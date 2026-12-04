"""Simulador interativo realista da Célula Robótica 4-DOF (Servos MG90 + PCA9685 + ESP32) no MuJoCo.

Célula Industrial WEG by Schutz (Tudo em Azul):
1. Máquina CNC (`maquina_cnc.stl`): Ponto de processo onde o robô leva o Motor WEG (`motor_weg.stl`).
2. Esteira Industrial Azul: O robô deposita o Motor WEG no início da esteira após o processo na CNC;
   a esteira desloca o motor linearmente até a outra extremidade do alcance do robô.
3. Pallet Industrial Azul: O robô coleta o Motor WEG na saída da esteira e o deposita sobre o pallet,
   reiniciando o processo em loop contínuo de demonstração.

Uso:
  python sim/simulador.py                   # Abre em Modo Manual + Painel MG90/PCA9685
  python sim/simulador.py --desafio         # Já inicia executando o Loop CNC -> Esteira -> Pallet
  python sim/simulador.py --port COM3       # Conecta ao ESP32 na porta COM3 em tempo real
  python sim/simulador.py --no-gui          # Usa apenas a janela 3D do MuJoCo (sem painel Tkinter)
"""
import os
import sys
import time
import math
import ctypes
import argparse
import json
import csv
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
X64 = os.path.join(HERE, "x64")
if os.path.exists(X64):
    os.environ["PATH"] = X64 + os.pathsep + os.environ.get("PATH", "")
    for dll in ["dxil.dll", "libglapi.dll", "libgallium_wgl.dll", "opengl32.dll"]:
        p = os.path.join(X64, dll)
        if os.path.exists(p):
            try:
                ctypes.CDLL(p)
            except Exception:
                pass

import numpy as np
import mujoco
import mujoco.viewer

import socket

try:
    from ml_collision_avoidance import MLPCollisionShield
    ML_SHIELD = MLPCollisionShield()
except Exception:
    ML_SHIELD = None

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

XML_DEFAULT = os.path.abspath(os.path.join(HERE, "..", "models", "arm.xml"))

# Coordenadas exatas dos pivôs no frame neutro (extraídas do CAD / STLs em metros)
P_J1 = np.array([0.022828, 0.051405, 0.054312])
P_J2 = np.array([0.034824, 0.057804, 0.077586])
P_J3 = np.array([0.022953, 0.012061, 0.123375])
P_GRIP0 = np.array([0.023550, 0.126490, 0.106960])
Z_FLOOR = 0.030236
IK_VISUAL_FLOOR_CLEARANCE = 0.008   # Folga de 8 mm no centro da garra (~2 mm na ponta dos dedos)
HARDWARE_FLOOR_CLEARANCE = 0.008    # Mesma margem física fiel ao gêmeo digital sem bater no chão
BALL_SPAWN_POS = np.array([0.02355, 0.1558, 0.0410])
ROUTINE_FILE = os.path.join(HERE, "rotina_abb.json")
CALIBRATION_DIR = os.path.join(HERE, "logs_calibracao")
HOME_POSE_DEG = np.array([0.0, 0.0, 0.0, 0.0], dtype=float)

# Limites operacionais seguros de cada junta (evitam colisão mecânica entre elos e contra a base/chão)
J1_MIN_DEG, J1_MAX_DEG = -90.0, 90.0   # Base: 544 us .. 2400 us (tick 111 .. 492)
J2_MIN_DEG, J2_MAX_DEG = -76.0, 60.0   # Ombro: 690 us .. 2100 us (tick 141 .. 430) — alcança próximo ao solo
J3_MIN_DEG, J3_MAX_DEG = -19.0, 30.0   # Cotovelo: limites físicos reais medidos [-19.0°, +30.0°]
GARRA_MIN_DEG = 0.0                    # Garra fechada (0.0° = 1500 us / tick 307 = view_mockup.py)
GARRA_MAX_DEG = 38.0                   # Garra aberta (+38.0° = 1880 us / tick 385)

JOINT_MIN_DEGS = (J1_MIN_DEG, J2_MIN_DEG, J3_MIN_DEG, GARRA_MIN_DEG)
JOINT_MAX_DEGS = (J1_MAX_DEG, J2_MAX_DEG, J3_MAX_DEG, GARRA_MAX_DEG)

# Constantes seguras do Servo MG90 + PCA9685 (padrão oficial Arduino Servo.h / Wokwi)
PCA9685_FREQ_HZ = 50.0
MG90_MIN_US = 544.0      # -90.0° (tick ~111)
MG90_CENTER_US = 1500.0  #   0.0° (tick 307 — Pose do view_mockup.py)
MG90_MAX_US = 2400.0     # +90.0° (tick ~492)

# Direção física dos 4 servos no ESP32 real (+1 normal, -1 invertido).
# O simulador envia ângulos lógicos do MuJoCo e configura o ESP32 com DIR:1,1,-1,1 na conexão
# para evitar dupla inversão e manter a proteção cinemática do firmware alinhada ao modelo 3D.
PHYSICAL_SERVO_DIRS = [+1.0, +1.0, -1.0, +1.0]


def j3_min_safe_for_j2(j2_deg: float) -> float:
    """Retorna o ângulo mínimo permitido para o cotovelo J3 em função do ombro J2
    para manter pelo menos 8 mm de folga no centro da garra (~2 mm na ponta dos dedos).
    """
    if j2_deg >= -36.0:
        return J3_MIN_DEG
    val = 0.00946 * (j2_deg * j2_deg) - 0.1579 * j2_deg - 36.96
    return max(J3_MIN_DEG, min(J3_MAX_DEG, val))


def clamp_safe_workspace(j1_deg: float, j2_deg: float, j3_deg: float, j4_deg: float,
                         enforce_floor: bool = True):
    """Aplica os limites individuais das 4 juntas e a restrição cinemática acoplada (J2, J3)
    contra colisão com o solo.
    """
    if use_ml and ML_SHIELD is not None and ML_SHIELD.loaded:
        return ML_SHIELD.project_safe_joints(j1_deg, j2_deg, j3_deg, j4_deg, safety_margin_mm=1.2)
    j1 = max(J1_MIN_DEG, min(J1_MAX_DEG, float(j1_deg)))
    j2 = max(J2_MIN_DEG, min(J2_MAX_DEG, float(j2_deg)))
    j3 = max(J3_MIN_DEG, min(J3_MAX_DEG, float(j3_deg)))
    if enforce_floor:
        j3 = max(j3_min_safe_for_j2(j2), j3)
    j4 = max(GARRA_MIN_DEG, min(GARRA_MAX_DEG, float(j4_deg)))
    return j1, j2, j3, j4


def deg_to_pca9685(deg: float, freq_hz: float = PCA9685_FREQ_HZ):
    """Converte o ângulo da junta (em graus, 0° = view_mockup.py) em (pulso_us, tick_12bit) do PCA9685."""
    clamped = max(-90.0, min(90.0, float(deg)))
    if clamped >= 0.0:
        pulse_us = MG90_CENTER_US + (clamped / 90.0) * (MG90_MAX_US - MG90_CENTER_US)
    else:
        pulse_us = MG90_CENTER_US + (clamped / 90.0) * (MG90_CENTER_US - MG90_MIN_US)
    period_us = 1_000_000.0 / freq_hz
    tick = int(round((pulse_us / period_us) * 4096.0))
    tick = max(0, min(4095, tick))
    return pulse_us, tick


def fk_grip_xyz(j1_deg: float, j2_deg: float, j3_deg: float) -> np.ndarray:
    """Cinemática Direta analítica exata do centro da garra (idêntica ao site `grip_center`)."""
    j1, j2, j3 = math.radians(j1_deg), math.radians(j2_deg), math.radians(j3_deg)
    c3, s3 = math.cos(j3), math.sin(j3)
    v3 = P_GRIP0 - P_J3
    p = np.array([
        P_J3[0] + v3[0],
        P_J3[1] + c3 * v3[1] - s3 * v3[2],
        P_J3[2] + s3 * v3[1] + c3 * v3[2],
    ])

    c2, s2 = math.cos(j2), math.sin(j2)
    v2 = p - P_J2
    p = np.array([
        P_J2[0] + v2[0],
        P_J2[1] + c2 * v2[1] - s2 * v2[2],
        P_J2[2] + s2 * v2[1] + c2 * v2[2],
    ])

    c1, s1 = math.cos(j1), math.sin(j1)
    dx, dy = p[0] - P_J1[0], p[1] - P_J1[1]
    return np.array([P_J1[0] + c1 * dx - s1 * dy, P_J1[1] + s1 * dx + c1 * dy, p[2]])


def solve_ik_3d(x: float, y: float, z: float,
                floor_clearance: float = IK_VISUAL_FLOOR_CLEARANCE):
    """Cinemática Inversa 3D analítica para posicionar o centro da garra em (x, y, z).

    Retorna (j1_deg, j2_deg, j3_deg) dentro dos limites operacionais seguros e sem colisão com o solo,
    ou None se o ponto estiver fora do alcance seguro.
    """
    z_safe = max(float(z), Z_FLOOR + floor_clearance)
    dx = x - P_J1[0]
    dy = y - P_J1[1]
    r_xy = math.hypot(dx, dy)
    dx0 = P_GRIP0[0] - P_J1[0]
    if r_xy < abs(dx0) + 0.045:
        return None

    y_local = math.sqrt(max(1e-8, r_xy * r_xy - dx0 * dx0))
    j1 = math.atan2(-dx, dy) + math.atan2(dx0, y_local)
    y_eq = P_J1[1] + y_local

    v1_y, v1_z = P_J3[1] - P_J2[1], P_J3[2] - P_J2[2]
    v2_y, v2_z = P_GRIP0[1] - P_J3[1], P_GRIP0[2] - P_J3[2]
    L1 = math.hypot(v1_y, v1_z)
    L2 = math.hypot(v2_y, v2_z)
    phi1 = math.atan2(v1_z, v1_y)
    phi2 = math.atan2(v2_z, v2_y)

    Dy = y_eq - P_J2[1]
    Dz = z_safe - P_J2[2]
    D = math.hypot(Dy, Dz)
    cos_alpha = (D * D - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    if abs(cos_alpha) > 1.0:
        return None

    best = None
    for sgn in (-1.0, 1.0):
        alpha = sgn * math.acos(cos_alpha)
        j3 = alpha - (phi2 - phi1)
        theta_D = math.atan2(Dz, Dy)
        beta = math.atan2(L2 * math.sin(alpha), L1 + L2 * math.cos(alpha))
        j2 = theta_D - phi1 - beta
        j1_d, j2_d, j3_d = math.degrees(j1), math.degrees(j2), math.degrees(j3)
        if J1_MIN_DEG <= j1_d <= J1_MAX_DEG and J2_MIN_DEG <= j2_d <= J2_MAX_DEG and J3_MIN_DEG <= j3_d <= J3_MAX_DEG:
            _, cj2, cj3, _ = clamp_safe_workspace(j1_d, j2_d, j3_d, 0.0, use_ml=False)
            score = j2_d
            if best is None or score < best[0]:
                best = (score, j1_d, cj2, cj3)
    return best[1:] if best else None


def _find_workpiece_body_id(model: mujoco.MjModel) -> int:
    for name in ("motor_weg", "bolinha"):
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
        if bid >= 0:
            return bid
    return -1


def _find_workpiece_joint_id(model: mujoco.MjModel) -> int:
    for name in ("motor_free", "bolinha_free"):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid >= 0:
            return jid
    return -1


def set_workpiece_pose(model: mujoco.MjModel, data: mujoco.MjData, pos, yaw_deg: float = -72.86):
    """Posiciona o Motor WEG com orientação vertical alinhada ao ângulo yaw_deg e velocidade zero."""
    jnt_id = _find_workpiece_joint_id(model)
    if jnt_id >= 0:
        qpos_adr = model.jnt_qposadr[jnt_id]
        qvel_adr = model.jnt_dofadr[jnt_id]
        half_yaw = math.radians(yaw_deg) * 0.5
        data.qpos[qpos_adr : qpos_adr + 3] = pos
        data.qpos[qpos_adr + 3 : qpos_adr + 7] = [math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw)]
        data.qvel[qvel_adr : qvel_adr + 6] = 0.0


def reset_ball(model: mujoco.MjModel, data: mujoco.MjData, pos=BALL_SPAWN_POS):
    """Reposiciona o Motor WEG suavemente na estação inicial com velocidade zero."""
    set_workpiece_pose(model, data, pos, yaw_deg=-72.86)
    mujoco.mj_forward(model, data)


class ESP32SerialBridge:
    """Ponte híbrida (TCP Socket para Wokwi localhost:4000 / PySerial para COMx USB) entre MuJoCo e ESP32."""

    def __init__(self, port: str = "", baud: int = 115200):
        self.port = port
        self.baud = baud
        self.ser = None
        self.sock = None
        self.last_send_time = 0.0
        self.last_auto_probe = 0.0
        self.last_sent_cmd = ""
        self.auto_wokwi = not bool(port)
        self.rx_buffer = ""
        self.last_rx_line = ""
        self.status_msg = "Aguardando Wokwi (localhost:4000)..." if not port else f"Conectando em {port}..."
        if port:
            self.connect(port)
        else:
            self.try_auto_connect_wokwi()

    @property
    def is_connected(self) -> bool:
        if self.sock is not None:
            return True
        return self.ser is not None and self.ser.is_open

    def try_auto_connect_wokwi(self) -> bool:
        if self.is_connected or not self.auto_wokwi:
            return self.is_connected
        now = time.time()
        if (now - self.last_auto_probe) < 1.0:
            return False
        self.last_auto_probe = now
        return self.connect("wokwi", quiet=True)

    def connect(self, port: str, quiet: bool = False) -> bool:
        self.disconnect()
        target = port.strip()
        if not target or target.lower() in ("wokwi", "localhost:4000", "4000", "rfc2217://localhost:4000"):
            try:
                sock = socket.create_connection(("localhost", 4000), timeout=0.15)
                sock.sendall(b"\n")
                sock.setblocking(False)
                self.sock = sock
                self.rx_buffer = ""
                self.port = "wokwi"
                self.status_msg = "Conectado: Wokwi (localhost:4000)"
                print("[ESP32 Wokwi] Conectado com sucesso em localhost:4000!", flush=True)
                return True
            except Exception as e:
                self.sock = None
                self.status_msg = "Wokwi (porta 4000) aguardando Play..."
                if not quiet:
                    print(f"[ESP32 Wokwi] Porta localhost:4000 ainda fechada ({e})", flush=True)
                return False

        if serial is None:
            self.status_msg = "pyserial não instalado"
            return False
        try:
            ser = serial.Serial()
            ser.port = target
            ser.baudrate = self.baud
            ser.timeout = 0.0
            ser.write_timeout = 0.05
            ser.dtr = False
            ser.rts = False
            ser.open()
            ser.dtr = False
            ser.rts = False
            ser.reset_input_buffer()
            ser.reset_output_buffer()
            self.ser = ser
            self.port = target
            self.auto_wokwi = False
            self.last_sent_cmd = ""
            self.status_msg = f"Conectado: {target}"
            print(f"[ESP32 Serial] Conectado em {target} ({self.baud} baud)", flush=True)
            # Limpa qualquer lixo inicial no buffer UART do ESP32 e sincroniza direção física
            time.sleep(0.12)
            ser.reset_input_buffer()
            dir_cmd = "\nDIR:" + ",".join("1" if d >= 0 else "-1" for d in PHYSICAL_SERVO_DIRS)
            self.send_command(dir_cmd)
            return True
        except Exception as e:
            self.ser = None
            self.status_msg = f"Sem conexão ({target})"
            if not quiet:
                print(f"[ESP32 Serial] Falha ao abrir {target}: {e}", flush=True)
            return False

    def disconnect(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.status_msg = "Desconectado"

    def poll_incoming(self):
        if not self.is_connected:
            return
        try:
            raw = ""
            if self.sock is not None:
                try:
                    data = self.sock.recv(4096)
                    if data == b"":
                        self.disconnect()
                        return
                    raw = data.decode("utf-8", errors="replace")
                except BlockingIOError:
                    return
            elif self.ser is not None:
                waiting = self.ser.in_waiting
                if waiting > 0:
                    raw = self.ser.read(waiting).decode("utf-8", errors="replace")
            if not raw:
                return
            self.rx_buffer += raw
            while "\n" in self.rx_buffer:
                line, self.rx_buffer = self.rx_buffer.split("\n", 1)
                line_s = line.strip()
                if line_s:
                    self.last_rx_line = line_s
                    print(f"[ESP32 -> PC] {line_s}", flush=True)
                    if self.ser is not None and "BRACO ROBOTICO" in line_s:
                        dir_cmd = "DIR:" + ",".join("1" if d >= 0 else "-1" for d in PHYSICAL_SERVO_DIRS)
                        self.send_command(dir_cmd)
        except Exception:
            self.disconnect()

    def send_command(self, line: str):
        if not self.is_connected:
            self.try_auto_connect_wokwi()
        if not self.is_connected:
            return
        try:
            if not line.endswith("\n"):
                line += "\n"
            payload = line.encode("ascii", errors="ignore")
            if self.sock is not None:
                self.sock.sendall(payload)
            elif self.ser is not None:
                self.ser.write(payload)
        except Exception as e:
            if serial is not None and isinstance(e, serial.SerialTimeoutException):
                try:
                    self.ser.reset_output_buffer()
                except Exception:
                    pass
                return
            self.status_msg = f"Erro envio: {e}"
            self.disconnect()

    def stream_joints_deg(self, degs):
        """Envia S:j1,j2,j3,j4 em até 50 Hz (a cada 20 ms) quando há mudança, sem congestionar a UART."""
        if not self.is_connected:
            self.try_auto_connect_wokwi()
            if not self.is_connected:
                return
        self.poll_incoming()
        now = time.time()
        cmd = f"S:{degs[0]:.1f},{degs[1]:.1f},{degs[2]:.1f},{degs[3]:.1f}\n"
        changed = (cmd != self.last_sent_cmd)
        min_interval = 0.020 if changed else 0.500
        if (now - self.last_send_time) < min_interval:
            return
        self.last_send_time = now
        self.last_sent_cmd = cmd
        self.send_command(cmd)


class PickAndDropLoopController:
    """Máquina de estados para a Célula Industrial em Loop Contínuo:
    1. Pega o Motor WEG e leva até a Máquina CNC (maquina_cnc.stl)
    2. Motor WEG recebe o processo industrial na Máquina CNC
    3. Robô retira o Motor WEG da CNC e o coloca no início da Esteira
    4. A Esteira desloca o Motor WEG até a outra extremidade do robô
    5. O robô pega o Motor WEG no fim da Esteira e o coloca no Pallet
    """

    GRIP_OPEN_DEG = 34.0
    GRIP_CLOSED_DEG = 5.0
    HOVER_DZ = 0.025

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        self.model = model
        self.data = data
        self.ball_id = _find_workpiece_body_id(model)
        self.motor_jnt_id = _find_workpiece_joint_id(model)
        self.grip_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "grip_center")
        self.cnc_ponteira_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "cnc_ponteira")
        self.friso_ids = [
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"friso_{i}")
            for i in range(1, 7)
        ]
        self.friso_base_x = [-0.045, -0.027, -0.009, 0.009, 0.027, 0.045]
        self.belt_offset = 0.0

        # Pré-calcula as soluções analíticas de Cinemática Inversa 3D com folga sólida sobre os plates
        self.ik_cnc_grasp = solve_ik_3d(STATION_CNC_POS[0], STATION_CNC_POS[1], STATION_CNC_POS[2] + GRASP_CLEARANCE_DZ)
        self.ik_cnc_hover = solve_ik_3d(STATION_CNC_POS[0], STATION_CNC_POS[1], STATION_CNC_POS[2] + self.HOVER_DZ)

        self.ik_conv_in_grasp = solve_ik_3d(STATION_CONV_IN_POS[0], STATION_CONV_IN_POS[1], STATION_CONV_IN_POS[2] + GRASP_CLEARANCE_DZ)
        self.ik_conv_in_hover = solve_ik_3d(STATION_CONV_IN_POS[0], STATION_CONV_IN_POS[1], STATION_CONV_IN_POS[2] + self.HOVER_DZ)

        self.ik_conv_out_grasp = solve_ik_3d(STATION_CONV_OUT_POS[0], STATION_CONV_OUT_POS[1], STATION_CONV_OUT_POS[2] + GRASP_CLEARANCE_DZ)
        self.ik_conv_out_hover = solve_ik_3d(STATION_CONV_OUT_POS[0], STATION_CONV_OUT_POS[1], STATION_CONV_OUT_POS[2] + self.HOVER_DZ)

        self.ik_pallet_grasp = solve_ik_3d(STATION_PALLET_POS[0], STATION_PALLET_POS[1], STATION_PALLET_POS[2] + GRASP_CLEARANCE_DZ)
        self.ik_pallet_hover = solve_ik_3d(STATION_PALLET_POS[0], STATION_PALLET_POS[1], STATION_PALLET_POS[2] + self.HOVER_DZ)

        self.cycle_count = 0
        self.phase_idx = 0
        self.phase_time = 0.0
        self.phase_duration = 0.8
        self.start_ctrl_deg = np.zeros(4)
        self.target_ctrl_deg = np.zeros(4)
        self.motor_state = "pallet"  # 'gripper', 'cnc', 'conv_in', 'conveyor_moving', 'conv_out', 'pallet'
        self.status_text = "Pronto"

    def start(self):
        self.phase_idx = 0
        set_workpiece_pose(self.model, self.data, STATION_PALLET_POS, yaw_deg=self.ik_pallet_grasp[0])
        self.motor_state = "pallet"
        self._prepare_next_cycle()

    def _current_ctrl_deg(self) -> np.ndarray:
        return np.degrees(self.data.ctrl[:4].copy())

    def _ensure_ball_reachable(self):
        bx, by, bz = self.data.xpos[self.ball_id]
        sol_h = solve_ik_3d(bx, by, 0.072)
        sol_g = solve_ik_3d(bx, by, 0.0405)
        if sol_h is None or sol_g is None or bz < Z_FLOOR - 0.01:
            reset_ball(self.model, self.data, BALL_SPAWN_POS)
            bx, by, bz = self.data.xpos[self.ball_id]
            sol_h = solve_ik_3d(bx, by, 0.072)
            sol_g = solve_ik_3d(bx, by, 0.0405)
        self.sol_hover = sol_h
        self.sol_grasp = sol_g

    def _prepare_next_cycle(self):
        self.cycle_count += 1
        self._enter_phase(1)

    def _enter_phase(self, phase: int):
        self.phase_idx = phase
        self.phase_time = 0.0
        self.start_ctrl_deg = self._current_ctrl_deg()

        # 12 fases com separação entre giro aéreo (hover) e descida vertical (grasp):
        if phase == 1:
            # Desce no Pallet com a garra aberta e fecha no final para coletar o Motor WEG
            j1, j2, j3 = self.ik_pallet_grasp
            self.target_ctrl_deg = np.array([j1, j2, j3, self.GRIP_CLOSED_DEG])
            self.phase_duration = 0.85
            self.motor_state = "pallet"
            self.status_text = f"Ciclo #{self.cycle_count} · 1/6 Coletando Motor WEG no Pallet"
        elif phase == 2:
            # Sobe do Pallet e gira por cima até a Máquina CNC (hover CNC)
            j1, j2, j3 = self.ik_cnc_hover
            self.target_ctrl_deg = np.array([j1, j2, j3, self.GRIP_CLOSED_DEG])
            self.phase_duration = 1.15
            self.motor_state = "gripper"
            self.status_text = f"Ciclo #{self.cycle_count} · 1/6 Levando Motor WEG até a Máquina CNC"
        elif phase == 3:
            # Desce verticalmente posicionando o Motor WEG na bancada da Máquina CNC
            j1, j2, j3 = self.ik_cnc_grasp
            self.target_ctrl_deg = np.array([j1, j2, j3, self.GRIP_CLOSED_DEG])
            self.phase_duration = 0.75
            self.motor_state = "gripper"
            self.status_text = f"Ciclo #{self.cycle_count} · 1/6 Posicionando Motor WEG na Máquina CNC"
        elif phase == 4:
            # Abre a garra e recua levemente acima enquanto a Máquina CNC executa o processo
            j1, j2, j3 = self.ik_cnc_hover
            self.target_ctrl_deg = np.array([j1, j2, j3, self.GRIP_OPEN_DEG])
            self.phase_duration = 1.05
            self.motor_state = "cnc"
            self.status_text = f"Ciclo #{self.cycle_count} · 2/6 Máquina CNC executando processo no Motor WEG"
        elif phase == 5:
            # Desce na CNC e fecha a garra para retirar o Motor WEG processado
            j1, j2, j3 = self.ik_cnc_grasp
            self.target_ctrl_deg = np.array([j1, j2, j3, self.GRIP_CLOSED_DEG])
            self.phase_duration = 0.70
            self.motor_state = "cnc"
            self.status_text = f"Ciclo #{self.cycle_count} · 3/6 Retirando Motor WEG processado da CNC"
        elif phase == 6:
            # Sobe da CNC e gira até acima do início da Esteira (hover CONV_IN)
            j1, j2, j3 = self.ik_conv_in_hover
            self.target_ctrl_deg = np.array([j1, j2, j3, self.GRIP_CLOSED_DEG])
            self.phase_duration = 0.80
            self.motor_state = "gripper"
            self.status_text = f"Ciclo #{self.cycle_count} · 3/6 Levando Motor WEG para a Esteira"
        elif phase == 7:
            # Desce verticalmente e apoia o Motor WEG no início da Esteira
            j1, j2, j3 = self.ik_conv_in_grasp
            self.target_ctrl_deg = np.array([j1, j2, j3, self.GRIP_CLOSED_DEG])
            self.phase_duration = 0.70
            self.motor_state = "gripper"
            self.status_text = f"Ciclo #{self.cycle_count} · 3/6 Colocando Motor WEG no início da Esteira"
        elif phase == 8:
            # Abre a garra depositando na Esteira; Esteira desloca o motor até a outra extremidade
            # enquanto o robô sobe e vai aguardar na saída da Esteira (hover CONV_OUT)
            j1, j2, j3 = self.ik_conv_out_hover
            self.target_ctrl_deg = np.array([j1, j2, j3, self.GRIP_OPEN_DEG])
            self.phase_duration = 1.45
            self.motor_state = "conveyor_moving"
            self.status_text = f"Ciclo #{self.cycle_count} · 4/6 Esteira deslocando Motor WEG até a outra extremidade"
        elif phase == 9:
            # Motor chegou na outra extremidade da Esteira: robô desce e fecha a garra para pegá-lo
            j1, j2, j3 = self.ik_conv_out_grasp
            self.target_ctrl_deg = np.array([j1, j2, j3, self.GRIP_CLOSED_DEG])
            self.phase_duration = 0.75
            self.motor_state = "conv_out"
            self.status_text = f"Ciclo #{self.cycle_count} · 5/6 Pegando Motor WEG na extremidade da Esteira"
        elif phase == 10:
            # Levanta da Esteira e gira por cima até acima do Pallet (hover PALLET)
            j1, j2, j3 = self.ik_pallet_hover
            self.target_ctrl_deg = np.array([j1, j2, j3, self.GRIP_CLOSED_DEG])
            self.phase_duration = 0.85
            self.motor_state = "gripper"
            self.status_text = f"Ciclo #{self.cycle_count} · 6/6 Levando Motor WEG para o Pallet"
        elif phase == 11:
            # Desce verticalmente e apoia o Motor WEG sobre o Pallet
            j1, j2, j3 = self.ik_pallet_grasp
            self.target_ctrl_deg = np.array([j1, j2, j3, self.GRIP_CLOSED_DEG])
            self.phase_duration = 0.75
            self.motor_state = "gripper"
            self.status_text = f"Ciclo #{self.cycle_count} · 6/6 Colocando Motor WEG no Pallet"
        elif phase == 12:
            # Abre a garra no Pallet e sobe exibindo a peça entregue no Pallet
            j1, j2, j3 = self.ik_pallet_hover
            self.target_ctrl_deg = np.array([j1, j2, j3, self.GRIP_OPEN_DEG])
            self.phase_duration = 0.75
            self.motor_state = "pallet"
            self.status_text = f"Ciclo #{self.cycle_count} · 6/6 Motor WEG entregue no Pallet!"

    def _update_environment_and_workpiece(self, dt: float, u: float):
        """Atualiza o transporte físico do Motor WEG, animação dos frisos da esteira e cabeçote da CNC."""
        if self.cnc_ponteira_id >= 0:
            if self.phase_idx == 4:
                stroke = 0.0080 * math.sin(math.pi * u)
                self.model.geom_pos[self.cnc_ponteira_id, 2] = 0.038 - stroke
            else:
                self.model.geom_pos[self.cnc_ponteira_id, 2] = 0.038

        if self.motor_jnt_id < 0:
            return

        if self.motor_state == "gripper" and self.grip_site_id >= 0:
            gpos = self.data.site_xpos[self.grip_site_id].copy()
            gpos[2] -= 0.0018
            cur_j1_deg = math.degrees(float(self.data.qpos[0]))
            set_workpiece_pose(self.model, self.data, gpos, yaw_deg=cur_j1_deg)
        elif self.motor_state == "cnc":
            set_workpiece_pose(self.model, self.data, STATION_CNC_POS, yaw_deg=self.ik_cnc_grasp[0])
        elif self.motor_state == "conv_in":
            set_workpiece_pose(self.model, self.data, STATION_CONV_IN_POS, yaw_deg=0.0)
        elif self.motor_state == "conveyor_moving":
            u_belt = min(1.0, max(0.0, (u - 0.06) / 0.88))
            pos = STATION_CONV_IN_POS + u_belt * (STATION_CONV_OUT_POS - STATION_CONV_IN_POS)
            yaw_interp = (1.0 - u_belt) * self.ik_conv_in_grasp[0] + u_belt * self.ik_conv_out_grasp[0]
            set_workpiece_pose(self.model, self.data, pos, yaw_deg=yaw_interp)

            if 0.06 <= u <= 0.94:
                self.belt_offset = (self.belt_offset + 0.088 * dt) % 0.018
                for idx, gid in enumerate(self.friso_ids):
                    if gid >= 0:
                        bx = self.friso_base_x[idx] + self.belt_offset - 0.009
                        self.model.geom_pos[gid, 0] = bx
        elif self.motor_state == "conv_out":
            set_workpiece_pose(self.model, self.data, STATION_CONV_OUT_POS, yaw_deg=self.ik_conv_out_grasp[0])
        elif self.motor_state == "pallet":
            set_workpiece_pose(self.model, self.data, STATION_PALLET_POS, yaw_deg=self.ik_pallet_grasp[0])

    def step(self, dt: float) -> np.ndarray:
        if self.phase_idx == 0:
            self.start()

        self.phase_time += dt
        u = min(1.0, self.phase_time / max(1e-4, self.phase_duration))
        # Atinge o comando-alvo em 70% da fase e mantém 30% de estabilização física nos servos
        u_move = min(1.0, u / 0.70)
        alpha = 0.5 * (1.0 - math.cos(math.pi * u_move))
        cmd_deg = self.start_ctrl_deg + alpha * (self.target_ctrl_deg - self.start_ctrl_deg)

        # Arco aéreo anti-colisão planejado por Machine Learning nas transições entre estações (Fases 2, 6, 8, 10)
        if self.phase_idx in (2, 6, 8, 10):
            arc_lift = 14.0 * math.sin(math.pi * u_move)
            cmd_deg[1] = min(0.0, cmd_deg[1] + arc_lift)

        # Nas fases de coleta (1, 5, 9), mantém a garra aberta durante a descida e fecha nos últimos 30%
        if self.phase_idx in (1, 5, 9):
            if u < 0.70:
                cmd_deg[3] = self.GRIP_OPEN_DEG
            else:
                u_grip = min(1.0, (u - 0.70) / 0.25)
                cmd_deg[3] = self.GRIP_OPEN_DEG + u_grip * (self.GRIP_CLOSED_DEG - self.GRIP_OPEN_DEG)

        self._update_environment_and_workpiece(dt, u)

        if u >= 1.0:
            cur_q_deg = np.degrees(self.data.qpos[:3])
            pos_err = float(np.max(np.abs(cur_q_deg - self.target_ctrl_deg[:3])))
            if pos_err < 3.2 or self.phase_time >= self.phase_duration + 0.45:
                if self.phase_idx < 12:
                    self._enter_phase(self.phase_idx + 1)
                else:
                    self._prepare_next_cycle()

        return cmd_deg


class ManeuverController:
    """Manobra cíclica segura dentro dos limites reais medidos de cada junta."""

    WAYPOINTS = [
        (-75.0, -30.0,  22.0,  4.0),
        (-45.0, -55.0,  26.0, 32.0),
        (  0.0, -45.0,  20.0,  4.0),
        ( 45.0, -55.0,  26.0, 32.0),
        ( 75.0, -30.0,  22.0,  4.0),
        ( 45.0,  20.0,  -8.0, 32.0),
        (  0.0,  30.0, -14.0,  4.0),
        (-45.0,  20.0,  -8.0, 32.0),
        (  0.0,   0.0,   0.0,  0.0),
    ]

    def __init__(self):
        self.index = 0
        self.phase_time = 0.0
        self.phase_duration = 1.8
        self.start_deg = np.zeros(4)
        self.target_deg = np.zeros(4)

    def start(self, current_deg):
        self.index = 0
        self.phase_time = 0.0
        self.start_deg = np.array(current_deg, dtype=float)
        self.target_deg = self._waypoint(self.index)

    def _waypoint(self, index):
        return np.array(clamp_safe_workspace(*self.WAYPOINTS[index]), dtype=float)

    def step(self, dt, current_deg):
        if self.phase_time == 0.0 and np.allclose(self.target_deg, 0.0):
            self.start(current_deg)
        self.phase_time += dt
        u = min(1.0, self.phase_time / self.phase_duration)
        alpha = 0.5 * (1.0 - math.cos(math.pi * u))
        result = self.start_deg + alpha * (self.target_deg - self.start_deg)
        if u >= 1.0:
            self.index = (self.index + 1) % len(self.WAYPOINTS)
            self.start_deg = self.target_deg.copy()
            self.target_deg = self._waypoint(self.index)
            self.phase_time = 0.0
        return result


class ABBRoutineManager:
    """Sistema Teach & Play estilo ABB: grava movimentos manuais, gera mapa HOME->Início->Rotina->HOME e executa."""

    def __init__(self, filepath: str = ROUTINE_FILE):
        self.filepath = filepath
        self.recording = False
        self.playing = False
        self.loop_enabled = False

        self.raw_waypoints = []
        self.home_to_start = []
        self.waypoints = []
        self.end_to_home = []

        self.exec_queue = []
        self.exec_idx = 0
        self.seg_time = 0.0
        self.seg_duration = 0.4
        self.seg_start_deg = HOME_POSE_DEG.copy()
        self.in_dwell = False
        self.dwell_time = 0.0
        self.cycle_count = 0
        self.current_stage = "PRONTO"
        self.status_text = "Sem rotina"

        self._last_captured = HOME_POSE_DEG.copy()
        self._prev_sample = HOME_POSE_DEG.copy()
        self._still_time = 0.0
        self._waiting_first_move = False
        self.load()

    @property
    def has_routine(self) -> bool:
        return len(self.waypoints) > 0

    @staticmethod
    def _safe_clearance_pose(pose):
        """Gera uma pose intermediária elevada quando a pose alvo fica baixa ou distante em J1."""
        j1, j2, j3, j4 = [float(v) for v in pose]
        gz = fk_grip_xyz(j1, j2, j3)[2]
        if gz >= (Z_FLOOR + 0.055) and not (abs(j1) > 15.0 and j2 < -28.0):
            return None
        j2_app = max(j2, -32.0)
        j3_app = max(j3, 16.0)
        while j3_app < J3_MAX_DEG and fk_grip_xyz(j1, j2_app, j3_app)[2] < (Z_FLOOR + 0.065):
            j3_app = min(J3_MAX_DEG, j3_app + 1.0)
        while j2_app < J2_MAX_DEG and fk_grip_xyz(j1, j2_app, j3_app)[2] < (Z_FLOOR + 0.065):
            j2_app = min(J2_MAX_DEG, j2_app + 1.0)
        c = clamp_safe_workspace(j1, j2_app, j3_app, j4)
        return [round(v, 2) for v in c]

    def start_recording(self, current_deg):
        cur = np.array(clamp_safe_workspace(*current_deg), dtype=float)
        self.playing = False
        self.recording = True
        self.raw_waypoints = []
        self._last_captured = cur.copy()
        self._prev_sample = cur.copy()
        self._still_time = 0.0
        if np.max(np.abs(cur - HOME_POSE_DEG)) >= 1.5:
            self._waiting_first_move = False
            self.raw_waypoints.append({
                "deg": [round(float(v), 2) for v in cur],
                "dwell": 0.0,
            })
        else:
            self._waiting_first_move = True
        self.status_text = f"GRAVANDO ({len(self.raw_waypoints)} pts)"
        print("[Rotina ABB] Gravacao iniciada! Mova os eixos manualmente e clique em PARAR ao finalizar.", flush=True)

    def record_tick(self, current_deg, dt: float):
        if not self.recording:
            return
        cur = np.array(current_deg, dtype=float)
        if self._waiting_first_move:
            if np.max(np.abs(cur - HOME_POSE_DEG)) >= 1.5:
                self._waiting_first_move = False
                self._last_captured = cur.copy()
                self.raw_waypoints.append({
                    "deg": [round(float(v), 2) for v in cur],
                    "dwell": 0.0,
                })
                self._still_time = 0.0
            self._prev_sample = cur.copy()
            return

        delta_last = float(np.max(np.abs(cur - self._last_captured)))
        speed_est = float(np.max(np.abs(cur - self._prev_sample))) / max(dt, 1e-4)

        if delta_last >= 4.0:
            self.raw_waypoints.append({
                "deg": [round(float(v), 2) for v in cur],
                "dwell": 0.0,
            })
            self._last_captured = cur.copy()
            self._still_time = 0.0
        elif speed_est < 1.0:
            self._still_time += dt
            if self._still_time >= 0.25:
                if delta_last >= 0.8:
                    self.raw_waypoints.append({
                        "deg": [round(float(v), 2) for v in cur],
                        "dwell": 0.25,
                    })
                    self._last_captured = cur.copy()
                    self._still_time = 0.0
                elif self.raw_waypoints:
                    self.raw_waypoints[-1]["dwell"] = round(
                        min(1.5, float(self.raw_waypoints[-1]["dwell"]) + dt), 2
                    )
        else:
            self._still_time = 0.0

        self._prev_sample = cur.copy()
        self.status_text = f"GRAVANDO ({len(self.raw_waypoints)} pts)"

    def stop_recording(self, current_deg) -> bool:
        if not self.recording:
            return False
        self.recording = False
        cur = np.array(clamp_safe_workspace(*current_deg), dtype=float)
        if not self._waiting_first_move and np.max(np.abs(cur - self._last_captured)) >= 0.6:
            self.raw_waypoints.append({
                "deg": [round(float(v), 2) for v in cur],
                "dwell": 0.15,
            })

        # Remove eventuais pontos iniciais ainda parados na HOME
        while len(self.raw_waypoints) > 1 and max(abs(v) for v in self.raw_waypoints[0]["deg"]) < 1.5:
            self.raw_waypoints.pop(0)

        if len(self.raw_waypoints) == 0:
            self.load()
            self.status_text = "Nenhum movimento gravado"
            print("[Rotina ABB] Nenhum movimento significativo foi gravado.", flush=True)
            return False

        self.build_transition_map()
        self.save()
        self.print_map()
        self.status_text = f"Rotina salva ({len(self.waypoints)} pts)"
        return True

    def build_transition_map(self):
        """Constrói o mapa completo: HOME -> Início da Rotina -> Corpo -> Fim -> HOME."""
        self.waypoints = []
        for idx, wp in enumerate(self.raw_waypoints):
            c = clamp_safe_workspace(*wp["deg"])
            self.waypoints.append({
                "stage": "ROTINA",
                "label": f"Ponto {idx + 1}",
                "deg": [round(float(v), 2) for v in c],
                "dwell": float(wp.get("dwell", 0.0)),
            })

        start_deg = self.waypoints[0]["deg"]
        end_deg = self.waypoints[-1]["deg"]

        self.home_to_start = []
        app_pose = self._safe_clearance_pose(start_deg)
        if app_pose is not None:
            self.home_to_start.append({
                "stage": "HOME->INICIO",
                "label": "Aproximacao segura",
                "deg": app_pose,
                "dwell": 0.08,
            })
        self.home_to_start.append({
            "stage": "HOME->INICIO",
            "label": "Inicio da rotina",
            "deg": start_deg,
            "dwell": 0.10,
        })

        self.end_to_home = []
        ret_pose = self._safe_clearance_pose(end_deg)
        if ret_pose is not None:
            self.end_to_home.append({
                "stage": "FIM->HOME",
                "label": "Recuo seguro",
                "deg": ret_pose,
                "dwell": 0.08,
            })
        self.end_to_home.append({
            "stage": "FIM->HOME",
            "label": "Retorno a HOME",
            "deg": [0.0, 0.0, 0.0, 0.0],
            "dwell": 0.15,
        })

    def save(self):
        data = {
            "version": 1,
            "home": [0.0, 0.0, 0.0, 0.0],
            "home_to_start": self.home_to_start,
            "waypoints": self.waypoints,
            "end_to_home": self.end_to_home,
        }
        try:
            with open(self.filepath, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=2, ensure_ascii=False)
        except Exception as e:
            print(f"[Rotina ABB] Aviso ao salvar {self.filepath}: {e}", flush=True)

    def load(self) -> bool:
        if not os.path.exists(self.filepath):
            return False
        try:
            with open(self.filepath, "r", encoding="utf-8") as f:
                data = json.load(f)
            wps = data.get("waypoints", [])
            if not wps:
                return False
            self.raw_waypoints = [{"deg": w["deg"], "dwell": w.get("dwell", 0.0)} for w in wps]
            self.build_transition_map()
            self.status_text = f"Rotina pronta ({len(self.waypoints)} pts)"
            return True
        except Exception:
            return False

    def print_map(self):
        print("\n" + "=" * 68, flush=True)
        print("MAPA DA ROTINA ABB GRAVADA (HOME -> ROTINA -> HOME)", flush=True)
        print("=" * 68, flush=True)
        print("  [1] SAIDA DE HOME [0.0, 0.0, 0.0, 0.0] -> INICIO:")
        for st in self.home_to_start:
            print(f"      -> {st['label']}: {st['deg']}")
        print(f"  [2] ROTINA PRINCIPAL ({len(self.waypoints)} pontos):")
        print(f"      Inicio: {self.waypoints[0]['deg']}  ...  Fim: {self.waypoints[-1]['deg']}")
        print("  [3] ULTIMA ACAO -> RETORNO A HOME:")
        for st in self.end_to_home:
            print(f"      -> {st['label']}: {st['deg']}")
        print("=" * 68 + "\n", flush=True)

    def _build_exec_queue(self, current_deg):
        q = []
        cur = np.array(current_deg, dtype=float)
        if np.max(np.abs(cur - HOME_POSE_DEG)) > 1.5:
            ret = self._safe_clearance_pose(cur)
            if ret is not None:
                q.append({"stage": "INDO->HOME", "label": "Recuo seguro", "deg": ret, "dwell": 0.05})
            q.append({"stage": "INDO->HOME", "label": "Ir para HOME", "deg": [0.0, 0.0, 0.0, 0.0], "dwell": 0.15})
        q.extend(self.home_to_start)
        if len(self.waypoints) > 1:
            q.extend(self.waypoints[1:])
        q.extend(self.end_to_home)
        return q

    def _prepare_segment(self, idx: int, start_deg: np.ndarray, speed_deg_s: float):
        self.exec_idx = idx
        self.seg_time = 0.0
        self.in_dwell = False
        self.dwell_time = 0.0
        self.seg_start_deg = np.array(start_deg, dtype=float)
        target = np.array(self.exec_queue[idx]["deg"], dtype=float)
        dist = float(np.max(np.abs(target - self.seg_start_deg)))
        spd = max(20.0, float(speed_deg_s))
        self.seg_duration = max(0.06, dist / spd)
        self.current_stage = self.exec_queue[idx]["stage"]

    def start_playback(self, current_deg, speed_deg_s: float) -> bool:
        if not self.has_routine:
            self.status_text = "Sem rotina gravada"
            print("[Rotina ABB] Nenhuma rotina gravada ainda. Clique em GRAVAR primeiro!", flush=True)
            return False
        self.recording = False
        self.playing = True
        self.cycle_count += 1
        self.exec_queue = self._build_exec_queue(current_deg)
        self._prepare_segment(0, np.array(current_deg, dtype=float), speed_deg_s)
        self.status_text = f"PLAY #{self.cycle_count} · {self.current_stage}"
        return True

    def stop_playback(self):
        self.playing = False
        self.current_stage = "PRONTO"
        self.status_text = f"Rotina pronta ({len(self.waypoints)} pts)" if self.has_routine else "Sem rotina"

    def step_playback(self, dt: float, speed_deg_s: float):
        """Avança um passo da execução; retorna (deg_array, finished_cycle_bool)."""
        if not self.playing or not self.exec_queue:
            return HOME_POSE_DEG.copy(), True

        seg = self.exec_queue[self.exec_idx]
        target = np.array(seg["deg"], dtype=float)

        if self.in_dwell:
            self.dwell_time += dt
            if self.dwell_time < float(seg.get("dwell", 0.0)):
                return target, False
            next_idx = self.exec_idx + 1
            if next_idx < len(self.exec_queue):
                self._prepare_segment(next_idx, target, speed_deg_s)
                self.status_text = f"PLAY #{self.cycle_count} · {self.current_stage}"
                return target, False
            if self.loop_enabled:
                self.cycle_count += 1
                self.exec_queue = self._build_exec_queue(target)
                self._prepare_segment(0, target, speed_deg_s)
                self.status_text = f"PLAY #{self.cycle_count} · {self.current_stage}"
                return target, False
            self.playing = False
            self.current_stage = "HOME"
            self.status_text = "Rotina concluida (HOME)"
            return HOME_POSE_DEG.copy(), True

        self.seg_time += dt
        u = min(1.0, self.seg_time / max(1e-4, self.seg_duration))
        alpha = 0.5 * (1.0 - math.cos(math.pi * u))
        pose = self.seg_start_deg + alpha * (target - self.seg_start_deg)
        if u >= 1.0:
            if float(seg.get("dwell", 0.0)) > 0.01:
                self.in_dwell = True
                self.dwell_time = 0.0
                return target, False
            next_idx = self.exec_idx + 1
            if next_idx < len(self.exec_queue):
                self._prepare_segment(next_idx, target, speed_deg_s)
                self.status_text = f"PLAY #{self.cycle_count} · {self.current_stage}"
                return target, False
            if self.loop_enabled:
                self.cycle_count += 1
                self.exec_queue = self._build_exec_queue(target)
                self._prepare_segment(0, target, speed_deg_s)
                self.status_text = f"PLAY #{self.cycle_count} · {self.current_stage}"
                return target, False
            self.playing = False
            self.current_stage = "HOME"
            self.status_text = "Rotina concluida (HOME)"
            return HOME_POSE_DEG.copy(), True
        return pose, False


class CalibrationLogger:
    """Registra logs nomeados (ex: J3_MAX, J3_MIN, TOQUE_CHAO) e telemetria CSV para calibrar gêmeo vs robô real."""

    PRESET_TAGS = [
        ("J1_MIN", "Minimo J1 Base"),
        ("J1_ZERO", "Centro J1 Base"),
        ("J1_MAX", "Maximo J1 Base"),
        ("J2_MIN", "Minimo J2 Ombro"),
        ("J2_ZERO", "Vertical J2 Ombro"),
        ("J2_MAX", "Maximo J2 Ombro"),
        ("J3_MIN", "Minimo J3 Cotovelo"),
        ("J3_ZERO", "Horizontal J3"),
        ("J3_MAX", "Maximo J3 Cotovelo"),
        ("J4_MIN", "Garra Fechada Real"),
        ("J4_MAX", "Garra Aberta Real"),
        ("TOQUE_CHAO", "Tocou Chao Real"),
        ("ALTURA_BOLINHA", "Altura Bolinha Real"),
    ]

    def __init__(self, log_dir: str = CALIBRATION_DIR):
        self.log_dir = log_dir
        self.session_id = ""
        self.session_start = 0.0
        self.json_path = ""
        self.csv_path = ""
        self.summary_path = os.path.join(self.log_dir, "ultimo_resumo_calibracao.json")
        self.snapshots = []
        self.summary_by_tag = {}
        self.telemetry_active = False
        self.last_telem_time = 0.0
        self.last_telem_cmd = None

    def ensure_session(self):
        if self.session_id:
            return
        os.makedirs(self.log_dir, exist_ok=True)
        self.session_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.session_start = time.time()
        self.json_path = os.path.join(self.log_dir, f"calibracao_{self.session_id}.json")
        self.csv_path = os.path.join(self.log_dir, f"telemetria_{self.session_id}.csv")
        with open(self.csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "elapsed_s", "timestamp", "mode", "tag",
                "j1_vis", "j2_vis", "j3_vis", "j4_vis",
                "j1_hw", "j2_hw", "j3_hw", "j4_hw",
                "u1_us", "u2_us", "u3_us", "u4_us",
                "tick1", "tick2", "tick3", "tick4",
                "fk_x_mm", "fk_y_mm", "fk_z_mm", "clearance_mm", "note",
            ])

    @staticmethod
    def _current_mode(state) -> str:
        if state.auto_loop:
            return "AUTO_LOOP"
        if state.maneuver_mode:
            return "MANOBRA"
        if state.routine.playing:
            return f"ROTINA:{state.routine.current_stage}"
        if state.calibration_unclamped:
            return "MANUAL_ENSAIO"
        return "MANUAL"

    def _build_measurement(self, state):
        vis = [round(float(v), 2) for v in state.smoothed_deg]
        hw_arr = state.hardware_safe_angles()
        hw = [round(float(v), 2) for v in hw_arr]
        pulses, ticks = [], []
        for i in range(4):
            pus, tk = deg_to_pca9685(hw_arr[i] * PHYSICAL_SERVO_DIRS[i], state.pwm_freq_hz)
            pulses.append(round(float(pus), 1))
            ticks.append(int(tk))
        fk_vis = fk_grip_xyz(*vis[:3])
        fk_hw = fk_grip_xyz(*hw[:3])
        return {
            "mode": self._current_mode(state),
            "visual_deg": vis,
            "hardware_deg": hw,
            "physical_pulse_us": pulses,
            "physical_tick_12b": ticks,
            "fk_visual_xyz_mm": [round(float(v) * 1000.0, 2) for v in fk_vis],
            "fk_hardware_xyz_mm": [round(float(v) * 1000.0, 2) for v in fk_hw],
            "floor_clearance_visual_mm": round(float(fk_vis[2] - Z_FLOOR) * 1000.0, 2),
            "floor_clearance_hardware_mm": round(float(fk_hw[2] - Z_FLOOR) * 1000.0, 2),
        }

    def _append_csv_row(self, meas: dict, tag: str = "", note: str = ""):
        self.ensure_session()
        elapsed = round(time.time() - self.session_start, 3)
        ts = datetime.now().isoformat(timespec="milliseconds")
        vis = meas["visual_deg"]
        hw = meas["hardware_deg"]
        pus = meas["physical_pulse_us"]
        tks = meas["physical_tick_12b"]
        xyz = meas["fk_hardware_xyz_mm"]
        clr = meas["floor_clearance_hardware_mm"]
        with open(self.csv_path, "a", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                elapsed, ts, meas["mode"], tag,
                *vis, *hw, *pus, *tks,
                xyz[0], xyz[1], xyz[2], clr, note,
            ])

    def capture_snapshot(self, tag: str, state, note: str = "") -> dict:
        self.ensure_session()
        clean_tag = tag.strip().upper().replace(" ", "_") or "MARCADOR"
        meas = self._build_measurement(state)
        entry = {
            "id": len(self.snapshots) + 1,
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "elapsed_s": round(time.time() - self.session_start, 2),
            "tag": clean_tag,
            "note": note.strip(),
            **meas,
        }
        self.snapshots.append(entry)
        self.summary_by_tag[clean_tag] = entry
        self._append_csv_row(meas, tag=clean_tag, note=note.strip())
        self._save_json(state)
        print(
            f"[Calibracao LOG] #{entry['id']} {clean_tag} | "
            f"Vis={meas['visual_deg']} | Hw={meas['hardware_deg']} | "
            f"us={meas['physical_pulse_us']} | Folga={meas['floor_clearance_hardware_mm']:.1f}mm"
            + (f" | Nota: {note.strip()}" if note.strip() else ""),
            flush=True,
        )
        return entry

    def log_telemetry_tick(self, state):
        if not self.telemetry_active:
            return
        now = time.time()
        if (now - self.last_telem_time) < 0.10:
            return
        self.last_telem_time = now
        meas = self._build_measurement(state)
        sig = tuple(meas["hardware_deg"])
        if sig == self.last_telem_cmd:
            return
        self.last_telem_cmd = sig
        self._append_csv_row(meas, tag="STREAM", note="")

    def _save_json(self, state):
        payload = {
            "session_id": self.session_id,
            "updated_at": datetime.now().isoformat(timespec="seconds"),
            "files": {
                "session_json": self.json_path,
                "telemetry_csv": self.csv_path,
            },
            "hardware_config": {
                "physical_servo_dirs": PHYSICAL_SERVO_DIRS,
                "pwm_freq_hz": state.pwm_freq_hz,
                "joint_min_deg": list(JOINT_MIN_DEGS),
                "joint_max_deg": list(JOINT_MAX_DEGS),
                "z_floor_mm": round(Z_FLOOR * 1000.0, 3),
                "visual_floor_clearance_mm": round(IK_VISUAL_FLOOR_CLEARANCE * 1000.0, 2),
                "hardware_floor_clearance_mm": round(HARDWARE_FLOOR_CLEARANCE * 1000.0, 2),
            },
            "summary_by_tag": self.summary_by_tag,
            "snapshots": self.snapshots,
        }
        for path in (self.json_path, self.summary_path):
            with open(path, "w", encoding="utf-8") as f:
                json.dump(payload, f, indent=2, ensure_ascii=False)


class SimuladorState:
    """Estado compartilhado entre o loop físico MuJoCo, ponte Serial ESP32 e painel GUI."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, start_desafio: bool = False, serial_port: str = ""):
        self.model = model
        self.data = data
        self.ball_id = _find_workpiece_body_id(model)
        self.motor_jnt_id = _find_workpiece_joint_id(model)
        self.grip_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "grip_center")
        self.auto_loop = start_desafio
        self.maneuver_mode = False
        self.max_deg_per_sec = 95.0
        self.pwm_freq_hz = PCA9685_FREQ_HZ
        self.manual_holding = False
        # Começa na Pose Zero exata do view_mockup.py: [0°, 0°, 0°, 0°] (todos os servos em 1500 us / tick 307)
        self.manual_target_deg = np.array([0.0, 0.0, 0.0, 0.0], dtype=float)
        self.smoothed_deg = self.manual_target_deg.copy()
        self.last_written_ctrl = np.radians(self.smoothed_deg)
        self.data.ctrl[:4] = self.last_written_ctrl.copy()
        self.loop_ctrl = PickAndDropLoopController(model, data)
        self.maneuver_ctrl = ManeuverController()
        self.routine = ABBRoutineManager()
        self.cal_logger = CalibrationLogger()
        self.calibration_unclamped = False
        self.open_cal_requested = False
        self.grip_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "grip_center")
        self.esp32 = ESP32SerialBridge(port=serial_port)
        if start_desafio:
            self.loop_ctrl.start()
        self.running = True
        self.gui_dirty = True

    def set_mode(self, auto_loop: bool):
        if self.auto_loop == auto_loop and not (not auto_loop and (self.maneuver_mode or self.routine.playing)):
            return
        self.auto_loop = auto_loop
        if auto_loop:
            self.maneuver_mode = False
            self.routine.stop_playback()
            if self.routine.recording:
                self.routine.stop_recording(self.smoothed_deg)
            self.loop_ctrl.start()
        else:
            self.maneuver_mode = False
            self.routine.stop_playback()
            cur_deg = np.degrees(self.data.ctrl[:4].copy())
            self.manual_target_deg[:] = cur_deg
            self.smoothed_deg[:] = cur_deg
            self.gui_dirty = True

    def toggle_maneuver(self):
        self.auto_loop = False
        self.routine.stop_playback()
        if self.routine.recording:
            self.routine.stop_recording(self.smoothed_deg)
        self.maneuver_mode = not self.maneuver_mode
        if self.maneuver_mode:
            self.maneuver_ctrl.start(self.smoothed_deg)
        else:
            cur_deg = np.degrees(self.data.ctrl[:4].copy())
            self.manual_target_deg[:] = cur_deg
            self.smoothed_deg[:] = cur_deg
        self.gui_dirty = True

    def toggle_record_routine(self):
        self.auto_loop = False
        self.maneuver_mode = False
        self.routine.stop_playback()
        if self.routine.recording:
            self.routine.stop_recording(self.smoothed_deg)
        else:
            self.routine.start_recording(self.smoothed_deg)
        self.gui_dirty = True

    def toggle_play_routine(self):
        self.auto_loop = False
        self.maneuver_mode = False
        if self.routine.recording:
            self.routine.stop_recording(self.smoothed_deg)
        if self.routine.playing:
            self.routine.stop_playback()
            cur_deg = np.degrees(self.data.ctrl[:4].copy())
            self.manual_target_deg[:] = cur_deg
            self.smoothed_deg[:] = cur_deg
        else:
            self.routine.start_playback(self.smoothed_deg, self.max_deg_per_sec)
        self.gui_dirty = True

    def toggle_routine_loop(self):
        self.routine.loop_enabled = not self.routine.loop_enabled
        self.gui_dirty = True

    def hardware_safe_angles(self):
        """Garante ao robô físico pelo menos 8 mm de folga acima do piso (exceto no modo ensaio)."""
        degs = self.smoothed_deg
        if self.calibration_unclamped and not (self.auto_loop or self.maneuver_mode or self.routine.playing):
            return degs
        j1, j2, j3, j4 = float(degs[0]), float(degs[1]), float(degs[2]), float(degs[3])
        gx, gy, gz = fk_grip_xyz(j1, j2, j3)
        z_min = Z_FLOOR + HARDWARE_FLOOR_CLEARANCE
        if gz >= z_min:
            return degs

        safe = solve_ik_3d(gx, gy, z_min, floor_clearance=HARDWARE_FLOOR_CLEARANCE)
        if safe is not None and abs(safe[0] - j1) < 15.0:
            return np.array([j1, safe[1], safe[2], j4], dtype=float)

        # Fallback contínuo caso o ponto esteja fora da zona da IK analítica
        j3_safe = j3
        while j3_safe < J3_MAX_DEG and fk_grip_xyz(j1, j2, j3_safe)[2] < z_min:
            j3_safe = min(J3_MAX_DEG, j3_safe + 0.5)
        j2_safe = j2
        while j2_safe < J2_MAX_DEG and fk_grip_xyz(j1, j2_safe, j3_safe)[2] < z_min:
            j2_safe = min(J2_MAX_DEG, j2_safe + 0.5)
        return np.array([j1, j2_safe, j3_safe, j4], dtype=float)

    def move_to_ball_ik(self):
        """Posiciona os alvos manuais logo acima do Motor WEG usando Cinemática Inversa."""
        self.set_mode(False)
        if self.ball_id >= 0:
            bx, by, bz = self.data.xpos[self.ball_id]
        else:
            bx, by, bz = STATION_PALLET_POS
        sol = solve_ik_3d(bx, by, max(bz, Z_FLOOR + 0.015))
        if sol is None:
            reset_ball(self.model, self.data)
            bx, by, bz = self.data.xpos[self.ball_id]
            sol = solve_ik_3d(bx, by, max(bz, Z_FLOOR + 0.015))
        if sol is not None:
            self.manual_target_deg[:] = [sol[0], sol[1], sol[2], 32.0]
            self.gui_dirty = True

    def reset_zero_mockup(self):
        """Move o gêmeo e os servos para a posição HOME (0.0° = pose view_mockup.py)."""
        self.set_mode(False)
        self.manual_target_deg[:] = [0.0, 0.0, 0.0, 0.0]
        if np.max(np.abs(self.smoothed_deg)) <= 4.0:
            self.smoothed_deg[:] = [0.0, 0.0, 0.0, 0.0]
            self.last_written_ctrl = np.zeros(4)
            self.data.ctrl[:4] = self.last_written_ctrl
            self.esp32.send_command("ZERO")
        self.gui_dirty = True

    def _step_manual_workpiece_physics(self, dt: float):
        """Em Modo Manual, permite pegar o Motor WEG fechando a garra perto dele e ativa a esteira quando apoiado nela."""
        if self.ball_id < 0 or self.motor_jnt_id < 0 or self.grip_site_id < 0:
            return
        gpos = self.data.site_xpos[self.grip_site_id]
        mpos = self.data.xpos[self.ball_id].copy()
        j4_deg = math.degrees(float(self.data.qpos[3]))
        dist = float(np.linalg.norm(gpos - mpos))

        if j4_deg <= 12.0 and (self.manual_holding or dist < 0.022):
            self.manual_holding = True
            target_pos = gpos.copy()
            target_pos[2] -= 0.0018
            cur_j1_deg = math.degrees(float(self.data.qpos[0]))
            set_workpiece_pose(self.model, self.data, target_pos, yaw_deg=cur_j1_deg)
            return

        self.manual_holding = False
        # Se o Motor WEG estiver apoiado sobre a esteira, a esteira o desloca até a extremidade de saída (+0.082)
        if -0.045 <= mpos[0] < STATION_CONV_OUT_POS[0] and 0.122 <= mpos[1] <= 0.154 and 0.046 <= mpos[2] <= 0.060:
            new_x = min(STATION_CONV_OUT_POS[0], mpos[0] + 0.075 * dt)
            set_workpiece_pose(self.model, self.data, [new_x, STATION_CONV_OUT_POS[1], STATION_CONV_OUT_POS[2]], yaw_deg=-33.95)

    def step_controller(self, dt: float):
        if self.auto_loop:
            cmd_deg = np.array(clamp_safe_workspace(*self.loop_ctrl.step(dt)), dtype=float)
            self.manual_target_deg[:] = cmd_deg
            self.smoothed_deg[:] = cmd_deg
            self.last_written_ctrl = np.radians(cmd_deg)
            self.data.ctrl[:4] = self.last_written_ctrl
            self.gui_dirty = True
        elif self.maneuver_mode:
            cmd_deg = self.maneuver_ctrl.step(dt, self.smoothed_deg)
            cmd_deg = np.array(clamp_safe_workspace(*cmd_deg), dtype=float)
            self.manual_target_deg[:] = cmd_deg
            self.smoothed_deg[:] = cmd_deg
            self.last_written_ctrl = np.radians(cmd_deg)
            self.data.ctrl[:4] = self.last_written_ctrl
            self.gui_dirty = True
        elif self.routine.playing:
            pose, finished = self.routine.step_playback(dt, self.max_deg_per_sec)
            cmd_deg = np.array(clamp_safe_workspace(*pose), dtype=float)
            self.manual_target_deg[:] = cmd_deg
            self.smoothed_deg[:] = cmd_deg
            self.last_written_ctrl = np.radians(cmd_deg)
            self.data.ctrl[:4] = self.last_written_ctrl
            if finished:
                self.esp32.send_command("ZERO")
            self.gui_dirty = True
        else:
            diff_viewer = np.abs(self.data.ctrl[:4] - self.last_written_ctrl)
            if np.any(diff_viewer > 1e-4):
                viewer_deg = np.degrees(self.data.ctrl[:4])
                for i in range(4):
                    if diff_viewer[i] > 1e-4:
                        self.manual_target_deg[i] = viewer_deg[i]
                self.gui_dirty = True

            enforce = not self.calibration_unclamped
            clamped_target = np.array(
                clamp_safe_workspace(*self.manual_target_deg, enforce_floor=enforce), dtype=float
            )
            if np.any(np.abs(clamped_target - self.manual_target_deg) > 1e-3):
                self.gui_dirty = True
            self.manual_target_deg[:] = clamped_target

            max_step = self.max_deg_per_sec * dt
            for i in range(4):
                err = self.manual_target_deg[i] - self.smoothed_deg[i]
                if abs(err) <= max_step:
                    self.smoothed_deg[i] = self.manual_target_deg[i]
                else:
                    self.smoothed_deg[i] += math.copysign(max_step, err)

            # Proteção visual anti-solo + limites articulares reais no gêmeo digital
            self.smoothed_deg[:] = clamp_safe_workspace(*self.smoothed_deg, enforce_floor=enforce)
            self.last_written_ctrl = np.radians(self.smoothed_deg)
            self.data.ctrl[:4] = self.last_written_ctrl
            if self.routine.recording:
                self.routine.record_tick(self.smoothed_deg, dt)


def create_tk_panel(state: SimuladorState):
    """Cria a interface SCHUTZ CONTROLS no estilo cockpit hardware MSI Afterburner."""
    import tkinter as tk
    from collections import deque

    W, H = 780, 500
    root = tk.Tk()
    root.title("SCHUTZ CONTROLS // 4-DOF CNC + ESTEIRA + PALLET COCKPIT")
    root.geometry(f"{W}x{H}")
    root.configure(bg="#0b0d10")
    root.resizable(False, False)

    cv = tk.Canvas(root, width=W, height=H, bg="#0b0d10", highlightthickness=0, bd=0)
    cv.pack(fill="both", expand=True)

    hist_len = 120
    pulse_history = [deque([1500.0] * hist_len, maxlen=hist_len) for _ in range(4)]

    # ==================== CHASSIS METÁLICO E MOLDURAS (ESTILO AFTERBURNER) ====================
    cv.create_polygon(
        18, 18, 250, 18, 270, 6, 510, 6, 530, 18, W - 18, 18,
        W - 6, 30, W - 6, 336, W - 18, 348, 18, 348, 6, 336, 6, 30,
        fill="#1e222a", outline="#4b5563", width=2
    )
    cv.create_polygon(
        24, 26, 252, 26, 272, 12, 508, 12, 528, 26, W - 24, 26,
        W - 14, 36, W - 14, 330, W - 24, 340, 24, 340, 14, 330, 14, 36,
        fill="#13161c", outline="#2d333f", width=1
    )

    cv.create_polygon(
        248, 6, 532, 6, 512, 50, 268, 50,
        fill="#222630", outline="#64748b", width=2
    )
    cv.create_line(276, 47, 504, 47, fill="#38bdf8", width=2)
    cv.create_text(W // 2, 20, text="S C H U T Z", font=("Segoe UI", 13, "bold italic"), fill="#f8fafc")
    cv.create_text(W // 2, 37, text="C N C  ·  E S T E I R A  ·  P A L L E T", font=("Consolas", 8, "bold"), fill="#38bdf8")

    cv.create_rectangle(274, 56, 506, 332, fill="#0f1217", outline="#262b36", width=1)

    # ==================== MEDIDORES RADIAIS DUPLOS (ESQUERDA E DIREITA) ====================
    def draw_static_dial(cx, cy, r, top_tag, bot_tag):
        cv.create_oval(cx - r - 8, cy - r - 8, cx + r + 8, cy + r + 8, fill="#262b35", outline="#525b6c", width=2)
        cv.create_oval(cx - r, cy - r, cx + r, cy + r, fill="#0c0e12", outline="#333a48", width=2)
        cv.create_oval(cx - r + 18, cy - r + 18, cx + r - 18, cy + r - 18, outline="#1e2430", width=1)

        for deg in range(-90, 91, 6):
            ang_rad = math.radians(90.0 - deg * (120.0 / 90.0))
            ca, sa = math.cos(ang_rad), math.sin(ang_rad)
            is_major = (deg % 30 == 0)
            r_out = r - 3
            r_in = r - (12 if is_major else 7)
            col = "#cbd5e1" if is_major else "#475569"
            cv.create_line(
                cx + r_in * ca, cy - r_in * sa,
                cx + r_out * ca, cy - r_out * sa,
                fill=col, width=2 if is_major else 1
            )
            if is_major:
                r_txt = r - 22
                cv.create_text(
                    cx + r_txt * ca, cy - r_txt * sa,
                    text=f"{deg:+d}" if deg != 0 else "0",
                    font=("Consolas", 7, "bold"), fill="#94a3b8"
                )

        cv.create_line(cx - r + 24, cy, cx + r - 24, cy, fill="#262c38", width=1)
        cv.create_line(cx - r + 32, cy - 32, cx + r - 32, cy - 32, fill="#1c212b", width=1)
        cv.create_line(cx - r + 32, cy + 32, cx + r - 32, cy + 32, fill="#1c212b", width=1)

        cv.create_rectangle(cx - 42, cy - 66, cx + 42, cy - 48, fill="#171b22", outline="#2e3646")
        cv.create_text(cx, cy - 57, text=top_tag, font=("Segoe UI", 7, "bold"), fill="#94a3b8")

        cv.create_rectangle(cx - 42, cy + 48, cx + 42, cy + 66, fill="#171b22", outline="#2e3646")
        cv.create_text(cx, cy + 57, text=bot_tag, font=("Segoe UI", 7, "bold"), fill="#94a3b8")

    LCX, LCY, DR = 144, 190, 110
    RCX, RCY = 636, 190
    draw_static_dial(LCX, LCY, DR, "J1 BASE", "J2 SHOULDER")
    draw_static_dial(RCX, RCY, DR, "J3 ELBOW", "J4 GRIPPER")

    l_top_deg = cv.create_text(LCX - 8, LCY - 15, text="+0.0°", font=("Consolas", 15, "bold"), fill="#f8fafc")
    l_top_us = cv.create_text(LCX + 46, LCY - 12, text="1500us", font=("Consolas", 8), fill="#ef4444")
    l_bot_deg = cv.create_text(LCX - 8, LCY + 16, text="+0.0°", font=("Consolas", 15, "bold"), fill="#f8fafc")
    l_bot_us = cv.create_text(LCX + 46, LCY + 19, text="1500us", font=("Consolas", 8), fill="#38bdf8")

    r_top_deg = cv.create_text(RCX - 8, RCY - 15, text="+0.0°", font=("Consolas", 15, "bold"), fill="#f8fafc")
    r_top_us = cv.create_text(RCX + 46, RCY - 12, text="1500us", font=("Consolas", 8), fill="#a855f7")
    r_bot_deg = cv.create_text(RCX - 8, RCY + 16, text="+0.0°", font=("Consolas", 15, "bold"), fill="#f8fafc")
    r_bot_us = cv.create_text(RCX + 46, RCY + 19, text="1500us", font=("Consolas", 8), fill="#10b981")

    ptr_j1 = cv.create_polygon(0, 0, 0, 0, 0, 0, fill="#ef4444", outline="#fca5a5")
    ptr_j2 = cv.create_polygon(0, 0, 0, 0, 0, 0, fill="#38bdf8", outline="#bae6fd")
    ptr_j3 = cv.create_polygon(0, 0, 0, 0, 0, 0, fill="#a855f7", outline="#e9d5ff")
    ptr_j4 = cv.create_polygon(0, 0, 0, 0, 0, 0, fill="#10b981", outline="#a7f3d0")

    def update_dial_pointer(poly_id, cx, cy, r, deg_val):
        ang = math.radians(90.0 - max(-90.0, min(90.0, deg_val)) * (120.0 / 90.0))
        ca, sa = math.cos(ang), math.sin(ang)
        pa, psa = -sa, ca
        tip_x, tip_y = cx + (r - 13) * ca, cy - (r - 13) * sa
        b1_x, b1_y = cx + (r - 2) * ca + 4.5 * pa, cy - (r - 2) * sa - 4.5 * psa
        b2_x, b2_y = cx + (r - 2) * ca - 4.5 * pa, cy - (r - 2) * sa + 4.5 * psa
        cv.coords(poly_id, tip_x, tip_y, b1_x, b1_y, b2_x, b2_y)

    # ==================== COLUNA CENTRAL: 5 SLIDERS SEGMENTADOS + 3 BOTÕES TÁTICOS ====================
    slider_defs = [
        ("J1 BASE (Z)", J1_MIN_DEG, J1_MAX_DEG, "#ef4444"),
        ("J2 SHOULDER (X)", J2_MIN_DEG, J2_MAX_DEG, "#38bdf8"),
        ("J3 ELBOW (X)", J3_MIN_DEG, J3_MAX_DEG, "#a855f7"),
        ("J4 GRIPPER", GARRA_MIN_DEG, GARRA_MAX_DEG, "#10b981"),
        ("SPEED (DEG/S)", 20.0, 240.0, "#f59e0b"),
    ]

    SX0, SX1 = 290, 490
    SW = SX1 - SX0
    slider_items = []

    for idx, (label, lo, hi, accent) in enumerate(slider_defs):
        sy = 78 + idx * 43
        cv.create_text(SX0, sy - 11, text=label, anchor="w", font=("Segoe UI", 8, "bold"), fill="#cbd5e1")
        val_id = cv.create_text(SX1, sy - 11, text="+0.0°", anchor="e", font=("Consolas", 8, "bold"), fill=accent)

        cv.create_rectangle(SX0, sy, SX1, sy + 10, fill="#090b0e", outline="#272c37")
        for tx in range(SX0 + 4, SX1 - 2, 6):
            cv.create_line(tx, sy + 2, tx, sy + 8, fill="#1e232d", width=1)

        fill_id = cv.create_rectangle(SX0 + 1, sy + 2, SX0 + 1, sy + 8, fill=accent, outline="")
        knob_id = cv.create_oval(SX0 - 6, sy - 3, SX0 + 6, sy + 13, fill="#cbd5e1", outline="#0f172a", width=2)
        slider_items.append((lo, hi, sy, val_id, fill_id, knob_id, accent))

    active_slider = {"idx": None}

    def set_slider_from_x(idx, x_pixel):
        lo, hi, sy, _, _, _, _ = slider_items[idx]
        ratio = max(0.0, min(1.0, (x_pixel - SX0) / float(SW)))
        val = lo + ratio * (hi - lo)
        if idx < 4:
            if state.auto_loop or state.maneuver_mode or state.routine.playing:
                state.set_mode(False)
            state.manual_target_deg[idx] = val
            state.manual_target_deg[:] = clamp_safe_workspace(
                *state.manual_target_deg, enforce_floor=not state.calibration_unclamped
            )
            state.gui_dirty = True
        else:
            state.max_deg_per_sec = round(val)

    # Botões táticos inferiores da coluna central (Linha 1: HOME | AUTO LOOP | MANOBRA; Linha 2: ABB Teach & Play)
    btn_defs = [
        ("HOME", 282, 276, 350, 299, state.reset_zero_mockup),
        ("AUTO LOOP", 354, 276, 426, 299, lambda: state.set_mode(not state.auto_loop)),
        ("MANOBRA", 430, 276, 498, 299, state.toggle_maneuver),
        ("GRAVAR", 282, 304, 362, 327, state.toggle_record_routine),
        ("PLAY", 366, 304, 444, 327, state.toggle_play_routine),
        ("LOOP 1x", 448, 304, 498, 327, state.toggle_routine_loop),
    ]
    canvas_btns = []
    for btxt, bx0, by0, bx1, by1, bcmd in btn_defs:
        rid = cv.create_rectangle(bx0, by0, bx1, by1, fill="#1f242f", outline="#475569", width=1)
        tid = cv.create_text((bx0 + bx1) // 2, (by0 + by1) // 2, text=btxt, font=("Segoe UI", 7, "bold"), fill="#e2e8f0")
        canvas_btns.append((rid, tid, bx0, by0, bx1, by1, bcmd))

    # ==================== BARRA DE HARDWARE & GRÁFICO DE TELEMETRIA (PARTE INFERIOR) ====================
    cv.create_polygon(
        24, 354, W - 24, 354, W - 14, 364, W - 14, 386, 14, 386, 14, 364,
        fill="#161a22", outline="#333a48", width=1
    )
    cv.create_text(28, 370, text="PORT:", anchor="w", font=("Consolas", 8, "bold"), fill="#94a3b8")

    port_var = tk.StringVar(value="COM4" if not state.esp32.port or "4000" in state.esp32.port else state.esp32.port)
    port_entry = tk.Entry(
        root, textvariable=port_var, width=8, font=("Consolas", 8, "bold"),
        bg="#0b0d10", fg="#38bdf8", insertbackground="white", relief="flat", bd=1
    )
    cv.create_window(64, 370, window=port_entry, anchor="w", width=62, height=18)

    def toggle_link():
        if state.esp32.is_connected:
            state.esp32.auto_wokwi = False
            state.esp32.disconnect()
        else:
            state.esp32.auto_wokwi = True
            state.esp32.connect(port_var.get())

    cal_win = {"win": None, "live_lbl": None, "listbox": None, "path_lbl": None}

    def refresh_cal_list():
        lb = cal_win["listbox"]
        if lb is None or cal_win["win"] is None:
            return
        try:
            lb.delete(0, "end")
            for entry in reversed(state.cal_logger.snapshots):
                vis = entry["visual_deg"]
                pus = entry["physical_pulse_us"]
                clr = entry["floor_clearance_hardware_mm"]
                note_part = f" | {entry['note']}" if entry["note"] else ""
                line = (
                    f"#{entry['id']:02d} [{entry['tag']}] "
                    f"Vis({vis[0]:+.1f},{vis[1]:+.1f},{vis[2]:+.1f},{vis[3]:+.1f}) "
                    f"PWM({pus[0]:.0f},{pus[1]:.0f},{pus[2]:.0f},{pus[3]:.0f}) "
                    f"Alt:{clr:.1f}mm{note_part}"
                )
                lb.insert("end", line)
            if cal_win["path_lbl"] is not None and state.cal_logger.json_path:
                cal_win["path_lbl"].config(text=f"Arquivo: {state.cal_logger.summary_path}")
        except Exception:
            pass

    def open_calibration_window():
        if cal_win["win"] is not None:
            try:
                if cal_win["win"].winfo_exists():
                    cal_win["win"].lift()
                    cal_win["win"].focus_force()
                    return
            except Exception:
                pass

        win = tk.Toplevel(root)
        win.title("CALIBRAÇÃO GÊMEO vs ROBÔ REAL // LOGS")
        win.geometry("620x510")
        win.configure(bg="#0f1217")
        win.resizable(False, False)
        cal_win["win"] = win

        tk.Label(
            win, text="REGISTRADOR DE LOGS DE CALIBRAÇÃO (GÊMEO DIGITAL ⇄ ROBÔ REAL)",
            font=("Segoe UI", 10, "bold"), bg="#161a22", fg="#38bdf8", pady=8
        ).pack(fill="x")

        live_lbl = tk.Label(
            win, text="Aguardando telemetria...", font=("Consolas", 9, "bold"),
            bg="#090b0e", fg="#4ade80", pady=6
        )
        live_lbl.pack(fill="x", padx=10, pady=(8, 4))
        cal_win["live_lbl"] = live_lbl

        # Opções de ensaio e telemetria contínua
        opt_frame = tk.Frame(win, bg="#0f1217")
        opt_frame.pack(fill="x", padx=10, pady=2)

        unclamp_var = tk.BooleanVar(value=state.calibration_unclamped)
        telem_var = tk.BooleanVar(value=state.cal_logger.telemetry_active)

        def on_toggle_unclamp():
            state.calibration_unclamped = bool(unclamp_var.get())

        def on_toggle_telem():
            state.cal_logger.telemetry_active = bool(telem_var.get())
            if state.cal_logger.telemetry_active:
                state.cal_logger.ensure_session()

        tk.Checkbutton(
            opt_frame, text="Modo Ensaio (desativar trava chão)", variable=unclamp_var,
            command=on_toggle_unclamp, bg="#0f1217", fg="#fbbf24", selectcolor="#1e293b",
            activebackground="#0f1217", activeforeground="#fbbf24", font=("Segoe UI", 8, "bold")
        ).pack(side="left", padx=(0, 14))

        tk.Checkbutton(
            opt_frame, text="Telemetria Contínua CSV (10 Hz)", variable=telem_var,
            command=on_toggle_telem, bg="#0f1217", fg="#a78bfa", selectcolor="#1e293b",
            activebackground="#0f1217", activeforeground="#a78bfa", font=("Segoe UI", 8, "bold")
        ).pack(side="left")

        # Campo de nota opcional
        note_frame = tk.Frame(win, bg="#0f1217")
        note_frame.pack(fill="x", padx=10, pady=6)
        tk.Label(note_frame, text="Nota / Medida Real:", font=("Segoe UI", 8, "bold"), bg="#0f1217", fg="#cbd5e1").pack(side="left")
        note_var = tk.StringVar(value="")
        note_entry = tk.Entry(note_frame, textvariable=note_var, font=("Consolas", 9), bg="#161a22", fg="#f8fafc", insertbackground="white")
        note_entry.pack(side="left", fill="x", expand=True, padx=6)

        def capture_tag(tag_name):
            state.cal_logger.capture_snapshot(tag_name, state, note=note_var.get())
            note_var.set("")
            refresh_cal_list()

        # Botões rápidos com nomes padrão de calibração
        preset_frame = tk.LabelFrame(
            win, text=" Marcadores Rápidos (1 clique grava Visual + Hardware + PWM + Altura) ",
            font=("Segoe UI", 8, "bold"), bg="#0f1217", fg="#94a3b8", padx=6, pady=6
        )
        preset_frame.pack(fill="x", padx=10, pady=4)

        for idx, (tag_code, tag_label) in enumerate(CalibrationLogger.PRESET_TAGS):
            r, c = divmod(idx, 3)
            bg_col = "#7f1d1d" if "MIN" in tag_code or "CHAO" in tag_code else ("#14532d" if "MAX" in tag_code or "BOLINHA" in tag_code else "#1e293b")
            tk.Button(
                preset_frame, text=f"{tag_code}\n({tag_label})",
                command=lambda t=tag_code: capture_tag(t),
                bg=bg_col, fg="#f8fafc", font=("Segoe UI", 7, "bold"),
                relief="flat", padx=4, pady=3, width=23
            ).grid(row=r, column=c, padx=3, pady=3, sticky="ew")

        # Campo para marcador personalizado
        custom_frame = tk.Frame(win, bg="#0f1217")
        custom_frame.pack(fill="x", padx=10, pady=4)
        tk.Label(custom_frame, text="Tag Personalizada:", font=("Segoe UI", 8, "bold"), bg="#0f1217", fg="#cbd5e1").pack(side="left")
        custom_var = tk.StringVar(value="OBSERVACAO")
        tk.Entry(custom_frame, textvariable=custom_var, width=22, font=("Consolas", 9, "bold"), bg="#161a22", fg="#38bdf8", insertbackground="white").pack(side="left", padx=6)
        tk.Button(
            custom_frame, text="GRAVAR LOG PERSONALIZADO",
            command=lambda: capture_tag(custom_var.get()),
            bg="#0284c7", fg="#ffffff", font=("Segoe UI", 8, "bold"), relief="flat", padx=10, pady=3
        ).pack(side="left", padx=4)

        # Histórico da sessão
        lb_frame = tk.Frame(win, bg="#0f1217")
        lb_frame.pack(fill="both", expand=True, padx=10, pady=(4, 4))
        lb = tk.Listbox(lb_frame, font=("Consolas", 8), bg="#080a0d", fg="#e2e8f0", selectbackground="#1e3a8a", height=7)
        lb.pack(fill="both", expand=True)
        cal_win["listbox"] = lb

        path_lbl = tk.Label(win, text="Logs salvos em sim/logs_calibracao/", font=("Consolas", 7), bg="#0f1217", fg="#64748b", anchor="w")
        path_lbl.pack(fill="x", padx=10, pady=(0, 6))
        cal_win["path_lbl"] = path_lbl
        refresh_cal_list()

    # Botões na barra inferior: [LINK], [BALL RST] e [LOG CAL]
    link_rect = cv.create_rectangle(134, 360, 184, 380, fill="#1e293b", outline="#475569")
    link_txt = cv.create_text(159, 370, text="LINK", font=("Segoe UI", 7, "bold"), fill="#f8fafc")
    canvas_btns.append((link_rect, link_txt, 134, 360, 184, 380, toggle_link))

    rst_rect = cv.create_rectangle(190, 360, 248, 380, fill="#1e293b", outline="#475569")
    rst_txt = cv.create_text(219, 370, text="MOTOR RST", font=("Segoe UI", 7, "bold"), fill="#f8fafc")
    canvas_btns.append((rst_rect, rst_txt, 190, 360, 248, 380, lambda: reset_ball(state.model, state.data)))

    cal_rect = cv.create_rectangle(254, 360, 314, 380, fill="#1e293b", outline="#38bdf8")
    cal_txt = cv.create_text(284, 370, text="LOG CAL", font=("Segoe UI", 7, "bold"), fill="#38bdf8")
    canvas_btns.append((cal_rect, cal_txt, 254, 360, 314, 380, open_calibration_window))

    hw_status_id = cv.create_text(
        326, 370, text="ESP32 + PCA9685 // STANDBY", anchor="w", font=("Consolas", 8, "bold"), fill="#4ade80"
    )
    mode_badge_id = cv.create_text(
        W - 26, 370, text="MANUAL · 50Hz", anchor="e", font=("Consolas", 8, "bold"), fill="#94a3b8"
    )

    GX0, GY0, GX1, GY1 = 14, 394, W - 14, H - 10
    GW, GH = GX1 - GX0, GY1 - GY0
    cv.create_rectangle(GX0, GY0, GX1, GY1, fill="#080a0d", outline="#2d333f", width=1)
    for gy in range(GY0 + 20, GY1, 20):
        cv.create_line(GX0 + 1, gy, GX1 - 1, gy, fill="#12161f")
    for gx in range(GX0 + 30, GX1, 30):
        cv.create_line(gx, GY0 + 1, gx, GY1 - 1, fill="#12161f")

    cv.create_text(GX0 + 8, GY0 + 10, text="Min: 544 us   Max: 2400 us", anchor="w", font=("Consolas", 7), fill="#64748b")
    cv.create_text(GX1 - 8, GY0 + 10, text="PWM PULSE TELEMETRY (J1..J4)", anchor="e", font=("Consolas", 7, "bold"), fill="#94a3b8")

    trace_colors = ["#ef4444", "#38bdf8", "#a855f7", "#10b981"]
    trace_lines = [cv.create_line(GX0, (GY0 + GY1) // 2, GX1, (GY0 + GY1) // 2, fill=c, width=1.5) for c in trace_colors]

    def on_canvas_down(event):
        x, y = event.x, event.y
        for idx, (_, _, sy, _, _, _, _) in enumerate(slider_items):
            if SX0 - 10 <= x <= SX1 + 10 and sy - 10 <= y <= sy + 18:
                active_slider["idx"] = idx
                set_slider_from_x(idx, x)
                return
        for rid, tid, bx0, by0, bx1, by1, bcmd in canvas_btns:
            if bx0 <= x <= bx1 and by0 <= y <= by1:
                bcmd()
                return

    def on_canvas_drag(event):
        if active_slider["idx"] is not None:
            set_slider_from_x(active_slider["idx"], event.x)

    def on_canvas_up(event):
        active_slider["idx"] = None

    cv.bind("<Button-1>", on_canvas_down)
    cv.bind("<B1-Motion>", on_canvas_drag)
    cv.bind("<ButtonRelease-1>", on_canvas_up)

    def sync_gui():
        if not state.running:
            return

        degs = state.smoothed_deg
        pulses = []
        ticks = []
        for i in range(4):
            pus, tk_val = deg_to_pca9685(degs[i] * PHYSICAL_SERVO_DIRS[i], state.pwm_freq_hz)
            pulses.append(pus)
            ticks.append(tk_val)
            pulse_history[i].append(pus)

        update_dial_pointer(ptr_j1, LCX, LCY, DR, degs[0])
        update_dial_pointer(ptr_j2, LCX, LCY, DR, degs[1])
        update_dial_pointer(ptr_j3, RCX, RCY, DR, degs[2])
        update_dial_pointer(ptr_j4, RCX, RCY, DR, degs[3])

        cv.itemconfig(l_top_deg, text=f"{degs[0]:+5.1f}°")
        cv.itemconfig(l_top_us, text=f"{pulses[0]:4.0f}us")
        cv.itemconfig(l_bot_deg, text=f"{degs[1]:+5.1f}°")
        cv.itemconfig(l_bot_us, text=f"{pulses[1]:4.0f}us")

        cv.itemconfig(r_top_deg, text=f"{degs[2]:+5.1f}°")
        cv.itemconfig(r_top_us, text=f"{pulses[2]:4.0f}us")
        cv.itemconfig(r_bot_deg, text=f"{degs[3]:+5.1f}°")
        cv.itemconfig(r_bot_us, text=f"{pulses[3]:4.0f}us")

        vals_now = [degs[0], degs[1], degs[2], degs[3], state.max_deg_per_sec]
        for idx, (lo, hi, sy, val_id, fill_id, knob_id, _) in enumerate(slider_items):
            v = vals_now[idx]
            ratio = max(0.0, min(1.0, (v - lo) / max(1e-6, hi - lo)))
            kx = SX0 + ratio * SW
            cv.coords(fill_id, SX0 + 1, sy + 2, kx, sy + 8)
            cv.coords(knob_id, kx - 6, sy - 3, kx + 6, sy + 13)
            if idx < 4:
                cv.itemconfig(val_id, text=f"{v:+5.1f}° | T:{ticks[idx]:3d}")
            else:
                cv.itemconfig(val_id, text=f"{v:3.0f} °/s")

        # Atualiza destaque dos botões táticos e textos de status (ABB Teach & Play + Modos)
        loop_rect, loop_txt = canvas_btns[1][0], canvas_btns[1][1]
        man_rect, man_txt = canvas_btns[2][0], canvas_btns[2][1]
        rec_rect, rec_txt = canvas_btns[3][0], canvas_btns[3][1]
        play_rect, play_txt = canvas_btns[4][0], canvas_btns[4][1]
        rloop_rect, rloop_txt = canvas_btns[5][0], canvas_btns[5][1]

        cv.itemconfig(loop_rect, fill="#1f242f", outline="#475569")
        cv.itemconfig(loop_txt, text="AUTO LOOP")
        cv.itemconfig(man_rect, fill="#1f242f", outline="#475569")
        cv.itemconfig(man_txt, text="MANOBRA")
        cv.itemconfig(rec_rect, fill="#1f242f", outline="#475569")
        cv.itemconfig(rec_txt, text="GRAVAR")
        cv.itemconfig(play_rect, fill="#1f242f", outline="#475569")
        cv.itemconfig(play_txt, text=f"PLAY ({len(state.routine.waypoints)})" if state.routine.has_routine else "PLAY")

        if state.routine.loop_enabled:
            cv.itemconfig(rloop_rect, fill="#1e3a8a", outline="#60a5fa")
            cv.itemconfig(rloop_txt, text="LOOP ∞")
        else:
            cv.itemconfig(rloop_rect, fill="#1f242f", outline="#475569")
            cv.itemconfig(rloop_txt, text="LOOP 1x")

        if state.auto_loop:
            cv.itemconfig(loop_rect, fill="#0284c7", outline="#38bdf8")
            cv.itemconfig(loop_txt, text="STOP LOOP")
            cv.itemconfig(mode_badge_id, text=f"AUTO LOOP #{state.loop_ctrl.cycle_count}", fill="#f87171")
        elif state.maneuver_mode:
            cv.itemconfig(man_rect, fill="#7c2d12", outline="#fb923c")
            cv.itemconfig(man_txt, text="STOP")
            cv.itemconfig(mode_badge_id, text="MANOBRA · 8mm", fill="#fb923c")
        elif state.routine.playing:
            cv.itemconfig(play_rect, fill="#065f46", outline="#34d399")
            cv.itemconfig(play_txt, text="STOP ■")
            cv.itemconfig(mode_badge_id, text=f"PLAY · {state.routine.current_stage}", fill="#34d399")
        elif state.routine.recording:
            cv.itemconfig(rec_rect, fill="#991b1b", outline="#ef4444")
            cv.itemconfig(rec_txt, text=f"PARAR ● {len(state.routine.raw_waypoints)}")
            cv.itemconfig(mode_badge_id, text=f"REC ABB · {len(state.routine.raw_waypoints)} PTS", fill="#ef4444")
        else:
            cv.itemconfig(mode_badge_id, text="MANUAL · 8mm", fill="#38bdf8")

        cv.itemconfig(
            hw_status_id,
            text=f"ESP32: {state.esp32.status_msg.upper()}",
            fill="#4ade80" if state.esp32.is_connected else "#f59e0b",
        )

        for i in range(4):
            pts = []
            hist = pulse_history[i]
            n_pts = len(hist)
            for k, pus in enumerate(hist):
                px = GX0 + 4 + (k / max(1, n_pts - 1)) * (GW - 8)
                norm = (pus - MG90_MIN_US) / (MG90_MAX_US - MG90_MIN_US)
                py = (GY1 - 6) - norm * (GH - 24)
                pts.extend((px, py))
            if len(pts) >= 4:
                cv.coords(trace_lines[i], *pts)

        state.cal_logger.log_telemetry_tick(state)
        if state.open_cal_requested:
            state.open_cal_requested = False
            open_calibration_window()
        if cal_win["win"] is not None and cal_win["live_lbl"] is not None:
            try:
                if cal_win["win"].winfo_exists():
                    hw_d = state.hardware_safe_angles()
                    gz_mm = (fk_grip_xyz(*hw_d[:3])[2] - Z_FLOOR) * 1000.0
                    cal_win["live_lbl"].config(
                        text=f"Vis: ({degs[0]:+.1f}, {degs[1]:+.1f}, {degs[2]:+.1f}, {degs[3]:+.1f})  |  "
                             f"PWM: ({pulses[0]:.0f}, {pulses[1]:.0f}, {pulses[2]:.0f}, {pulses[3]:.0f})us  |  "
                             f"Alt: {gz_mm:.1f}mm"
                    )
            except Exception:
                pass

        state.gui_dirty = False

    def on_close():
        state.running = False

    root.protocol("WM_DELETE_WINDOW", on_close)
    return root, sync_gui


def main():
    parser = argparse.ArgumentParser(description="Simulador e Gêmeo Digital do Braço Robótico 4-DOF (MG90 + PCA9685)")
    parser.add_argument("--desafio", action="store_true", help="Inicia diretamente no modo Loop de pegar e soltar a bolinha")
    parser.add_argument("--port", type=str, default="COM4", help="Porta Serial do ESP32 (padrão: COM4)")
    parser.add_argument("--no-gui", action="store_true", help="Executa sem o painel lateral Tkinter (apenas MuJoCo Viewer)")
    parser.add_argument("--duration", type=float, default=0.0, help="Tempo máximo em segundos (0 = ilimitado)")
    parser.add_argument("xml", nargs="?", default=XML_DEFAULT, help="Caminho para o modelo MJCF (padrão: models/arm.xml)")
    args = parser.parse_args()

    xml_path = os.path.abspath(args.xml)
    model = mujoco.MjModel.from_xml_path(xml_path)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    state = SimuladorState(model, data, start_desafio=args.desafio, serial_port=args.port)

    STEP_KEY_DEG = 2.5

    def key_callback(keycode: int):
        if keycode in (ord("L"), ord("l")):
            state.set_mode(not state.auto_loop)
            print(f"[Simulador] Modo Loop (CNC -> Esteira -> Pallet): {'ATIVADO' if state.auto_loop else 'MANUAL'}")
        elif keycode in (ord("R"), ord("r")):
            reset_ball(model, data)
            print("[Simulador] Motor WEG reposicionado no Pallet.")
        elif keycode in (ord("G"), ord("g")):
            state.move_to_ball_ik()
            print("[Simulador] Braco posicionado sobre a bolinha (Cinematica Inversa).")
        elif keycode in (ord("M"), ord("m")):
            state.toggle_maneuver()
            print(f"[Simulador] Manobra coordenada: {'ATIVADA' if state.maneuver_mode else 'PARADA'}")
        elif keycode in (ord("T"), ord("t")):
            state.toggle_record_routine()
        elif keycode in (ord("P"), ord("p")):
            state.toggle_play_routine()
        elif keycode in (ord("O"), ord("o")):
            state.toggle_routine_loop()
        elif keycode in (ord("C"), ord("c")):
            state.open_cal_requested = True
        elif keycode in (ord("0"), ord("Z"), ord("z"), ord("N"), ord("n")):
            state.reset_zero_mockup()
            print("[Simulador] HOME (0.0 deg = 1500 us / tick 307).")
        elif keycode == ord("1"):
            state.set_mode(False)
            state.manual_target_deg[0] -= STEP_KEY_DEG
            state.gui_dirty = True
        elif keycode == ord("2"):
            state.set_mode(False)
            state.manual_target_deg[0] += STEP_KEY_DEG
            state.gui_dirty = True
        elif keycode == ord("3"):
            state.set_mode(False)
            state.manual_target_deg[1] -= STEP_KEY_DEG
            state.gui_dirty = True
        elif keycode == ord("4"):
            state.set_mode(False)
            state.manual_target_deg[1] += STEP_KEY_DEG
            state.gui_dirty = True
        elif keycode == ord("5"):
            state.set_mode(False)
            state.manual_target_deg[2] -= STEP_KEY_DEG
            state.gui_dirty = True
        elif keycode == ord("6"):
            state.set_mode(False)
            state.manual_target_deg[2] += STEP_KEY_DEG
            state.gui_dirty = True
        elif keycode == ord("7"):
            state.set_mode(False)
            state.manual_target_deg[3] -= 2.0
            state.gui_dirty = True
        elif keycode == ord("8"):
            state.set_mode(False)
            state.manual_target_deg[3] += 2.0
            state.gui_dirty = True

    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

    print("=" * 76)
    print("CELULA ROBOTICA 4-DOF WEG BY SCHUTZ (CNC + ESTEIRA + PALLET // TUDO EM AZUL)")
    print("=" * 76)
    print("Fluxo em Loop: Pallet -> Maquina CNC (Processo) -> Esteira (Deslocamento) -> Pallet")
    print("Atalhos na janela 3D:")
    print("  [Z / 0] Ir para HOME (0.0 graus = 1500 us = view_mockup.py)")
    print("  [T / P] Gravar rotina manual ABB [T] | Executar rotina [P] | Loop [O]")
    print("  [C]     Abrir janela de Logs de Calibracao (J1..J4 MIN/MAX, Chao, CSV)")
    print("  [L]     Alternar Modo Desafio (Loop Pegar/Soltar Bolinha) <-> Modo Manual")
    print("  [R]     Reposicionar a bolinha no centro")
    print("  [G]     Ir ate a bolinha automaticamente (Cinematica Inversa)")
    print("  [1/2]   J1 Base | [3/4] J2 Ombro | [5/6] J3 Cotovelo | [7/8] J4 Garra")
    print("=" * 76, flush=True)

    with mujoco.viewer.launch_passive(model, data, key_callback=key_callback) as viewer:
        viewer.cam.lookat[:] = [0.015, 0.095, 0.068]
        viewer.cam.distance = 0.34
        viewer.cam.azimuth = 132
        viewer.cam.elevation = -27
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_INERTIA] = 0
        viewer.opt.geomgroup[4] = 0
        viewer.opt.sitegroup[4] = 0

        tk_root = None
        sync_gui = None
        if not args.no_gui:
            try:
                tk_root, sync_gui = create_tk_panel(state)
            except Exception as e:
                print(f"[Aviso] Painel Tkinter indisponivel ({e}); usando apenas a janela 3D do MuJoCo.")

        t_start = time.time()
        last_wall = t_start
        dt_phys = model.opt.timestep

        while viewer.is_running() and state.running:
            now = time.time()
            if args.duration > 0 and (now - t_start) >= args.duration:
                break

            elapsed = min(0.05, now - last_wall)
            last_wall = now
            steps = max(1, int(round(elapsed / dt_phys)))

            for _ in range(steps):
                state.step_controller(dt_phys)
                mujoco.mj_step(model, data)

            # Envia 1 atualização por frame (até 50 Hz) mantendo proteção física de 30 mm em todos os modos
            hardware_deg = state.hardware_safe_angles()
            state.esp32.stream_joints_deg(hardware_deg)

            viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_INERTIA] = 0
            viewer.opt.geomgroup[4] = 0
            viewer.opt.sitegroup[4] = 0
            viewer.sync()

            if tk_root is not None and sync_gui is not None:
                try:
                    sync_gui()
                    tk_root.update_idletasks()
                    tk_root.update()
                except Exception:
                    state.running = False
                    break

            time.sleep(0.012)

        state.esp32.disconnect()
        if tk_root is not None:
            try:
                tk_root.destroy()
            except Exception:
                pass
        sys.stdout.flush()
        os._exit(0)


if __name__ == "__main__":
    main()
