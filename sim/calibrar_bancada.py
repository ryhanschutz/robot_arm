"""Assistente Guiado de Calibração Física de Bancada (Modo RAWUS Seguro).

Conecta exclusivamente à porta Serial do ESP32 (padrão COM4), comanda pulsos brutos
suavizados (RAWUS <= 250 us/s ~ 0.44 rad/s) sem interferência das travas angulares antigas,
garante retorno suave de segurança (guard-proof homing <= 0.45 rad/s) ao encerrar ou receber
Ctrl+C, e guia passo a passo a coleta de dados reais (régua + folha de papel) para o SysID.

Uso:
  python sim/calibrar_bancada.py               # Auto-detecta COM4 (ou porta CP210x/CH340)
  python sim/calibrar_bancada.py --port COM4   # Porta específica
  python sim/calibrar_bancada.py --dry-run     # Testa a interface sem hardware conectado
"""
import argparse
import json
import math
import os
import signal
import sys
import time
from datetime import datetime

import numpy as np

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

HERE = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(HERE, "logs_calibracao")
RAW_CAL_PATH = os.path.join(LOG_DIR, "bancada_raw.json")

SAFE_MIN_US = 520.0
SAFE_MAX_US = 2480.0
DEFAULT_PARK_US = [1500.0, 1500.0, 1500.0, 1500.0]
MAX_SLEW_US_PER_SEC = 250.0  # <= 0.44 rad/s (abaixo do teto de segurança de 0.50 rad/s)

JOINT_LABELS = [
    "J1 Base (CH0 - Giro Z)",
    "J2 Ombro (CH1 - Braço 1)",
    "J3 Cotovelo (CH2 - Antebraço)",
    "J4 Garra (CH3 - Dedos)",
]

# Roteiro guiado passo a passo
CALIBRATION_STEPS = [
    {
        "id": "J1_ZERO",
        "title": "1/16 · Zero da Base (J1 = 0°)",
        "focus_joints": [0],
        "needs_value": False,
        "value_label": "",
        "default_val": "",
        "instruction": (
            "Use os botões de J1 Base (CH0) para alinhar o braço apontando RETO PARA FRENTE "
            "(alinhado com o eixo central da base).\n"
            "Dica: deixe J2 e J3 erguidos longe da mesa. Quando estiver reto, clique em SALVAR PONTO."
        ),
    },
    {
        "id": "J1_ESQ_REF",
        "title": "2/16 · Escala e Sentido da Base (J1 para a ESQUERDA)",
        "focus_joints": [0],
        "needs_value": True,
        "value_label": "Ângulo girado p/ ESQUERDA (graus, ex: 90 ou 45):",
        "default_val": "90",
        "instruction": (
            "Olhando POR TRÁS do robô para frente, gire J1 Base para a ESQUERDA até ficar "
            "perpendicular à base (90°) — ou 45° se preferir.\n"
            "Informe o ângulo positivo girado (ex: 90) no campo abaixo e clique em SALVAR PONTO."
        ),
    },
    {
        "id": "J1_ESQ_MAX",
        "title": "3/16 · Limite Máximo de J1 para a ESQUERDA",
        "focus_joints": [0],
        "needs_value": False,
        "value_label": "",
        "default_val": "",
        "instruction": (
            "Continue girando J1 devagar para a ESQUERDA até o limite operacional seguro "
            "(antes de forçar o batente interno do servo ou esticar os cabos) e salve."
        ),
    },
    {
        "id": "J1_DIR_MAX",
        "title": "4/16 · Limite Máximo de J1 para a DIREITA",
        "focus_joints": [0],
        "needs_value": False,
        "value_label": "",
        "default_val": "",
        "instruction": (
            "Agora gire J1 devagar para o outro lado (DIREITA, olhando por trás) até o limite "
            "operacional seguro sem forçar batente ou cabos. Depois de salvar, volte J1 perto do centro!"
        ),
    },
    {
        "id": "J2_VERTICAL",
        "title": "5/16 · Marco Vertical do Ombro (Braço 1 em pé a 90° da mesa)",
        "focus_joints": [1],
        "needs_value": True,
        "value_label": "Altura mesa -> centro parafuso cotovelo J3 (mm, opcional ~112):",
        "default_val": "112",
        "instruction": (
            "Volte J1 para frente. Ajuste J2 Ombro (CH1) até o Braço 1 (elo entre o parafuso do ombro "
            "e o parafuso do cotovelo) ficar 100% VERTICAL EM PÉ (ponto mais alto possível do parafuso do cotovelo).\n"
            "Meça com a régua da mesa até o centro do parafuso do cotovelo (no CAD é ~112 mm) e salve!"
        ),
    },
    {
        "id": "J2_RECUADO_REGUA",
        "title": "6/16 · Escala do Ombro com Régua (J2 inclinado para TRÁS)",
        "focus_joints": [1],
        "needs_value": True,
        "value_label": "Altura mesa -> centro parafuso cotovelo J3 (mm):",
        "default_val": "85",
        "instruction": (
            "Incline J2 Ombro (CH1) cerca de 30° a 45° PARA TRÁS da vertical (afastando da frente da mesa, "
            "de modo que o parafuso do cotovelo desça ~20 a 35 mm).\n"
            "Meça com a régua a altura (mm) da mesa até o CENTRO DO PARAFUSO DO COTOVELO (J3) e digite abaixo!"
        ),
    },
    {
        "id": "J4_FECHADA",
        "title": "7/16 · Zero da Garra (Dedos encostados = 0°)",
        "focus_joints": [3],
        "needs_value": False,
        "value_label": "",
        "default_val": "",
        "instruction": (
            "Ajuste J4 Garra (CH3) em passos finos (±3 us) até as pontas dos dois dedos apenas "
            "ENCOSTAREM no centro, SEM FORÇAR/ESMAGAR o motor SG90! Salve o ponto."
        ),
    },
    {
        "id": "J4_ABERTA_MAX",
        "title": "8/16 · Abertura Máxima Segura da Garra + Medida do Vão",
        "focus_joints": [3],
        "needs_value": True,
        "value_label": "Vão interno entre as pontas dos dedos abertos (mm):",
        "default_val": "55",
        "instruction": (
            "Abra J4 Garra (CH3) devagar até a abertura máxima livre (antes das engrenagens da garra "
            "encostarem em fim de curso). Meça com a régua o VÃO INTERNO (mm) entre as duas pontas "
            "dos dedos, digite abaixo e salve! (Depois feche a garra de volta para medir as alturas)."
        ),
    },
    {
        "id": "J2_TRAS_MAX",
        "title": "9/16 · Limite Seguro de J2 Ombro para TRÁS",
        "focus_joints": [1, 2],
        "needs_value": False,
        "value_label": "",
        "default_val": "",
        "instruction": (
            "Deixe a garra fechada. Incline J2 Ombro para TRÁS devagar até o limite máximo seguro "
            "(2 mm antes de qualquer peça encostar na base/tampa ou fim do servo) e salve."
        ),
    },
    {
        "id": "J3_CIMA_MAX",
        "title": "10/16 · Limite Seguro de J3 Cotovelo para CIMA",
        "focus_joints": [1, 2],
        "needs_value": False,
        "value_label": "",
        "default_val": "",
        "instruction": (
            "Volte J2 perto da vertical. Suba J3 Cotovelo (CH2) devagar PARA CIMA até 2 mm antes "
            "do antebraço/garra encostar no Braço 1 (ou limite do servo) e salve."
        ),
    },
    {
        "id": "J3_BAIXO_AUTOCOLISAO",
        "title": "11/16 · Limite de Autocolisão de J3 Cotovelo para BAIXO (no ar)",
        "focus_joints": [1, 2],
        "needs_value": False,
        "value_label": "",
        "default_val": "",
        "instruction": (
            "Mantendo J2 perto da vertical (garra longe da mesa!), desça J3 Cotovelo (CH2) devagar "
            "PARA BAIXO até 2 mm antes do antebraço/cotovelo encostar no Braço 1, tampa ou base! Salve."
        ),
    },
    {
        "id": "REGUA_GARRA_ALTA",
        "title": "12/16 · Régua no Ar #1 — Ponta da Garra em Pose Alta (~70–100 mm)",
        "focus_joints": [1, 2],
        "needs_value": True,
        "value_label": "Altura da MESA até o ponto MAIS BAIXO da garra fechada (mm):",
        "default_val": "80",
        "instruction": (
            "CONFIRA QUE A GARRA ESTÁ FECHADA e J1 apontando para frente!\n"
            "Posicione J2 e J3 numa pose alta confortável (~7 a 10 cm da mesa). Meça com a régua na vertical "
            "da superfície da mesa até a QUINA/PONTA MAIS BAIXA da garra e digite em mm."
        ),
    },
    {
        "id": "REGUA_GARRA_MEDIA",
        "title": "13/16 · Régua no Ar #2 — Ponta da Garra em Pose Média (~30–50 mm)",
        "focus_joints": [1, 2],
        "needs_value": True,
        "value_label": "Altura da MESA até o ponto MAIS BAIXO da garra fechada (mm):",
        "default_val": "40",
        "instruction": (
            "Mantendo a garra fechada, desça J3 (e/ou J2) para deixar a ponta da garra a cerca de "
            "3 a 5 cm da mesa. Meça com a régua da mesa até o ponto MAIS BAIXO da garra (mm) e salve."
        ),
    },
    {
        "id": "CHAO_PERTO",
        "title": "14/16 · Toque na Folha de Papel #1 — Perto da Base",
        "focus_joints": [1, 2],
        "needs_value": False,
        "value_label": "",
        "default_val": "",
        "instruction": (
            "Coloque uma FOLHA DE PAPEL na mesa embaixo da garra fechada.\n"
            "Com J2 levemente inclinado à frente (alcance curto, perto da base), desça J3 de 3 em 3 us "
            "até a ponta da garra APENAS PRENDER/TRISCAR o papel (sem empurrar a mesa!). Salve."
        ),
    },
    {
        "id": "CHAO_MEDIO",
        "title": "15/16 · Toque na Folha de Papel #2 — Alcance Médio (Zona da Bolinha)",
        "focus_joints": [1, 2],
        "needs_value": False,
        "value_label": "",
        "default_val": "",
        "instruction": (
            "Suba J3 um pouco (+60 us) primeiro! Agora incline J2 mais para frente (alcance médio, onde fica "
            "a bolinha ~13-15 cm) e desça J3 de 3 em 3 us até apenas TRISCAR na folha de papel. Salve."
        ),
    },
    {
        "id": "CHAO_ESTICADO",
        "title": "16/16 · Toque na Folha de Papel #3 — Braço Esticado à Frente",
        "focus_joints": [1, 2],
        "needs_value": False,
        "value_label": "",
        "default_val": "",
        "instruction": (
            "Suba J3 (+80 us) primeiro! Incline J2 bem para frente (alcance máximo de trabalho) e ajuste "
            "J3 (ou J2) de 3 em 3 us até apenas TRISCAR na folha de papel. Salve e clique em FINALIZAR!"
        ),
    },
]


def detect_esp32_port() -> str:
    if serial is None:
        return ""
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        desc = (p.description or "").upper()
        hwid = (p.hwid or "").upper()
        if any(k in desc or k in hwid for k in ("CP210", "CH340", "USB SERIAL", "UART", "10C4:EA60", "1A86:7523")):
            return p.device
    for p in ports:
        if p.device.upper() != "COM1":
            return p.device
    return ""


class SafeRawServoOwner:
    """Processo único dono da porta Serial com rampa suave (<= 250 us/s) e estacionamento seguro."""

    def __init__(self, port: str, baud: int = 115200, dry_run: bool = False):
        self.port = port
        self.baud = baud
        self.dry_run = dry_run
        self.ser = None
        self.current_us = list(DEFAULT_PARK_US)
        self.target_us = list(DEFAULT_PARK_US)
        self.park_us = list(DEFAULT_PARK_US)
        self.up_dir_j3 = -1.0  # Em PHYSICAL_SERVO_DIRS[2]=-1, diminuir us sobe J3 (ajustado se J3_CIMA_MAX salvo)
        self.last_step_time = time.time()
        self.last_tx_time = 0.0
        self.last_tx_str = ""
        self.closed = False
        self.status_text = "MODO SIMULAÇÃO (DRY-RUN)" if dry_run else "Desconectado"
        self.rx_buf = ""

        if not dry_run:
            self._open_serial()

    def _open_serial(self):
        if serial is None:
            raise RuntimeError("pyserial não está instalado.")
        ser = serial.Serial()
        ser.port = self.port
        ser.baudrate = self.baud
        ser.timeout = 0.02
        ser.write_timeout = 0.10
        ser.dtr = False
        ser.rts = False
        ser.open()
        ser.dtr = False
        ser.rts = False
        time.sleep(0.15)
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        self.ser = ser
        self.status_text = f"Conectado em {self.port} (RAWUS <= 250 us/s)"
        # Lê estado atual real do ESP32 antes de enviar qualquer comando
        self._send_line("RAWSTATUS")
        deadline = time.time() + 0.5
        while time.time() < deadline:
            self.poll_rx()
            time.sleep(0.02)

    def _send_line(self, cmd: str):
        if self.dry_run or self.ser is None or not self.ser.is_open:
            return
        if not cmd.endswith("\n"):
            cmd += "\n"
        try:
            self.ser.write(cmd.encode("ascii", errors="ignore"))
        except Exception as e:
            self.status_text = f"Erro Serial: {e}"

    def poll_rx(self):
        if self.dry_run or self.ser is None or not self.ser.is_open:
            return
        try:
            waiting = self.ser.in_waiting
            if waiting <= 0:
                return
            chunk = self.ser.read(waiting).decode("utf-8", errors="replace")
            self.rx_buf += chunk
            while "\n" in self.rx_buf:
                line, self.rx_buf = self.rx_buf.split("\n", 1)
                line = line.strip()
                if line.startswith("RAWSTATE:"):
                    # Formato: RAWSTATE:u1,u2,u3,u4|t1,t2,t3,t4|moving
                    parts = line[len("RAWSTATE:"):].split("|")
                    us_vals = [float(x) for x in parts[0].split(",")]
                    if len(us_vals) == 4:
                        self.current_us = us_vals
                        if not hasattr(self, "_synced_initial"):
                            self.target_us = list(us_vals)
                            self._synced_initial = True
        except Exception:
            pass

    def set_target_joint(self, idx: int, new_us: float):
        clamped = max(SAFE_MIN_US, min(SAFE_MAX_US, float(new_us)))
        self.target_us[idx] = round(clamped, 1)

    def nudge_joint(self, idx: int, delta_us: float):
        self.set_target_joint(idx, self.target_us[idx] + delta_us)

    def emergency_retreat(self):
        """Congela avanço imediatamente e ergue o cotovelo/ombro suavemente para afastar do chão."""
        self._send_line("RAWSTOP")
        self.target_us = list(self.current_us)
        # Afasta J3 e J2 em direção ao centro elevado (park_us) ou sobe J3
        for j in (1, 2):
            diff_to_park = self.park_us[j] - self.current_us[j]
            if abs(diff_to_park) > 15.0:
                step = math.copysign(min(70.0, abs(diff_to_park)), diff_to_park)
                self.set_target_joint(j, self.current_us[j] + step)
            else:
                self.set_target_joint(j, self.current_us[j] + self.up_dir_j3 * 60.0)

    def step_tick(self):
        """Interpola suavemente em passos limitados (<= 250 us/s) e mantém heartbeat."""
        now = time.time()
        dt = min(0.06, max(0.001, now - self.last_step_time))
        self.last_step_time = now
        self.poll_rx()

        max_step = MAX_SLEW_US_PER_SEC * dt
        moved = False
        for i in range(4):
            err = self.target_us[i] - self.current_us[i]
            if abs(err) > 0.2:
                moved = True
                if abs(err) <= max_step:
                    self.current_us[i] = self.target_us[i]
                else:
                    self.current_us[i] += math.copysign(max_step, err)

        cmd = f"RAWUS:{self.current_us[0]:.1f},{self.current_us[1]:.1f},{self.current_us[2]:.1f},{self.current_us[3]:.1f}"
        if (moved and (now - self.last_tx_time) >= 0.025) or ((now - self.last_tx_time) >= 0.40):
            if cmd != self.last_tx_str or (now - self.last_tx_time) >= 0.40:
                self._send_line(cmd)
                self.last_tx_str = cmd
                self.last_tx_time = now

    def safe_park_and_close(self):
        """Guard-proof homing: sobe primeiro J2/J3 para limpar obstáculos/mesa e depois centraliza J1/J4."""
        if self.closed:
            return
        self.closed = True
        print("\n[Segurança] Executando retorno suave (PARK <= 250 us/s) antes de encerrar...", flush=True)
        try:
            if not self.dry_run and self.ser is not None and self.ser.is_open:
                self._send_line("RAWSTATUS")
                time.sleep(0.06)
                self.poll_rx()

                # Fase A: Erguer Ombro (J2) e Cotovelo (J3) para pose segura elevada antes de girar a base
                stage1 = [self.current_us[0], self.park_us[1], self.park_us[2], self.current_us[3]]
                self._ramp_blocking(stage1)

                # Fase B: Centralizar Base (J1) e Garra (J4)
                self._ramp_blocking(self.park_us)
                time.sleep(0.15)
        except Exception as e:
            print(f"[Segurança] Aviso durante retorno: {e}", flush=True)
        finally:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
            print("[Segurança] Braço estacionado e porta Serial liberada com segurança.", flush=True)

    def _ramp_blocking(self, goal_us):
        dt = 0.025
        step_lim = MAX_SLEW_US_PER_SEC * dt
        for _ in range(400):
            done = True
            for i in range(4):
                err = goal_us[i] - self.current_us[i]
                if abs(err) > 0.5:
                    done = False
                    if abs(err) <= step_lim:
                        self.current_us[i] = goal_us[i]
                    else:
                        self.current_us[i] += math.copysign(step_lim, err)
            cmd = f"RAWUS:{self.current_us[0]:.1f},{self.current_us[1]:.1f},{self.current_us[2]:.1f},{self.current_us[3]:.1f}"
            self._send_line(cmd)
            if done:
                break
            time.sleep(dt)


class CalibrationSessionStore:
    def __init__(self, filepath: str = RAW_CAL_PATH):
        self.filepath = filepath
        os.makedirs(os.path.dirname(filepath), exist_ok=True)
        self.points = {}
        self.history = []
        self.load()

    def load(self):
        if os.path.exists(self.filepath):
            try:
                with open(self.filepath, "r", encoding="utf-8") as f:
                    data = json.load(f)
                self.points = data.get("points", {})
                self.history = data.get("history", [])
            except Exception:
                pass

    def record(self, step_id: str, pulse_us, measured_value=None, note: str = ""):
        entry = {
            "step_id": step_id,
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "pulse_us": [round(float(u), 1) for u in pulse_us],
            "measured_value": measured_value,
            "note": note.strip(),
        }
        self.points[step_id] = entry
        self.history.append(entry)
        payload = {
            "updated_at": datetime.now().isoformat(timespec="seconds"),
            "num_points": len(self.points),
            "points": self.points,
            "history": self.history,
        }
        with open(self.filepath, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2, ensure_ascii=False)
        print(
            f"[Calibração Salva] {step_id:22s} | us={entry['pulse_us']} | medida={measured_value}",
            flush=True,
        )


def run_gui(owner: SafeRawServoOwner, store: CalibrationSessionStore):
    import subprocess
    import tkinter as tk
    from tkinter import messagebox

    root = tk.Tk()
    root.title("CALIBRAÇÃO GUIADA DE BANCADA // SCHUTZ 4-DOF (RAWUS SEGURO)")
    root.geometry("880x640")
    root.configure(bg="#0f172a")
    root.resizable(False, False)

    step_idx = [0]
    # Avança automaticamente para o primeiro passo ainda não gravado, se houver sessão anterior
    for i, st in enumerate(CALIBRATION_STEPS):
        if st["id"] not in store.points:
            step_idx[0] = i
            break

    # Cabeçalho
    hdr = tk.Frame(root, bg="#1e293b", padx=16, pady=10)
    hdr.pack(fill="x")
    lbl_port = tk.Label(hdr, text=owner.status_text, font=("Consolas", 10, "bold"), fg="#38bdf8", bg="#1e293b")
    lbl_port.pack(side="left")
    lbl_prog = tk.Label(hdr, text="", font=("Consolas", 10, "bold"), fg="#a7f3d0", bg="#1e293b")
    lbl_prog.pack(side="right")

    # Card da Etapa Atual
    card = tk.Frame(root, bg="#1e293b", padx=18, pady=14, highlightbackground="#38bdf8", highlightthickness=1)
    card.pack(fill="x", padx=16, pady=10)

    lbl_step_title = tk.Label(card, text="", font=("Segoe UI", 13, "bold"), fg="#f8fafc", bg="#1e293b", anchor="w")
    lbl_step_title.pack(fill="x")

    lbl_step_desc = tk.Label(
        card, text="", font=("Segoe UI", 10), fg="#cbd5e1", bg="#1e293b",
        justify="left", anchor="w", wraplength=820
    )
    lbl_step_desc.pack(fill="x", pady=(6, 8))

    val_frame = tk.Frame(card, bg="#1e293b")
    lbl_val = tk.Label(val_frame, text="", font=("Segoe UI", 10, "bold"), fg="#fde047", bg="#1e293b")
    lbl_val.pack(side="left", padx=(0, 8))
    val_var = tk.StringVar()
    ent_val = tk.Entry(val_frame, textvariable=val_var, font=("Consolas", 12, "bold"), width=12, bg="#0f172a", fg="#f8fafc", insertbackground="#f8fafc")
    ent_val.pack(side="left")

    lbl_saved_badge = tk.Label(card, text="", font=("Consolas", 9, "bold"), fg="#4ade80", bg="#1e293b", anchor="w")
    lbl_saved_badge.pack(fill="x", pady=(4, 0))

    # Painel das 4 Juntas com botões de micro-passo
    joints_box = tk.Frame(root, bg="#0f172a", padx=16)
    joints_box.pack(fill="x", pady=4)

    row_frames = []
    us_labels = []
    STEPS_US = [-50, -15, -3, +3, +15, +50]

    for j in range(4):
        rf = tk.Frame(joints_box, bg="#1e293b", padx=12, pady=8, highlightbackground="#334155", highlightthickness=1)
        rf.pack(fill="x", pady=4)
        row_frames.append(rf)

        tk.Label(rf, text=JOINT_LABELS[j], font=("Segoe UI", 10, "bold"), fg="#f1f5f9", bg="#1e293b", width=28, anchor="w").pack(side="left")
        ul = tk.Label(rf, text="1500.0 us", font=("Consolas", 12, "bold"), fg="#38bdf8", bg="#0f172a", width=13, padx=6, pady=2)
        ul.pack(side="left", padx=8)
        us_labels.append(ul)

        btn_wrap = tk.Frame(rf, bg="#1e293b")
        btn_wrap.pack(side="right")
        for delta in STEPS_US:
            txt = f"{delta:+d} us"
            is_fine = abs(delta) <= 3
            bg_c = "#0284c7" if delta > 0 else "#475569"
            if is_fine:
                bg_c = "#0d9488" if delta > 0 else "#334155"
            b = tk.Button(
                btn_wrap, text=txt, font=("Consolas", 9, "bold"),
                bg=bg_c, fg="#ffffff", activebackground="#38bdf8",
                relief="flat", width=7, pady=3,
                command=lambda idx=j, d=delta: owner.nudge_joint(idx, d)
            )
            b.pack(side="left", padx=2)

    # Barra de Segurança e Navegação
    nav = tk.Frame(root, bg="#0f172a", padx=16, pady=10)
    nav.pack(fill="x")

    btn_emerg = tk.Button(
        nav, text="[ESPAÇO] RECUAR / SUBIR GARRA", font=("Segoe UI", 10, "bold"),
        bg="#dc2626", fg="#ffffff", activebackground="#ef4444", relief="flat", padx=14, pady=8,
        command=owner.emergency_retreat
    )
    btn_emerg.pack(side="left")

    def refresh_step_ui():
        st = CALIBRATION_STEPS[step_idx[0]]
        lbl_step_title.config(text=st["title"])
        lbl_step_desc.config(text=st["instruction"])
        lbl_prog.config(text=f"Pontos salvos: {len(store.points)}/{len(CALIBRATION_STEPS)}")

        if st["needs_value"]:
            lbl_val.config(text=st["value_label"])
            prev = store.points.get(st["id"], {}).get("measured_value")
            val_var.set(str(prev) if prev is not None else st["default_val"])
            val_frame.pack(fill="x", pady=(2, 4))
        else:
            val_frame.pack_forget()

        if st["id"] in store.points:
            p = store.points[st["id"]]
            lbl_saved_badge.config(
                text=f"✔ JÁ GRAVADO: {p['pulse_us']} us"
                + (f" | Medida={p['measured_value']}" if p["measured_value"] is not None else ""),
                fg="#4ade80"
            )
        else:
            lbl_saved_badge.config(text="⏳ Aguardando captura deste ponto...", fg="#94a3b8")

        for j, rf in enumerate(row_frames):
            if j in st["focus_joints"]:
                rf.config(highlightbackground="#38bdf8", highlightthickness=2)
            else:
                rf.config(highlightbackground="#334155", highlightthickness=1)

    def go_prev():
        if step_idx[0] > 0:
            step_idx[0] -= 1
            refresh_step_ui()

    def go_next():
        if step_idx[0] < len(CALIBRATION_STEPS) - 1:
            step_idx[0] += 1
            refresh_step_ui()

    def save_current_point():
        st = CALIBRATION_STEPS[step_idx[0]]
        meas_val = None
        if st["needs_value"]:
            raw_txt = val_var.get().strip().replace(",", ".")
            try:
                meas_val = float(raw_txt)
            except ValueError:
                messagebox.showwarning("Valor inválido", "Digite um número válido (ex: 82.5) no campo de medida.")
                return

        store.record(st["id"], owner.current_us, measured_value=meas_val)
        # Atualiza pose segura de estacionamento assim que os zeros reais forem descobertos
        if st["id"] == "J1_ZERO":
            owner.park_us[0] = owner.current_us[0]
        elif st["id"] == "J2_VERTICAL":
            owner.park_us[1] = owner.current_us[1]
        elif st["id"] == "J4_FECHADA":
            owner.park_us[3] = owner.current_us[3]
        elif st["id"] == "J3_CIMA_MAX":
            owner.up_dir_j3 = 1.0 if owner.current_us[2] >= owner.park_us[2] else -1.0

        refresh_step_ui()
        if step_idx[0] < len(CALIBRATION_STEPS) - 1:
            step_idx[0] += 1
            refresh_step_ui()

    def run_sysid_now():
        sysid_script = os.path.join(HERE, "ajustar_sysid.py")
        if not os.path.exists(sysid_script):
            messagebox.showinfo("SysID", "Dados salvos em bancada_raw.json! Avise no chat para rodar o SysID.")
            return
        res = subprocess.run([sys.executable, sysid_script], capture_output=True, text=True)
        out = (res.stdout or "") + ("\n" + res.stderr if res.stderr else "")
        print(out, flush=True)
        messagebox.showinfo("Resultado SysID", out[-1400:] if len(out) > 1400 else out)

    btn_sysid = tk.Button(
        nav, text="CALCULAR SYSID (.json)", font=("Segoe UI", 10, "bold"),
        bg="#7c3aed", fg="#ffffff", activebackground="#8b5cf6", relief="flat", padx=12, pady=8,
        command=run_sysid_now
    )
    btn_sysid.pack(side="right", padx=(6, 0))

    btn_save = tk.Button(
        nav, text="SALVAR PONTO & PRÓXIMO ->", font=("Segoe UI", 10, "bold"),
        bg="#16a34a", fg="#ffffff", activebackground="#22c55e", relief="flat", padx=16, pady=8,
        command=save_current_point
    )
    btn_save.pack(side="right", padx=6)

    btn_next = tk.Button(
        nav, text="Pular ->", font=("Segoe UI", 9, "bold"),
        bg="#334155", fg="#e2e8f0", relief="flat", padx=10, pady=8,
        command=go_next
    )
    btn_next.pack(side="right", padx=3)

    btn_prev = tk.Button(
        nav, text="<- Anterior", font=("Segoe UI", 9, "bold"),
        bg="#334155", fg="#e2e8f0", relief="flat", padx=10, pady=8,
        command=go_prev
    )
    btn_prev.pack(side="right", padx=3)

    root.bind("<space>", lambda e: owner.emergency_retreat())

    def on_close():
        owner.safe_park_and_close()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)

    def tick():
        if owner.closed:
            return
        owner.step_tick()
        lbl_port.config(text=owner.status_text)
        for j in range(4):
            tgt = owner.target_us[j]
            cur = owner.current_us[j]
            txt = f"{cur:6.1f} us" if abs(tgt - cur) < 0.5 else f"{cur:6.1f}->{tgt:.0f}"
            us_labels[j].config(text=txt)
        root.after(25, tick)

    refresh_step_ui()
    root.after(25, tick)
    root.mainloop()


def main():
    parser = argparse.ArgumentParser(description="Assistente Guiado de Calibração Física (RAWUS Seguro)")
    parser.add_argument("--port", default="", help="Porta Serial do ESP32 (ex: COM4)")
    parser.add_argument("--dry-run", action="store_true", help="Executa sem conexão física para testar a GUI")
    args = parser.parse_args()

    port = args.port.strip() or detect_esp32_port() or "COM4"
    dry_run = args.dry_run
    owner = SafeRawServoOwner(port=port, dry_run=dry_run)
    store = CalibrationSessionStore()

    def _sig_handler(signum, frame):
        owner.safe_park_and_close()
        sys.exit(0)

    signal.signal(signal.SIGINT, _sig_handler)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _sig_handler)

    try:
        run_gui(owner, store)
    finally:
        owner.safe_park_and_close()


if __name__ == "__main__":
    main()
