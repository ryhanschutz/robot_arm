"""Motor de System Identification (Sim-to-Real SysID) para o Braço Robótico 4-DOF.

Lê os dados brutos coletados na bancada (`sim/logs_calibracao/bancada_raw.json`),
acopla a Cinemática Direta 3D EXATA das malhas STL no MuJoCo (`models/arm.xml`) com
otimização não-linear (`scipy.optimize.least_squares`), identifica:
  - Centro real em microssegundos (`center_us`) de cada servo (corrige dente do horn);
  - Sentido físico real (`dir` = +1 ou -1);
  - Ganho real `us_per_deg` de cada servo (MG90S vs SG90);
  - Coeficiente de flexão elástica sob gravidade (`sag_mm_per_m`);
  - Limites angulares reais anti-autocolisão (`joint_min_deg`, `joint_max_deg`);
  - Curva quadrática exata de proteção contra o chão (`floor_poly`: J3_min(J2)) baseada
    no VÉRTICE STL MAIS BAIXO DA GARRA (e não apenas no `grip_center`!).

Salva o resultado mestre em `.robot_calibration.json` na raiz do projeto.

Uso:
  python sim/ajustar_sysid.py                        # Ajusta e gera .robot_calibration.json
  python sim/ajustar_sysid.py --clearance-mm 3.5     # Define margem mínima real acima da mesa
  python sim/ajustar_sysid.py --self-test            # Valida o otimizador com dados sintéticos
"""
import argparse
import ctypes
import json
import math
import os
import sys
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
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

import mujoco
import numpy as np
from scipy.optimize import least_squares

XML_PATH = os.path.join(ROOT, "models", "arm.xml")
RAW_CAL_PATH = os.path.join(HERE, "logs_calibracao", "bancada_raw.json")
OUT_CAL_PATH = os.path.join(ROOT, ".robot_calibration.json")
Z_FLOOR_M = 0.030236


class ExactRobotKinematics:
    """Avalia posições exatas dos pivôs e o vértice STL mais baixo real no MuJoCo."""

    def __init__(self, xml_path: str = XML_PATH):
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        self.j1_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "j1_base")
        self.j2_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "j2_ombro")
        self.j3_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "j3_cotovelo")
        self.gc_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "grip_center")

        # Pré-carrega vértices subamostrados dos elos móveis distais para avaliação ultra-rápida
        self.distal_geoms = []
        for gid in range(self.model.ngeom):
            mid = self.model.geom_dataid[gid]
            if mid < 0 or self.model.geom_type[gid] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            mname = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_MESH, mid)
            if mname in ("braco_2", "base_garra", "garra_esquerda", "garra_direita"):
                vadr = self.model.mesh_vertadr[mid]
                vnum = self.model.mesh_vertnum[mid]
                verts = self.model.mesh_vert[vadr : vadr + vnum].copy()
                self.distal_geoms.append((mname, gid, verts))

    def _set_angles_deg(self, j1_deg: float, j2_deg: float, j3_deg: float, j4_deg: float = 0.0):
        self.data.qpos[0] = math.radians(j1_deg)
        self.data.qpos[1] = math.radians(j2_deg)
        self.data.qpos[2] = math.radians(j3_deg)
        self.data.qpos[3] = math.radians(j4_deg)
        self.data.qpos[4] = math.radians(j4_deg)
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_comPos(self.model, self.data)

    def elbow_height_mm(self, j2_deg: float) -> float:
        self._set_angles_deg(0.0, j2_deg, 0.0, 0.0)
        # xanchor só é atualizado em mj_kinematics
        return float(self.data.xanchor[self.j3_id][2] - Z_FLOOR_M) * 1000.0

    def lowest_tip_and_reach(self, j1_deg: float, j2_deg: float, j3_deg: float, j4_deg: float = 0.0):
        """Retorna (altura_minima_stl_acima_mesa_mm, alcance_radial_m)."""
        self._set_angles_deg(j1_deg, j2_deg, j3_deg, j4_deg)
        min_z_m = 10.0
        tip_xy = None
        for _, gid, verts in self.distal_geoms:
            mat = self.data.geom_xmat[gid].reshape(3, 3)
            pos = self.data.geom_xpos[gid]
            z_world = verts @ mat[2, :] + pos[2]
            idx = int(np.argmin(z_world))
            if z_world[idx] < min_z_m:
                min_z_m = float(z_world[idx])
                wpt = verts[idx] @ mat.T + pos
                tip_xy = (float(wpt[0]), float(wpt[1]))

        p_j1 = self.data.xanchor[self.j1_id]
        reach_m = math.hypot(tip_xy[0] - p_j1[0], tip_xy[1] - p_j1[1]) if tip_xy else 0.10
        return (min_z_m - Z_FLOOR_M) * 1000.0, reach_m

    def gripper_inner_gap_mm(self, j4_deg: float) -> float:
        self._set_angles_deg(0.0, 0.0, 0.0, j4_deg)
        vle = vri = None
        for mname, gid, verts in self.distal_geoms:
            if mname == "garra_esquerda":
                vle = (verts @ self.data.geom_xmat[gid].reshape(3, 3).T + self.data.geom_xpos[gid]) * 1000.0
            elif mname == "garra_direita":
                vri = (verts @ self.data.geom_xmat[gid].reshape(3, 3).T + self.data.geom_xpos[gid]) * 1000.0
        mask_l = vle[:, 1] > 130.0
        mask_r = vri[:, 1] > 130.0
        if not np.any(mask_l) or not np.any(mask_r):
            return 0.0
        return float(vri[mask_r, 0].min() - vle[mask_l, 0].max())


def solve_sysid(points: dict, clearance_mm: float = 3.5):
    kin = ExactRobotKinematics()

    # -------------------- 1. J1 BASE --------------------
    u0_j1 = 1500.0
    dir_j1 = 1.0
    k_j1 = 10.3
    if "J1_ZERO" in points:
        u0_j1 = float(points["J1_ZERO"]["pulse_us"][0])
    if "J1_ESQ_REF" in points:
        u_esq = float(points["J1_ESQ_REF"]["pulse_us"][0])
        ref_deg = abs(float(points["J1_ESQ_REF"].get("measured_value") or 90.0))
        du = u_esq - u0_j1
        if abs(du) > 20.0 and ref_deg >= 10.0:
            dir_j1 = 1.0 if du >= 0.0 else -1.0
            k_j1 = float(np.clip(abs(du) / ref_deg, 6.5, 14.5))

    def us_to_j1(u):
        return (float(u) - u0_j1) / (dir_j1 * k_j1)

    j1_candidates = [-90.0, 90.0]
    if "J1_ESQ_MAX" in points or "J1_DIR_MAX" in points:
        j1_candidates = []
        for tag in ("J1_ESQ_MAX", "J1_DIR_MAX"):
            if tag in points:
                j1_candidates.append(us_to_j1(points[tag]["pulse_us"][0]))
        if len(j1_candidates) == 1:
            j1_candidates.append(-j1_candidates[0])
    j1_min_deg = round(max(-90.0, min(j1_candidates)), 1)
    j1_max_deg = round(min(90.0, max(j1_candidates)), 1)

    # -------------------- 2. J4 GARRA --------------------
    u0_j4 = 1500.0
    dir_j4 = 1.0
    k_j4 = 10.0
    j4_max_deg = 38.0
    if "J4_FECHADA" in points:
        u0_j4 = float(points["J4_FECHADA"]["pulse_us"][3])
    if "J4_ABERTA_MAX" in points:
        u_open = float(points["J4_ABERTA_MAX"]["pulse_us"][3])
        gap_target = float(points["J4_ABERTA_MAX"].get("measured_value") or 55.0)
        du4 = u_open - u0_j4
        if abs(du4) > 15.0:
            dir_j4 = 1.0 if du4 >= 0.0 else -1.0
            # Inverte tabela gap_mm(j4_deg) do STL
            grid_j4 = np.linspace(2.0, 55.0, 107)
            gaps = np.array([kin.gripper_inner_gap_mm(a) for a in grid_j4])
            best_idx = int(np.argmin(np.abs(gaps - gap_target)))
            est_open_deg = float(grid_j4[best_idx])
            k_j4 = float(np.clip(abs(du4) / max(8.0, est_open_deg), 6.0, 15.0))
            j4_max_deg = round(abs(du4) / k_j4, 1)

    # -------------------- 3. SENTIDOS DE J2 E J3 --------------------
    dir_j2 = 1.0
    if "J2_VERTICAL" in points and "J2_RECUADO_REGUA" in points:
        # Recuar para trás aumenta theta2 de -45° rumo a 0°/+30°
        du2 = float(points["J2_RECUADO_REGUA"]["pulse_us"][1]) - float(points["J2_VERTICAL"]["pulse_us"][1])
        if abs(du2) > 15.0:
            dir_j2 = 1.0 if du2 >= 0.0 else -1.0
    elif "J2_TRAS_MAX" in points and "CHAO_ESTICADO" in points:
        du2 = float(points["J2_TRAS_MAX"]["pulse_us"][1]) - float(points["CHAO_ESTICADO"]["pulse_us"][1])
        if abs(du2) > 15.0:
            dir_j2 = 1.0 if du2 >= 0.0 else -1.0

    dir_j3 = -1.0  # Padrão histórico do hardware (PHYSICAL_SERVO_DIRS[2] = -1)
    if "J3_CIMA_MAX" in points and "J3_BAIXO_AUTOCOLISAO" in points:
        # Subir cotovelo aumenta theta3 no MuJoCo
        du3 = float(points["J3_CIMA_MAX"]["pulse_us"][2]) - float(points["J3_BAIXO_AUTOCOLISAO"]["pulse_us"][2])
        if abs(du3) > 15.0:
            dir_j3 = 1.0 if du3 >= 0.0 else -1.0

    # -------------------- 4. OTIMIZAÇÃO CONJUNTA (J2, J3, SAG) --------------------
    # Chute inicial inteligente a partir de J2_VERTICAL (theta2 = -45°)
    k2_init = 10.3
    u0_2_init = 1500.0
    if "J2_VERTICAL" in points:
        u_vert = float(points["J2_VERTICAL"]["pulse_us"][1])
        # u_vert = u0_2 + dir_j2 * k2 * (-45.0)  =>  u0_2 = u_vert + 45 * dir_j2 * k2
        u0_2_init = u_vert + 45.0 * dir_j2 * k2_init

    u0_3_init = 1500.0
    k3_init = 10.0

    # Coleta amostras de altura da ponta da garra (régua no ar + toques na folha de papel)
    tip_samples = []
    for key, entry in points.items():
        if key.startswith("CHAO_"):
            tip_samples.append((key, entry["pulse_us"], 0.15, 2.0))  # folha de papel ~0.15 mm (peso alto)
        elif key.startswith("REGUA_GARRA_") and entry.get("measured_value") is not None:
            tip_samples.append((key, entry["pulse_us"], float(entry["measured_value"]), 1.5))

    def unpack_params(p):
        return float(p[0]), float(p[1]), float(p[2]), float(p[3]), float(p[4])

    def predict_tip_mm(u_vec, p):
        u0_2, k2, u0_3, k3, sag_coeff = unpack_params(p)
        th1 = us_to_j1(u_vec[0])
        th2 = (float(u_vec[1]) - u0_2) / (dir_j2 * k2)
        th3 = (float(u_vec[2]) - u0_3) / (dir_j3 * k3)
        z_mm, reach_m = kin.lowest_tip_and_reach(th1, th2, th3, 0.0)
        sag_mm = sag_coeff * max(0.0, reach_m - 0.055)
        return z_mm - sag_mm, (th1, th2, th3)

    def residuals(p):
        u0_2, k2, u0_3, k3, sag_coeff = unpack_params(p)
        res = []

        # Marco 1: J2_VERTICAL -> theta2 == -45.0°
        if "J2_VERTICAL" in points:
            u2v = float(points["J2_VERTICAL"]["pulse_us"][1])
            th2_v = (u2v - u0_2) / (dir_j2 * k2)
            res.append(2.5 * (th2_v - (-45.0)))

        # Marco 2: J2_RECUADO_REGUA -> altura do parafuso do cotovelo
        if "J2_RECUADO_REGUA" in points and points["J2_RECUADO_REGUA"].get("measured_value") is not None:
            u2r = float(points["J2_RECUADO_REGUA"]["pulse_us"][1])
            h_meas = float(points["J2_RECUADO_REGUA"]["measured_value"])
            # Se J2_VERTICAL também teve régua, ajusta eventual offset constante de referência do parafuso
            bias_j3_screw = 0.0
            if "J2_VERTICAL" in points and points["J2_VERTICAL"].get("measured_value") is not None:
                bias_j3_screw = float(points["J2_VERTICAL"]["measured_value"]) - 112.07
            th2_r = (u2r - u0_2) / (dir_j2 * k2)
            h_pred = kin.elbow_height_mm(th2_r) + bias_j3_screw
            res.append(2.0 * (h_pred - h_meas))

        # Marcos 3..N: Pontos de régua da garra + folha de papel no chão
        for _, u_vec, h_meas, w in tip_samples:
            h_pred, _ = predict_tip_mm(u_vec, p)
            res.append(w * (h_pred - h_meas))

        # Regularização leve para evitar deriva se houver poucos pontos
        res.append(0.15 * (k2 - 10.0))
        res.append(0.15 * (k3 - 10.0))
        res.append(0.05 * sag_coeff)
        return np.array(res, dtype=float)

    x0 = np.array([u0_2_init, k2_init, u0_3_init, k3_init, 15.0], dtype=float)
    lb = np.array([800.0, 6.5, 800.0, 6.5, 0.0], dtype=float)
    ub = np.array([2200.0, 14.5, 2200.0, 14.5, 220.0], dtype=float)
    x0 = np.clip(x0, lb + 1e-3, ub - 1e-3)

    opt = least_squares(residuals, x0, bounds=(lb, ub), loss="soft_l1", f_scale=3.0)
    u0_j2, k_j2, u0_j3, k_j3, sag_coeff = unpack_params(opt.x)

    # Avalia erro antes (modelo padrão 1500 us, 10.3 us/deg, grip_center) vs depois (SysID)
    p_default = (1500.0, 10.3, 1500.0, 10.3, 0.0)
    err_before, err_after, sample_report = [], [], []
    for tag, u_vec, h_meas, _ in tip_samples:
        h_old, _ = predict_tip_mm(u_vec, p_default)
        h_new, ths = predict_tip_mm(u_vec, opt.x)
        err_before.append(abs(h_old - h_meas))
        err_after.append(abs(h_new - h_meas))
        sample_report.append({
            "tag": tag,
            "measured_mm": round(h_meas, 2),
            "pred_before_mm": round(h_old, 2),
            "pred_sysid_mm": round(h_new, 2),
            "abs_err_mm": round(abs(h_new - h_meas), 2),
            "calibrated_deg": [round(v, 2) for v in ths],
        })

    # -------------------- 5. LIMITES ANGULARES REAIS DE J2 E J3 --------------------
    def us_to_j2(u):
        return (float(u) - u0_j2) / (dir_j2 * k_j2)

    def us_to_j3(u):
        return (float(u) - u0_j3) / (dir_j3 * k_j3)

    j2_seen = [us_to_j2(e["pulse_us"][1]) for e in points.values()]
    j3_seen = [us_to_j3(e["pulse_us"][2]) for e in points.values()]

    j2_min_deg = round(min(j2_seen) - 2.0, 1) if j2_seen else -76.0
    j2_max_deg = round(us_to_j2(points["J2_TRAS_MAX"]["pulse_us"][1]), 1) if "J2_TRAS_MAX" in points else round(max(j2_seen, default=60.0), 1)
    if j2_min_deg > j2_max_deg:
        j2_min_deg, j2_max_deg = j2_max_deg, j2_min_deg

    j3_min_deg = round(us_to_j3(points["J3_BAIXO_AUTOCOLISAO"]["pulse_us"][2]), 1) if "J3_BAIXO_AUTOCOLISAO" in points else round(min(j3_seen, default=-19.0), 1)
    j3_max_deg = round(us_to_j3(points["J3_CIMA_MAX"]["pulse_us"][2]), 1) if "J3_CIMA_MAX" in points else round(max(j3_seen, default=35.0), 1)
    if j3_min_deg > j3_max_deg:
        j3_min_deg, j3_max_deg = j3_max_deg, j3_min_deg

    # -------------------- 6. ENVELOPE EXATO ANTI-CHÃO (MALHA STL + SAG) --------------------
    j2_grid = np.linspace(j2_min_deg, j2_max_deg, 65)
    j3_scan = np.linspace(j3_min_deg, j3_max_deg + 10.0, 140)
    active_j2, req_j3 = [], []

    for j2_val in j2_grid:
        # Procura o menor j3 que mantém o vértice STL mais baixo (descontando sag) >= clearance_mm
        safe_j3 = None
        for j3_val in j3_scan:
            z_mm, reach_m = kin.lowest_tip_and_reach(0.0, float(j2_val), float(j3_val), 0.0)
            z_real_mm = z_mm - sag_coeff * max(0.0, reach_m - 0.055)
            if z_real_mm >= clearance_mm:
                safe_j3 = float(j3_val)
                break
        if safe_j3 is None:
            safe_j3 = float(j3_max_deg)
        if safe_j3 > j3_min_deg + 0.3:
            active_j2.append(float(j2_val))
            req_j3.append(safe_j3)

    if len(active_j2) >= 3:
        arr_j2 = np.array(active_j2)
        arr_j3 = np.array(req_j3)
        poly = np.polyfit(arr_j2, arr_j3, deg=2)
        # Empurra +0.8° para cima para garantir envelope conservador (nunca abaixo dos pontos exatos)
        resid_max = float(np.max(arr_j3 - np.polyval(poly, arr_j2)))
        poly[2] += max(0.5, resid_max + 0.4)
        j2_thresh = round(float(np.max(arr_j2)) + 1.5, 1)
        floor_poly = {
            "a": round(float(poly[0]), 6),
            "b": round(float(poly[1]), 5),
            "c": round(float(poly[2]), 3),
            "j2_thresh_deg": j2_thresh,
            "clearance_mm": clearance_mm,
        }
    else:
        floor_poly = {
            "a": 0.00946,
            "b": -0.1579,
            "c": -36.96,
            "j2_thresh_deg": -36.0,
            "clearance_mm": clearance_mm,
        }

    result = {
        "schema_version": 1,
        "calibrated_at": datetime.now().isoformat(timespec="seconds"),
        "joints": {
            "J1_base": {"channel": 0, "center_us": round(u0_j1, 1), "dir": dir_j1, "us_per_deg": round(k_j1, 4), "min_deg": j1_min_deg, "max_deg": j1_max_deg},
            "J2_ombro": {"channel": 1, "center_us": round(u0_j2, 1), "dir": dir_j2, "us_per_deg": round(k_j2, 4), "min_deg": j2_min_deg, "max_deg": j2_max_deg},
            "J3_cotovelo": {"channel": 2, "center_us": round(u0_j3, 1), "dir": dir_j3, "us_per_deg": round(k_j3, 4), "min_deg": j3_min_deg, "max_deg": j3_max_deg},
            "J4_garra": {"channel": 3, "center_us": round(u0_j4, 1), "dir": dir_j4, "us_per_deg": round(k_j4, 4), "min_deg": 0.0, "max_deg": j4_max_deg},
        },
        "center_us": [round(u0_j1, 1), round(u0_j2, 1), round(u0_j3, 1), round(u0_j4, 1)],
        "servo_dirs": [dir_j1, dir_j2, dir_j3, dir_j4],
        "us_per_deg": [round(k_j1, 4), round(k_j2, 4), round(k_j3, 4), round(k_j4, 4)],
        "joint_min_deg": [j1_min_deg, j2_min_deg, j3_min_deg, 0.0],
        "joint_max_deg": [j1_max_deg, j2_max_deg, j3_max_deg, j4_max_deg],
        "gravity_sag_mm_per_m": round(sag_coeff, 2),
        "floor_protection_poly": floor_poly,
        "accuracy_report": {
            "num_height_samples": len(tip_samples),
            "mae_before_mm": round(float(np.mean(err_before)), 2) if err_before else None,
            "mae_after_sysid_mm": round(float(np.mean(err_after)), 2) if err_after else None,
            "max_err_after_mm": round(float(np.max(err_after)), 2) if err_after else None,
            "samples": sample_report,
        },
    }
    return result


def run_self_test():
    """Valida matematicamente o SysID simulando um robô com desalinhamento de 18° no horn + SG90."""
    kin = ExactRobotKinematics()
    true_u0 = [1485.0, 1540.0, 1665.0, 1490.0]  # ~18° de erro de dente no cotovelo!
    true_dir = [1.0, 1.0, -1.0, 1.0]
    true_k = [10.4, 10.1, 9.15, 9.5]
    true_sag = 65.0  # ~6.5 mm de queda elástica a 15.5 cm de alcance

    def synth_us(j1, j2, j3, j4=0.0):
        angs = [j1, j2, j3, j4]
        return [round(true_u0[i] + true_dir[i] * true_k[i] * angs[i], 1) for i in range(4)]

    pts = {
        "J1_ZERO": {"pulse_us": synth_us(0, -45, 10, 0)},
        "J1_ESQ_REF": {"pulse_us": synth_us(90, -45, 10, 0), "measured_value": 90.0},
        "J1_ESQ_MAX": {"pulse_us": synth_us(88, -45, 10, 0)},
        "J1_DIR_MAX": {"pulse_us": synth_us(-86, -45, 10, 0)},
        "J2_VERTICAL": {"pulse_us": synth_us(0, -45, 10, 0), "measured_value": 112.1},
        "J2_RECUADO_REGUA": {"pulse_us": synth_us(0, 5, 10, 0), "measured_value": round(kin.elbow_height_mm(5.0), 1)},
        "J4_FECHADA": {"pulse_us": synth_us(0, -45, 10, 0)},
        "J4_ABERTA_MAX": {"pulse_us": synth_us(0, -45, 10, 34), "measured_value": round(kin.gripper_inner_gap_mm(34.0), 1)},
        "J2_TRAS_MAX": {"pulse_us": synth_us(0, 52, 0, 0)},
        "J3_CIMA_MAX": {"pulse_us": synth_us(0, -45, 38, 0)},
        "J3_BAIXO_AUTOCOLISAO": {"pulse_us": synth_us(0, -35, -22, 0)},
    }
    for tag, (j2, j3) in [
        ("REGUA_GARRA_ALTA", (-30.0, 18.0)),
        ("REGUA_GARRA_MEDIA", (-50.0, 14.0)),
    ]:
        z, r = kin.lowest_tip_and_reach(0, j2, j3, 0)
        pts[tag] = {"pulse_us": synth_us(0, j2, j3, 0), "measured_value": round(z - true_sag * max(0.0, r - 0.055), 1)}

    # Encontra 3 poses reais de toque no chão (z_real == 0.15 mm)
    for tag, j2 in [("CHAO_PERTO", -46.0), ("CHAO_MEDIO", -60.0), ("CHAO_ESTICADO", -72.0)]:
        best_j3 = 0.0
        best_err = 999.0
        for j3 in np.linspace(-25.0, 40.0, 650):
            z, r = kin.lowest_tip_and_reach(0, j2, float(j3), 0)
            zr = z - true_sag * max(0.0, r - 0.055)
            if abs(zr - 0.15) < best_err:
                best_err = abs(zr - 0.15)
                best_j3 = float(j3)
        pts[tag] = {"pulse_us": synth_us(0, j2, best_j3, 0)}

    res = solve_sysid(pts, clearance_mm=3.5)
    print("=== SELF-TEST SYSID CONCLUÍDO ===")
    print("Verdadeiro center_us:", true_u0, "| Estimado:", res["center_us"])
    print("Verdadeiro us_per_deg:", true_k, "| Estimado:", res["us_per_deg"])
    print("Erro médio antes (mm):", res["accuracy_report"]["mae_before_mm"], "-> Pós-SysID (mm):", res["accuracy_report"]["mae_after_sysid_mm"])
    assert res["accuracy_report"]["mae_after_sysid_mm"] < 0.8, "Falha de precisão no self-test!"


def main():
    parser = argparse.ArgumentParser(description="Otimizador Sim-to-Real SysID do Braço 4-DOF")
    parser.add_argument("--input", default=RAW_CAL_PATH, help="Arquivo JSON de coleta de bancada")
    parser.add_argument("--output", default=OUT_CAL_PATH, help="Arquivo .robot_calibration.json de saída")
    parser.add_argument("--clearance-mm", type=float, default=3.5, help="Margem mínima real acima da mesa (mm)")
    parser.add_argument("--self-test", action="store_true", help="Executa validação matemática interna")
    args = parser.parse_args()

    if args.self_test:
        run_self_test()
        return

    if not os.path.exists(args.input):
        print(f"[Erro] Arquivo de coleta não encontrado: {args.input}")
        print("Execute `python sim/calibrar_bancada.py` primeiro para coletar os pontos físicos.")
        sys.exit(1)

    with open(args.input, "r", encoding="utf-8") as f:
        raw = json.load(f)
    points = raw.get("points", {})
    if len(points) < 4:
        print(f"[Aviso] Apenas {len(points)} pontos salvos em {args.input}. Colete pelo menos os pontos principais.")

    result = solve_sysid(points, clearance_mm=args.clearance_mm)
    with open(args.output, "w", encoding="utf-8") as f:
        json.dump(result, f, indent=2, ensure_ascii=False)

    rep = result["accuracy_report"]
    fp = result["floor_protection_poly"]
    print("=" * 68)
    print("RESULTADO DO SYSTEM IDENTIFICATION (SIM-TO-REAL CALIBRATION)")
    print("=" * 68)
    print(f"Salvo em: {args.output}")
    print(f"Pulsos de Zero (0° CAD): {result['center_us']} us")
    print(f"Direções Físicas       : {result['servo_dirs']}")
    print(f"Ganhos Reais (us/grau) : {result['us_per_deg']}")
    print(f"Limites Mínimos (graus): {result['joint_min_deg']}")
    print(f"Limites Máximos (graus): {result['joint_max_deg']}")
    print(f"Queda Elástica (sag)   : {result['gravity_sag_mm_per_m']} mm/m")
    print(f"Curva Anti-Chão J3(J2) : {fp['a']}*J2² + ({fp['b']})*J2 + ({fp['c']}) p/ J2 < {fp['j2_thresh_deg']}° (folga >= {fp['clearance_mm']} mm)")
    if rep["mae_after_sysid_mm"] is not None:
        print(f"Erro Médio na Altura Z : ANTES = {rep['mae_before_mm']} mm  --->  AGORA = {rep['mae_after_sysid_mm']} mm (máx {rep['max_err_after_mm']} mm)")
    print("=" * 68)


if __name__ == "__main__":
    main()
