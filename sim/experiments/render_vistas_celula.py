"""Gera e salva em docs/images/ as prints de visualização das malhas STL e das vistas da célula robótica CNC.

Arquivos gerados em docs/images/:
  - preview_stls.png        (4 ângulos das malhas maquina_cnc.stl e motor_weg.stl)
  - painel_4_estacoes.png   (Robô posicionado nas 4 estações: CNC, Esteira Início, Esteira Fim e Pallet)
  - vistas_celula_cnc.png   (4 ângulos de câmera da célula completa com CNC, Esteira, Pallet e Motor WEG)

Uso:
  python sim/experiments/render_vistas_celula.py
"""
import os
import sys
import math
import ctypes

HERE = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(HERE, ".."))
X64 = os.path.join(SIM_DIR, "x64")
if os.path.exists(X64):
    os.environ["PATH"] = X64 + os.pathsep + os.environ.get("PATH", "")
    for dll in ["dxil.dll", "libglapi.dll", "libgallium_wgl.dll", "opengl32.dll"]:
        p = os.path.join(X64, dll)
        if os.path.exists(p):
            try:
                ctypes.CDLL(p)
            except Exception:
                pass

sys.path.insert(0, SIM_DIR)
import numpy as np
import mujoco
from PIL import Image, ImageDraw, ImageFont
from simulador import (
    XML_DEFAULT,
    STATION_CNC_POS,
    STATION_CONV_IN_POS,
    STATION_CONV_OUT_POS,
    STATION_PALLET_POS,
    solve_ik_3d,
    set_workpiece_pose,
)

OUT_DIR = os.path.abspath(os.path.join(HERE, "..", "..", "docs", "images"))
os.makedirs(OUT_DIR, exist_ok=True)

try:
    FONT = ImageFont.truetype("segoeui.ttf", 14)
except Exception:
    FONT = ImageFont.load_default()


def render_4_camera_views():
    """Renderiza a célula completa a partir de 4 ângulos de câmera (Isométrica, Frontal, Lateral CNC, Lateral Pallet)."""
    m = mujoco.MjModel.from_xml_path(XML_DEFAULT)
    d = mujoco.MjData(m)

    # Posiciona o robô na entrada da esteira e o motor WEG na esteira para visão geral
    sol = solve_ik_3d(*STATION_CONV_IN_POS)
    d.qpos[0] = math.radians(sol[0])
    d.qpos[1] = math.radians(sol[1])
    d.qpos[2] = math.radians(sol[2])
    d.qpos[3] = math.radians(10.0)
    d.qpos[4] = math.radians(10.0)
    set_workpiece_pose(m, d, STATION_CONV_IN_POS, yaw_deg=sol[0])
    mujoco.mj_forward(m, d)

    W, H = 560, 420
    r = mujoco.Renderer(m, H, W)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = [0.015, 0.095, 0.068]

    views = [
        ("Vista Isometrica Frontal (Az 132°)", 132, -27, 0.34),
        ("Vista Lateral Maquina CNC (Az 55°)", 55, -24, 0.34),
        ("Vista Lateral Pallet & Esteira (Az 215°)", 215, -25, 0.34),
        ("Vista Superior de Planta da Celula (El -78°)", 90, -78, 0.35),
    ]

    imgs = []
    for title, az, el, dist in views:
        cam.azimuth = az
        cam.elevation = el
        cam.distance = dist
        r.update_scene(d, camera=cam)
        im = Image.fromarray(r.render())
        draw = ImageDraw.Draw(im)
        draw.rectangle([0, 0, W, 28], fill=(12, 24, 48))
        draw.text((10, 5), title, fill=(56, 189, 248), font=FONT)
        imgs.append(im)

    grid = Image.new("RGB", (W * 2, H * 2))
    grid.paste(imgs[0], (0, 0))
    grid.paste(imgs[1], (W, 0))
    grid.paste(imgs[2], (0, H))
    grid.paste(imgs[3], (W, H))
    out_path = os.path.join(OUT_DIR, "vistas_celula_cnc.png")
    grid.save(out_path)
    print(f"Salvo: {out_path}")


def render_4_stations_panel():
    """Renderiza o robô segurando o Motor WEG exatamente nas 4 estações da célula."""
    m = mujoco.MjModel.from_xml_path(XML_DEFAULT)
    d = mujoco.MjData(m)

    W, H = 560, 420
    r = mujoco.Renderer(m, H, W)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = [0.015, 0.095, 0.068]
    cam.distance = 0.34
    cam.azimuth = 132
    cam.elevation = -27

    stations = [
        ("1. Estacao Maquina CNC (Processo Motor WEG)", STATION_CNC_POS),
        ("2. Entrada da Esteira Industrial", STATION_CONV_IN_POS),
        ("3. Saida da Esteira (Outra Extremidade)", STATION_CONV_OUT_POS),
        ("4. Estacao Pallet Industrial (Expedicao)", STATION_PALLET_POS),
    ]

    imgs = []
    for title, pos in stations:
        sol = solve_ik_3d(*pos)
        d.qpos[0] = math.radians(sol[0])
        d.qpos[1] = math.radians(sol[1])
        d.qpos[2] = math.radians(sol[2])
        d.qpos[3] = math.radians(5.0)
        d.qpos[4] = math.radians(5.0)
        set_workpiece_pose(m, d, pos, yaw_deg=sol[0])
        mujoco.mj_forward(m, d)
        r.update_scene(d, camera=cam)
        im = Image.fromarray(r.render())
        draw = ImageDraw.Draw(im)
        draw.rectangle([0, 0, W, 28], fill=(12, 24, 48))
        draw.text((10, 5), title, fill=(56, 189, 248), font=FONT)
        imgs.append(im)

    grid = Image.new("RGB", (W * 2, H * 2))
    grid.paste(imgs[0], (0, 0))
    grid.paste(imgs[1], (W, 0))
    grid.paste(imgs[2], (0, H))
    grid.paste(imgs[3], (W, H))
    out_path = os.path.join(OUT_DIR, "painel_4_estacoes.png")
    grid.save(out_path)
    print(f"Salvo: {out_path}")


if __name__ == "__main__":
    render_4_camera_views()
    render_4_stations_panel()
