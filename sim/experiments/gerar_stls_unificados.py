"""Gera os modelos STL unificados em escala real 1:1 (em milímetros, scale="0.001 0.001 0.001" no MuJoCo)
integrando os plates redondos (berços circulares de posicionamento), bancada da CNC e estrutura da esteira
para que a impressão 3D da maquete física seja 100% idêntica ao Gêmeo Digital.

Arquivos gerados (em `meshes/` e em `prints/celula_cnc/`):
  1. maquina_cnc_unificada.stl  (Máquina CNC + Bancada frontal + Plate redondo integrado + Cabeçote interno)
  2. esteira_unificada.stl      (Esteira Industrial completa + Frisos + 2 Plates redondos de Entrada e Saída)
  3. pallet_unificado.stl       (Pallet Industrial + Plate redondo central integrado no topo)
  4. motor_weg_unificado.stl    (Motor WEG em escala 1:1 da maquete pronto para impressão 3D)

Uso:
  python sim/experiments/gerar_stls_unificados.py
"""
import os
import math
import struct
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
MESHES_DIR = os.path.join(ROOT, "meshes")
PRINTS_DIR = os.path.join(ROOT, "prints", "celula_cnc")
os.makedirs(MESHES_DIR, exist_ok=True)
os.makedirs(PRINTS_DIR, exist_ok=True)


def read_binary_or_ascii_stl(path: str) -> np.ndarray:
    """Lê um arquivo STL e retorna um array (N, 3, 3) de vértices dos triângulos."""
    with open(path, "rb") as f:
        header = f.read(80)
        n_tri = struct.unpack("<I", f.read(4))[0]
        data = f.read()
    if len(data) == n_tri * 50:
        dt = np.dtype([
            ("normal", "<f4", 3),
            ("v1", "<f4", 3),
            ("v2", "<f4", 3),
            ("v3", "<f4", 3),
            ("attr", "<u2"),
        ])
        arr = np.frombuffer(data, dtype=dt)
        tris = np.stack([arr["v1"], arr["v2"], arr["v3"]], axis=1).astype(np.float64)
        return tris

    verts = []
    with open(path, "r", errors="ignore") as f:
        for line in f:
            parts = line.strip().split()
            if parts and parts[0] == "vertex":
                verts.append([float(parts[1]), float(parts[2]), float(parts[3])])
    verts = np.array(verts, dtype=np.float64)
    return verts.reshape((-1, 3, 3))


def write_binary_stl(path: str, tris: np.ndarray, header_text: str = "Unified Digital Twin STL - Schutz"):
    """Salva um array (N, 3, 3) de triângulos em formato STL binário padrão (unidades em mm)."""
    tris = np.asarray(tris, dtype=np.float32)
    n_tri = len(tris)
    v1, v2, v3 = tris[:, 0, :], tris[:, 1, :], tris[:, 2, :]
    normals = np.cross(v2 - v1, v3 - v1)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, np.maximum(norms, 1e-12))

    dt = np.dtype([
        ("normal", "<f4", 3),
        ("v1", "<f4", 3),
        ("v2", "<f4", 3),
        ("v3", "<f4", 3),
        ("attr", "<u2"),
    ])
    out = np.zeros(n_tri, dtype=dt)
    out["normal"] = normals
    out["v1"] = v1
    out["v2"] = v2
    out["v3"] = v3
    out["attr"] = 0

    hdr = header_text.encode("ascii", errors="ignore")[:80].ljust(80, b"\x00")
    with open(path, "wb") as f:
        f.write(hdr)
        f.write(struct.pack("<I", n_tri))
        f.write(out.tobytes())


def transform_tris(tris: np.ndarray, scale=(1.0, 1.0, 1.0), euler_z_deg: float = 0.0, offset=(0.0, 0.0, 0.0)) -> np.ndarray:
    """Aplica escala, rotação em torno de Z (graus) e translação (mm) aos triângulos."""
    t = tris.copy() * np.asarray(scale, dtype=np.float64)
    if abs(euler_z_deg) > 1e-9:
        rad = math.radians(euler_z_deg)
        c, s = math.cos(rad), math.sin(rad)
        R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        t = t @ R.T
    t += np.asarray(offset, dtype=np.float64)
    return t


def make_box_tris(center_xyz, half_size_xyz) -> np.ndarray:
    """Cria os 12 triângulos de um paralelepípedo centrado em center_xyz com semi-dimensões half_size_xyz (mm)."""
    cx, cy, cz = center_xyz
    hx, hy, hz = half_size_xyz
    c = np.array([
        [cx - hx, cy - hy, cz - hz],
        [cx + hx, cy - hy, cz - hz],
        [cx + hx, cy + hy, cz - hz],
        [cx - hx, cy + hy, cz - hz],
        [cx - hx, cy - hy, cz + hz],
        [cx + hx, cy - hy, cz + hz],
        [cx + hx, cy + hy, cz + hz],
        [cx - hx, cy + hy, cz + hz],
    ], dtype=np.float64)
    faces = [
        (0, 2, 1), (0, 3, 2),  # -Z
        (4, 5, 6), (4, 6, 7),  # +Z
        (0, 1, 5), (0, 5, 4),  # -Y
        (2, 3, 7), (2, 7, 6),  # +Y
        (0, 4, 7), (0, 7, 3),  # -X
        (1, 2, 6), (1, 6, 5),  # +X
    ]
    return np.array([[c[i], c[j], c[k]] for (i, j, k) in faces], dtype=np.float64)


def make_cylinder_tris(center_xyz, radius: float, half_len: float, axis: str = "z", n_seg: int = 36) -> np.ndarray:
    """Cria uma malha fechada de cilindro (como os plates redondos e roletes) ao longo do eixo 'z', 'y' ou 'x'."""
    cx, cy, cz = center_xyz
    angles = np.linspace(0.0, 2.0 * math.pi, n_seg, endpoint=False)
    tris = []
    for i in range(n_seg):
        a0, a1 = angles[i], angles[(i + 1) % n_seg]
        u0, v0 = radius * math.cos(a0), radius * math.sin(a0)
        u1, v1 = radius * math.cos(a1), radius * math.sin(a1)

        p_bot_c = [0.0, 0.0, -half_len]
        p_top_c = [0.0, 0.0, +half_len]
        b0 = [u0, v0, -half_len]
        b1 = [u1, v1, -half_len]
        t0 = [u0, v0, +half_len]
        t1 = [u1, v1, +half_len]

        tris.append([p_bot_c, b1, b0])
        tris.append([p_top_c, t0, t1])
        tris.append([b0, b1, t1])
        tris.append([b0, t1, t0])

    arr = np.array(tris, dtype=np.float64)
    if axis == "y":
        # Rotate +Z to +Y (around X by -90 deg)
        R = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
        arr = arr @ R.T
    elif axis == "x":
        R = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])
        arr = arr @ R.T

    arr += np.array([cx, cy, cz], dtype=np.float64)
    return arr


def build_maquina_cnc_unificada():
    """Une maquina_cnc.stl + bancada frontal + plate redondo + fuso/cabeçote em um único STL (mm).
    Referencial local centrado na bancada de processo (-75.0, +77.0, 30.236 mm no mundo, euler_z = -14.66 deg).
    """
    raw_cnc = read_binary_or_ascii_stl(os.path.join(ROOT, "maquina_cnc.stl"))
    # No mundo:
    # estacao_cnc estava em (-107.0, 100.88, 30.236) mm com euler_z = +75.34 deg
    # cnc_bancada estava em (-75.0, 77.0, 30.236) mm com euler_z = -14.66 deg
    # Diferença no mundo: d_world = (-32.0, +23.88, 0.0) mm
    # Convertendo para o referencial de cnc_bancada (rotacionando por +14.66 deg) e girando a CNC por (75.34 - (-14.66)) = +90 deg:
    d_world = np.array([-107.0 - (-75.0), 100.88 - 77.0, 0.0])
    rad = math.radians(14.66)
    c, s = math.cos(rad), math.sin(rad)
    R_inv = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    offset_local = R_inv @ d_world

    cnc_scaled = transform_tris(raw_cnc, scale=(0.50, 0.50, 0.50), euler_z_deg=90.0, offset=offset_local)
    # Bancada frontal sólida + plate redondo integrado no topo (Z = 27.86 mm) + anel guia do plate
    bancada_box = make_box_tris((0.0, 0.0, 13.93), (15.5, 15.5, 13.93))
    plate_redondo = make_cylinder_tris((0.0, 0.0, 28.00), radius=12.5, half_len=0.55, axis="z", n_seg=48)
    fuso_guia = make_cylinder_tris((-8.0, 8.0, 48.0), radius=2.2, half_len=8.0, axis="z", n_seg=24)

    unified = np.concatenate([cnc_scaled, bancada_box, plate_redondo, fuso_guia], axis=0)
    for folder in (MESHES_DIR, PRINTS_DIR):
        out_p = os.path.join(folder, "maquina_cnc_unificada.stl")
        write_binary_stl(out_p, unified, "Maquina CNC Unificada + Bancada + Plate Redondo (mm)")
    print(f"[STL 1/4] maquina_cnc_unificada.stl gerado ({len(unified)} triangulos)")


def build_esteira_unificada():
    """Cria o STL único da Esteira Industrial com estrutura, sapatas, roletes, frisos e os 2 plates redondos integrados (mm)."""
    parts = [
        # 6 Pés verticais
        make_box_tris((-58.0, -12.5, 6.5), (4.0, 2.5, 6.5)),
        make_box_tris((-58.0, +12.5, 6.5), (4.0, 2.5, 6.5)),
        make_box_tris((  0.0, -12.5, 6.5), (4.0, 2.5, 6.5)),
        make_box_tris((  0.0, +12.5, 6.5), (4.0, 2.5, 6.5)),
        make_box_tris((+58.0, -12.5, 6.5), (4.0, 2.5, 6.5)),
        make_box_tris((+58.0, +12.5, 6.5), (4.0, 2.5, 6.5)),
        # 3 Sapatas horizontais de base
        make_box_tris((-58.0, 0.0, 1.0), (6.0, 15.5, 1.0)),
        make_box_tris((  0.0, 0.0, 1.0), (6.0, 15.5, 1.0)),
        make_box_tris((+58.0, 0.0, 1.0), (6.0, 15.5, 1.0)),
        # 2 Longarinas/guias laterais
        make_box_tris((0.0, -14.2, 15.5), (68.0, 1.8, 3.8)),
        make_box_tris((0.0, +14.2, 15.5), (68.0, 1.8, 3.8)),
        # Mesa e lona principal (topo em Z = 17.764 mm)
        make_box_tris((0.0, 0.0, 15.264), (67.0, 12.5, 2.5)),
        # Roletes de tração nas duas pontas e motorredutor lateral
        make_cylinder_tris((-67.0, 0.0, 15.264), radius=3.2, half_len=13.5, axis="y", n_seg=32),
        make_cylinder_tris((+67.0, 0.0, 15.264), radius=3.2, half_len=13.5, axis="y", n_seg=32),
        make_cylinder_tris((+67.0, 18.5, 15.264), radius=4.2, half_len=4.0, axis="y", n_seg=32),
        # 2 Plates redondos integrados (Entrada em X=-56 mm e Saída em X=+56 mm)
        make_cylinder_tris((-56.0, 0.0, 17.90), radius=10.5, half_len=0.35, axis="z", n_seg=48),
        make_cylinder_tris((+56.0, 0.0, 17.90), radius=10.5, half_len=0.35, axis="z", n_seg=48),
    ]
    # 6 Frisos transversais integrados
    for fx in (-45.0, -27.0, -9.0, 9.0, 27.0, 45.0):
        parts.append(make_box_tris((fx, 0.0, 17.85), (1.2, 11.8, 0.25)))

    unified = np.concatenate(parts, axis=0)
    for folder in (MESHES_DIR, PRINTS_DIR):
        out_p = os.path.join(folder, "esteira_unificada.stl")
        write_binary_stl(out_p, unified, "Esteira Industrial Unificada + 2 Plates Redondos (mm)")
    print(f"[STL 2/4] esteira_unificada.stl gerado ({len(unified)} triangulos)")


def build_pallet_unificado():
    """Une pallet.stl na escala exata da maquete + plate redondo central integrado no topo (mm)."""
    raw_pallet = read_binary_or_ascii_stl(os.path.join(ROOT, "pallet.stl"))
    pallet_scaled = transform_tris(raw_pallet, scale=(0.62, 0.62, 1.48), euler_z_deg=0.0, offset=(1.5, -1.2, 0.0))
    plate_redondo = make_cylinder_tris((0.0, 0.0, 11.90), radius=11.5, half_len=0.35, axis="z", n_seg=48)
    unified = np.concatenate([pallet_scaled, plate_redondo], axis=0)
    for folder in (MESHES_DIR, PRINTS_DIR):
        out_p = os.path.join(folder, "pallet_unificado.stl")
        write_binary_stl(out_p, unified, "Pallet Industrial Unificado + Plate Redondo Central (mm)")
    print(f"[STL 3/4] pallet_unificado.stl gerado ({len(unified)} triangulos)")


def build_motor_weg_unificado():
    """Gera o Motor WEG na escala exata da maquete (1:1 em mm) com base plana para impressão 3D e operação com a garra."""
    raw_motor = read_binary_or_ascii_stl(os.path.join(ROOT, "motor_weg.stl"))
    # Para o Gêmeo Digital (centrado no ponto de preensão, pés em Z = -6.34 mm):
    motor_centered = transform_tris(raw_motor, scale=(0.46, 0.46, 0.46), euler_z_deg=0.0, offset=(-0.6, -0.7, -6.34))
    write_binary_stl(os.path.join(MESHES_DIR, "motor_weg_unificado.stl"), motor_centered, "Motor WEG Escala Maquete 1:1 (mm)")

    # Para impressão 3D direta na mesa da impressora (pés apoiados em Z = 0.0 mm + base de aderência entre as sapatas):
    motor_print = transform_tris(raw_motor, scale=(0.46, 0.46, 0.46), euler_z_deg=0.0, offset=(-0.6, -0.7, 0.0))
    base_sapata = make_box_tris((0.0, 0.0, 0.6), (6.5, 6.5, 0.6))
    motor_print_unified = np.concatenate([motor_print, base_sapata], axis=0)
    write_binary_stl(os.path.join(PRINTS_DIR, "motor_weg_unificado.stl"), motor_print_unified, "Motor WEG 3D Print Ready (mm)")
    print(f"[STL 4/4] motor_weg_unificado.stl gerado ({len(motor_print_unified)} triangulos)")


if __name__ == "__main__":
    build_maquina_cnc_unificada()
    build_esteira_unificada()
    build_pallet_unificado()
    build_motor_weg_unificado()
