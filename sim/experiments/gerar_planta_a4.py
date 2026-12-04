"""Gera a Planta Baixa / Gabarito Técnico em Escala Real 1:1 para Folha A4 Paisagem (297.0 mm x 210.0 mm)
para montagem física da maquete exatamente idêntica à simulação do Gêmeo Digital (MuJoCo).

Arquivos gerados:
  - docs/planta_maquete_A4_1para1.pdf         (PDF vetorial em tamanho exato A4 297x210 mm — imprimir em 100% / Tamanho Real)
  - docs/images/planta_maquete_A4_schema.png  (Imagem técnica de alta resolução da planta A4 com cotas e coordenadas)

Uso:
  python sim/experiments/gerar_planta_a4.py
"""
import os
import math
import struct
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon, FancyArrowPatch

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
MESHES_DIR = os.path.join(ROOT, "meshes")
DOCS_DIR = os.path.join(ROOT, "docs")
IMAGES_DIR = os.path.join(DOCS_DIR, "images")
os.makedirs(DOCS_DIR, exist_ok=True)
os.makedirs(IMAGES_DIR, exist_ok=True)

PDF_OUT = os.path.join(DOCS_DIR, "planta_maquete_A4_1para1.pdf")
PNG_OUT = os.path.join(IMAGES_DIR, "planta_maquete_A4_schema.png")

# Dimensões oficiais da Folha A4 em Paisagem (mm)
A4_W_MM = 297.0
A4_H_MM = 210.0

# Centro da Folha A4 no sistema de coordenadas do MuJoCo (em mm):
# No MuJoCo: X_center = +3.10 mm, Y_center = +95.00 mm
# Portanto:
#   X_a4 = X_world_mm - (-145.40) = X_world_mm + 145.40  (0 a 297 mm)
#   Y_a4 = Y_world_mm - (-10.00)  = Y_world_mm + 10.00   (0 a 210 mm)
WORLD_X0_MM = -145.40
WORLD_Y0_MM = -10.00


def world_to_a4(x_mm, y_mm):
    return x_mm - WORLD_X0_MM, y_mm - WORLD_Y0_MM


def load_stl_xy_points(stl_path: str, euler_z_deg: float = 0.0, offset_xy_mm=(0.0, 0.0), z_max_filter=None):
    with open(stl_path, "rb") as f:
        f.read(80)
        n_tri = struct.unpack("<I", f.read(4))[0]
        dt = np.dtype([("n", "<f4", 3), ("v1", "<f4", 3), ("v2", "<f4", 3), ("v3", "<f4", 3), ("a", "<u2")])
        arr = np.frombuffer(f.read(), dtype=dt)
        verts = np.vstack([arr["v1"], arr["v2"], arr["v3"]]).astype(np.float64)
    if z_max_filter is not None:
        verts = verts[verts[:, 2] <= z_max_filter]
    if abs(euler_z_deg) > 1e-9:
        r = math.radians(euler_z_deg)
        c, s = math.cos(r), math.sin(r)
        R = np.array([[c, -s], [s, c]])
        xy = verts[:, :2] @ R.T
    else:
        xy = verts[:, :2].copy()
    xy[:, 0] += offset_xy_mm[0] - WORLD_X0_MM
    xy[:, 1] += offset_xy_mm[1] - WORLD_Y0_MM
    return xy


def rotated_rect_corners(cx, cy, w, h, angle_deg):
    hx, hy = w * 0.5, h * 0.5
    pts = np.array([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]], dtype=np.float64)
    r = math.radians(angle_deg)
    c, s = math.cos(r), math.sin(r)
    R = np.array([[c, -s], [s, c]])
    return pts @ R.T + np.array([cx, cy])


def generate_a4_blueprint():
    # Polegadas exatas de uma folha A4 (297 x 210 mm = 11.692913 x 8.267717 in)
    fig = plt.figure(figsize=(A4_W_MM / 25.4, A4_H_MM / 25.4), dpi=300)
    # Eixo ocupando 100% da página A4 sem margens extras para garantir escala 1:1 exata
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0])
    ax.set_xlim(0.0, A4_W_MM)
    ax.set_ylim(0.0, A4_H_MM)
    ax.set_aspect("equal")
    ax.axis("off")

    # Fundo estilo Blueprint Técnico Azul Claro / Papel Técnico Industrial
    ax.add_patch(Rectangle((0, 0), A4_W_MM, A4_H_MM, facecolor="#f4f8fd", edgecolor="none"))

    # 1. Malha Milimetrada (5 mm pontilhada fina, 10 mm contínua suave, 50 mm reforçada)
    for x in np.arange(0, A4_W_MM + 1, 5):
        if x % 50 == 0:
            ax.axvline(x, color="#93c5fd", linewidth=0.65, zorder=1)
        elif x % 10 == 0:
            ax.axvline(x, color="#bfdbfe", linewidth=0.40, zorder=1)
        else:
            ax.axvline(x, color="#dbeafe", linewidth=0.20, linestyle=":", zorder=1)

    for y in np.arange(0, A4_H_MM + 1, 5):
        if y % 50 == 0:
            ax.axhline(y, color="#93c5fd", linewidth=0.65, zorder=1)
        elif y % 10 == 0:
            ax.axhline(y, color="#bfdbfe", linewidth=0.40, zorder=1)
        else:
            ax.axhline(y, color="#dbeafe", linewidth=0.20, linestyle=":", zorder=1)

    # Moldura Técnica A4 (Margem de 5 mm)
    ax.add_patch(Rectangle((5.0, 5.0), A4_W_MM - 10.0, A4_H_MM - 10.0, fill=False, edgecolor="#1e3a8a", linewidth=1.6, zorder=10))
    ax.add_patch(Rectangle((6.5, 6.5), A4_W_MM - 13.0, A4_H_MM - 13.0, fill=False, edgecolor="#2563eb", linewidth=0.6, zorder=10))

    # ==================== PROJEÇÃO REAL 1:1 DOS MODELOS STL UNIFICADOS ====================
    # Carrega a nuvem 2D dos STLs reais para desenhar a silhueta exata de montagem na folha A4
    xy_base = load_stl_xy_points(os.path.join(MESHES_DIR, "base_servo.stl"), 0.0, (0.0, 0.0))
    xy_cnc = load_stl_xy_points(os.path.join(MESHES_DIR, "maquina_cnc_unificada.stl"), -14.66, (-75.0, 77.0))
    xy_est = load_stl_xy_points(os.path.join(MESHES_DIR, "esteira_unificada.stl"), 0.0, (26.0, 138.0))
    xy_pal = load_stl_xy_points(os.path.join(MESHES_DIR, "pallet_unificado.stl"), -72.86, (118.0, 80.0))

    # Subamostra pontos dos STLs para silhueta técnica de montagem sobre o papel
    for pts, col in [
        (xy_base[::3], "#bfdbfe"),
        (xy_cnc[::8], "#bfdbfe"),
        (xy_est[::2], "#bfdbfe"),
        (xy_pal[::4], "#bfdbfe"),
    ]:
        ax.scatter(pts[:, 0], pts[:, 1], s=0.35, color=col, alpha=0.65, zorder=2)

    # Coordenadas A4 exatas dos centros de referência
    j1_x, j1_y = world_to_a4(22.828, 51.405)
    base_cx, base_cy = world_to_a4(22.81, 51.21)
    cnc_px, cnc_py = world_to_a4(-75.0, 77.0)
    cin_px, cin_py = world_to_a4(-30.0, 138.0)
    cout_px, cout_py = world_to_a4(82.0, 138.0)
    est_cx, est_cy = world_to_a4(26.0, 138.0)
    pal_px, pal_py = world_to_a4(118.0, 80.0)

    # ==================== 1. GABARITO DA BASE DO ROBÔ (base_servo.stl) ====================
    # Corpo quadrado da base (45.0 x 45.0 mm) + 4 abas/furos de fixação
    ax.add_patch(Rectangle((base_cx - 17.5, base_cy - 17.5), 35.0, 35.0, facecolor="#dbeafe", edgecolor="#1e40af", linewidth=1.6, zorder=4))
    ax.add_patch(Circle((j1_x, j1_y), radius=15.5, facecolor="#eff6ff", edgecolor="#1d4ed8", linewidth=1.2, linestyle="--", zorder=4))
    # 4 orelhas de parafusamento da base_servo.stl
    for dx_h, dy_h in [(-19.5, -19.5), (19.5, -19.5), (19.5, 19.5), (-19.5, 19.5)]:
        hx, hy = base_cx + dx_h, base_cy + dy_h
        ax.add_patch(Circle((hx, hy), radius=3.5, facecolor="#dbeafe", edgecolor="#1e40af", linewidth=1.1, zorder=4))
        ax.add_patch(Circle((hx, hy), radius=1.5, facecolor="#ffffff", edgecolor="#1e3a8a", linewidth=0.9, zorder=5))
    # Mira do Eixo J1
    ax.plot([j1_x - 6, j1_x + 6], [j1_y, j1_y], color="#1e3a8a", linewidth=1.2, zorder=6)
    ax.plot([j1_x, j1_x], [j1_y - 6, j1_y + 6], color="#1e3a8a", linewidth=1.2, zorder=6)
    ax.add_patch(Circle((j1_x, j1_y), radius=2.0, facecolor="#1d4ed8", edgecolor="#1e3a8a", zorder=6))
    ax.text(base_cx - 26.0, base_cy, "BASE DO ROBÔ 4-DOF\n(base_servo.stl)\nEixo J1: A4=(168.2, 61.4)mm\nMundo=(+22.8, +51.4)mm",
            fontsize=6.0, fontweight="bold", color="#1e3a8a", ha="right", va="center",
            bbox=dict(boxstyle="round,pad=0.25", fc="#ffffff", ec="#2563eb", lw=0.8), zorder=8)

    # ==================== 2. GABARITO DA MÁQUINA CNC UNIFICADA (maquina_cnc_unificada.stl) ====================
    # Gabinete principal da CNC (61.6 x 79.8 mm no frame local de cnc_bancada, centro em (-31.6, +8.2) mm local)
    cnc_cab_world_x = -75.0 + (-31.6 * math.cos(math.radians(-14.66)) - 8.2 * math.sin(math.radians(-14.66)))
    cnc_cab_world_y = 77.0 + (-31.6 * math.sin(math.radians(-14.66)) + 8.2 * math.cos(math.radians(-14.66)))
    cnc_cab_a4_x, cnc_cab_a4_y = world_to_a4(cnc_cab_world_x, cnc_cab_world_y)
    cnc_poly = rotated_rect_corners(cnc_cab_a4_x, cnc_cab_a4_y, 61.6, 79.8, -14.66)
    ax.add_patch(Polygon(cnc_poly, closed=True, facecolor="#dbeafe", edgecolor="#1e40af", linewidth=1.6, alpha=0.85, zorder=3))

    # Bancada frontal integrada da CNC (31.0 x 31.0 mm centrada em cnc_px, cnc_py)
    banc_poly = rotated_rect_corners(cnc_px, cnc_py, 31.0, 31.0, -14.66)
    ax.add_patch(Polygon(banc_poly, closed=True, facecolor="#bfdbfe", edgecolor="#1d4ed8", linewidth=1.5, zorder=4))
    # Plate Redondo Integrado da CNC (Diâmetro 25.0 mm -> Raio 12.5 mm)
    ax.add_patch(Circle((cnc_px, cnc_py), radius=12.5, facecolor="#38bdf8", edgecolor="#0369a1", linewidth=1.5, alpha=0.75, zorder=5))
    ax.plot([cnc_px - 5, cnc_px + 5], [cnc_py, cnc_py], color="#0c4a6e", linewidth=1.1, zorder=6)
    ax.plot([cnc_px, cnc_px], [cnc_py - 5, cnc_py + 5], color="#0c4a6e", linewidth=1.1, zorder=6)
    ax.text(cnc_cab_a4_x - 3.0, cnc_cab_a4_y + 10.0,
            "ESTAÇÃO 1: MÁQUINA CNC\n(maquina_cnc_unificada.stl)\nRot: -14.7° | J1 = +75.8°\nPlate Ø25mm: A4=(70.4, 87.0)mm\nTopo Bancada: Z=27.9mm",
            fontsize=6.2, fontweight="bold", color="#0c4a6e", ha="center", va="center",
            bbox=dict(boxstyle="round,pad=0.25", fc="#f0f9ff", ec="#0284c7", lw=0.8), zorder=8)

    # ==================== 3. GABARITO DA ESTEIRA UNIFICADA (esteira_unificada.stl) ====================
    # Corpo da Esteira (136.0 x 32.0 mm centrado em est_cx, est_cy)
    ax.add_patch(Rectangle((est_cx - 68.0, est_cy - 16.0), 136.0, 32.0, facecolor="#dbeafe", edgecolor="#1e40af", linewidth=1.6, zorder=3))
    ax.add_patch(Rectangle((est_cx - 67.0, est_cy - 12.5), 134.0, 25.0, facecolor="#bfdbfe", edgecolor="#1d4ed8", linewidth=1.1, zorder=4))
    # 3 Sapatas de apoio no chão (X_local = -58, 0, +58 mm)
    for sx_off in (-58.0, 0.0, 58.0):
        ax.add_patch(Rectangle((est_cx + sx_off - 6.0, est_cy - 15.5), 12.0, 31.0, fill=False, edgecolor="#1e3a8a", linewidth=1.0, linestyle="--", zorder=4))
    # Motorredutor lateral
    ax.add_patch(Rectangle((est_cx + 67.0 - 4.2, est_cy + 14.5), 8.4, 8.0, facecolor="#93c5fd", edgecolor="#1e40af", linewidth=1.1, zorder=4))

    # 2 Plates Redondos Integrados da Esteira (Entrada e Saída: Diâmetro 21.0 mm -> Raio 10.5 mm)
    for px, py, tag, j1_str in [
        (cin_px, cin_py, "PLATE ENTRADA\nØ21mm | J1=+31.8°\nA4=(115.4, 148.0)mm", "+31.8°"),
        (cout_px, cout_py, "PLATE SAÍDA\nØ21mm | J1=-34.0°\nA4=(227.4, 148.0)mm", "-34.0°"),
    ]:
        ax.add_patch(Circle((px, py), radius=10.5, facecolor="#38bdf8", edgecolor="#0369a1", linewidth=1.5, alpha=0.78, zorder=5))
        ax.plot([px - 4, px + 4], [py, py], color="#0c4a6e", linewidth=1.1, zorder=6)
        ax.plot([px, px], [py - 4, py + 4], color="#0c4a6e", linewidth=1.1, zorder=6)
        ax.text(px, py + 20.5, tag, fontsize=5.8, fontweight="bold", color="#0c4a6e", ha="center", va="bottom",
                bbox=dict(boxstyle="round,pad=0.2", fc="#f0f9ff", ec="#0284c7", lw=0.7), zorder=8)

    # Seta de deslocamento da Esteira
    ax.annotate("", xy=(cout_px - 13.0, est_cy - 1.5), xytext=(cin_px + 13.0, est_cy - 1.5),
                arrowprops=dict(arrowstyle="->", color="#0369a1", lw=2.2, mutation_scale=14), zorder=6)
    ax.text(est_cx, est_cy + 2.5, "DESLOCAMENTO DA ESTEIRA (112.0 mm -> +X) | Topo Z=17.8 mm",
            fontsize=6.0, fontweight="bold", color="#0c4a6e", ha="center", va="bottom", zorder=7)
    ax.text(est_cx, est_cy - 19.0, "ESTAÇÃO 2: ESTEIRA INDUSTRIAL (esteira_unificada.stl — Centro A4=(171.4, 148.0) mm)",
            fontsize=6.2, fontweight="bold", color="#1e3a8a", ha="center", va="top", zorder=7)

    # ==================== 4. GABARITO DO PALLET UNIFICADO (pallet_unificado.stl) ====================
    # Corpo do Pallet (57.7 x 38.4 mm rotacionado a -72.86 deg em torno de pal_px, pal_py)
    pal_poly = rotated_rect_corners(pal_px, pal_py, 57.7, 38.4, -72.86)
    ax.add_patch(Polygon(pal_poly, closed=True, facecolor="#dbeafe", edgecolor="#1e40af", linewidth=1.6, alpha=0.88, zorder=3))
    # Plate Redondo Integrado do Pallet (Diâmetro 23.0 mm -> Raio 11.5 mm)
    ax.add_patch(Circle((pal_px, pal_py), radius=11.5, facecolor="#38bdf8", edgecolor="#0369a1", linewidth=1.5, alpha=0.78, zorder=5))
    ax.plot([pal_px - 4.5, pal_px + 4.5], [pal_py, pal_py], color="#0c4a6e", linewidth=1.1, zorder=6)
    ax.plot([pal_px, pal_px], [pal_py - 4.5, pal_py + 4.5], color="#0c4a6e", linewidth=1.1, zorder=6)
    ax.text(pal_px, pal_py - 32.0,
            "ESTAÇÃO 3: PALLET INDUSTRIAL\n(pallet_unificado.stl)\nRot: -72.9° | J1 = -72.9°\nPlate Ø23mm: A4=(263.4, 90.0)mm\nTopo Deck: Z=11.8mm",
            fontsize=6.0, fontweight="bold", color="#0c4a6e", ha="center", va="top",
            bbox=dict(boxstyle="round,pad=0.25", fc="#f0f9ff", ec="#0284c7", lw=0.8), zorder=8)

    # ==================== RAIOS CINEMÁTICOS E ARCO DE TRABALHO DO ROBÔ ====================
    for tx, ty, ang_lbl in [
        (cnc_px, cnc_py, "R=101.0mm (J1=+75.8°)"),
        (cin_px, cin_py, "R=101.4mm (J1=+31.8°)"),
        (cout_px, cout_py, "R=104.9mm (J1=-34.0°)"),
        (pal_px, pal_py, "R=99.4mm (J1=-72.9°)"),
    ]:
        ax.plot([j1_x, tx], [j1_y, ty], color="#2563eb", linewidth=1.0, linestyle="-.", alpha=0.75, zorder=4)

    # Arco tracejado de raio médio R = 101.5 mm em torno do eixo J1
    arc_angs = np.linspace(math.radians(90 - 75.8), math.radians(90 + 72.9), 90)
    ax.plot(j1_x + 101.5 * np.cos(arc_angs), j1_y + 101.5 * np.sin(arc_angs),
            color="#0284c7", linewidth=1.2, linestyle=":", alpha=0.85, zorder=3)

    # ==================== RÉGUAS DE AFERIÇÃO DE ESCALA 1:1 (100 mm HORIZONTAL E 50 mm VERTICAL) ====================
    # Régua horizontal de 100 mm no canto inferior esquerdo (X = 15..115 mm, Y = 12..17 mm)
    rx0, ry0 = 14.0, 12.0
    ax.add_patch(Rectangle((rx0, ry0), 100.0, 5.5, facecolor="#ffffff", edgecolor="#1e3a8a", linewidth=1.2, zorder=10))
    for mm in range(0, 101, 5):
        if mm % 10 == 0:
            ax.plot([rx0 + mm, rx0 + mm], [ry0, ry0 + 5.5], color="#1e3a8a", linewidth=1.0, zorder=11)
            ax.text(rx0 + mm, ry0 + 6.5, f"{mm}", fontsize=5.5, fontweight="bold", color="#1e3a8a", ha="center", zorder=11)
        else:
            ax.plot([rx0 + mm, rx0 + mm], [ry0, ry0 + 3.0], color="#2563eb", linewidth=0.7, zorder=11)
    ax.text(rx0 + 50.0, ry0 + 10.5, "RÉGUA DE AFERIÇÃO 1:1 (DEVE MEDIR EXATAMENTE 100.0 mm NO PAPEL IMPRESSO)",
            fontsize=5.8, fontweight="bold", color="#1e3a8a", ha="center", zorder=11)

    # ==================== CABEÇALHO E TABELA TÉCNICA DE MONTAGEM DA MAQUETE ====================
    ax.add_patch(Rectangle((10.0, 184.0), A4_W_MM - 20.0, 18.0, facecolor="#1e3a8a", edgecolor="#1d4ed8", linewidth=1.2, zorder=10))
    ax.text(16.0, 194.5, "PLANTA BAIXA / GABARITO DE MONTAGEM 1:1 — CÉLULA ROBÓTICA CNC WEG BY SCHUTZ (FOLHA A4 297 x 210 mm)",
            fontsize=8.8, fontweight="bold", color="#ffffff", ha="left", va="center", zorder=11)
    ax.text(16.0, 188.2, "INSTRUÇÃO: Imprimir em Folha A4 Paisagem com Escala = 100% (Tamanho Real). Posicionar as peças STL impressas em 3D diretamente sobre os contornos azuis.",
            fontsize=6.5, color="#93c5fd", ha="left", va="center", zorder=11)

    # Carimbo técnico no rodapé direito
    ax.add_patch(Rectangle((132.0, 10.0), 155.0, 22.0, facecolor="#ffffff", edgecolor="#1e3a8a", linewidth=1.1, zorder=10))
    table_txt = (
        "TABELA DE COORDENADAS DOS PLATES REDONDOS & PEÇAS STL (ESCALA 1:1000 = 1 mm):\n"
        "• Base Robô (base_servo.stl)          | Pivô J1: A4=(168.2, 61.4)mm | Mundo=(+22.8, +51.4)mm | Rot=0.0°\n"
        "• Máquina CNC (maquina_cnc_unificada) | Plate Ø25: A4=( 70.4, 87.0)mm | Mundo=(-75.0, +77.0)mm | J1=+75.8°\n"
        "• Esteira In/Out (esteira_unificada)  | In: A4=(115.4,148.0) Out:(227.4,148.0) | Mundo=(-30/+82,+138) | J1=+31.8°/-34.0°\n"
        "• Pallet Industrial (pallet_unificado)| Plate Ø23: A4=(263.4, 90.0)mm | Mundo=(+118.0,+80.0)mm | J1=-72.9°"
    )
    ax.text(135.0, 21.0, table_txt, fontsize=5.3, fontfamily="monospace", fontweight="bold", color="#0f172a", ha="left", va="center", zorder=11)

    fig.savefig(PDF_OUT, format="pdf", dpi=300)
    fig.savefig(PNG_OUT, format="png", dpi=300)
    plt.close(fig)
    print(f"[Planta A4] PDF 1:1 salvo em: {PDF_OUT}")
    print(f"[Planta A4] PNG salvo em:     {PNG_OUT}")


if __name__ == "__main__":
    generate_a4_blueprint()
