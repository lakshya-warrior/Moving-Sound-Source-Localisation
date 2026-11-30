#!/usr/bin/env python3
"""
FLUSH enclosure for the 3-mic node (improved version of the reference pcb_esp32_3mic_1cm_mesh_v6.scad).

  uv run --with trimesh --with manifold3d --with numpy --with matplotlib --with networkx --with shapely make_enclosure_flush.py

writes box_flush.stl, lid_flush.stl (printed face-down) and flush_preview.png.  All sizes in mm.

Idea (same as the reference): the box is only about 1 cm tall.  The board sits low in it and the lid lies
just above the board, so it is almost flush with the PCB.  The three INMP441 modules and the ESP32 stand on
their 8 mm headers, i.e. ABOVE the lid, and poke up through cut-outs, so nothing sits over the mic ports.
Only the wires run under the lid (WIRE_ROOM mm of height).

Frame: x right, y up (top view, USB-C on the left), z up, z = 0 at the OUTSIDE bottom, x/y origin = board centre.
"""
import math
import os

import numpy as np
import trimesh
from trimesh import creation, transformations as tf

# ------------------------------------------------------------------ PARAMETERS
BOARD = (143.0, 93.0, 1.6)          # perfboard x, y, thickness
MIC_SPACING = (136.5, 81.0)         # config.py geometry: Mic1->Mic2 +x 136.5, Mic2->Mic3 81 down
MIC1_XY = (-64.6, 42.8)             # Mic1 centre relative to the board centre (matches the reference's mic positions)
HEADER_H, MODULE_T = 8.0, 1.6       # header pins 0.8 cm; mic module / ESP32 PCB thickness
ESP_XY, ESP_SIZE = (-1.9, 3.2), (58.0, 34.0)   # ESP32 cut-out (centre, size): module + sockets + 2 mm margin each side

FLOOR = 1.2                         # box floor
UNDER = 2.0                         # board stands this high on the ledges: room for solder / pin tails underneath
WIRE_ROOM = 3.7                     # board top -> lid underside: ONLY wires run here (measure your thickest crossing)
LID_T = 1.5
WALL = 2.4
CLEAR_X, CLEAR_Y = 10.0, 8.5        # board edge -> inner wall (x: mic sockets + cut-outs, y: screw posts)

MIC_CUT = 18.0                      # round cut-out per mic: passes the 8 mm socket (about 15 mm long) with margin
BORDER = 2.4                        # solid rim around every cut-out
MESH_FLAT, MESH_WALL, MESH_MARGIN = 3.0, 1.4, 6.0

BOSS_X, BOSS_R, PILOT_D, SCREW_HEAD_R = 45.0, 3.6, 2.6, 3.2   # M3 countersunk screws: lid holds with 4 screws
LIP_T, LIP_H, LIP_GAP = 1.2, 1.6, 0.25                        # press-fit locating lip under the lid
STOP_T, STOP_L, STOP_GAP = 1.5, 10.0, 0.5                     # board locating blocks (2 per side)

# ------------------------------------------------------------------ derived
IN_W, IN_D = BOARD[0] + 2 * CLEAR_X, BOARD[1] + 2 * CLEAR_Y
OUT_W, OUT_D = IN_W + 2 * WALL, IN_D + 2 * WALL
BOARD_BOT = FLOOR + UNDER
BOARD_TOP = BOARD_BOT + BOARD[2]
BOX_H = BOARD_TOP + WIRE_ROOM                                  # top of the walls = lid underside
TOTAL_H = BOX_H + LID_T
MICS = [MIC1_XY, (MIC1_XY[0] + MIC_SPACING[0], MIC1_XY[1]), (MIC1_XY[0] + MIC_SPACING[0], MIC1_XY[1] - MIC_SPACING[1])]
BOSSES = [(sx * BOSS_X, sy * (IN_D / 2 - BOSS_R + 0.4)) for sx in (-1, 1) for sy in (-1, 1)]
ex0, ex1 = ESP_XY[0] - ESP_SIZE[0] / 2, ESP_XY[0] + ESP_SIZE[0] / 2
ey0, ey1 = ESP_XY[1] - ESP_SIZE[1] / 2, ESP_XY[1] + ESP_SIZE[1] / 2
MIC_TOP_Z = BOARD_TOP + HEADER_H + MODULE_T
assert all(abs(m[0]) + MIC_CUT / 2 + 0.5 < IN_W / 2 for m in MICS), "mic cut-out reaches the wall: raise CLEAR_X"
assert all(not (ex0 - BOSS_R < x < ex1 + BOSS_R and ey0 - BOSS_R < y < ey1 + BOSS_R) for x, y in BOSSES)


def box(sx, sy, sz, cx, cy, z0):
    b = creation.box(extents=(sx, sy, sz))
    b.apply_translation((cx, cy, z0 + sz / 2))
    return b


def cyl(r, h, cx, cy, z0, sections=48):
    c = creation.cylinder(radius=r, height=h, sections=sections)
    c.apply_translation((cx, cy, z0 + h / 2))
    return c


def union(ms):
    return trimesh.boolean.union(ms, engine="manifold")


def diff(a, bs):
    return trimesh.boolean.difference([a] + (bs if isinstance(bs, list) else [bs]), engine="manifold")


def make_box():
    shell = diff(box(OUT_W, OUT_D, BOX_H, 0, 0, 0), box(IN_W, IN_D, BOX_H, 0, 0, FLOOR))
    parts = [shell]
    bl, br, bt, bb = -BOARD[0] / 2, BOARD[0] / 2, BOARD[1] / 2, -BOARD[1] / 2
    # board ledges (board rests on these, UNDER mm above the floor): mid-edge strips top and bottom + the empty 4th corner
    for sy in (-1, 1):
        parts.append(box(70.0, 7.0, UNDER, 0, sy * (BOARD[1] / 2 - 3.5), FLOOR))
    parts.append(box(14.0, 12.0, UNDER, bl + 7.0, bb + 6.0, FLOOR))                        # corner without a mic (bottom-left)
    h = BOARD_TOP + 1.0 - FLOOR                                                              # locating blocks: just above the board top
    for s in (-1, 1):                                                                        # left / right edge, 2 blocks each
        for y in (-20.0, 20.0):
            parts.append(box(STOP_T, STOP_L, h, (bl - STOP_GAP - STOP_T / 2) if s < 0 else (br + STOP_GAP + STOP_T / 2), y, FLOOR))
        for x in (-30.0, 30.0):                                                              # top / bottom edge
            parts.append(box(STOP_L, STOP_T, h, x, (bb - STOP_GAP - STOP_T / 2) if s < 0 else (bt + STOP_GAP + STOP_T / 2), FLOOR))
    for x, y in BOSSES:
        parts.append(cyl(BOSS_R, BOX_H - FLOOR, x, y, FLOOR))
    m = union(parts)
    return diff(m, [cyl(PILOT_D / 2, BOX_H - FLOOR - 1.5, x, y, FLOOR + 1.5, 24) for x, y in BOSSES])


def mesh_cuts():
    R = MESH_FLAT / math.sqrt(3)
    D = MESH_FLAT + MESH_WALL
    a = np.array([0.0, D])
    b = np.array([D * math.cos(math.radians(30)), D / 2])
    hx, hy = OUT_W / 2 - MESH_MARGIN, OUT_D / 2 - MESH_MARGIN
    cuts = []
    for i in range(-60, 61):
        for j in range(-60, 61):
            p = i * a + j * b
            if abs(p[0]) + R > hx or abs(p[1]) + R > hy:
                continue
            if any(math.hypot(p[0] - mx, p[1] - my) < MIC_CUT / 2 + BORDER + R for mx, my in MICS):
                continue
            if ex0 - BORDER - R < p[0] < ex1 + BORDER + R and ey0 - BORDER - R < p[1] < ey1 + BORDER + R:
                continue
            if any(math.hypot(p[0] - bx, p[1] - by) < BOSS_R + 3 + R for bx, by in BOSSES):
                continue
            cuts.append(cyl(R, LID_T + 2, p[0], p[1], BOX_H - 1, 6))
    return cuts


def make_lid():
    parts = [box(OUT_W, OUT_D, LID_T, 0, 0, BOX_H)]
    ring = diff(box(IN_W - 2 * LIP_GAP, IN_D - 2 * LIP_GAP, LIP_H, 0, 0, BOX_H - LIP_H),
                box(IN_W - 2 * LIP_GAP - 2 * LIP_T, IN_D - 2 * LIP_GAP - 2 * LIP_T, LIP_H + 2, 0, 0, BOX_H - LIP_H - 1))
    notch = [cyl(BOSS_R + 0.6, LIP_H + 2, x, y, BOX_H - LIP_H - 1) for x, y in BOSSES]
    notch += [cyl(MIC_CUT / 2 + 1.2, LIP_H + 2, x, y, BOX_H - LIP_H - 1) for x, y in MICS]
    parts.append(diff(ring, notch))
    m = union(parts)
    cuts = mesh_cuts()
    cuts += [cyl(MIC_CUT / 2, LID_T + 2, x, y, BOX_H - 1) for x, y in MICS]                       # MEMS cut-outs
    cuts.append(box(ESP_SIZE[0], ESP_SIZE[1], LID_T + 2, ESP_XY[0], ESP_XY[1], BOX_H - 1))       # ESP32 cut-out
    for x, y in BOSSES:                                                                          # countersunk M3
        cuts.append(cyl(1.7, LID_T + 2, x, y, BOX_H - 1, 24))
        cone = creation.cone(radius=SCREW_HEAD_R, height=SCREW_HEAD_R, sections=24)
        cone.apply_transform(tf.rotation_matrix(math.pi, (1, 0, 0)))                              # apex down
        cone.apply_translation((x, y, BOX_H + LID_T))
        cuts.append(cone)
    return diff(m, cuts)


def preview(b, l, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    def sec(m, origin, normal):
        s = m.section(plane_origin=origin, plane_normal=normal)
        return [] if s is None else [np.asarray(s.discrete[i]) for i in range(len(s.discrete))]

    fig = plt.figure(figsize=(15, 9))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.35, 1], width_ratios=[1, 1.25], hspace=0.25)
    ax = fig.add_subplot(gs[0, 0])
    for m, z, col in ((b, FLOOR + 0.5, "#5d6c2b"), (b, BOARD_TOP + 0.5, "#5d6c2b"), (l, BOX_H + LID_T / 2, "#3550c4")):
        for p in sec(m, (0, 0, z), (0, 0, 1)):
            ax.plot(p[:, 0], p[:, 1], color=col, lw=0.7)
    ax.add_patch(Rectangle((-BOARD[0] / 2, -BOARD[1] / 2), BOARD[0], BOARD[1], fill=False, ec="#999", ls="--", lw=0.8))
    for i, (x, y) in enumerate(MICS):
        ax.plot(x, y, "+", color="#c43b3b", ms=9)
        ax.annotate(f"Mic{i + 1}", (x, y), xytext=(8, -14), textcoords="offset points", color="#c43b3b", fontsize=8)
    ax.set_aspect("equal"); ax.set_title("Top view: lid (blue) over box walls, ledges, stops, posts (green)", loc="left", fontsize=10)

    def side(ax, y, title, shapes):
        for p in sec(b, (0, y, 0), (0, 1, 0)):
            ax.plot(p[:, 0], p[:, 2], color="#5d6c2b", lw=0.9)
        for p in sec(l, (0, y, 0), (0, 1, 0)):
            ax.plot(p[:, 0], p[:, 2], color="#3550c4", lw=0.9)
        for x0, x1, z0, z1, col, lab in shapes:
            ax.add_patch(Rectangle((x0, z0), x1 - x0, z1 - z0, color=col, alpha=0.55, lw=0))
        ax.axhline(BOX_H + LID_T, color="#3550c4", ls=":", lw=0.8)
        ax.set_aspect("equal"); ax.set_title(title, loc="left", fontsize=10); ax.set_ylim(-1, 17)

    hz = BOARD_TOP + HEADER_H
    side(fig.add_subplot(gs[0, 1]), MIC1_XY[1], f"Side section through the mics (y = {MIC1_XY[1]:.1f}): modules stand above the lid",
         [(-BOARD[0] / 2, BOARD[0] / 2, BOARD_BOT, BOARD_TOP, "#c98500", "board")] +
         [(mx - 7.5, mx + 7.5, BOARD_TOP, hz, "#222", "socket") for mx, _ in MICS[:2]] +
         [(mx - 7, mx + 7, hz, MIC_TOP_Z, "#2a8f2a", "mic") for mx, _ in MICS[:2]])
    side(fig.add_subplot(gs[1, 1]), ESP_XY[1], f"Side section through the ESP32 (y = {ESP_XY[1]:.1f}), wires fit in the {WIRE_ROOM:.1f} mm under the lid",
         [(-BOARD[0] / 2, BOARD[0] / 2, BOARD_BOT, BOARD_TOP, "#c98500", "board"),
          (ex0 + 2, ex1 - 2, BOARD_TOP, hz, "#222", "sockets"), (ex0 + 2, ex1 - 2, hz, hz + 1.6 + 3.5, "#2a8f2a", "esp")])
    ax = fig.add_subplot(gs[1, 0]); ax.axis("off")
    ax.text(0, 0.95, f"outside  {OUT_W:.1f} x {OUT_D:.1f} x {TOTAL_H:.1f} mm\n"
                     f"box walls {BOX_H:.1f} mm, lid {LID_T:.1f} mm\n"
                     f"board top at {BOARD_TOP:.1f} mm\n"
                     f"wire room under the lid {WIRE_ROOM:.1f} mm\n"
                     f"mic module tops at {MIC_TOP_Z:.1f} mm  ({MIC_TOP_Z - TOTAL_H:.1f} mm above the lid)\n"
                     f"mic cut-outs {MIC_CUT:.0f} mm, ESP32 cut-out {ESP_SIZE[0]:.0f} x {ESP_SIZE[1]:.0f} mm", va="top", fontsize=10)
    fig.savefig(path, dpi=120, bbox_inches="tight")


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    b, l = make_box(), make_lid()
    assert b.is_watertight and l.is_watertight
    lp = l.copy()
    lp.apply_transform(tf.rotation_matrix(math.pi, (1, 0, 0)))
    lp.apply_translation((0, 0, -lp.bounds[0][2]))
    b.export(os.path.join(here, "box_flush.stl"))
    lp.export(os.path.join(here, "lid_flush.stl"))
    preview(b, l, os.path.join(here, "flush_preview.png"))
    print(f"outside {OUT_W:.1f} x {OUT_D:.1f} x {TOTAL_H:.1f} mm  (walls {BOX_H:.1f} + lid {LID_T:.1f}); wire room {WIRE_ROOM:.1f} mm")
    print(f"mic modules stand {MIC_TOP_Z - TOTAL_H:.1f} mm above the lid; lid cut-outs: mics {MIC_CUT:.0f} mm, ESP32 {ESP_SIZE[0]:.0f}x{ESP_SIZE[1]:.0f} mm")


if __name__ == "__main__":
    main()
