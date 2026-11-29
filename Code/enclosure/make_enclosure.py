#!/usr/bin/env python3
"""
3D-printable enclosure for the 3-mic node board (perfboard + ESP32 + 3 INMP441).

  uv run --with trimesh --with manifold3d --with numpy --with matplotlib make_enclosure.py

writes  box.stl  (solid walls, USB-C slot, screw posts, board stops)
        lid.stl  (honeycomb mesh top, a hole + short sound tube above each mic; printed face-down)
        assembled.png (preview)
All sizes in mm.  Edit the PARAMETERS block, then re-run.  See ENCLOSURE.md for what to measure.

Frame: x to the right, y up (as in the top-view photo, USB-C on the LEFT), z up, origin = centre of the
board, z = 0 at the OUTSIDE bottom of the box.
"""
import math
import os

import numpy as np
import trimesh
from trimesh import creation, transformations as tf

# ------------------------------------------------------------------ PARAMETERS (measure + edit)
BOARD = (143.0, 93.0, 1.6)          # perfboard x, y, thickness
MIC_SPACING = (136.5, 81.0)         # config.py: Mic1->Mic2 along +x 136.5, Mic2->Mic3 81 down
MIC1_XY = (-64.6, 42.8)             # Mic1 (top-left in the photo) relative to the board centre
MIC_R = 7.0                         # INMP441 round module radius (overhangs the board edge)
HEADER_H = 8.0                      # height of the header pins / sockets under the ESP32 and the mics (0.8 cm)
MODULE_T = 1.6                      # PCB thickness of the mic module and of the ESP32 board
ESP_PARTS_H = 3.5                   # tallest part on top of the ESP32 PCB (WROOM can / USB-C connector)
WIRE_CLEAR = 6.0                    # free height kept above the tallest part for the wires and their bends
ESP_XY, ESP_SIZE = (-1.9, 3.2), (56.0, 32.0)   # ESP32 footprint on the board (centre, x/y size): kept free
USB_Y = 4.8                         # USB-C slot centre: y relative to the board centre
USB_W, USB_H = 17.0, 11.0           # slot size (fits an overmoulded USB-C plug)

WALL, FLOOR, LID_T = 2.5, 3.0, 2.5
CLEAR = 12.0                        # free space between board edge and inner wall (mic modules overhang, collars)

COLLAR_ID, COLLAR_OD = 16.0, 20.0   # cut-out for each MEMS module (module is about 14 mm) and the collar around it
COLLAR_OVERLAP = 1.5                # the collar ends this far BELOW the top of the mic module (centres + seals it)
MESH_FLAT, MESH_WALL = 4.0, 1.6     # honeycomb: hole flat-to-flat, bar width
MESH_MARGIN = 9.0                   # solid frame around the mesh
MIC_KEEPOUT = 12.5                  # no mesh holes this close to a mic axis

SCREW_X, BOSS_R, PILOT_D, CLEAR_D = 40.0, 3.8, 2.6, 3.4   # M3 self-tapping into the posts
LIP_T, LIP_H, LIP_GAP = 1.2, 2.5, 0.25                    # lid locating lip
STOP_T, STOP_LEG, STOP_H, STOP_GAP = 1.2, 7.0, 4.0, 0.6   # board corner stops

# ------------------------------------------------------------------ derived
IN_W, IN_D = BOARD[0] + 2 * CLEAR, BOARD[1] + 2 * CLEAR
OUT_W, OUT_D = IN_W + 2 * WALL, IN_D + 2 * WALL
BOARD_TOP = FLOOR + BOARD[2]                                   # z of the top of the perfboard
MIC_TOP_Z = BOARD_TOP + HEADER_H + MODULE_T                    # top of a mic module (port face)
ESP_TOP_Z = BOARD_TOP + HEADER_H + MODULE_T + ESP_PARTS_H      # top of the ESP32
USB_Z = BOARD_TOP + HEADER_H + MODULE_T + 1.6                  # USB-C connector centre
INNER_H = max(MIC_TOP_Z, ESP_TOP_Z) + WIRE_CLEAR - FLOOR       # floor -> lid underside
BOX_H = FLOOR + INNER_H
MICS = [MIC1_XY, (MIC1_XY[0] + MIC_SPACING[0], MIC1_XY[1]), (MIC1_XY[0] + MIC_SPACING[0], MIC1_XY[1] - MIC_SPACING[1])]
BOSSES = [(sx * SCREW_X, sy * (IN_D / 2 - BOSS_R + 0.4)) for sx in (-1, 1) for sy in (-1, 1)]
COLLAR_Z0 = MIC_TOP_Z - COLLAR_OVERLAP
ex0, ex1 = ESP_XY[0] - ESP_SIZE[0] / 2, ESP_XY[0] + ESP_SIZE[0] / 2
ey0, ey1 = ESP_XY[1] - ESP_SIZE[1] / 2, ESP_XY[1] + ESP_SIZE[1] / 2
assert COLLAR_Z0 < BOX_H - 4, "mic is too tall for the box"
assert not any(ex0 - BOSS_R < x < ex1 + BOSS_R and ey0 - BOSS_R < y < ey1 + BOSS_R for x, y in BOSSES), "a screw post is in the ESP32 area"
assert all(abs(MICS[i][0]) + COLLAR_OD / 2 < IN_W / 2 for i in range(3)), "mic collar hits the wall: raise CLEAR"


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
    outer = box(OUT_W, OUT_D, BOX_H, 0, 0, 0)
    cavity = box(IN_W, IN_D, BOX_H, 0, 0, FLOOR)
    shell = diff(outer, cavity)
    parts = [shell]
    for x, y in BOSSES:                                                     # screw posts, flush with the wall top
        parts.append(cyl(BOSS_R, INNER_H, x, y, FLOOR))
    bx, by = BOARD[0] / 2 + STOP_GAP, BOARD[1] / 2 + STOP_GAP               # board corner stops (L shapes)
    for sx in (-1, 1):
        for sy in (-1, 1):
            parts.append(box(STOP_LEG, STOP_T, STOP_H, sx * (bx + STOP_LEG / 2 - STOP_T), sy * (by + STOP_T / 2), FLOOR))
            parts.append(box(STOP_T, STOP_LEG, STOP_H, sx * (bx + STOP_T / 2), sy * (by + STOP_LEG / 2 - STOP_T), FLOOR))
    m = union(parts)
    cuts = [cyl(PILOT_D / 2, 12.0, x, y, BOX_H - 12.0, 24) for x, y in BOSSES]
    cuts.append(box(WALL + 2.0, USB_W, USB_H, -IN_W / 2 - WALL / 2, USB_Y, USB_Z - USB_H / 2))   # USB-C slot, left wall
    return diff(m, cuts)


def honeycomb_cuts():
    R = MESH_FLAT / math.sqrt(3)                  # circumradius
    D = MESH_FLAT + MESH_WALL                     # centre distance
    a = np.array([0.0, D])
    b = np.array([D * math.cos(math.radians(30)), D / 2])
    hx, hy = OUT_W / 2 - MESH_MARGIN, OUT_D / 2 - MESH_MARGIN
    cuts = []
    for i in range(-40, 41):
        for j in range(-40, 41):
            p = i * a + j * b
            if abs(p[0]) + R > hx or abs(p[1]) + R > hy:
                continue
            if any(math.hypot(p[0] - mx, p[1] - my) < MIC_KEEPOUT + R for mx, my in MICS):
                continue
            if any(math.hypot(p[0] - bx, p[1] - by) < BOSS_R + 4 + R for bx, by in BOSSES):
                continue
            cuts.append(cyl(R, LID_T + 2, p[0], p[1], BOX_H - 1, 6))
    return cuts


def make_lid():
    plate = box(OUT_W, OUT_D, LID_T, 0, 0, BOX_H)
    parts = [plate]
    ring = diff(box(IN_W - 2 * LIP_GAP, IN_D - 2 * LIP_GAP, LIP_H, 0, 0, BOX_H - LIP_H),
                box(IN_W - 2 * LIP_GAP - 2 * LIP_T, IN_D - 2 * LIP_GAP - 2 * LIP_T, LIP_H + 2, 0, 0, BOX_H - LIP_H - 1))
    ring = diff(ring, [cyl(BOSS_R + 0.5, LIP_H + 2, x, y, BOX_H - LIP_H - 1) for x, y in BOSSES])
    parts.append(ring)
    for x, y in MICS:                                                       # collars reaching down over the mic modules
        parts.append(cyl(COLLAR_OD / 2, BOX_H - COLLAR_Z0 + 0.5, x, y, COLLAR_Z0))
    m = union(parts)
    cuts = honeycomb_cuts()
    cuts += [cyl(COLLAR_ID / 2, BOX_H + LID_T + 2 - COLLAR_Z0 + 2, x, y, COLLAR_Z0 - 1) for x, y in MICS]   # MEMS cut-outs
    cuts += [cyl(CLEAR_D / 2, LID_T + 2, x, y, BOX_H - 1, 24) for x, y in BOSSES]
    cuts += [cyl(CLEAR_D, 1.4, x, y, BOX_H + LID_T - 1.4 + 0.01, 24) for x, y in BOSSES]   # screw-head recess
    return diff(m, cuts)


def preview(box_m, lid_m, path):
    """Plan views from real cross-sections (no shading artefacts): lid plate, box walls, and the two overlaid."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def lines(m, z):
        sec = m.section(plane_origin=(0, 0, z), plane_normal=(0, 0, 1))
        return [] if sec is None else [np.asarray(sec.discrete[i])[:, :2] for i in range(len(sec.discrete))]

    fig, axes = plt.subplots(1, 3, figsize=(17, 4.6))
    views = (("Lid, seen from the top (plate cut)", [(lid_m, BOX_H + LID_T / 2, "#3550c4")]),
             ("Box, plan view at z = 10 mm", [(box_m, 10.0, "#5d6c2b")]),
             ("Both, with mic centres", [(box_m, 10.0, "#5d6c2b"), (lid_m, BOX_H + LID_T / 2, "#3550c4")]))
    for ax, (ttl, layers) in zip(axes, views):
        for m, z, col in layers:
            for p in lines(m, z):
                ax.plot(p[:, 0], p[:, 1], color=col, lw=0.8)
        if "Both" in ttl or "Lid" in ttl:
            for i, (x, y) in enumerate(MICS):
                ax.plot(x, y, "+", color="#c43b3b", ms=10)
                ax.annotate(f"Mic{i + 1}", (x, y), xytext=(6, -12), textcoords="offset points", color="#c43b3b", fontsize=8)
        ax.add_patch(plt.Rectangle((-BOARD[0] / 2, -BOARD[1] / 2), BOARD[0], BOARD[1], fill=False, ec="#999", ls="--", lw=0.8))
        ax.add_patch(plt.Rectangle((ex0, ey0), ESP_SIZE[0], ESP_SIZE[1], fill=False, ec="#c98500", ls=":", lw=1.2))
        ax.annotate("ESP32 area", (ex0 + 2, ey1 - 5), color="#c98500", fontsize=8)
        ax.set_aspect("equal"); ax.set_title(ttl, loc="left", fontsize=10)
    fig.savefig(path, dpi=130, bbox_inches="tight")


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    b, l = make_box(), make_lid()
    for name, m in (("box", b), ("lid", l)):
        assert m.is_watertight, f"{name} is not watertight"
    # lid is built in the assembled position; print it face-down (outer face on the bed)
    lp = l.copy()
    lp.apply_transform(tf.rotation_matrix(math.pi, (1, 0, 0)))
    lp.apply_translation((0, 0, -lp.bounds[0][2]))
    b.export(os.path.join(here, "box.stl"))
    lp.export(os.path.join(here, "lid.stl"))
    preview(b, l, os.path.join(here, "assembled.png"))
    print(f"box  {OUT_W:.1f} x {OUT_D:.1f} x {BOX_H:.1f} mm   (inner {IN_W:.1f} x {IN_D:.1f} x {INNER_H:.1f})")
    print(f"lid  {OUT_W:.1f} x {OUT_D:.1f} x {lp.bounds[1][2]:.1f} mm, mic cut-outs {COLLAR_ID:.0f} mm with {BOX_H - COLLAR_Z0:.1f} mm collars")
    print(f"heights above the floor: board top {BOARD_TOP:.1f}, mic top {MIC_TOP_Z:.1f}, ESP32 top {ESP_TOP_Z:.1f}, lid underside {BOX_H:.1f} "
          f"(wire room above the ESP32: {BOX_H - ESP_TOP_Z:.1f} mm)")
    print("mic hole centres (board frame, mm):", [tuple(round(v, 1) for v in p) for p in MICS])
    print(f"triangles: box {len(b.faces)}, lid {len(l.faces)}")


if __name__ == "__main__":
    main()
