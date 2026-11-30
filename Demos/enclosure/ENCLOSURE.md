# Node enclosure

`box.stl` (solid walls) + `lid.stl` (honeycomb mesh top, a 16 mm cut-out with a collar over each mic).
Regenerate after editing the PARAMETERS block in `make_enclosure.py`:

    uv run --with trimesh --with manifold3d --with numpy --with matplotlib --with networkx --with shapely make_enclosure.py

Sizes were estimated from the photos. MEASURE these with calipers and edit them before printing the final parts:

| Parameter | Default | What to measure |
|---|---|---|
| BOARD | 143 x 93 x 1.6 | perfboard size |
| MIC1_XY | (-64.6, 42.8) | Mic1 centre from the board centre (x right, y up, USB-C on the left) |
| HEADER_H | 8 | header pin / socket height under the ESP32 and the mics (0.8 cm) |
| ESP_PARTS_H | 3.5 | tallest part on top of the ESP32 PCB |
| WIRE_CLEAR | 6 | free height kept above the tallest part for wires and bends |
| ESP_XY, ESP_SIZE | (-1.9, 3.2), 56 x 32 | where the ESP32 sits on the board (kept free of posts and stops) |
| COLLAR_ID | 16 | mic cut-out; the modules are about 14 mm across |

Heights above the floor (computed): board top 4.6, mic top 14.2, ESP32 top 17.7, lid underside 23.7 mm.

Print: box open side up; lid FACE DOWN (as exported, mesh side on the bed), no supports, 0.2 mm layers, 3-4 walls.
Fit: 4 x M3 self-tapping screws (about 8 mm) into the corner-less posts; the board is held by 4 small L stops.
Mic holes are at the exact mic spacing from config.py (136.5 x 81 mm); each collar reaches down over the top 1.5 mm of its mic module, which centres and seals it.

## Flush version (use this one)
`make_enclosure_flush.py` -> `box_flush.stl`, `lid_flush.stl`, `flush_preview.png`. Based on the reference `pcb_esp32_3mic_1cm_mesh_v6.scad`:
10.0 mm total (walls 8.5 + lid 1.5), the board sits low, the lid lies 3.7 mm above it (wires only), and the three mic modules and
the ESP32 stand on their 8 mm headers ABOVE the lid, through an 18 mm round cut-out per mic and a 58 x 34 mm ESP32 cut-out.
The first version (`make_enclosure.py`, 23.7 mm tall, lid over everything) is kept for reference.
Print the lid as exported (face down). 4 x M3 countersunk screws (about 8 mm) into the posts.
Check before the final print: WIRE_ROOM (your thickest wire crossing), ESP_XY / ESP_SIZE, MIC_CUT (the socket under each mic is about 15 mm long).
