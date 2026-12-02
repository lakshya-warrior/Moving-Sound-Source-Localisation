# What happens when the nodes are not on the same level

Simulated 02 Dec 2026 by `scenarios.py` for the node setup in config.py: A centre (0.09, -0.03) m; B centre (0.81, 1.83) m; C centre (2.01, -0.27) m. White-noise source, 20 dB SNR at 1 m, wall echoes, 1.5 s of audio per spot, live DSP + live triangulation. Areas are counted in the 5.1 m × 5.1 m square around the nodes (cells closer than 0.35 m to a node left out).

## Error over the floor

Heights are of each node's mic plane and of the source, in metres; node x, y stay where config.py says (measure them straight below the board).

| Case | Area <15 cm | Area <30 cm | No-fix area | Median over map | Inner 9 points | Worst test point | Points with a fix | Bearing error (median, A/B/C) | Node bearings valid |
|---|---|---|---|---|---|---|---|---|---|
| all nodes and the source at one level (baseline) | 27.0 m² | 27.5 m² | 1.6 m² | 2.4 cm | 1.3 cm | 3 cm | 11/11 | 0.43° / 0.45° / 0.41° | 100 % / 100 % / 100 % |
| node C 0.3 m higher | 27.0 m² | 27.4 m² | 1.7 m² | 2.6 cm | 1.2 cm | 3 cm | 11/11 | 0.43° / 0.46° / 0.43° | 100 % / 100 % / 100 % |
| node C 0.6 m higher | 27.0 m² | 27.4 m² | 1.7 m² | 2.5 cm | 1.5 cm | 3 cm | 11/11 | 0.43° / 0.44° / 0.45° | 100 % / 100 % / 100 % |
| node C 1.0 m higher | 26.9 m² | 27.4 m² | 1.7 m² | 2.7 cm | 1.9 cm | 5 cm | 11/11 | 0.43° / 0.44° / 0.52° | 100 % / 100 % / 100 % |
| steps: A 0, B 0.3, C 0.6 m; source 0.3 m | 27.0 m² | 27.4 m² | 1.6 m² | 2.6 cm | 1.7 cm | 3 cm | 11/11 | 0.43° / 0.45° / 0.43° | 100 % / 100 % / 100 % |
| steps: A 0, B 0.5, C 1.0 m; source 0.5 m | 27.1 m² | 27.4 m² | 1.6 m² | 2.7 cm | 1.9 cm | 4 cm | 11/11 | 0.4° / 0.45° / 0.42° | 100 % / 100 % / 100 % |
| A, B on 0.75 m tables, C on the floor; source 0.75 m | 26.9 m² | 27.4 m² | 1.7 m² | 2.5 cm | 1.5 cm | 5 cm | 11/11 | 0.45° / 0.45° / 0.46° | 100 % / 100 % / 100 % |
| node C tilted 10° | 27.0 m² | 27.4 m² | 1.7 m² | 2.8 cm | 1.5 cm | 7 cm | 11/11 | 0.44° / 0.44° / 0.52° | 100 % / 100 % / 100 % |
| node C tilted 20° | 26.5 m² | 27.5 m² | 1.6 m² | 3.7 cm | 2.5 cm | 19 cm | 11/11 | 0.44° / 0.45° / 1.04° | 100 % / 100 % / 100 % |
| every node tilted 10° (different directions) | 27.2 m² | 27.5 m² | 1.6 m² | 2.6 cm | 1.0 cm | 7 cm | 11/11 | 0.57° / 0.4° / 0.53° | 100 % / 100 % / 100 % |
| every node tilted 10°, source 0.6 m above | 19.2 m² | 25.6 m² | 2.2 m² | 9.8 cm | 8.3 cm | 31 cm | 10/11 | 1.64° / 1.61° / 1.95° | 100 % / 100 % / 100 % |

## One tilted node: bearing error vs tilt

Node A tilted about the x axis, source 1.5 m away in 18 directions. *Worst direction* = the largest median error over the 18 directions, i.e. the bias calibration at one angle cannot remove. *Theory* = worst error of the direction seen in the tilted frame.

| Tilt | Source level: median | worst direction | theory | Source at 30° elevation: median | worst direction | theory |
|---|---|---|---|---|---|---|
| 0° | 0.51° | 1.0° | 0.0° | 0.36° | 1.0° | 0.0° |
| 5° | 0.48° | 1.0° | 0.11° | 2.27° | 4.8° | 2.9° |
| 10° | 0.58° | 1.2° | 0.44° | 4.03° | 7.5° | 5.91° |
| 15° | 0.79° | 1.5° | 0.99° | 5.4° | 9.9° | 9.1° |
| 20° | 1.27° | 2.6° | 1.78° | 8.42° | 13.9° | 12.58° |
| 30° | 2.82° | 4.6° | 4.11° | 12.03° | 21.2° | 20.76° |

## Why

- **Different heights:** fusion works on the floor plan, and each node reports a horizontal bearing, so a node that is higher or lower simply sees the source at an elevation angle. The DSP searches 0–50° of elevation, so this costs almost nothing until the source is steeply above or below that node (horizontal distance less than about 0.84 × the height difference), where that node drops out.
- **Tilted (not levelled) boards** are worse per degree: the mic plane no longer matches the plane the DSP assumes, so a source in one direction is reported a few degrees off, and the error changes with direction (calibration at one angle cannot remove it). It is small when the source is level with the board (≈ tilt²/115 degrees: 10° tilt → under 1°) but grows quickly when the source is also above or below (≈ tilt × tan(elevation): 10° tilt at 30° elevation → about 5–6°).
- Practical rule: keep each board level to within about 5° (a phone level app), measure every node's x, y at the floor directly below its Mic1, and keep the source within about ±45° elevation of every node (horizontal distance ≥ height difference).

