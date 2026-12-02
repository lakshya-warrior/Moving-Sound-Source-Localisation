# What happens when the sound source is at a different height

Simulated 02 Dec 2026 by `scenarios.py` for the node setup in config.py: A centre (0.09, -0.03) m; B centre (0.81, 1.83) m; C centre (2.01, -0.27) m. White-noise source, 20 dB SNR at 1 m, wall echoes, 1.5 s of audio per spot, live DSP + live triangulation. Areas are counted in the 5.1 m × 5.1 m square around the nodes (cells closer than 0.35 m to a node left out).

## Error over the floor for each source height

| Case | Area <15 cm | Area <30 cm | No-fix area | Median over map | Inner 9 points | Worst test point | Points with a fix | Bearing error (median, A/B/C) | Node bearings valid |
|---|---|---|---|---|---|---|---|---|---|
| source at node height | 27.0 m² | 27.5 m² | 1.6 m² | 2.4 cm | 1.3 cm | 3 cm | 11/11 | 0.43° / 0.45° / 0.41° | 100 % / 100 % / 100 % |
| source 0.3 m above the nodes | 27.0 m² | 27.4 m² | 1.6 m² | 2.6 cm | 1.9 cm | 3 cm | 11/11 | 0.43° / 0.48° / 0.43° | 100 % / 100 % / 100 % |
| source 0.6 m above the nodes | 27.4 m² | 27.5 m² | 1.6 m² | 2.7 cm | 2.0 cm | 3 cm | 11/11 | 0.42° / 0.44° / 0.45° | 100 % / 100 % / 100 % |
| source 1.0 m above the nodes | 26.5 m² | 27.3 m² | 1.9 m² | 3.6 cm | 3.0 cm | 21 cm | 11/11 | 0.51° / 0.51° / 0.52° | 100 % / 100 % / 100 % |
| source 1.5 m above the nodes | 23.5 m² | 25.7 m² | 2.9 m² | 5.5 cm | 6.5 cm | 15 cm | 10/11 | 0.64° / 0.59° / 0.71° | 100 % / 99 % / 99 % |
| source 2.0 m above the nodes | 17.0 m² | 22.6 m² | 4.4 m² | 8.2 cm | 7.8 cm | 21 cm | 7/11 | 0.8° / 0.75° / 0.88° | 99 % / 99 % / 99 % |

## One node: bearing error vs elevation angle

Source 1.5 m from node A (horizontal), 12 directions, raised until it is seen at the given elevation. *Live* = the DSP as it runs now (SRP-PHAT also searches tilts 0–50°); *no elevation search* = the same DSP searching only the flat plane.

| Elevation | Source height at 1.5 m | Live: median error | Live: 95 % | Live: bearings valid | No elevation search: median | 95 % | valid |
|---|---|---|---|---|---|---|---|
| 0° | 0.00 m | 0.47° | 0.9° | 100 % | 0.44° | 0.9° | 100 % |
| 5° | 0.13 m | 0.56° | 1.0° | 100 % | 0.4° | 0.9° | 100 % |
| 10° | 0.26 m | 0.53° | 1.0° | 100 % | 0.67° | 1.2° | 100 % |
| 15° | 0.40 m | 0.39° | 0.9° | 100 % | 0.98° | 1.9° | 100 % |
| 20° | 0.55 m | 0.43° | 1.0° | 100 % | 1.42° | 3.2° | 100 % |
| 25° | 0.70 m | 0.48° | 1.0° | 100 % | 2.18° | 5.1° | 100 % |
| 30° | 0.87 m | 0.43° | 1.0° | 100 % | 3.43° | 7.5° | 100 % |
| 35° | 1.05 m | 0.4° | 1.0° | 100 % | 5.57° | 10.5° | 100 % |
| 40° | 1.26 m | 0.45° | 0.9° | 100 % | 9.72° | 14.7° | 100 % |
| 45° | 1.50 m | 0.52° | 1.1° | 100 % | 8.51° | 27.7° | 95 % |
| 50° | 1.79 m | 0.52° | 1.2° | 100 % | 10.21° | 21.9° | 84 % |
| 55° | 2.14 m | 2.64° | 7.3° | 100 % | 12.26° | 146.8° | 93 % |
| 60° | 2.60 m | 6.39° | 14.5° | 83 % | 13.54° | 166.3° | 64 % |
| 65° | 3.22 m | 9.51° | 22.2° | 83 % | 125.56° | 167.0° | 41 % |
| 70° | 4.12 m | 13.78° | 48.6° | 95 % | 159.97° | 167.1° | 19 % |
| 75° | 5.60 m | None° | None° | 0 % | None° | None° | 0 % |
| 80° | 8.51 m | None° | None° | 0 % | None° | None° | 0 % |

## Why

- Each node's three mics lie in one flat plane, so a node measures only the horizontal direction. A source above the plane at elevation φ shortens every mic-pair delay by cos φ (cos 30° = 0.87, cos 60° = 0.5).
- SRP-PHAT searches tilts of 0–50°, so it absorbs that shrink and keeps the horizontal bearing right; GCC-PHAT's direction fit rejects itself when the delays fall below 0.6× the flat value (about 53°).
- So what matters is the elevation angle seen by each node, φ = atan(height difference / horizontal distance). A source 1 m up is at 34° from 1.5 m away (fine) but 63° from 0.5 m away (outside the search): around every node there is a 'cone' of radius ≈ height / tan 50° ≈ 0.84 × height where that node fails, and the fix then rests on the other two nodes.
- Above and below are mirror images for a flat array (identical delays), so a source 1 m below the nodes behaves exactly like one 1 m above. The system reports x, y only; height cannot be measured with 3 mics in a plane.
- Not modelled: floor/ceiling echoes (they come from the same horizontal direction, so they mainly cost a little coherence) and the speaker's directivity (a speaker pointing at the ceiling sends less sound to the nodes).

