# What happens with more than one speaker

Simulated 02 Dec 2026 by `scenarios.py` with today's system (Testing_week9: SRP-PHAT with a GCC-PHAT check at every node, one bearing per node, one snapshot fix). Independent white-noise speakers unless stated, 20 dB SNR at 1 m, wall echoes, live DSP + live triangulation.

Where today's fix lands, per 0.17 s window: **at speaker 1** (within 50 cm), **at speaker 2**, **ghost** (a fix, but within 50 cm of no speaker), or **no fix** (the system refused).

## Error maps: speaker 1 fixed at (1.2, 0.9) m, speaker 2 at every spot of the floor

Colour = median distance of the fix from speaker 1; *Area <30 cm* = floor area where speaker 2 can stand without disturbing the tracking of speaker 1.

| Case | Area <15 cm | Area <30 cm | No-fix area | Fix at speaker 1 / 2 / ghost / none (whole map) | Bearing error to speaker 1 (A/B/C) |
|---|---|---|---|---|---|
| only speaker 1 (baseline: speaker 2 off) | 27.8 m² | 27.8 m² | 1.3 m² | 100 / 0 / 0 / 0 % | 0.26° / 0.35° / 0.16° |
| speaker 2 as loud as speaker 1 | 18.8 m² | 20.2 m² | 5.8 m² | 76 / 5 / 3 / 16 % | 1.14° / 0.75° / 1.91° |
| speaker 2 3 dB quieter | 23.3 m² | 24.1 m² | 3.6 m² | 90 / 0 / 1 / 9 % | 0.58° / 0.49° / 0.88° |
| speaker 2 6 dB quieter | 26.1 m² | 26.3 m² | 2.6 m² | 95 / 0 / 0 / 4 % | 0.34° / 0.39° / 0.5° |
| speaker 2 10 dB quieter | 27.5 m² | 27.7 m² | 1.4 m² | 100 / 0 / 0 / 0 % | 0.28° / 0.35° / 0.27° |
| speaker 2 20 dB quieter | 27.8 m² | 27.8 m² | 1.3 m² | 100 / 0 / 0 / 0 % | 0.27° / 0.34° / 0.17° |
| speaker 2 plays the SAME sound, as loud | 18.1 m² | 19.3 m² | 7.4 m² | 72 / 3 / 2 / 22 % | 1.14° / 0.74° / 1.92° |

## Two equal speakers: how far apart (3 centres × 4 orientations)

| Apart | Different sounds: at 1 / at 2 / ghost / none | Same sound: at 1 / at 2 / ghost / none |
|---|---|---|
| 0.3 m | 52 / 48 / 0 / 0 % | 42 / 50 / 0 / 8 % |
| 0.6 m | 24 / 26 / 0 / 50 % | 8 / 35 / 0 / 57 % |
| 0.9 m | 8 / 9 / 7 / 76 % | 8 / 8 / 0 / 83 % |
| 1.2 m | 9 / 9 / 18 / 64 % | 9 / 9 / 18 / 64 % |
| 1.8 m | 34 / 10 / 2 / 53 % | 38 / 12 / 0 / 50 % |
| 2.4 m | 48 / 17 / 0 / 35 % | 50 / 17 / 0 / 33 % |

## Second speaker quieter (1.2 m apart)

| Speaker 2 level | At speaker 1 | At speaker 2 | Ghost | No fix | Median distance from speaker 1 |
|---|---|---|---|---|---|
| 0 dB | 9 % | 9 % | 18 % | 64 % | 110.1 cm |
| -3 dB | 19 % | 0 % | 0 % | 81 % | 9.9 cm |
| -6 dB | 55 % | 0 % | 8 % | 37 % | 3.9 cm |
| -10 dB | 100 % | 0 % | 0 % | 0 % | 3.6 cm |
| -15 dB | 100 % | 0 % | 0 % | 0 % | 2.1 cm |
| -20 dB | 100 % | 0 % | 0 % | 0 % | 1.9 cm |
| -30 dB | 100 % | 0 % | 0 % | 0 % | 2.0 cm |

## One, two, three equal speakers (on a 0.75 m circle)

| Speakers | Fix at one of them | Ghost | No fix |
|---|---|---|---|
| 1 | 100 % | 0 % | 0 % |
| 2 | 0 % | 26 % | 74 % |
| 3 | 0 % | 7 % | 93 % |

## Why

- The system assumes ONE source. Each node sends its single strongest direction. PHAT whitening makes every frequency vote for whichever speaker is stronger *at that node*, so each node locks onto its nearest (or loudest) speaker.
- When the nodes lock onto different speakers their bearing lines disagree. With 3 nodes the outlier test drops one bearing and the fix lands on the speaker the other two agree on; if no two agree, or the lines cross badly, there is no fix (most common) or a fix where nobody stands (a ghost).
- A second speaker hurts most when it is about as loud as speaker 1 and closer than speaker 1 to one or more nodes. About 6–10 dB quieter (half the loudness or less) and the system simply follows speaker 1; standing next to speaker 1 just pulls the fix toward the middle of the two.
- The same sound through two speakers behaves like one source with a strong echo: the nodes see a blend of both directions, so the fix lands between them or is rejected.
- Tracking several speakers at once needs a different algorithm (several directions per node and a matching step in fusion); it is not part of the week 9 system.

