# Test results log (all measurements so far)

Everything we have measured, in one place, newest topics last. Hardware results are from the real
boards; simulator results are marked. The same file is kept in `Testing_week9`, `Testing_week10` and `Testing_week_final`.

Last updated: 28 Nov 2026.

## 1. Setup

| Item | Value |
|---|---|
| Nodes | 3 (A, B, C): ESP32 + 3 × INMP441 each, soldered PCBs (week 9) |
| Mic geometry (measured, all boards) | Mic1–Mic2 13.65 cm, Mic2–Mic3 8.1 cm, right angle at Mic2 (Mic1–Mic3 ≈ 15.9 cm) |
| Sampling | 12 kHz per mic, I2S0 master (Mic1, Mic2) + I2S1 slave (Mic3), sample-locked |
| USB link | 1 000 000 baud, 256-sample frames, CRC-16 |
| DSP | 1024-point FFT frames, 50 % overlap, 0.6 s analysis window, new bearing every 0.17 s, 300–4000 Hz, SRP-PHAT primary + GCC-PHAT check |
| Node layout in the tests (Mic1 positions) | A (0.00, 0.00), B (0.90, 2.10), C (2.10, 0.90) m, all heading 0° (30 cm floor tiles: A (0,0), B (3,7), C (7,3)) |
| Array centre (bearing origin) | 9.1 cm from Mic1 toward Mic2, 2.7 cm toward Mic3 |
| Test source | white noise from a phone speaker, at board height |

## 2. Calibration and the per-boot offset

**Finding (12 Nov):** the Mic2 and Mic3 channels shift by a whole sample (0 or −1) from one ESP32
boot to the next. This explained the "sometimes good, sometimes bad" results of week 7. One sample
of error moves a bearing by 10–25°.

History of stored calibration values (samples; channel order Mic1, Mic2, Mic3):

| Node | Values seen over time | Notes |
|---|---|---|
| A | Mic3: −1.03, −0.84, −0.32, −0.99 (week 7 history); 12 Nov: [0, −0.81, −1.19] | not whole numbers on 12 Nov |
| B | Mic3: −0.99, −0.02 (week 7); 12 Nov: [0, −0.98, −0.95]; 15 Nov: [0, −0.46, +0.49] | 15 Nov value is half-way between whole samples (ambiguous) |
| C | Mic3: −0.98, +0.45, −0.06 (week 7); previous [0, 0.03, −0.02]; 12 Nov 4-angle run: [0, −1.01, −1.02] (spread 0.12 / 0.09, check 271.1° for 270°); 15 Nov: [0, −1.01, −0.02] | |

Node C 4-angle calibration on 12 Nov (0/90/180/270°): measured delays at 0° and 180° were about
5.55 samples against 5.38 predicted, suggesting the Mic1–Mic2 spacing was about 15.9 cm on that
(old, breadboard) board, not 15.45 cm.

Fix in use: calibrate at every start-up in the same process
(`--calib 90 --int-cal --secs 5 --run`), so a reboot cannot invalidate it.

Reference-point test (week 8): a speaker in front of Mic1 read 94° instead of 90°; moved 3–4 cm
it read 90°. Cause: bearings are measured from the array centre (10.3 cm from Mic1 on the old
board), not Mic1; at 1.2 m that is a 4.9° difference. Fixed in procedure, not code.

## 3. Accuracy tests on hardware (15 Nov, week 8 code, white noise)

### accuracy_20261115_225238 (15 Nov 2026 22:52)

Nodes (Mic1 position, heading, calibration on the fuse laptop): A (0.00, 0.00) m, 0 deg, cal [0.0, -0.813, -1.188]; B (0.90, 2.10) m, 0 deg, cal [0.0, -0.977, -0.945]; C (2.10, 0.90) m, 0 deg, cal [0.0, -1.008, -0.016]

Test settings: tile 0.3 m, 15 s per point after 3 s settling.

| Point | True (m) | Mean estimate (m) | Dist. from centre (m) | Bias (cm) | Jitter (cm) | RMSE (cm) | Median (cm) | 95 % (cm) | Tracked | Bearing err A / B / C (deg, mean ± std) |
|---|---|---|---|---|---|---|---|---|---|---|
| centre | (1.20, 0.90) | (1.24, 0.91) | 0.13 | 4 | 2 | 5 | 4 | 7 | 100 % | -1.5 ± 0.3 / +1.9 ± 0.3 / -0.7 ± 0.3 |
| nearA | (0.60, 0.60) | (0.67, 0.70) | 0.62 | 13 | 3 | 13 | 13 | 18 | 100 % | -0.7 ± 0.2 / +0.8 ± 0.5 / -4.0 ± 0.5 |
| nearB | (0.90, 1.50) | (0.91, 1.39) | 0.56 | 11 | 3 | 12 | 12 | 15 | 100 % | -2.0 ± 0.5 / +2.0 ± 0.2 / +3.5 ± 3.4 |
| nearC | (1.50, 0.90) | (1.62, 0.90) | 0.42 | 12 | 4 | 12 | 11 | 20 | 100 % | -3.2 ± 0.4 / +4.2 ± 1.0 / -1.0 ± 0.3 |
| sideAB | (0.90, 0.90) | (0.94, 0.91) | 0.20 | 4 | 2 | 5 | 5 | 7 | 100 % | -1.5 ± 0.3 / +1.7 ± 0.3 / -0.9 ± 0.5 |
| sideAC | (1.20, 0.60) | (1.29, 0.63) | 0.39 | 9 | 3 | 10 | 9 | 14 | 100 % | -1.1 ± 0.3 / +3.5 ± 0.6 / -0.7 ± 0.5 |
| sideBC | (1.50, 1.20) | (1.62, 1.12) | 0.47 | 14 | 2 | 14 | 14 | 18 | 100 % | -3.5 ± 0.5 / +3.5 ± 0.7 / +2.6 ± 0.4 |

| Walk | Length (m) | Time (s) | Speed (m/s) | Off-path RMS (cm) | Max (cm) | Tracked |
|---|---|---|---|---|---|---|
| W1 | 0.95 | 13.4 | 0.07 | 3 | 6 | 100 % |
| W2 | 0.85 | 5.6 | 0.15 | 13 | 32 | 100 % |
| W3 | 0.95 | 8.0 | 0.12 | 12 | 21 | 100 % |

Overall: median 10 cm, 95 % within 17 cm, RMSE 11 cm, mean bias 10 cm, mean jitter 3 cm, tracked 100 %; walks off-path RMS 9 cm (max 32 cm).

Bearing error per node over all points: A: mean -1.9 deg, std 1.1 deg, RMS 2.2 deg (594 bearings, 100 % valid); B: mean +2.5 deg, std 1.3 deg, RMS 2.8 deg (596 bearings, 100 % valid); C: mean -0.2 deg, std 2.7 deg, RMS 2.7 deg (616 bearings, 100 % valid).

Error-cause analysis (accuracy.cause_analysis):

- **A:** good: 2.2 deg RMS, at the noise floor (room echo + noise); nothing to fix. RMS 2.2 deg; left after fitting rotation 1.0, position 0.6, calibration 1.0 deg.
- **B:** direction-dependent error of about ±6.2 deg: calibration (mic delays) or mic spacing in config.py - re-measure hole to hole. RMS 2.8 deg; left after fitting rotation 1.1, position 0.7, calibration 0.6 deg.
- **C:** good: 2.3 deg RMS, at the noise floor (room echo + noise); nothing to fix. RMS 2.3 deg; left after fitting rotation 2.3, position 1.5, calibration 1.0 deg.

### accuracy_20261115_232505 (15 Nov 2026 23:25) - left out: A3

Nodes (Mic1 position, heading, calibration on the fuse laptop): A (0.00, 0.00) m, 0 deg, cal [0.0, -0.813, -1.188]; B (0.90, 2.10) m, 0 deg, cal [0.0, -0.977, -0.945]; C (2.10, 0.90) m, 0 deg, cal [0.0, -1.008, -0.016]

Test settings: tile 0.3 m, 15 s per point after 3 s settling.

| Point | True (m) | Mean estimate (m) | Dist. from centre (m) | Bias (cm) | Jitter (cm) | RMSE (cm) | Median (cm) | 95 % (cm) | Tracked | Bearing err A / B / C (deg, mean ± std) |
|---|---|---|---|---|---|---|---|---|---|---|
| centre | (1.20, 0.90) | (1.24, 0.90) | 0.13 | 4 | 3 | 5 | 4 | 8 | 100 % | -1.7 ± 0.5 / +1.5 ± 0.4 / -0.6 ± 0.6 |
| BC1 | (1.80, 1.80) | (1.74, 1.82) | 1.09 | 6 | 8 | 10 | 7 | 18 | 100 % | -3.6 ± 0.9 / +1.2 ± 0.3 / +3.6 ± 1.1 |
| BC2 | (2.40, 2.40) | (2.39, 2.42) | 1.94 | 2 | 2 | 3 | 3 | 4 | 100 % | -2.1 ± 0.3 / +1.2 ± 0.2 / +0.7 ± 0.2 |
| BC3 | (3.00, 3.00) | (3.09, 3.05) | 2.78 | 10 | 3 | 11 | 10 | 14 | 100 % | -2.4 ± 0.3 / +0.5 ± 0.2 / -1.3 ± 0.3 |
| BC4 | (3.60, 3.60) | (3.65, 3.67) | 3.63 | 9 | 6 | 10 | 9 | 16 | 100 % | -2.5 ± 0.4 / +1.0 ± 0.2 / +0.1 ± 0.3 |
| AC1 | (1.50, -0.30) | (1.52, -0.25) | 1.34 | 5 | 4 | 6 | 5 | 10 | 100 % | +1.8 ± 0.4 / +7.6 ± 2.5 / -0.5 ± 0.4 |
| AC2 | (1.80, -0.90) | (1.87, -0.84) | 2.00 | 9 | 5 | 10 | 9 | 16 | 100 % | +1.4 ± 0.3 / +3.7 ± 0.6 / +0.8 ± 0.1 |
| AC3 | (2.10, -1.50) | (2.20, -1.36) | 2.67 | 17 | 6 | 18 | 17 | 24 | 100 % | +2.9 ± 0.3 / +5.5 ± 1.2 / +1.0 ± 0.5 |
| AC4 | (2.40, -2.10) | (2.65, -1.96) | 3.34 | 29 | 7 | 30 | 29 | 37 | 100 % | +4.0 ± 0.4 / +6.7 ± 0.8 / +3.8 ± 0.5 |
| AB1 | (-0.30, 1.50) | (-0.37, 1.52) | 1.49 | 8 | 4 | 8 | 8 | 11 | 100 % | +1.5 ± 0.5 / -2.7 ± 0.7 / +1.1 ± 0.6 |
| AB2 | (-0.90, 1.80) | (-1.01, 1.83) | 2.16 | 11 | 5 | 12 | 12 | 17 | 100 % | +1.3 ± 0.3 / -2.5 ± 0.4 / +2.3 ± 0.8 |
| AB3 | (-1.50, 2.10) | (-1.74, 2.23) | 2.83 | 27 | 8 | 28 | 27 | 37 | 100 % | +2.0 ± 0.5 / -2.9 ± 0.7 / +0.7 ± 1.1 |
| AB4 | (-2.10, 2.40) | (-2.80, 2.68) | 3.50 | 75 | 10 | 76 | 74 | 92 | 100 % | +4.7 ± 0.7 / -3.3 ± 0.5 / +1.8 ± 0.5 |
| A1 | (-0.60, -0.60) | (-1.21, -1.02) | 2.31 | 74 | 14 | 75 | 74 | 100 | 100 % | +0.6 ± 0.2 / -5.9 ± 0.5 / -1.7 ± 0.7 |
| A2 | (-1.20, -1.20) | (-1.73, -1.59) | 3.16 | 66 | 12 | 67 | 65 | 86 | 100 % | +0.3 ± 0.2 / -3.9 ± 0.4 / -1.0 ± 0.5 |

Overall: median 12 cm, 95 % within 80 cm, RMSE 35 cm, mean bias 24 cm, mean jitter 6 cm, tracked 100 %.

Bearing error per node over all points: A: mean +0.5 deg, std 2.5 deg, RMS 2.5 deg (1280 bearings, 100 % valid); B: mean +0.3 deg, std 3.8 deg, RMS 3.8 deg (1258 bearings, 97 % valid); C: mean +0.7 deg, std 1.7 deg, RMS 1.9 deg (1301 bearings, 99 % valid).

Error-cause analysis (accuracy.cause_analysis):

- **A:** good: 2.5 deg RMS, at the noise floor (room echo + noise); nothing to fix. RMS 2.5 deg; left after fitting rotation 2.4, position 2.3, calibration 2.0 deg.
- **B:** direction-dependent error of about ±4.8 deg: calibration (mic delays) or mic spacing in config.py - re-measure hole to hole. RMS 4.0 deg; left after fitting rotation 3.9, position 3.4, calibration 2.6 deg.
- **C:** good: 1.8 deg RMS, at the noise floor (room echo + noise); nothing to fix. RMS 1.8 deg; left after fitting rotation 1.6, position 1.6, calibration 1.6 deg.

### Range and boundary (from the second test)

Median error by distance from the centre of the node triangle, limit 30 cm, tracked ≥ 80 %:

| Direction | Boundary | Note |
|---|---|---|
| Through the B–C side | ≥ 3.6 m | limit not reached (9 cm at 3.6 m) |
| Through the A–C side | ≈ 3.3 m | 29 cm at 3.3 m |
| Through the A–B side | ≈ 2.8 m | 27 cm at 2.8 m, 74 cm at 3.5 m |
| Behind node A | < 0.9 m beyond A | 74 cm at the nearest point |

Inside the triangle: median about 4–14 cm. The source was tracked 100 % of the time at every
point, so the limit is the crossing angle of the bearing lines, not loudness. Point A3 (−1.8, −1.8)
was recorded but left out because it was outside the room.

## 4. Simulator benchmark (week 9 code, `locate.py bench --quick`)

Angular errors in degrees, position errors in metres, CPU in ms per bearing on the laptop.

| Scenario | Method | Bearing median / RMSE / 95 % | Valid | Fix median / 95 % | Track RMSE | CPU |
|---|---|---|---|---|---|---|
| static centre | GCC | 0.6 / 0.7 / 0.9 | 100 % | 0.01 / 0.01 | 0.02 | 0.19 |
| static centre | SRP | 0.6 / 0.6 / 0.8 | 100 % | 0.01 / 0.01 | 0.01 | 1.05 |
| static centre | combined | 0.6 / 0.6 / 0.8 | 100 % | 0.01 / 0.01 | 0.01 | 1.15 |
| zigzag 0.7 m/s | GCC | 0.6 / 1.0 / 2.3 | 99 % | 0.04 / 0.09 | 0.21 | 0.19 |
| zigzag 0.7 m/s | SRP | 0.6 / 1.0 / 2.3 | 99 % | 0.04 / 0.09 | 0.21 | 1.02 |
| zigzag 0.7 m/s | combined | 0.6 / 1.0 / 2.3 | 99 % | 0.04 / 0.09 | 0.21 | 1.14 |
| circle, SNR +3 dB | GCC | 0.8 / 1.5 / 3.7 | 60 % | 0.04 / 0.13 | 0.15 | 0.18 |
| circle, SNR +3 dB | SRP | 0.8 / 1.5 / 3.0 | 60 % | 0.04 / 0.14 | 0.16 | 1.01 |
| circle, SNR +3 dB | combined | 0.8 / 1.5 / 3.0 | 60 % | 0.04 / 0.14 | 0.16 | 1.12 |
| 30 % loss + node B out 5–9 s | GCC | 0.5 / 1.4 / 3.4 | 100 % | 0.04 / 0.12 | 0.14 | 0.19 |
| 30 % loss + node B out 5–9 s | SRP | 0.5 / 1.3 / 3.3 | 100 % | 0.04 / 0.12 | 0.14 | 1.04 |
| 30 % loss + node B out 5–9 s | combined | 0.5 / 1.3 / 3.3 | 100 % | 0.04 / 0.12 | 0.14 | 1.15 |

Conclusion: GCC and SRP tie with a strong signal; SRP has the smaller worst-case error at low
signal (3.0° vs 3.7° at 95 %) for about 5× the CPU.

## 5. Software tests

| Test | Result |
|---|---|
| Unit tests (week 9 and week 10) | 82 passed (75 earlier + 7 security tests) |
| Multi-process integration test, fake USB boards, unsigned | INTEGRATION OK, track (0.31, 1.51) for source (0.3, 1.5) |
| Same, with signed messages (shared key) | INTEGRATION OK |
| Forged / unsigned datagram to a fuse with a key | rejected ("bad signature" / "unsigned message rejected") |
| Dashboard from another machine without / with token | 401 / 200 |
| Cross-site or non-JSON POST to the dashboard | refused (403 / 415) |
| Firmware frames vs Python parser (week 8 host test) | byte-identical |

## 6. Wi-Fi tests (week 10)

### v1 on hardware: 16-bit audio, 128 samples per packet, 94 packets/s per board, phone hotspot (28 Nov)

All three boards found automatically (A 10.125.57.50, B .206, C .114). Signal −53 to −62 dBm.

| Run (time) | A packets/s, loss, delay median / p95 | B | C |
|---|---|---|---|
| 22:05 | 58.7, 37 %, 371 / 1299 ms | 86.3, 8 %, 22 / 496 ms | 71.5, 24 %, 33 / 987 ms |
| 22:06 | 25.0, 73 %, 1249 / 1826 ms | 10.6, 89 %, 1275 / 3009 ms | 12.7, 86 %, 1857 / 2611 ms |
| 22:09 | 4.4, 95 %, 2402 / 3065 ms | 24.2, 74 %, 996 / 1936 ms | 42.6, 55 %, 592 / 1601 ms |
| 22:18 | 22.3, 76 %, 716 / 4230 ms | 72.6, 23 %, 17 / 886 ms | 9.2, 90 %, 2141 / 5414 ms |
| 22:19 | 10.7, 89 %, 2769 / 3519 ms | 75.6, 19 %, 28 / 1043 ms | 3.8, 96 %, 5105 / 10968 ms |

When packets did flow, the clock estimate was steady (B 0.2 ms, C 0.7 ms offset spread in the
22:05 run). The huge "drift" values in those runs (± thousands of ppm) come from the growing
queue delay, not the boards' clocks.

Diagnosis: the hotspot was overloaded. Every packet crosses the air twice (board → phone →
laptop): about 560 packets/s through the phone. Delay grew to seconds, then packets were dropped.

**Hardware fault found:** board A Mic2 read level 0 in three runs (levels [439, 0, 396],
[504, 0, 477], [1117, 0, 984]) and normal in the 22:18 and 22:19 runs ([702, 743, 668],
[532, 582, 522]): a loose Mic2 connection on board A. Check its solder joints (week 9 solder test).

### v1 with fake boards (simulator, 1 % loss, 8 ms random delay)

93 packets/s, 0.8–1.1 % loss, clock offset steady to under 1 ms; one-laptop pipeline (fuse + 3
`node --wifi`): bearings within 1°, position error 2 cm; calibration over Wi-Fi recovered an
injected (0, −1, −1) offset.

### v2: 8-bit μ-law audio, 384 samples per packet, 31 packets/s per board

| Check | Result |
|---|---|
| μ-law vs 16-bit bearing accuracy (simulator, 3 positions, SNR 20 and 3 dB, normal and 10× quieter) | identical within 0.1° (e.g. median 0.94° vs 0.95°, 95 % 3.45° vs 3.42° at 3 dB) |
| Firmware μ-law encoder vs Python decoder | identical for all 65 536 sample values |
| Fake boards: link | 30.8–30.9 packets/s, 1.0–1.6 % loss (1 % injected), clock offset spread ≤ 0.4 ms |
| Fake boards: clap time sync | B −0.7 ms, C −1.8 ms after A on every clap; true sound-path differences −0.76 and −1.74 ms (sync error < 0.1 ms) |
| Fake boards: full one-laptop pipeline | bearings −0.3°, +1.0°, −0.7° off; position (1.22, 0.91) for truth (1.20, 0.90), 2 cm |
| v2 on hardware | see the next table: failed on the phone hotspot |

### v2 on hardware: phone hotspot "JeswinJphone", 28 Nov, 22:41–22:51

The first v2 build ran out of DMA memory and reboot-looped ("Error malloc dma buffer"); fixed by
small DMA buffers (12 × 128) and a mu-law queue (about 61 KB for audio instead of about 160 KB).
After that the boards started cleanly (i2s_err=0, send_fail=0, dropped=0 at start). Signal −63 to
−66 dBm.

| Time | Boards | Packets/s (want 31.25), loss, delay median / p95 / max |
|---|---|---|
| 22:41 | B | no data |
| 22:44 | A + C | A 24.9, 20 %, 12 / 101 / 260 ms; C 24.7, 21 %, 11 / 92 / 248 ms (clock spread 1.8 / 2.0 ms) |
| 22:45 | A + B + C | only B answered: 30.3, 2.9 %, 10 / 333 / 566 ms |
| 22:47 | B | 3.4, 89 %, 7483 / 11004 / 11272 ms |
| 22:48, 22:49 | B | no data (twice) |
| 22:49 | A + B + C | A 7.7, 75 %; B 2.0, 94 %; C 5.4, 83 %; delays 0.7–12 s |
| 22:50 | A + B + C | A 5.5, 82 %; B 5.9, 81 %; C no data; delays 4–13 s |

Board A's Mic2 read normally in every v2 run (769, 1019, 714).

**Conclusion.** v2 improved the best case: two boards at 20 % loss with about 10 ms delay, and
one board at 3 % loss. But within minutes the same hotspot collapsed, even for a single board
sending only 36 kB/s (89 % loss, 7–11 s delays). So the bottleneck is the phone hotspot's
handling of continuous device-to-device traffic, not the amount of data. Raw-audio streaming
through a phone hotspot is **not reliable enough** for the system. The evaluated system uses USB.
Untested alternatives are a dedicated Wi-Fi router, or GCC-PHAT on each ESP32 sending only
bearings (about 6 small messages/s).

## 7. Open items

- Wi-Fi: only worth retrying with a dedicated router (not a phone hotspot), or with on-board GCC-PHAT.
- Fix board A's intermittent Mic2.
- Node B: direction-dependent bearing error of ±5–6° in both accuracy tests. Re-measure B's mic
  spacing and calibrate with `--int-cal`.
- Firmware same-frame I2S start (week 8 fix for the per-boot offset): not verified on hardware.
