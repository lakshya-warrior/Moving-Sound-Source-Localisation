# Hardware test evidence: 2–3 November 2026

Three ESP32 nodes (A, B, C) tracked a speaker playing white noise. These are real hardware results; open **report.pdf** for the full write-up with figures and explanations.

| File | What it is |
|---|---|
| `report.pdf` | The report: setup, calibration, static tests, moving test, explanations, limitations, next steps |
| `report.html` | Same report as a web page (uses the images in `figures/`) |
| `line_test_track.csv` | Raw track log of the moving test (`locate.py fuse --log`) |
| `line_stats.json` | Statistics computed from that log |
| `config_snapshot.txt` | Node positions, settings and calibration values used |
| `figures/` | All figures (layout, static errors, moving track, time series, error distribution, offline replay) |

Key numbers:
- **Static source at (0, −1):** node errors +3.2°, −4.4° and +0.8°; position error 2–9 cm.
- **Moving source along a 1.4 m line:** median error 4–7 cm, confirmed track 99 % of the time.
- **Large errors** appear only during fast moves of the speaker. See section 5 of the report.
