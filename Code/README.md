# Code

**The final system is in [`Testing_week_final/`](Testing_week_final).** Its
[README](Testing_week_final/README.md) is the full setup and usage guide, and the
[top-level README](../README.md) has a quick start.

The other folders are the weekly iterations that led to it. They are kept to show how the project
developed, and each one is self-contained.

| Folder | What it is |
|---|---|
| `Testing_week_final/` | Final system: ESP32 firmware (`mic_node/`), node + fuse code, web dashboard, simulator, tests, results (`TEST_RESULTS.md`), security (`SECURITY.md`), PCB solder test (`SOLDER_TEST.md`) |
| `Testing_week10/` | Experiment: ESP32 streaming over Wi-Fi with μ-law audio. Not used in the final system because a phone hotspot lost too many packets; see its `TEST_RESULTS.md` |
| `Testing_week9_algos/` | Week 9 variant that adds the MUSIC direction-finding algorithm |
| `Testing_week9/` | Week 9 snapshot the final code was copied from |
| `Testing_week8/` | First web dashboard and browser accuracy test |
| `Testing_week7/` | Continuous streaming firmware, SRP-PHAT, Kalman tracker, simulator and first test suite |
| `Testing_week6/` | Relay / tracking prototypes (USB and Wi-Fi) |
| `Testing_week4/`, `Testing_week5/` | First 2- and 3-mic ESP32 sketches, data capture and calibration |
| `Testing_week0/`, `Testing_week2/` | Early TDOA and GCC-PHAT experiments between laptops |
| `firmware/` | Early ESP32 / I2S microphone firmware (`4mic_i2squad`) |
| `misc/` | Standalone helper scripts (mic test, serial data collector) |

Enclosure CAD models and generators are in [`Demos/enclosure/`](../Demos/enclosure).

Raw multi-minute recordings (WAV/CSV) are mostly not in git because of their size; a few sample
recordings are in `Testing_week_final/runs/`.
