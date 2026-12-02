# Distributed Acoustic Source Localization

Tracking a moving sound source with three ESP32 microphone nodes.

### Team Details
- Team Number: 37
- Team Name: Raspberry pie
- Course/Module: ESW - IoT Project 8
- Members: Lakshya Gupta, Jeswin Joyal, Naman Modi, Ashwin Mishra
- Prof: Harikumar Kandath · Mentor: Yash Mani Prakash · TA: Sai M Pujith

---

## Problem

Find the X, Y position of a moving sound source in a room using only small microphone arrays,
for example where cameras cannot be used (indoor tracking, search and rescue).

## Approach

```
3 x INMP441 mics ─I2S─> ESP32 node ─USB 1 Mbaud─> node laptop ─UDP + HMAC─> fuse laptop ─> web dashboard
     (x3 nodes)          12 kHz, 3 mics           bearing every 0.17 s          triangulation
                         sample-locked            SRP-PHAT (+ GCC, MUSIC)        + Kalman tracker
```

- **Nodes:** each node is an ESP32 with 3 INMP441 MEMS microphones in a 13.7 × 8.1 cm triangle on a
  soldered PCB, in a 3D-printed enclosure. Two I2S ports keep all 3 mics sample-locked at 12 kHz.
- **Bearing per node:** SRP-PHAT is the primary direction estimate. GCC-PHAT and MUSIC vote as
  cross-checks.
- **Calibration:** at every start-up a speaker is placed at a known angle and the per-mic sample
  offset is measured, because the I2S channels can shift by one sample on each boot.
- **Fusion:** the bearings from the three nodes are triangulated and smoothed by a Kalman tracker,
  with time sync between laptops. The live map is shown on a web dashboard.
- **Security:** every UDP message is signed (HMAC-SHA256), with replay and flood protection and a
  dashboard access token.

## Results (real hardware, indoor room)

- About 10 cm median position error inside the node triangle, with 100% of the time tracked.
- Over a wider area (session 2, 21 points, 3 walks): 12 cm median error, 95% within 80 cm.
- Moving source: walked paths are tracked live.
- 82 automated tests pass. A simulator benchmark and a node-placement study are also included.

Full measurements are in [Code/Testing_week_final/TEST_RESULTS.md](Code/Testing_week_final/TEST_RESULTS.md).

## Setup and run

The final code is in [Code/Testing_week_final](Code/Testing_week_final). Its
[README](Code/Testing_week_final/README.md) has the full guide.

Requirements:
- Python 3.14 and [uv](https://docs.astral.sh/uv/). Dependencies (numpy, matplotlib, pyserial) are
  installed by `uv run`.
- Arduino IDE with the ESP32 core 2.0.x.
- 3 nodes, each an ESP32 with 3 × INMP441.

1. Flash `Code/Testing_week_final/mic_node/mic_node.ino` on each ESP32. Set `NODE_HAS_JUMPER` as
   described in [SOLDER_TEST.md](Code/Testing_week_final/SOLDER_TEST.md).
2. Set node positions and mic geometry in `config.py`.
3. Create the shared key once with `uv run locate.py keygen`, then copy `secret.key` to every laptop.
4. Start the fuse laptop:
   ```bash
   uv run locate.py fuse --nodes A,B,C --web      # dashboard at http://localhost:8000
   ```
5. Start each node laptop, which calibrates with the speaker at known angles and then runs:
   ```bash
   uv run locate.py node --name A --port /dev/cu.usbserial-XXXX --calib 0,90,180,270 --int-cal --run --send <fuse-IP>:5005
   ```

You can try it without hardware using the simulator:
`uv run locate.py sim --traj circle --center 1.5,-1.0 --size 0.7 --secs 120 --web`

**Assumptions and limits:**
- The source must be roughly at node height (within about 1 m).
- The system must be recalibrated after every power loss.
- The reliable range is about 4–5 m.
- The evaluated system uses USB links. Wi-Fi over a phone hotspot lost too many packets (see
  `Code/Testing_week10`).

## Repository structure

| Folder | Contents |
|---|---|
| [Code/](Code) | All code. Weekly iterations; the final system is in `Code/Testing_week_final` |
| [Demos/](Demos) | Demo videos (Google Drive link), screenshots, enclosure CAD |
| [Presentation/](Presentation) | Evaluation decks. The final one is `Presentation/End_eval/ESW_end_ppt.pptx` |
| [Resources/](Resources) | References and the AI usage disclosure |

## Links

- Demo videos: https://drive.google.com/drive/folders/1unKQ7Wajbi0TuOLgaEaRL8US1xyyMP3B?usp=share_link
- References: [Resources/references.txt](Resources/references.txt)

## AI usage

AI tools were used, and this is declared in full in [Resources/README.md](Resources/README.md).
- Claude (via Claude Code) was used for code review, the dashboard, tests, documentation, and
  repository and presentation organisation.
- Gemini was also used. The chat links are in the Resources README.

All hardware work, physical measurements and design decisions were done by the team.
