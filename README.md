# Distributed Acoustic Source Localization

Track a moving sound source around a room using three small, low-cost microphone nodes
(ESP32 + 3 × INMP441 MEMS mics each). Every node works out the **direction** the sound comes
from; a laptop combines the three directions into an **X, Y position**, smooths it into a track,
and shows it live on a web dashboard.

![Live tracking dashboard](Presentation/End_eval/Live_tracking_dashboard.png)

**Results on real hardware (indoor room):** about **10 cm median position error** inside the
triangle formed by the nodes, with the source tracked 100 % of the time. Over a wider area
(21 points, 3 walks) the median error was 12 cm, with 95 % of points within 80 cm. Full numbers are in
[TEST_RESULTS.md](Code/Testing_week_final/TEST_RESULTS.md).

**You can run it without any hardware**: a built-in room simulator produces realistic microphone
audio and feeds it through the same code. See [Quick start](#quick-start-no-hardware).

---

## How it works

```
 3 × INMP441 mics ──I2S──► ESP32 node ──USB serial──► node laptop ──UDP (signed)──► fuse laptop ──► web dashboard
     (per node)            12 kHz, 3 channels,         direction of arrival          triangulation
                           sample-locked               (SRP-PHAT / GCC-PHAT)          + Kalman tracker
```

1. **Capture.** Each node is an ESP32 with three INMP441 microphones in a 13.7 × 8.1 cm triangle.
   Two I2S ports share one clock, so all three mics are sampled at exactly the same instants
   (12 kHz). The ESP32 streams raw audio over USB at 1 Mbaud in CRC-checked frames.
2. **Direction per node.** The sound reaches each mic at a slightly different time. From those
   tiny delays the node laptop computes the bearing to the source about 6 times a second, using
   **SRP-PHAT** (main method) with **GCC-PHAT** as a cross-check.
3. **Calibration.** At start-up a speaker is placed at known angles around the node and the
   per-mic sample offset is measured. This is needed because the I2S channels can shift by
   one sample on every boot.
4. **Fusion.** The fuse laptop receives the bearings from all nodes, syncs their clocks,
   intersects the bearing lines (triangulation) and smooths the result with a **Kalman filter**.
5. **Dashboard.** A small built-in web server shows the live map, each node's raw data, an
   algorithm comparison, a browser-driven accuracy test and a printable report.
6. **Security.** Node → fuse messages are signed with HMAC-SHA256 and protected against replay and
   flooding. Other devices can only open the dashboard with an access token. See
   [SECURITY.md](Code/Testing_week_final/SECURITY.md).

---

## Quick start (no hardware)

You need **Python 3.9+**. The easiest way is [uv](https://docs.astral.sh/uv/), which installs the
right Python version and dependencies for you.

```bash
git clone <this-repo-url>
cd <repo-folder>/Code/Testing_week_final

# simulate a source walking in a circle and open the live dashboard
uv run locate.py sim --traj circle --center 1.2,0.9 --size 0.5 --speed 0.25 --secs 300 --web
```

Open **http://localhost:8000** in a browser to see the source being tracked.

Without uv:

```bash
cd Code/Testing_week_final
python3 -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python locate.py sim --traj circle --center 1.2,0.9 --size 0.5 --speed 0.25 --secs 300 --web
```

Other things to try:

```bash
uv run locate.py sim --traj zigzag --plot        # matplotlib animation instead of the web page
uv run locate.py sim --traj circle --snr 3       # noisier conditions
uv run locate.py bench --quick                   # benchmark all methods over many scenarios
uv run --with pytest python -m pytest -q         # run the 82 automated tests
```

Trajectories: `static`, `line`, `circle`, `ellipse`, `zigzag`, `tour`. Run
`uv run locate.py sim --help` for all options (signal type, reverb, packet loss, latency, …).

---

## Running on real hardware

### What you need

| Item | Qty | Notes |
|---|---|---|
| ESP32 dev board (classic ESP32, 2 I2S ports) | 3 | one per node |
| INMP441 I2S MEMS microphone | 9 | 3 per node |
| Perfboard / PCB, wires | 3 | mic layout: Mic1 (0, 0), Mic2 (13.65, 0) cm, Mic3 (13.65, −8.1) cm |
| Laptop per node | 3 | runs the node DSP; one of them can also be the fuse laptop |
| Speaker (phone is fine) | 1 | for calibration and testing; white noise works best |
| Optional: 3D-printed enclosure | 3 | STL files in [Demos/enclosure](Demos/enclosure) |

Software: the [Arduino IDE](https://www.arduino.cc/en/software) with the **ESP32 board package
2.0.x** (the firmware uses the legacy `driver/i2s.h` API, so 3.x will not compile), and Python +
uv as above. All laptops must be on the same network.

### Wiring (same on every node)

| Mic | SCK | WS | SD | Slot |
|---|---|---|---|---|
| Mic1 | GPIO 14 | GPIO 25 | GPIO 32 | right |
| Mic2 | GPIO 14 | GPIO 25 | GPIO 32 | left |
| Mic3 | GPIO 26 | GPIO 27 | GPIO 33 | right |

Mic VDD → 3V3, GND → GND. Some boards have jumper wires 14→26 and 25→27 (set
`NODE_HAS_JUMPER 1` in the firmware); without them the clock is routed internally
(`NODE_HAS_JUMPER 0`). The [solder test sketch](Code/Testing_week_final/SOLDER_TEST.md) checks
every mic and joint and tells you which value to use.

### Steps

All commands run in `Code/Testing_week_final`.

1. **Flash the firmware.** Open `mic_node/mic_node.ino` in the Arduino IDE, set `NODE_HAS_JUMPER`,
   and upload it to each ESP32.
2. **Describe your room** in `config.py`: for each node set `pos` (x, y in metres, of Mic1),
   `heading_deg` (which way the node's +x axis points) and `mics`. The coordinate conventions are
   explained at the top of the file.
3. **Create a shared key once**, then copy `secret.key` to the same folder on every laptop:
   ```bash
   uv run locate.py keygen
   ```
4. **Start the fuse laptop:**
   ```bash
   uv run locate.py fuse --nodes A,B,C --web
   ```
   The dashboard is at http://localhost:8000. Other devices use the `?token=…` link it prints.
5. **Start each node laptop** with its ESP32 plugged in (find the port with `uv run locate.py ports`).
   Calibration asks you to play noise from a speaker 1.5–2 m away at each listed angle, then
   tracking starts:
   ```bash
   uv run locate.py node --name A --port /dev/cu.usbserial-XXXX \
       --calib 0,90,180,270 --int-cal --run --send <fuse-laptop-IP>:5005
   ```
   On Windows the port looks like `COM5`. Both sides print
   `network: signed with HMAC-SHA256, key id xxxxxxxx`, and the ids must match.

Useful extras: `uv run locate.py link-test --port …` checks the USB link without mics, and
`--diag` / `--plot` on `node` show live diagnostics. `--save rec` records WAVs that you can replay
later with `locate.py offline`. The [final code README](Code/Testing_week_final/README.md) covers
recording sessions, offline studies and the what-if simulations.

### Assumptions and limits

- The source should be roughly at the same height as the nodes (within about 1 m).
- Recalibrate after every power cycle of the ESP32s.
- Reliable range is about 4–5 m from the nodes; accuracy is best inside the node triangle.
- One source at a time. Two simultaneous speakers are studied in simulation only.
- The evaluated system uses USB links. A Wi-Fi version exists (`Code/Testing_week10`) but lost too
  many packets over a phone hotspot.

---

## Repository structure

| Path | Contents |
|---|---|
| [`Code/Testing_week_final/`](Code/Testing_week_final) | **The final system.** Start here. |
| ├ `locate.py` | Command-line entry point: `node`, `fuse`, `sim`, `bench`, `offline`, `keygen`, … |
| ├ `dsp.py`, `fusion.py` | Direction finding (GCC-PHAT, SRP-PHAT) and triangulation + Kalman tracker |
| ├ `node.py`, `protocol.py` | Serial frame parsing and the node → fuse UDP messages |
| ├ `web.py`, `dashboard/` | Web dashboard server and front end |
| ├ `sim.py`, `bench.py` | Room simulator and benchmark |
| ├ `security.py` | Message signing, replay / flood protection, dashboard token |
| ├ `accuracy.py`, `record_session.py`, `study.py`, `scenarios.py`, `layouts.py` | Accuracy tests and offline / what-if studies |
| ├ `mic_node/` | ESP32 firmware |
| ├ `tests/`, `tools/` | Automated tests, fake boards and firmware host tests |
| └ `runs/`, `scenarios/`, `layouts/` | Saved test results and plots |
| [`Code/Testing_week*/`](Code) | Earlier weekly iterations, kept to show how the project developed |
| [`Demos/`](Demos) | Screenshots, early recordings and the 3D-printable enclosure |
| [`Presentation/`](Presentation) | Evaluation slide decks |
| [`Resources/`](Resources) | References and the AI usage disclosure |

Demo videos: [Google Drive](https://drive.google.com/drive/folders/1unKQ7Wajbi0TuOLgaEaRL8US1xyyMP3B?usp=share_link)

---

## Team

Built as **Team 37 "Raspberry pie"** for the Embedded Systems Workshop (ESW, IoT project 8) by
Lakshya Gupta, Jeswin Joyal, Naman Modi and Ashwin Mishra.
Professor: Harikumar Kandath · Mentor: Yash Mani Prakash · TA: Sai M Pujith.

## References and AI usage

The papers, datasheets and libraries used are listed in
[Resources/references.txt](Resources/references.txt). AI tools (Claude via Claude Code, and Gemini)
were used for code review, the dashboard, tests and documentation. This is declared in full in
[Resources/README.md](Resources/README.md). All hardware work, physical measurements and design
decisions were done by the team.

## License

Released under the [MIT License](LICENSE).
