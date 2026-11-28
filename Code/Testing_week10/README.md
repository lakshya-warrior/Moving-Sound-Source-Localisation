# Week 10 (test): ESP32 over Wi-Fi, one laptop, power banks

Goal: check whether the boards can send their audio over Wi-Fi, so two laptops can be replaced by
power banks and everything runs on one laptop. This is a **feasibility test**, not a finished
system: the code is week 9 plus a Wi-Fi firmware, a Wi-Fi receiver and a link checker.

## Why it should work

- **Bandwidth:** one board sends 12 kHz × 3 mics × 2 bytes = 72 kB/s (0.6 Mbit/s); three boards
  about 1.8 Mbit/s. Any 2.4 GHz router or phone hotspot handles that.
- **Time sync:** the direction of a sound needs the 3 mics of ONE board to be in step, and they
  still are (same I2S clock, unchanged). Across boards, the laptop only needs to know *when* each
  bearing was measured, to about 10–50 ms. Every packet carries its chunk number; the laptop maps
  it onto its own clock from the fastest packet seen (`protocol.SampleClock`, the same method used
  for USB). With all boards received by one laptop there is a single clock, so no laptop-to-laptop
  sync is needed any more.
- **Compute:** one bearing costs about 1 ms of laptop CPU; three nodes are under 3 % of one core.
- **Power:** an ESP32 with Wi-Fi on draws about 120–250 mA at 5 V. A 10 000 mAh power bank runs
  it for well over 10 hours.

What can go wrong: weak Wi-Fi (boards far from the router), a power bank that switches itself off
at low current, the hotspot blocking broadcast (use `--board-ip`). The per-boot Mic2/Mic3 offset is
unchanged, so each board still has to be calibrated after it powers on.

## What is here

| File | What it does |
|---|---|
| `mic_node_wifi/mic_node_wifi.ino` | Firmware: same mics and I2S as before, frames over UDP. Edit `wifi_config.h` first |
| `wifi_source.py` | Laptop side: finds the board (`HELLO A` broadcast) and receives its frames |
| `wifi_check.py` | Link test: packet rate, loss, delay jitter, clock stability, clap time-sync test |
| `locate.py node --wifi` | The normal node, reading from Wi-Fi instead of USB |
| `tools/fake_wifi_board.py` | Fake Wi-Fi board for testing without hardware |

`CHUNK` is 128 in this folder's `config.py` (one frame = one Wi-Fi packet). Week 9 boards and code
use 256, so do not mix the two folders.

## Step by step

1. **Flash.** Open `mic_node_wifi/mic_node_wifi.ino` in the Arduino IDE. In `wifi_config.h` set your
   2.4 GHz Wi-Fi name and password, and `NODE_NAME` (`"A"`, `"B"` or `"C"`, different per board).
   Keep `NODE_HAS_JUMPER` as each board needs. Upload. In the Serial Monitor (115200) it prints
   `connected, IP ..., signal -xx dBm`. Better than −70 dBm is good.
2. **Power** the boards from power banks, and put the laptop on the same Wi-Fi.
3. **Link test** (from `Testing_week10`):
   ```bash
   uv run wifi_check.py --nodes A,B,C
   ```
   You want about 94 packets/s, loss under 1–2 %, and a clock offset spread of a few ms for every
   board.
4. **Time-sync test:** no white noise; stand near the middle and clap 5–6 times, 2 s apart:
   ```bash
   uv run wifi_check.py --nodes A,B,C --clap
   ```
   Each clap prints when B and C heard it relative to A. The numbers should be a few ms (the
   sound's travel-time difference) and the **same every clap** from the same spot.
5. **Full system on one laptop:** four terminals in `Testing_week10`.
   ```bash
   uv run locate.py fuse --nodes A,B,C --web
   ```
   Then for each node (speaker at that node's 90°, 1.5–2 m, for the first 5 s):
   ```bash
   uv run locate.py node --name A --wifi --calib 90 --int-cal --secs 5 --run --send 127.0.0.1:5005
   ```
   Repeat with `--name B` and `--name C`. Open http://localhost:8000.

If a board is never found, broadcast is probably blocked: read the board's IP from the Serial
Monitor and add `--board-ip 192.168.x.y` (wifi_check takes a comma list in `--nodes` order).

## Tested so far (no hardware)

With three fake Wi-Fi boards (1 % loss, 8 ms average random delay) on this laptop:

- **Link:** 93 packets/s, 0.8–1.1 % loss; clock offset steady to under 1 ms.
- **Clap sync:** B and C relative to A were −0.7 ms and −2.3 ms on every clap; the sound
  travel-time differences are −0.8 ms and −1.7 ms.
- **Full pipeline** (fuse + 3 `node --wifi`): bearings within 1° of truth, position 2 cm off.
- **Calibration over Wi-Fi:** found the −1, −1 sample offset put into the fake board.
- **Firmware:** syntax-checked on the host (`tools/fw_host_test/run.sh`) but **not compiled for or
  run on an ESP32 yet**.
