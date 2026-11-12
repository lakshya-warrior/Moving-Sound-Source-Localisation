# Week 8: web dashboard and a fix for the boot-dependent Mic3 offset

This folder is the week 7 system (same commands, same files) plus two things.

## 1. Web dashboard

Add `--web` to the fuse host and open the printed address in a browser. Any laptop on the same
network can open it too. No extra packages and no internet are needed.

```bash
uv run locate.py fuse --nodes A,B,C --web                 # live, http://localhost:8000
uv run locate.py fuse --nodes A,B,C --web 8080 --truth 0.6,-1.0 --log run1.csv
uv run locate.py sim --traj circle --center 1.3,-0.9 --size 0.6 --speed 0.4 --secs 120 --web   # no hardware
uv run locate.py offline --files rec_A_all.wav,rec_B_all.wav,rec_C_all.wav --web
```

The nodes are started exactly as in week 7 (`locate.py node --name A --port ... --send HOST:5005`).
`--web` and `--plot` can be used together.

What the page shows:

| Part | Content |
|---|---|
| Top row | Track state, position, 1σ uncertainty, speed and heading, how many nodes hear the source, error against `--truth` (or the latest snapshot fix) |
| Room map | Room outline, nodes, each node's bearing ray with its ±2σ wedge, snapshot fixes, the track with its 2σ ellipse, velocity arrow and fading trail, the true position when known. Hover for coordinates and the distance and bearing from every node |
| Node cards | Bearing ± sigma, signal above the noise floor, level, audio frames/s, lost chunks, clock sync, message rate, share of valid bearings, used/gated counts, estimator, and the reason when a node gives no bearing |
| Charts (last 60 s) | x, y, speed, uncertainty, error vs truth, bearing per node, signal per node. Hover for values |
| Events | Track started / deleted / re-initialised |
| Calibration and settings | The channel delays in use per node with their date, node positions, and the main settings from `config.py` |
| Download CSV | The whole session (10 rows per second): track, fix, truth, error, per-node bearing, sigma and signal |

Files: `web.py` (HTTP server, standard library only) and `dashboard/index.html` (the page; edit it and
reload the browser, no restart needed). Endpoints: `/api/state`, `/api/config`, `/api/series`,
`/api/history.csv`.

## 2. Why results were sometimes good and sometimes bad

The Mic3 channel delay is not a constant of the board. `calib.json` in git shows it for all three
nodes: Mic3 measured −0.99 samples on one day and −0.02 on another (node B), −0.98 / −0.06 (node C),
−1.03 / −0.32 / −0.99 (node A). The values are whole samples plus measurement noise, and which one
you get is decided when the ESP32 boots:

- `i2s_driver_install()` starts a port immediately. The master (Mic1, Mic2) was already capturing
  while its clock pins were still being routed to the slave (Mic3), so the slave started 0 or 1
  frame later depending on timing.
- One sample at 12 kHz is 2.9 cm of sound path. Mic2–Mic3 are 6.3 cm apart, so a 1-sample error
  moves the bearing by 10–25°.
- Most ESP32 dev boards reboot when a program opens their serial port (the DTR/RTS auto-reset
  circuit), so the offset measured by `--calib` was often not the offset of the run that followed.
- The recordings cannot reveal it: several offset candidates give the same coherence, so the
  wrong one still produces a confident bearing.

Two changes address it:

| Change | Where | Needs |
|---|---|---|
| The serial port is opened without resetting the board (DTR/RTS held low), and the node prints `WARNING: the board has just REBOOTED` if a reset happened anyway | `node.py` (also applied to `Testing_week7`) | Nothing. With the old firmware a calibration now stays valid until the board loses power or is reset by hand |
| Both I2S ports are stopped after pin setup and restarted slave first, master last, so they capture from the same first frame on every boot. `#INFO` reports `i2s_sync=1` | `mic_node/mic_node.ino` (this folder only) | Re-flash, then calibrate once. **Not yet tested on the boards** (it compiles against the host stubs only) |

After flashing the week 8 firmware, check that it worked: run `--calib 0,90,180,270 --dry-run`,
press the EN button, run it again, and repeat a few times. The printed `cal` should be the same
every time. If it still changes, keep using the week 7 firmware with the no-reset serial open.

`BAUD` in the week 8 sketch is 1000000, the same as `config.py` and the boards in the lab (the week 7
sketch in git still says 921600, which does not match `config.py`).

---

The rest of this document is the week 7 README; everything in it still applies.

# Week 7: real-time moving-source tracking (SRP-PHAT + multi-node EKF)

Three laptops, each with an ESP32 and 3 × INMP441 microphones, track a moving sound source in
the room. Each laptop estimates a **bearing** continuously (about 12 per second). One laptop fuses
the bearings into a **position + velocity track** and shows it live.

```
 ESP32 (mic_node.ino)  --USB serial, CRC frames, 12 kHz x 3 ch-->  laptop: locate.py node --name A
   reads both I2S ports in lock-step, never blocks                   rolling sub-frames, GCC-PHAT +
                                                                      SRP-PHAT, sample-clock timestamps
                                                       UDP JSON bearings (+ clock-sync pings)
                                                                      |
 laptop 2: locate.py node --name B  ----------------------------------+--> locate.py fuse --plot
 laptop 3: locate.py node --name C  ----------------------------------+    robust triangulation,
                                                                           CV-EKF tracker, live map
```

## Files (everything goes in `Testing_week7/`)

| File | Runs on | What it does |
|---|---|---|
| `mic_node/mic_node.ino` | every ESP32 (same sketch; only `NODE_HAS_JUMPER` differs) | Continuous streaming firmware, protocol v2 |
| `locate.py` | every laptop | The command-line program: `node`, `fuse`, `sim`, `bench`, `offline`, `link-test`, `ports` |
| `config.py` | every laptop (keep it **identical** on all three) | All settings: geometry, sample rate, thresholds |
| `protocol.py` | every laptop | Serial frame parser (CRC, resync), sequence/gap tracking, sample clock, clock sync, message validation |
| `dsp.py` | every laptop | GCC-PHAT, SRP-PHAT, combined estimator, streaming analysis, calibration |
| `node.py` | node laptops | Serial reader thread, replay, UDP client, WAV recorder, processing |
| `fusion.py` | fuse laptop | Time-ordered fusion, robust triangulation, EKF tracker |
| `viz.py` | any laptop using `--plot` | Live room map and node diagnostics |
| `sim.py`, `bench.py` | anywhere | Moving-source simulator and benchmark matrix |
| `tests/` | anywhere | 72 pytest tests |
| `tools/fake_board.py`, `tools/integration_test.py` | macOS/Linux | Software ESP32s on pseudo-terminals, for a full multi-process test without hardware |
| `tools/fw_host_test/run.sh` | macOS/Linux | Host-side check of the firmware's frame format |
| `results/bench_simulation.txt` | – | The benchmark output quoted below |
| `calib.json` | created by `--calib` | Per-node channel delays; overrides `cal` in `config.py` |

---

## 1. What changed compared to week 5, and why

| Week 5 | Problem | Week 7 |
|---|---|---|
| `'R'` records 5 s, the host waits for an 8 s `PERIOD` slot | A moving source is reported every 8 s; the source moves meters between reports | The board streams continuously. Bearings come from overlapping 0.3 s windows, updated every 85 ms |
| 16 kHz at 1,000,000 baud | Continuous streaming needs 98 % of the UART capacity, so data is lost (measured week-6 behaviour) | **12 kHz at 921,600 baud = 79 % load**. Works on every USB-UART. The 300–4000 Hz analysis band fits inside 6 kHz, so no accuracy is lost (see §4). 16 kHz is possible at 2 Mbaud. The sketch refuses to compile any combination above 85 % load |
| Frame has no CRC; the trailer is not checked; lost chunks are replaced with zeros and analysed anyway | Corrupted or missing audio silently becomes wrong delays | Every 256-sample chunk is framed with version, channel count, length, rate, sequence number, drop counter, timestamp and CRC-16. The parser resynchronises after corruption. Gaps keep the timeline exact and mark the affected sub-frames invalid, so they are never analysed |
| Calibration via `np.roll`, integer samples only | `roll` wraps the end of the recording to the start. A 0.4-sample error is already ~12° on the 5.4 cm short side (see bench) | Fractional delays applied as a frequency-domain phase. Multi-angle calibration reports whether the geometry is wrong |
| Rays start at `pos` (Mic1) | The plane-wave direction is measured from the **array centre**: up to ~4° ray-origin error at 1.5 m | Rays start at the array centre (`fusion.node_origin`) |
| Fusion waits up to 3 s per slot, needs NTP | High latency; mixes bearings from different moments | Each bearing carries its capture time in the fuse host's clock (built-in clock sync, no NTP). The EKF applies bearings one at a time at their own timestamps. Late UDP packets are re-ordered exactly |
| Triangulation weight 1/σ² | Ignores range: a far node's ray was over-trusted | Weights 1/(σ·range)², robust outlier handling, crossing-angle, behind-node, covariance and room checks |
| `keep = rms > 0.5*max` | Drops valid quieter frames of a moving source | Absolute `MIN_RMS` gate. Validity comes from coherence/consistency tests |

All week-5 features are kept: the `L` level command, `--diag`, wiring/permutation test, `--calib`,
WAV saving (now continuous, plus mono copies), `--replay`, and `sim`.

---

## 2. How it works

### 2.1 SRP-PHAT on this 3-mic triangle
The mics form a thin triangle, for example node A at (0, 0), (0.14, 0) and (0.14, −0.054) m.
For a far-field source in direction **u**, mic *k* hears the sound at `t_k = t0 − u·p_k / c`.
Each pair (i, j) therefore has `τ_ij(θ) = −u(θ)·(p_i − p_j)/c`. This sign convention is checked by
`tests/test_dsp.py::test_delay_sign_convention`, because nothing was assumed from week 5.

Every sub-frame (1024 samples, Hann window, 50 % overlap) is FFT'd once per channel. The calibration
phase is removed and the 300–4000 Hz band is kept. The pair cross-spectra `S_ij = X_i X_j*` of the
last 0.3 s are averaged (Welch).
- **PHAT:** `G_ij = S_ij / |S_ij|` (whitening, robust to reverberation and spectral colour).
- **Coherence weighting:** each frequency bin is weighted by `γ²/(1−γ²)`, where γ² is the
  inter-mic coherence over the averaged sub-frames. This is the ML (Hannan-Thomson) weight: bins that
  hold only noise, or only the wrong partials of a tonal sound, carry no weight. It turns off
  automatically when fewer than 3 sub-frames are active.
- **SRP:** `P(θ) = Σ_pairs Σ_f Re{G_ij(f) · exp(+jω τ_ij(θ))} / normaliser`, on a 1° grid
  (360 × 3 × ~290 complex multiply-adds, as one precomputed matrix-vector product), refined with a
  parabolic fit. `P = 1` means all pairs are perfectly coherent at θ. The peak value ("coherence")
  and the best side lobe more than 25° away are the confidence measures.
- **GCC-PHAT baseline:** the same `G_ij`. The peak lag of each pair (1/16-sample interpolation,
  limited to the physical range + 1 sample) goes into a least-squares plane-wave fit. `|u|` and the
  fit residual measure consistency.
- **Uncertainty σ:** every active sub-frame also gets its own single-frame bearing. Their circular
  spread, divided by √(n/2) (half-overlapping frames), gives σ. σ is inflated when coherence is
  low, and floored at `SIGMA_FLOOR_DEG`.

Spatial aliasing starts near c/(2·0.15 m) ≈ 1.1 kHz. PHAT summed over a broad band tolerates this.
A pure tone stays ambiguous, and the system rejects it (low coherence / large spread) rather than
reporting a wrong angle.

### 2.2 The combined estimator (`--method combined`, the default)
GCC and SRP are computed from the **same cross-spectra**, so their errors are strongly correlated.
Averaging them does not cancel errors; it only mixes in GCC's extra noise (measured: it made low-SNR
tracking worse). The rules are therefore:
1. Both valid and agree within `max(3·√(σg²+σs²), 6°)`: output SRP's bearing and σ.
2. Both valid but disagree: SRP is the joint maximum over all pairs, while GCC picks each pair's peak
   separately and fails first. Keep SRP only if it is clearly peaked (coherence ≥ 2 ×
   `SRP_MIN_COHERENCE`), and widen σ to |Δ|/3. Otherwise reject.
3. Only SRP valid: SRP.
4. Only GCC valid: accept GCC (σ × 1.5) only if the weaker SRP peak still points the same way.
5. Otherwise: no bearing. The node still sends an "invalid" heartbeat with the reason.

### 2.3 Continuous streaming
- **Firmware:** `reader_task` on core 0 reads I2S0 (Mic1+Mic2) and I2S1 (Mic3) in lock-step, forever.
  Each 256-sample chunk goes into a 24-chunk (0.5 s) queue. `loop()` on core 1 is the only code that
  writes to Serial. It frames and sends chunks and answers commands, so text replies can never land
  inside a binary frame. If USB stalls, the queue fills and chunks are dropped and counted, but the
  sequence number still advances. Acquisition never stops, and the host knows exactly which samples
  are missing. If I2S stops delivering for 3 s, the board restarts itself.
- **Host:** a serial thread parses and validates frames and pushes them into a queue. If processing
  falls behind, the result is a gap, never a stall. The processing thread maps
  `sample_index = seq × 256` to host time using the *lower envelope* of frame arrival times, since USB
  latency only ever adds delay (≈ ms accuracy). It feeds the rolling buffer and emits a bearing
  every `UPDATE_S`. FFT tables are precomputed and each sub-frame is FFT'd exactly once.
  Measured cost: **0.2–0.3 ms per update** on this Mac (≈ 0.3 % of one core).

### 2.4 Synchronising and fusing the nodes
- **Clock sync (no NTP needed):** each node pings the fuse host every second (5 times per second at
  start). The NTP-style offset with the smallest round-trip time wins; its error is at most RTT/2,
  typically 1–10 ms on Wi-Fi. A bearing's timestamp is the energy-weighted centre of its active
  sub-frames, converted to the fuse clock. If a node is not synced yet, fusion falls back to
  "arrival time − reported age" and shows a warning.
- **Time order:** bearings are applied in timestamp order. A bearing that arrives late (another node
  had more latency) triggers a rollback: the tracker returns to its saved state and the last 0.8 s
  is re-applied in the right order. Nothing is dropped and nothing is mis-ordered (tested).
  Measurements older than `STALE_S` are rejected.
- **Snapshot fix** (shown as an ×, used to start and recover the track): the newest bearing of each
  node, only if all are within `SYNC_TOL_S`. Weighted least squares on perpendicular ray distances,
  weight 1/(σ·r)², iterated. It is rejected if the rays cross at less than 12°, the point lies behind
  a node, the 1σ error exceeds 0.5 m, or the point is outside the room.
  **With 3 nodes there is only one redundant bearing.** An inconsistency can be *detected* (χ² test)
  but, mathematically, not *attributed* to a node. The track's prediction is used to decide which node
  is wrong; without a track the fix is refused rather than guessed. With 4 or more nodes,
  studentised deleted residuals identify the outlier.
- **Tracker:** a constant-velocity EKF on `[x, y, vx, vy]`, updated **with each bearing
  individually**. One node's bearing still corrects the position across its ray when the others are
  silent. Measurement noise is the node's σ. χ² gating (≈3σ) rejects reflections. An innovation-based
  manoeuvre detector raises the process noise during sudden turns, and speed is clamped to 3 m/s.
  Track states:
  - `tentative`: started from a fix, shown grey.
  - `confirmed`: after 4 accepted bearings.
  - `coasting`: no accepted bearing for 0.6 s; shown yellow with a dashed ellipse.
  - Deleted after 3 s of silence, if the 1σ error exceeds 1.2 m, or if the track leaves the room.
  - Re-initialised from a fresh fix if 8 bearings in a row are rejected.
  The display shows the track predicted to *now*, which hides the ≈0.2 s measurement latency.

### 2.5 Live views
- **`fuse --plot`:**
  - Room rectangle, nodes (with mic triangles and heading arrows).
  - Bearing rays with ±2σ wedges, fading with age and dotted when stale.
  - The snapshot fix (×; green with 3 nodes, olive with 2).
  - The track with its 2σ ellipse and a velocity arrow (1 s of motion).
  - A fading trail (`--trail` seconds).
  - A status banner: state, position, ±σ, speed, heading.
  - A per-node panel: OK / no source / SILENT / NO DATA, update rate, measurement age, valid/gated
    counts, level, lost chunks, clock-sync error, clipping and sync warnings, plus recent events.
- **`node --plot`:**
  - Array geometry with the output, SRP and GCC arrows.
  - The SRP-PHAT polar curve.
  - The three GCC-PHAT curves with the physical lag range and the predicted lag.
  - Per-mic levels for the last 6 s with `MIN_RMS`.
  - A 20 s bearing history for all three methods.
  - Link statistics.

Plotting runs in the main thread at 6–12 fps from copied snapshots. Acquisition, networking and
fusion run in their own threads and never wait for drawing (draw time ≈ 30–50 ms per frame).

---

## 3. Setup and running on the three laptops

### 3.1 Install (every laptop)
Python 3.9+ on macOS, Linux or Windows.

With [uv](https://docs.astral.sh/uv/) (it reads the dependency header in `locate.py` itself):
```bash
cd Testing_week7
```
```bash
uv run locate.py ports
```
Or with pip:
```bash
python3 -m pip install -r requirements.txt
```
(With pip, use `python3 locate.py ...` wherever this README says `uv run locate.py ...`.)

Serial-port notes:
- **macOS:** ports appear as `/dev/cu.usbserial-*`, `/dev/cu.SLAB_USBtoUART` or `/dev/cu.wchusbserial*`.
  Install the CP210x or CH340 driver if nothing shows up.
- **Linux:** `/dev/ttyUSB0` or `/dev/ttyACM0`. Add yourself to the `dialout` group once, then log
  out and in:
  ```bash
  sudo usermod -aG dialout $USER
  ```
- **Windows:** `COM5` and so on (Device Manager → Ports).

### 3.2 Flash the ESP32s (once per board)
1. Arduino IDE → Boards Manager → **esp32 by Espressif, version 2.0.x** (2.0.17 recommended; the
   sketch uses the legacy `driver/i2s.h`, as week 5 did).
2. Open `mic_node/mic_node.ino`. Set `NODE_HAS_JUMPER` to 1 on boards with the 14→26 and 25→27
   wires, and 0 on boards without them. Pins are unchanged from week 5.
3. Board "ESP32 Dev Module", then Upload. Close the Serial Monitor afterwards; only one program can
   own the port.
4. Check the link. The firmware streams a known test pattern, so this needs no mics:
   ```bash
   uv run locate.py link-test --port /dev/cu.usbserial-110
   ```
   It must print `LINK OK` (≈46.9 frames/s, 0 CRC errors, 0 gaps). If it doesn't, see §6.

### 3.3 Measure the room and edit `config.py` (same file on all three laptops)
- Pick a room origin and axes (x right, y forward, angles counter-clockwise from +x).
- For every node, set `pos` (world metres of Mic1's position, the node frame origin) and
  `heading_deg` (rotation of the node's +x axis), and check `mics`. Measure to about 1 cm and 1°.
  At 3 m, a 2° heading error is a 10 cm position error.
- Set `ROOM` to the room's rectangle. It sets the plot limits and rejects impossible fixes.

### 3.4 Network
- All laptops on the same network. Campus Wi-Fi often blocks laptop-to-laptop traffic (client
  isolation); a phone hotspot or a small router works.
- On the **fuse laptop**, find its IP address:
  - macOS: `ipconfig getifaddr en0`
  - Linux: `hostname -I`
  - Windows: `ipconfig`
- Allow UDP port 5005 through its firewall (macOS asks "accept incoming connections" for Python:
  click Allow).
- Disable sleep and Wi-Fi power saving on all laptops.

### 3.5 First-time bring-up (per node)
```bash
uv run locate.py node --name A --port /dev/cu.usbserial-110 --plot --diag
```
Check:
- All three mic levels rise together when you clap. No `DEAD`, no clipping.
- The GCC peaks sit inside the grey physical range.
- The idle `levels rms` value (set `MIN_RMS` ≈ 2× it).

Calibrate the channel delays. Play broadband sound (noise, speech, claps; **not** a pure tone)
1–2 m away at each node-local angle when prompted:
```bash
uv run locate.py node --name A --port /dev/cu.usbserial-110 --calib 0,90,180,270 --diag
```
- This writes `calib.json` (fractional delays). Use `--int-cal` to round, `--dry-run` to only look.
- `--diag` adds the week-5 wiring test (all channel permutations, mirroring).
- A spread above 0.15 samples across angles means the mic coordinates are wrong, not the timing.
- **Re-calibrate after re-flashing, power-cycling or resetting a board.** The I2S0/I2S1 alignment
  is fixed at boot and changes by one sample between boots (the `calib.json` history shows Mic3
  flipping between 0 and −1), which shifts bearings by 10–25°. The node now opens the serial port
  without resetting the board, so a calibration stays valid while the board keeps its power, and
  it prints a `WARNING: the board has just REBOOTED` line when a reset happened anyway.
  `--diag` sometimes catches a wrong offset ("Mic3 looks offset by k samples") but not always.
- `calib.json` must be on the laptop that runs that node (each node applies its own calibration).

### 3.6 Every session: start the system

**Laptop 1 (fuse host, also node A).** Terminal 1:
```bash
uv run locate.py fuse --nodes A,B,C --plot --log run1.csv
```
Terminal 2:
```bash
uv run locate.py node --name A --port /dev/cu.usbserial-110 --send 127.0.0.1:5005
```

**Laptop 2** (replace 192.168.1.20 with laptop 1's IP):
```bash
uv run locate.py node --name B --port /dev/cu.usbserial-110 --send 192.168.1.20:5005
```

**Laptop 3:**
```bash
uv run locate.py node --name C --port COM5 --send 192.168.1.20:5005
```

The start order does not matter. Nodes retry, re-open unplugged ports, re-send the stream command
after a board reset, and sync their clocks as soon as the fuse host answers. A healthy node prints
lines like
`[A] bearing 81.6 deg world (81.6 local) ±1.5 via srp+gcc`. With `--diag` it also shows
`net ... clock offset +0.0012s ±2.1ms`. Stop everything with Ctrl-C; ports, sockets and windows are
released and files are closed.

Useful options:
- `--method gcc|srp|combined`: compare the estimators live.
- `--save rec`: continuous WAV + JSON per node.
- `--plot` on a node: diagnostics.
- `fuse --truth 0.6,1.8`: prints the position error for a source at a known point.

### 3.7 Testing on the hardware (suggested protocol)
1. **Static accuracy.** Speaker playing pink noise at 4–5 marked points:
   ```bash
   uv run locate.py fuse --nodes A,B,C --truth 0.6,1.8 --log static_06_18.csv
   ```
2. **Moving paths.** Walk the speaker along a taped line, circle or ellipse at a steady pace. Record
   on all nodes (`--save rec`) and log the track (`--log`). Compare against the tape positions.
3. **Compare methods offline on identical audio:**
   ```bash
   uv run locate.py offline --files rec_A_..._all.wav,rec_B_..._all.wav,rec_C_..._all.wav --method srp --plot
   ```
   Run it again with `--method gcc` and `--method combined`. The JSON sidecars carry each
   recording's start time in the fuse clock, so the three files are aligned automatically.

---

## 4. Validation results

### What was run here (macOS, Python 3.9, numpy 2.0)

| Check | Command | Result |
|---|---|---|
| Unit + end-to-end tests (fixed seeds) | `uv run --with-requirements requirements.txt pytest -q tests` | **72 passed** |
| Firmware syntax (both jumper variants) + wire format | `tools/fw_host_test/run.sh` | OK. The sketch's real frame/CRC code, built on the host, produces frames **byte-identical** to `protocol.encode_frame`. 16 kHz @ 1 Mbaud is correctly refused at compile time |
| Full multi-process system, simulated boards | `python tools/integration_test.py --secs 20 --traj circle` | 3 boards + 3 node processes + fuse, over real pseudo-serial ports and UDP with clock sync. 46.9 frames/s per node, 0 CRC errors, 0 gaps, sync error ±0.1 ms. **Real-time track error median 0.035 m, 95 % 0.076 m** |
| Same with link faults | `... --traj zigzag --speed 0.7 --drop-every 17 --corrupt-every 23` | ≈10 % of chunks lost or corrupted, all detected. Median 0.051 m, 95 % 0.256 m (turns) |
| Link test against a simulated board | `locate.py link-test --port <pty>` | `LINK OK`, 187/187 pattern frames correct |
| Record → offline fusion | `integration_test.py --save DIR`, then `locate.py offline` | Offline track error median 0.027 m (static source) |
| Replay / calibration from a recording | `node --replay ... [--calib 82 --yes]` | Bearings match the live run. Calibration recovered ≈0 offsets (≤0.06 sample) |
| Benchmark matrix | `uv run locate.py bench` | `results/bench_simulation.txt` (60 runs, ~1 min) |

**These numbers are simulation results**, not hardware measurements. The simulator uses spherical
propagation, wall reflections (image sources), 1/r attenuation, independent mic noise, network
latency, loss and clock errors. It does **not** model mic-position or heading errors, speaker
directivity, non-white room noise, real reverberation tails, or the source's height above the
mics. Expect hardware errors to be several times larger, dominated by geometry and calibration.

### Benchmark (simulation, 3 nodes, SNR 20 dB at 1 m unless stated; full table in `results/`)
Track error is the *real-time* error (prediction to "now" vs. true position). Angle error is per node bearing.

| Scenario | Method | Bearing median / p95 (°) | Track RMSE / median / p95 (m) | Track coverage |
|---|---|---|---|---|
| static centre | gcc / srp / combined | 0.6/0.9 · 0.6/0.9 · 0.6/0.9 | 0.04/0.03/0.06 · 0.03/0.03/0.05 · 0.03/0.03/0.05 | 100 % |
| zigzag 0.7 m/s (sharp turns) | gcc / srp / combined | 0.6/1.4 · 0.6/1.3 · 0.6/1.3 | 0.10/0.05/0.24 (all) | 100 % |
| tour of the room 0.6 m/s | gcc / srp / combined | 0.8/2.2 · 0.7/2.4 · 0.7/2.4 | 0.11 · 0.12 · 0.12 (p95 0.26–0.28) | 100 % |
| circle, SNR **+3 dB** | gcc / srp / combined | 0.7/1.9 · 0.8/1.8 · 0.8/1.8 | **0.33** · **0.20** · **0.20** (p95 0.64 / 0.40 / 0.40) | 84 % |
| speech bursts 8 dB | gcc / srp / combined | 0.6/**2.7** · 0.7/**1.6** · 0.7/1.6 | 0.21 (all), median 0.14 / 0.09 / 0.09 | 100 % |
| harmonic voice-like | gcc / srp / combined | 0.9/3.0 · 1.0/2.4 · 1.0/2.4 | 0.12 · 0.09 · 0.09 | 100 % |
| strong reverb (β = 0.75, 2nd order) | gcc / srp / combined | 0.7/2.3 · 0.7/2.0 · 0.7/2.0 | 0.10 · 0.07 · 0.07 | 100 % |
| channel cal error 0.4 sample | gcc / srp / combined | **11.7**/22 · 2.7/22 · 2.7/22 | 0.96 · 0.69 · **0.58** (p95 1.64 / 1.44 / **0.94**) | 100 % |
| I2S offset 1–2 smp, **uncalibrated** | gcc / srp / combined | 21.5 · 6.3 · 6.3 | – · 0.61 · 0.62 | 0 / 80 / 80 % |
| I2S offset, calibrated | all | 0.4–0.5 / 1.2–1.3 | 0.05 | 100 % |
| 30 % message loss + node B out 4 s | combined | 0.6/1.3 | 0.10/0.06/0.20 | 100 % |
| clock error 30 ms + 150 ms latency | combined | 0.5/1.3 | 0.08/0.07/0.13 | 100 % |
| only nodes A, B | combined | 0.4/1.4 | 0.10/0.05/0.19 | 100 % |
| A, B with source near the A–B line | gcc / srp / combined | – | 0.08 · 0.08 · 0.08 | 100 / 74 / 74 % (no fix where rays are parallel) |
| circle, SNR −3 dB | all | – | no track (correctly refused) | 0 % |

Other measured figures: 11.7 bearings/s per node; measurement age at the fuse host ≈ 0.20 s
(mostly half of the 0.3 s window); 0.2–0.3 ms CPU per update. Reported 2σ intervals contained
≥ 98 % of errors in all calibrated scenarios, so σ is conservative in simulation.

**What the comparison shows (honestly):**
- With clean, broadband sound all three methods are equally good (0.4–0.8° median). SRP-PHAT does
  not improve these cases.
- SRP-PHAT is clearly better where it matters for real rooms: low SNR (track RMSE 0.20 vs 0.33 m),
  speech (p95 bearing 1.6° vs 2.7°), harmonic sounds, reverberation (0.07 vs 0.10 m), the endfire
  direction of the long baseline, and calibration errors (median bearing 2.7° vs 11.7°).
- *Combined* equals SRP everywhere and is better than both when calibration is imperfect
  (p95 0.94 m vs 1.44 m), because GCC disagreement makes its σ honest. An earlier version averaged
  GCC and SRP and was **worse** at low SNR. That is why it now uses SRP as the primary estimate
  (§2.2).
- The biggest accuracy risk is calibration of the short (5.4–6.3 cm) side. Calibrate every session.

### Still needs the physical hardware
- Compiling and flashing for the ESP32 (only a host-side syntax and wire-format check was possible
  here).
- Real throughput and drop rate of your USB-UART at 921,600 baud (`link-test`).
- Whether the I2S0/I2S1 offset changes per boot on your boards.
- Real mic levels, `MIN_RMS`, clipping, reverberation.
- Real bearing/position accuracy and Wi-Fi clock-sync error.
- Tuning `ACCEL_STD` to your walking speed.

---

## 5. Configuration guide (`config.py`)

| Parameter | Default | Meaning / when to change |
|---|---|---|
| `FS`, `BAUD` | 12000, 921600 | Must match `SAMPLE_RATE`/`BAUD` in the sketch (the node warns on mismatch). For 16 kHz use 2,000,000 baud (CH340/CP2102N only; run `link-test`). Re-calibrate after changing |
| `CHUNK` | 256 | Samples per serial frame (sketch constant too) |
| `TEMP_C` | 22 | Speed of sound (0.17 %/°C) |
| `FRAME`, `FRAME_HOP` | 1024, 512 | FFT sub-frame (85 ms) and hop |
| `WINDOW_S` | 0.30 | Analysis window. Longer = steadier and works at lower SNR, but more lag (0.25–0.6 tested: 0.6 adds 0.1 s lag and raises zig-zag p95 from 0.22 to 0.33 m) |
| `UPDATE_S` | 0.085 | Bearing update period (rounded to whole hops) |
| `FMIN`, `FMAX` | 300, 4000 Hz | Analysis band. Raise `FMIN` if there is low-frequency hum. Lower `FMAX` (e.g. 2500) for tonal or musical sources to reduce aliasing |
| `METHOD` | combined | Default estimator (`--method` overrides) |
| `WEIGHTING` | coherence | `phat` = plain PHAT (for comparison) |
| `SRP_GRID_DEG` | 1.0 | SRP search grid. Parabolic refinement gives sub-grid accuracy; 2° halves the CPU |
| `GCC_INTERP` | 16 | GCC lag resolution 1/16 sample |
| `MIN_RMS` | 20 | Activity floor (int16 rms). Set ≈ 2× the idle level that `--diag` prints |
| `SRP_MIN_COHERENCE`, `SRP_MIN_PEAK_RATIO` | 0.12, 1.05 | SRP confidence thresholds. Raise them if you see confident wrong bearings in an echoey room |
| `GCC_MAX_RESID` | 0.6 smp | GCC pair-consistency limit |
| `SIGMA_FLOOR_DEG`, `SIGMA_MAX_DEG` | 1.5, 25 | Smallest σ reported, and the largest σ still sent as valid. Raise the floor to ≈ your real geometry error (2–3°) once you have measured it |
| `NODES[*]` | pos, heading_deg, mics, cal | Geometry. `cal` is overridden by `calib.json` |
| `ROOM`, `ROOM_MARGIN` | −3..3 × −1..4.5 m, 0.75 | Plot limits and the sanity check for fixes and tracks |
| `SYNC_PERIOD_S`, `SYNC_MAX_RTT_S` | 1.0, 0.25 | Clock-sync ping rate and the slowest ping accepted |
| `SYNC_TOL_S` | 0.25 | Max time spread of bearings in one snapshot fix |
| `REORDER_S`, `OOSM_S`, `STALE_S` | 0.03, 0.8, 1.0 | Hold time, out-of-order window, and age limit for measurements |
| `MIN_CROSS_DEG`, `MAX_FIX_STD`, `MIN_RANGE` | 12°, 0.5 m, 0.25 m | Snapshot-fix geometry checks |
| `CHI2_GATE`, `FIX_CHI2` | 9, 6.6 | EKF bearing gate (≈3σ) and the 3-node consistency test |
| `ACCEL_STD` | 0.8 m/s² | Tracking process noise. Higher = follows turns faster but jitters more (0.4: smoother, turn p95 0.31 m; 1.5: turn p95 0.23 m, noisier at low SNR) |
| `MANEUVER_GAIN`, `NIS_ALPHA` | 6, 0.3 | Process-noise boost during detected manoeuvres |
| `CONFIRM_UPDATES`, `COAST_S`, `EXPIRE_S`, `MAX_POS_STD`, `REINIT_MISSES`, `MAX_SPEED` | 4, 0.6 s, 3 s, 1.2 m, 8, 3 m/s | Track life cycle |
| `TRAIL_S`, `PLOT_FPS` | 8 s, 12 | Display |

Firmware-only settings (`mic_node.ino`):
- `GAIN_SHIFT` 14: +12 dB. Use 15 or 16 if `--diag` reports clipping.
- `QUEUE_CHUNKS` 24: 0.5 s of USB slack.
- `STALL_RESTART` 6: about 3 s without I2S data before the board restarts itself.

---

## 6. Troubleshooting

| Symptom | Fix |
|---|---|
| `link-test`: frames/s < 46.9, gaps or CRC errors | Try another cable or USB port. If it persists, use `SAMPLE_RATE 8000` (FMAX ≤ 3500) or a CP2102N/CH340 at 2 Mbaud |
| `CONFIG MISMATCH: board fs=...` | Re-flash the sketch, or make `FS` in `config.py` match |
| `serial problem ... reopening` | Port is busy (Serial Monitor open?) or the cable was unplugged. The node keeps retrying |
| `clock offset NOT SYNCED` | Fuse host unreachable: wrong IP, firewall, or client isolation on the Wi-Fi |
| A node is always `no source` | Level below `MIN_RMS`; move the source closer or lower `MIN_RMS` |
| Bearings stable but offset at all angles | `heading_deg` wrong. Use `fuse --truth`; the per-node bearing error is the heading correction |
| Bearings wrong in a direction-dependent way | Calibrate again. Multi-angle spread > 0.15 sample means re-measure `mics`. Run the wiring test with `--calib N --diag` |
| `inconsistent bearings` in fuse | One node disagrees. Check its heading, position and calibration |
| Track jitters | Lower `ACCEL_STD`, raise `WINDOW_S`, check that σ is realistic |
| Track lags in turns | Raise `ACCEL_STD`, lower `WINDOW_S` |
| Pure tone gives no bearing | Expected: a single tone is ambiguous with 14–15 cm spacing. Use broadband sound |

### Tests without hardware
Tests and benchmark:
```bash
uv run --with-requirements requirements.txt pytest -q tests
```
```bash
uv run locate.py bench --quick
```
Animated simulation (try `--snr 3`, `--signal speech`, `--drop 0.3`, `--offset 0,0,1`):
```bash
uv run locate.py sim --traj zigzag --plot
```
Full system with software ESP32s (macOS/Linux):
```bash
uv run --with-requirements requirements.txt python tools/integration_test.py --secs 20 --traj circle
```
Firmware syntax and wire format:
```bash
tools/fw_host_test/run.sh
```
