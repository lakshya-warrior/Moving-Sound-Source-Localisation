# Final system

This is the code used for the end evaluation. See the [top-level README](../../README.md) for what
the project does, the hardware and a quick start. This file is the detailed reference.

Run every command below from this folder (`Code/Testing_week_final`). `uv run` installs the
dependencies automatically; without uv, `pip install -r requirements.txt` and use `python`
instead of `uv run`.

## Web dashboard

Start it by adding `--web` to `fuse`, `sim` or `offline`, then open http://localhost:8000.

- **Live map:** fused position, track and each node's bearing line. Light and dark themes.
- **Nodes page:** click a node to see its live SRP-PHAT power by direction, the GCC-PHAT
  correlation of each mic pair, its bearing per algorithm, mic levels and the calibration it uses.
- **Algorithms page:** GCC-PHAT, SRP-PHAT, Combined and the Kalman tracker side by side, each with
  its own fix, map and statistics, plus a page per algorithm.
- **Test page:** the accuracy test from `accuracy.py`, run from the browser (Go / Arrived / Redo /
  Skip / Finish), with a map showing where to stand.
- **Results page:** every saved test: true vs calculated positions, per-point table (untick a
  point to leave it out), error per point, error distribution, range vs distance with the
  boundary per direction, bearing error per node, and the likely cause of the error per node.
- **Report page:** one printable document with everything (system, setup, accuracy, range, error
  causes, algorithms, security, Q&A, limitations, references). Print → Save as PDF.
- **Security:** signed node → fuse messages, replay and flood protection, a dashboard access
  token, browser security headers. See [SECURITY.md](SECURITY.md).

To check a newly soldered board, use the PCB solder test in [SOLDER_TEST.md](SOLDER_TEST.md) and `solder_test/`.

## Run it

Flash `mic_node/mic_node.ino` on every ESP32 (Arduino IDE, ESP32 core 2.0.x). On every laptop, set
`config.py` (node positions, headings, `mics`) to match your boards and room. `calib.json` is
written by the calibration step.

**Once:** create the shared key on one laptop and copy `secret.key` to this folder on every
laptop (USB stick, AirDrop, …). Never commit it.

```bash
uv run locate.py keygen
```

**Fuse laptop:**

```bash
uv run locate.py fuse --nodes A,B,C --web
```

Open http://localhost:8000. Other laptops and phones use the `?token=` link it prints.

**Each node laptop.** Calibration asks you to play noise from a speaker 1.5–2 m away at each listed
node-local angle (5 s each), then tracking starts. Use `127.0.0.1` if the node runs on the fuse
laptop, otherwise the fuse laptop's IP address. Find the serial port with `uv run locate.py ports`.

```bash
uv run locate.py node --name B --port /dev/cu.usbserial-110 --calib 0,90,180,270 --diag --int-cal --secs 5 --run --send 127.0.0.1:5005
```

Both sides print `network: signed with HMAC-SHA256, key id xxxxxxxx`; the ids must match.

**No hardware:**

```bash
uv run locate.py sim --traj circle --center 1.2,0.9 --size 0.5 --speed 0.25 --secs 300 --web
```

## Recording sessions and offline studies (record_session.py, study.py)

**Record** (fuse laptop, with fuse `--web` running; every node started with `--save rec`):

```bash
uv run record_session.py --label baseline
```

It first prints where each node goes (Mic1 hole position in metres and tile corners, direction,
height), then guides you through the speaker positions like the Test page. It saves
`sessions/<date>_<label>/` with `session.json` (everything), `nodes.csv` (node positions, heights
and the calibration each node used), `steps.csv` (speaker positions and recording times),
`samples.csv` and the HTML report. Options: `--plan range`, `--node-z A=0,B=0,C=0.5`,
`--source-z 0.5`, `--notes "..."`.

Then copy every node laptop's `rec_<node>_..._all.wav` and `_all.json` to the fuse laptop and attach them:

```bash
uv run record_session.py --attach sessions/<folder> rec_A_..._all.wav rec_B_..._all.wav rec_C_..._all.wav
```

**Study** the recordings later (no hardware needed):

```bash
uv run study.py sessions/<folder>
```

```bash
uv run study.py sessions/<flat> sessions/<raised>
```

Results go to `sessions/<folder>/study/study.md` (+ CSV, PNG):

1. **3 vs 2 nodes:** the same audio located with all nodes and with each pair.
2. **Scalability:** measured CPU per node, network per node, and simulated accuracy with 2–6 nodes.
3. **Two speakers:** recordings of two points added together, then a two-peak SRP search per node
   and a two-position solve.
4. **Heights:** compares sessions recorded with different `--node-z` / `--source-z`, plus a
   simulation of height offsets.

## What-if studies (scenarios.py, simulated)

Same idea as `layouts.py` (which node arrangement works best), for three other questions, on
today's node layout from `config.py`. Each renders real audio (3-D distances, wall echoes, mic
noise) and runs the live DSP and triangulation:

```bash
uv run scenarios.py height      # sound source raised above / below the nodes (0 to 2 m)
uv run scenarios.py speakers    # two or three speakers at once (today's system vs SRP peaks vs MUSIC)
uv run scenarios.py levels      # nodes at different heights, and tilted (not levelled) boards
uv run scenarios.py all         # all three, about 5 min
```

Results go to `scenarios/` (`<study>.md` with tables and explanations, `.csv`, `.png`, `.json`)
and to the dashboard pages **Height**, **Speakers** and **Levels**.

The WAVs are not committed to git (about 4 MB per node per minute); keep them on a shared drive.

## Messages (protocol v3)

Nodes and the fuse laptop must both run this code (`MSG_VERSION = 3`).

- `meas` (about 6 per second): as week 8, plus `alg` = the GCC-PHAT and SRP-PHAT result separately
  (`[bearing, sigma, ok, quality]`, node-local degrees).
- `diag` (2 per second): the SRP curve (360 values), the three GCC curves, measured and expected
  pair delays, mic levels and the node's calibration. Used only by the dashboard.

## Accuracy tests and results

- Saved tests live in `runs/` (the two tests from 15 Nov are already there).
- The terminal version still works: `uv run accuracy.py ...` (it writes into the current folder;
  move the folder into `runs/` to see it on the website).
- Error-cause analysis (`accuracy.cause_analysis`) fits each node's bearing errors with three
  models: rotation (same error everywhere), position (grows close to the node) and calibration
  (changes sign with direction).

## Tests

```bash
uv run --with pytest python -m pytest -q
```

```bash
uv run python tools/integration_test.py --secs 15 --traj static
```

82 unit tests (7 new in `tests/test_security.py`). The integration test passes unsigned and
with a key (`ESW_KEY=<hex> uv run python tools/integration_test.py ...`).
