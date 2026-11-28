# Week 9: full dashboard, algorithm pages, web accuracy test, report, security

Same localisation system as week 8 (week 8 is unchanged). New this week:

- **A cleaner website** with an olive / off-white light theme and a dark theme (toggle top right).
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

The PCB solder test from earlier this week is in [SOLDER_TEST.md](SOLDER_TEST.md) and `solder_test/`.

## Run it

All laptops: pull, then work in `Testing_week9`. Copy your `config.py` (positions, `mics`) and
your `calib.json` from week 8 if you changed them there after this folder was made.

**Once:** create the shared key on one laptop and copy `secret.key` to every laptop's
`Testing_week9` (USB / AirDrop):

```bash
uv run locate.py keygen
```

**Fuse laptop:**

```bash
uv run locate.py fuse --nodes A,B,C --web
```

Open http://localhost:8000. Other laptops and phones use the `?token=` link it prints.

**Each node laptop** (speaker at 90°, 1.5–2 m, for the first 5 s):

```bash
uv run locate.py node --name A --port /dev/cu.usbserial-110 --calib 90 --int-cal --secs 5 --run --send <fuse-IP>:5005
```

Both sides print `network: signed with HMAC-SHA256, key id xxxxxxxx`; the ids must match.

**No hardware:**

```bash
uv run locate.py sim --traj circle --center 1.2,0.9 --size 0.5 --speed 0.25 --secs 300 --web
```

## Messages (protocol v3)

Nodes and the fuse laptop must both run week 9 (`MSG_VERSION = 3`).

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
