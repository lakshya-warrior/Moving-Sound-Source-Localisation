#!/usr/bin/env python3
"""
Full multi-process test on one machine (macOS / Linux), no hardware:
  3 x fake_board.py (pseudo-terminals speaking the firmware protocol)
  3 x `locate.py node --port <pty> --send 127.0.0.1:PORT`   (real serial + UDP + clock-sync code)
  1 x `locate.py fuse --log track.csv`
then compares the logged track with the simulated trajectory.

  python tools/integration_test.py --secs 20 --traj circle
  python tools/integration_test.py --secs 15 --traj static --drop-every 17 --corrupt-every 23
"""
import argparse
import csv
import os
import signal
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import numpy as np  # noqa: E402

import sim  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--secs", type=float, default=20.0)
    ap.add_argument("--traj", default="circle")
    ap.add_argument("--speed", type=float, default=0.5)
    ap.add_argument("--src", default="0.3,1.5")
    ap.add_argument("--port", type=int, default=5099)
    ap.add_argument("--drop-every", type=int, default=0)
    ap.add_argument("--corrupt-every", type=int, default=0)
    ap.add_argument("--method", default="combined")
    ap.add_argument("--save", metavar="DIR", help="nodes also record WAVs into DIR (then try `locate.py offline`)")
    a = ap.parse_args()
    py = sys.executable
    origin = time.time()
    tmp = tempfile.mkdtemp(prefix="srcloc_")
    log = os.path.join(tmp, "track.csv")
    procs = []
    try:
        ports = {}
        for n in "ABC":
            p = subprocess.Popen([py, os.path.join(HERE, "tools", "fake_board.py"), "--name", n, "--origin", str(origin),
                                  "--traj", a.traj, "--speed", str(a.speed), "--src", a.src, "--secs", str(a.secs + 15),
                                  "--drop-every", str(a.drop_every), "--corrupt-every", str(a.corrupt_every)],
                                 stdout=subprocess.PIPE, text=True)
            procs.append(p)
            line = p.stdout.readline().strip()
            if not line.startswith("PORT "):
                raise SystemExit(f"fake board {n} failed: {line}")
            ports[n] = line.split()[1]
            print(f"fake board {n} on {ports[n]}")
        fuse = subprocess.Popen([py, "-W", "ignore", os.path.join(HERE, "locate.py"), "fuse", "--nodes", "A,B,C",
                                 "--listen", str(a.port), "--log", log, "--print-every", "2"],
                                stdout=open(os.path.join(tmp, "fuse.txt"), "w"), stderr=subprocess.STDOUT)
        procs.append(fuse)
        for n in "ABC":
            procs.append(subprocess.Popen([py, "-W", "ignore", os.path.join(HERE, "locate.py"), "node", "--name", n,
                                           "--port", ports[n], "--send", f"127.0.0.1:{a.port}", "--method", a.method,
                                           "--diag", "--print-every", "5", "--no-calib"] +
                                          (["--save", os.path.join(a.save, "rec")] if a.save else []),
                                          stdout=open(os.path.join(tmp, f"node_{n}.txt"), "w"),
                                          stderr=subprocess.STDOUT))
        print(f"running {a.secs:.0f} s ... (logs in {tmp})")
        time.sleep(a.secs)
    finally:
        for p in reversed(procs):
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        time.sleep(2.0)
        for p in procs:
            if p.poll() is None:
                p.kill()
    if a.traj == "static":
        traj = sim.trajectory("static", point=tuple(float(v) for v in a.src.split(",")))
    else:
        traj = sim.trajectory(a.traj, a.speed, center=(0.0, 1.6), size=0.9)
    rows = list(csv.DictReader(open(log))) if os.path.exists(log) else []
    err = [np.hypot(float(r["x"]) - traj(np.array(float(r["wall"]) - origin))[0],
                    float(r["y"]) - traj(np.array(float(r["wall"]) - origin))[1])
           for r in rows if r["state"] in ("confirmed", "coasting")]
    steps = len([r for r in rows])
    print(f"\ntrack rows {len(rows)}, confirmed/coasting {len(err)}")
    for n in "ABC":
        txt = open(os.path.join(tmp, f"node_{n}.txt")).read().splitlines()
        link = [l for l in txt if "[diag" in l and "link" in l]
        net = [l for l in txt if "[diag" in l and " net " in l]
        print(f"node {n}: " + (link[-1].split("] ", 1)[1] if link else "no diag") + "\n        " +
              (net[-1].split("] ", 1)[1] if net else ""))
    if err:
        e = np.array(err)
        print(f"real-time track error vs simulated truth: median {np.median(e):.3f} m, "
              f"95% {np.percentile(e, 95):.3f} m, max {e.max():.3f} m")
    print("fuse log tail:\n" + "\n".join(open(os.path.join(tmp, "fuse.txt")).read().splitlines()[-6:]))
    ok = len(err) > 0.5 * max(steps, 1) and err and np.median(err) < 0.2
    print("INTEGRATION OK" if ok else "INTEGRATION FAILED")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
