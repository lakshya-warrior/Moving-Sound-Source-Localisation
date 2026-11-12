#!/usr/bin/env python3
"""
Accuracy of a moving-source run along a KNOWN path, from the CSV written by `locate.py fuse --log`.

No timing is needed: for each tracked point we measure how far it is from the taped path
(cross-track error). That is the honest accuracy of a moving test without a motion-capture system.

  python tools/path_error.py run_line.csv --line 0.3,1.0,1.8,1.0
  python tools/path_error.py run_circle.csv --circle 1.05,1.3,0.6 --plot
  python tools/path_error.py run_line.csv --line 0.3,1.0,1.8,1.0 --skip 2   # ignore the first 2 s
"""
import argparse
import csv
import math
import sys

import numpy as np


def floats(s, n, what):
    try:
        v = [float(t) for t in s.split(",")]
    except ValueError:
        sys.exit(f"{what}: numbers separated by commas")
    if len(v) != n:
        sys.exit(f"{what}: needs {n} numbers")
    return v


def dist_to_segment(P, a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = b - a
    t = np.clip(((P - a) * d).sum(axis=1) / max(float((d * d).sum()), 1e-12), 0.0, 1.0)
    return np.linalg.norm(P - (a + t[:, None] * d), axis=1), t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--line", help="x1,y1,x2,y2 of the taped straight path (m, room frame)")
    g.add_argument("--circle", help="cx,cy,r of the taped circle (m)")
    ap.add_argument("--skip", type=float, default=0.0, help="ignore the first N seconds of the log")
    ap.add_argument("--plot", action="store_true")
    # "--line -0.3,0,-0.3,-1.4" starts with '-', which older argparse reads as an option: glue it on
    argv = sys.argv[1:]
    for i in range(len(argv) - 1):
        if argv[i] in ("--line", "--circle") and argv[i + 1][:1] == "-":
            argv[i], argv[i + 1] = f"{argv[i]}={argv[i + 1]}", ""
    a = ap.parse_args([s for s in argv if s != ""])

    rows = list(csv.DictReader(open(a.csv)))
    if not rows:
        sys.exit("empty log")
    t0 = float(rows[0]["t"])
    pts, tt = [], []
    n_all = 0
    for r in rows:
        t = float(r["t"]) - t0
        if t < a.skip:
            continue
        n_all += 1
        if r["state"] in ("confirmed", "coasting") and r["x"] not in ("", "nan"):
            pts.append((float(r["x"]), float(r["y"])))
            tt.append(t)
    if not pts:
        sys.exit("no confirmed track points in the log (did the track ever confirm?)")
    P = np.array(pts)
    if a.line:
        x1, y1, x2, y2 = floats(a.line, 4, "--line")
        err, along = dist_to_segment(P, (x1, y1), (x2, y2))
        cover = float(np.ptp(along)) * 100
        shape = f"line ({x1},{y1}) -> ({x2},{y2}), length {math.hypot(x2 - x1, y2 - y1):.2f} m"
        extra = f"   path covered by the track: {cover:.0f} % of the line"
    else:
        cx, cy, rad = floats(a.circle, 3, "--circle")
        d = np.linalg.norm(P - (cx, cy), axis=1)
        err = np.abs(d - rad)
        ang = np.degrees(np.arctan2(P[:, 1] - cy, P[:, 0] - cx))
        hist = np.histogram(ang, bins=36, range=(-180, 180))[0]
        shape = f"circle centre ({cx},{cy}) radius {rad} m"
        extra = f"   angles of the circle visited: {100 * np.mean(hist > 0):.0f} %"
    print(f"path: {shape}")
    print(f"track points used: {len(P)} of {n_all} log rows ({100 * len(P) / max(n_all, 1):.0f} % of the time a confirmed track existed)")
    print(f"distance from the path:  median {np.median(err):.3f} m   mean {err.mean():.3f} m   "
          f"95 % {np.percentile(err, 95):.3f} m   max {err.max():.3f} m")
    print(extra)
    if a.plot:
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(12, 5))
        if a.line:
            ax[0].plot([x1, x2], [y1, y2], "k-", lw=3, alpha=0.4, label="taped path")
        else:
            th = np.linspace(0, 2 * np.pi, 200)
            ax[0].plot(cx + rad * np.cos(th), cy + rad * np.sin(th), "k-", lw=3, alpha=0.4, label="taped path")
        sc = ax[0].scatter(P[:, 0], P[:, 1], c=err, s=8, cmap="viridis")
        fig.colorbar(sc, ax=ax[0], label="distance from path (m)")
        ax[0].set_aspect("equal")
        ax[0].grid(True, ls=":")
        ax[0].legend()
        ax[0].set_title("tracked points")
        ax[1].plot(tt, err, ".", ms=3)
        ax[1].set_xlabel("time in log (s)")
        ax[1].set_ylabel("distance from path (m)")
        ax[1].grid(True, ls=":")
        ax[1].set_title("error over time")
        fig.tight_layout()
        plt.show()


if __name__ == "__main__":
    main()
