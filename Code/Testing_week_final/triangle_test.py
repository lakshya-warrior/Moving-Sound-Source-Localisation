#!/usr/bin/env python3
"""
Triangle test: 4 speaker positions - the CENTRE of the node triangle and the MIDDLE OF EACH OF ITS
3 EDGES - with the usual accuracy report (error vs actual) and one CSV per node with the raw
values of every mic.

STEP 1 - run the test (fuse laptop, `locate.py fuse --nodes A,B,C --web` running; every node
         laptop started with --save so it records the raw 3-mic audio):

    uv run triangle_test.py                       # Enter-driven, 15 s per point
    uv run triangle_test.py --show-plan           # only print where the 4 points are
    uv run triangle_test.py --hands-free 8        # no keyboard, 8 s to move between points
    uv run triangle_test.py --tile 0              # do not snap the points to the 30 cm floor tiles

  -> triangle_<date>/ with report.html (error-vs-actual plots, same as accuracy.py), summary.json,
     samples.csv (tracker output), session.json

STEP 2 - after the node laptops stopped (their rec_<node>_..._all.wav + _all.json are complete),
         copy those files to this laptop and cut them into the 3 node CSVs:

    uv run triangle_test.py --export triangle_<date> rec_A_..._all.wav rec_B_..._all.wav rec_C_..._all.wav

  -> triangle_<date>/node_A.csv, node_B.csv, node_C.csv, one row per audio sample:
       point, true_x, true_y, t_fuse, mic1, mic2, mic3
     (raw int16 values of the node's three mics, the 15 s window of each point, 12 kHz)
"""
import argparse
import csv
import json
import math
import os
import sys
import threading
import time
import urllib.request
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

import accuracy
import config
import node as nodemod

NAMES = ("centre", "edge{}{}")


def triangle_plan(cfg, tile):
    """centre (centroid) + the midpoint of each edge, snapped to the floor tiles (tile 0 = exact)."""
    names = cfg["names"]
    if len(names) != 3:
        sys.exit(f"the triangle test needs exactly 3 nodes, the dashboard has {len(names)}: {', '.join(names)}")
    O = np.array([cfg["nodes"][n]["origin"] for n in names], float)

    def snap(p):
        return np.round(p / tile) * tile if tile > 0 else p

    raw = [("centre", O.mean(axis=0))]
    for i in range(3):
        j = (i + 1) % 3
        raw.append((f"edge{names[i]}{names[j]}", 0.5 * (O[i] + O[j])))
    plan = []
    for name, p in raw:
        q = snap(p)
        plan.append(dict(kind="point", name=name, xy=[float(q[0]), float(q[1])]))
    return plan


# ------------------------------------------------------------------ CSV export
def export_csv(folder, wavs):
    with open(os.path.join(folder, "session.json")) as f:
        session = json.load(f)
    names = session["config"]["names"]
    audio = {}
    for p in wavs:
        x, fs, meta = nodemod.load_wav(p)
        n, t0 = meta.get("node"), meta.get("t_first_fuse")
        if n not in names:
            sys.exit(f"{p}: node {n!r} is not one of {names} (is the .json next to the .wav?)")
        if t0 is None:
            sys.exit(f"{p}: no fusion-clock time in its .json - the node was not connected to fuse when it started recording")
        audio.setdefault(n, []).append((t0, x, int(fs)))
    for n in names:
        if n not in audio:
            print(f"! no WAV for node {n} - node_{n}.csv not written")
    for n, chunks in sorted(audio.items()):
        path = os.path.join(folder, f"node_{n}.csv")
        rows = 0
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["point", "true_x", "true_y", "t_fuse", "mic1", "mic2", "mic3"])
            for rec in session["steps"]:
                st = rec["step"]
                ts = [s["now"] for s in rec["samples"] if s.get("now") is not None]
                if not ts:
                    continue
                t0, t1 = min(ts), max(ts)
                seg = None
                for start, x, fs in chunks:
                    i0, i1 = int(round((t0 - start) * fs)), int(round((t1 - start) * fs))
                    if i0 >= 0 and i1 <= len(x) and i1 > i0:
                        seg, seg_t0 = x[i0:i1], start + i0 / fs
                        break
                if seg is None:
                    print(f"! node {n}: audio does not cover point {st['name']}")
                    continue
                t = seg_t0 + np.arange(len(seg)) / fs
                for k in range(0, len(seg), 20000):
                    w.writerows([[st["name"], round(st["xy"][0], 3), round(st["xy"][1], 3), f"{t[i]:.5f}",
                                  int(seg[i, 0]), int(seg[i, 1]), int(seg[i, 2])]
                                 for i in range(k, min(k + 20000, len(seg)))])
                rows += len(seg)
        print(f"node {n}: {rows} samples -> {path}")


# ------------------------------------------------------------------ live view (this test only)
# The real dashboard is not touched: a small proxy serves the same page, but its app.js gets a few
# extra lines that draw the 4 test points as crosses on the live map.
OVERLAY_JS = """
let __PTS = [];
const __loadPts = () => fetch("/triangle_points.json").then(r => r.json()).then(j => { __PTS = j; }).catch(() => {});
__loadPts();
function mapChart(host, o) {
  const T = __mapChart0(host, o), cv = host.querySelector("canvas");
  if (!cv || !T || !__PTS.length) return T;
  const ctx = cv.getContext("2d"), col = "#ff3b5c";
  ctx.save(); ctx.lineWidth = 3.5; ctx.strokeStyle = col; ctx.fillStyle = col; ctx.setLineDash([]);
  ctx.font = "bold 12px ui-sans-serif, -apple-system, sans-serif"; ctx.textAlign = "left"; ctx.textBaseline = "top";
  __PTS.forEach((p, i) => {
    const x = T.x(p.xy[0]), y = T.y(p.xy[1]), r = 9;
    ctx.beginPath(); ctx.moveTo(x - r, y - r); ctx.lineTo(x + r, y + r); ctx.moveTo(x - r, y + r); ctx.lineTo(x + r, y - r); ctx.stroke();
    ctx.fillText((i + 1) + " " + p.name, x + r + 3, y + 3);
  });
  ctx.restore();
  return T;
}
"""


def start_live_view(base, plan, port, open_browser=True):
    pts = json.dumps([dict(name=s["name"], xy=s["xy"]) for s in plan]).encode()

    class P(BaseHTTPRequestHandler):
        def _fwd(self):
            if self.path.startswith("/triangle_points.json"):
                body, ctype, code = pts, "application/json", 200
            else:
                body = None
                data = None
                if self.command == "POST":
                    data = self.rfile.read(int(self.headers.get("Content-Length") or 0))
                req = urllib.request.Request(base + self.path, data=data, method=self.command)
                if self.headers.get("Content-Type"):
                    req.add_header("Content-Type", self.headers["Content-Type"])
                try:
                    with urllib.request.urlopen(req, timeout=30) as r:
                        body, ctype, code = r.read(), r.headers.get("Content-Type", "text/plain"), r.status
                except urllib.error.HTTPError as e:
                    body, ctype, code = e.read(), e.headers.get("Content-Type", "text/plain"), e.code
                except Exception as e:
                    body, ctype, code = str(e).encode(), "text/plain", 502
                if self.path.split("?")[0] == "/app.js" and code == 200:
                    body = body.decode().replace("function mapChart(host, o) {", OVERLAY_JS + "function __mapChart0(host, o) {", 1).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        do_GET = do_POST = _fwd

        def log_message(self, *a):
            pass

    try:
        srv = ThreadingHTTPServer(("127.0.0.1", port), P)
    except OSError as e:
        print(f"! live view not started (port {port}: {e})")
        return
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    url = f"http://localhost:{port}/#/live"
    print(f"live view with the 4 test points as crosses: {url}\n")
    if open_browser:
        webbrowser.open(url)


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="localhost", help="machine running fuse --web")
    ap.add_argument("--web", type=int, default=8000, metavar="PORT")
    ap.add_argument("--tile", type=float, default=0.30, help="floor tile size in m (points are snapped to it; 0 = no snapping)")
    ap.add_argument("--secs", type=float, default=15.0, help="recording time per point (s)")
    ap.add_argument("--settle", type=float, default=3.0, help="wait before recording (s)")
    ap.add_argument("--walk-speed", type=float, default=0.25, help=argparse.SUPPRESS)
    ap.add_argument("--hands-free", type=float, default=0.0, metavar="SEC", help="no key presses: SEC s to move before each point")
    ap.add_argument("--view-port", type=int, default=8001, help="port of the live view with the 4 points marked")
    ap.add_argument("--no-view", action="store_true", help="do not open the live view in the browser")
    ap.add_argument("--show-plan", action="store_true", help="print the 4 points and exit")
    ap.add_argument("--out", help="output folder (default triangle_<date>_<time>)")
    ap.add_argument("--export", metavar="DIR", help="cut node WAVs into DIR/node_<X>.csv (WAV files follow)")
    ap.add_argument("files", nargs="*", help="with --export: rec_<node>_..._all.wav files")
    a = ap.parse_args()

    if a.export:
        if not a.files:
            sys.exit("--export DIR needs the node WAV files after it")
        return export_csv(a.export, a.files)

    base = f"http://{a.host}:{a.web}"
    try:
        cfg = accuracy.get_json(base, "/api/config")
    except Exception as e:
        sys.exit(f"cannot reach the dashboard at {base} ({e}).\nStart it first:  uv run locate.py fuse --nodes A,B,C --web")
    plan = triangle_plan(cfg, a.tile)
    accuracy.print_plan(plan, cfg, a.tile)
    if a.show_plan:
        return
    start_live_view(base, plan, a.view_port, not a.no_view)
    print("Every node laptop must run with --save, otherwise there is no raw mic data for the CSVs.\n")
    started = time.time()
    steps = []
    try:
        accuracy.run_test(a, base, cfg, plan, steps)
    except (KeyboardInterrupt, EOFError):
        print("\nstopped early - writing the report for the points that finished")
    if not steps:
        sys.exit("no point recorded - nothing written")
    session = dict(started=started, config=cfg, plan=plan, steps=steps,
                   args=dict(tile=a.tile, secs=a.secs, settle=a.settle, walk_speed=a.walk_speed, hands_free=a.hands_free))
    out = a.out or time.strftime("triangle_%Y%m%d_%H%M%S", time.localtime(started))
    accuracy.write_outputs(session, out)
    print(f"\nnext (after the node laptops stopped and you copied their rec_*_all.wav/.json here):\n"
          f"  uv run triangle_test.py --export {out} rec_A_..._all.wav rec_B_..._all.wav rec_C_..._all.wav")


if __name__ == "__main__":
    main()
