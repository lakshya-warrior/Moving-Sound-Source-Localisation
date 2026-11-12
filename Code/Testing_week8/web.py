"""
Web dashboard (week 8): everything the fusion host knows, as a web page.

  uv run locate.py fuse --nodes A,B,C --web            # live hardware  -> http://<this laptop>:8000
  uv run locate.py sim --traj circle --web             # no hardware (simulated room)
  uv run locate.py offline --files a.wav,b.wav --web   # replay recordings

Standard library only (http.server): no extra packages, no internet needed in the lab.  The page
(dashboard/index.html) polls three read-only JSON endpoints:

  /api/config        room, node geometry, calibration, settings      (static for one run)
  /api/state         latest track / fix / per-node status / events   (changes ~10x per second)
  /api/series        the last 2 minutes of the session log           (fills the charts on page load)
  /api/history.csv   the whole session log as CSV                    (the "Download CSV" button)

Dashboard.publish() is called by whoever owns the FusionEngine (under its lock); the HTTP threads
only ever hand out bytes that publish() prepared, so they never touch the engine.
"""
import json
import math
import os
import socket
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

import config
import fusion

HERE = os.path.dirname(os.path.abspath(__file__))
PAGE = os.path.join(HERE, "dashboard", "index.html")
PUBLISH_S = 0.1              # state is rebuilt at most this often (wall clock)
LOG_ROWS = 200000            # ~5.5 h at 10 rows/s
SERIES_S = 120.0             # history handed to a freshly loaded page


def _r(v, nd=3):
    """Rounded finite float, or None (JSON has no NaN)."""
    try:
        v = float(v)
    except (TypeError, ValueError):
        return None
    return round(v, nd) if math.isfinite(v) else None


def _ellipse(cov, k=2.0):
    """k-sigma ellipse of a 2x2 covariance: [semi-major m, semi-minor m, angle of major axis deg]."""
    w, V = np.linalg.eigh(np.asarray(cov, float))
    w = np.maximum(w, 0.0)
    return [_r(k * math.sqrt(w[1])), _r(k * math.sqrt(w[0])), _r(math.degrees(math.atan2(V[1, 1], V[0, 1])), 1)]


def lan_ip():
    """Address other laptops can use to reach this one (no packet is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


class Dashboard:
    def __init__(self, names, nodes, mode="live", port=8000, calib=None, trail_s=config.TRAIL_S, title=""):
        self.names, self.nodes, self.mode, self.port = list(names), nodes, mode, port
        self.trail_s = trail_s
        self.lock = threading.Lock()
        self.state = b"{}"
        self.log = deque(maxlen=LOG_ROWS)
        self.cols = (["t", "wall", "state", "x", "y", "vx", "vy", "speed", "std", "fix_x", "fix_y", "err",
                      "truth_x", "truth_y"] + [f"bearing_{n}" for n in self.names] +
                     [f"sigma_{n}" for n in self.names] + [f"snr_{n}" for n in self.names])
        self._last = -math.inf
        self.t_start = time.time()
        self.httpd = None
        calib = calib or {}
        cfg_nodes = {}
        for n in self.names:
            c = nodes[n]
            ci = calib.get(n) or {}
            cfg_nodes[n] = dict(
                pos=[_r(v) for v in c["pos"]], heading=_r(c["heading_deg"], 1),
                origin=[_r(v) for v in fusion.node_origin(c)],
                mics=[[_r(v, 4) for v in p] for p in fusion.mics_world(c)],
                cal=[_r(v) for v in c.get("cal", [0, 0, 0])],
                cal_date=ci.get("date"), cal_angles=ci.get("angles"),
                cal_spread=[_r(v, 2) for v in ci.get("spread", [])] or None)
        self.config = json.dumps(dict(
            title=title or "Sound source tracker", mode=mode, names=self.names, nodes=cfg_nodes,
            room=config.ROOM, room_margin=config.ROOM_MARGIN, trail_s=trail_s, started=self.t_start,
            stale_s=config.STALE_S,
            settings=[
                ["Sample rate", f"{config.FS} Hz"], ["Serial link", f"{config.BAUD} baud, {config.CHUNK} samples/frame"],
                ["DOA method", config.METHOD], ["Analysis band", f"{config.FMIN:.0f}–{config.FMAX:.0f} Hz"],
                ["Analysis window", f"{config.WINDOW_S:.2f} s, new bearing every {config.UPDATE_S:.2f} s"],
                ["Activity threshold", f"rms > {config.MIN_RMS:.0f}"],
                ["Speed of sound", f"{config.C:.1f} m/s at {config.TEMP_C:.0f} °C"],
                ["Bearing gate", f"χ² < {config.CHI2_GATE:.0f}, sigma {config.SIGMA_FLOOR_DEG}–{config.SIGMA_MAX_DEG}°"],
                ["Snapshot fix", f"bearings within {config.SYNC_TOL_S} s, crossing ≥ {config.MIN_CROSS_DEG:.0f}°, "
                                 f"1σ ≤ {config.MAX_FIX_STD} m"],
                ["Track life", f"confirm after {config.CONFIRM_UPDATES} bearings, coast {config.COAST_S} s, "
                               f"expire {config.EXPIRE_S} s"],
                ["Process noise", f"{config.ACCEL_STD} m/s² (×{config.MANEUVER_GAIN:.0f} in a manoeuvre)"],
            ])).encode()

    # ------------------------------------------------------------------ server
    def start(self):
        dash = self

        class H(BaseHTTPRequestHandler):
            def _send(self, body, ctype, code=200, extra=()):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                for k, v in extra:
                    self.send_header(k, v)
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                path = self.path.split("?", 1)[0]
                try:
                    if path in ("/", "/index.html"):
                        with open(PAGE, "rb") as f:
                            self._send(f.read(), "text/html; charset=utf-8")
                    elif path == "/api/state":
                        with dash.lock:
                            body = dash.state
                        self._send(body, "application/json")
                    elif path == "/api/config":
                        self._send(dash.config, "application/json")
                    elif path == "/api/series":
                        self._send(dash.series(), "application/json")
                    elif path == "/api/history.csv":
                        name = time.strftime("track_%Y%m%d_%H%M%S.csv")
                        self._send(dash.csv(), "text/csv; charset=utf-8",
                                   extra=[("Content-Disposition", f'attachment; filename="{name}"')])
                    else:
                        self._send(b"not found", "text/plain", 404)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def log_message(self, *a):          # keep the fuse console clean
                pass

        try:
            self.httpd = ThreadingHTTPServer(("0.0.0.0", self.port), H)
        except OSError as e:
            raise SystemExit(f"cannot serve the dashboard on port {self.port}: {e} (try --web {self.port + 1})")
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, kwargs=dict(poll_interval=0.1), daemon=True,
                         name="web").start()
        ip = lan_ip()
        print(f"dashboard: http://localhost:{self.port}" +
              (f"   (other laptops: http://{ip}:{self.port})" if ip != "127.0.0.1" else ""), flush=True)

    def stop(self):
        if self.httpd is not None:
            self.httpd.shutdown()
            self.httpd.server_close()
            self.httpd = None

    # ------------------------------------------------------------------ data
    def publish(self, eng, snap, truth=None, force=False):
        """Build the JSON state from a FusionEngine snapshot.  Call with the engine lock held."""
        wall = time.monotonic()
        if not force and wall - self._last < PUBLISH_S:
            return
        self._last = wall
        now = snap["now"]
        tr, fx = snap["track"], snap["fix"]
        out = dict(now=_r(now), wall=_r(time.time()), mode=self.mode, fix_reason=snap["fix_reason"],
                   late=snap.get("late", 0), oosm=eng.n_oosm, track=None, fix=None, truth=None, err=None)
        row = dict.fromkeys(self.cols)
        row.update(t=_r(now), wall=_r(time.time()), state="none")
        if truth is not None:
            out["truth"] = [_r(truth[0]), _r(truth[1])]
            row.update(truth_x=out["truth"][0], truth_y=out["truth"][1])
        if tr is not None:
            p, v, c = tr["pos_now"], tr["vel"], tr["cov_now"]
            sp = math.hypot(v[0], v[1])
            std = math.sqrt(max(float(np.linalg.eigvalsh(c).max()), 0.0))
            out["track"] = dict(state=tr["state"], x=_r(p[0]), y=_r(p[1]), vx=_r(v[0]), vy=_r(v[1]),
                                speed=_r(sp), heading=_r(math.degrees(math.atan2(v[1], v[0])) % 360, 1),
                                std=_r(std), ellipse=_ellipse(c), quiet=_r(tr["quiet"]), n=tr["n"],
                                maneuver=bool(tr["maneuver"]))
            row.update(state=tr["state"], x=_r(p[0]), y=_r(p[1]), vx=_r(v[0]), vy=_r(v[1]), speed=_r(sp), std=_r(std))
            if truth is not None:
                out["err"] = _r(math.hypot(p[0] - truth[0], p[1] - truth[1]))
                row["err"] = out["err"]
        if fx is not None:
            out["fix"] = dict(x=_r(fx["pos"][0]), y=_r(fx["pos"][1]), std=_r(fx["std"]), used=list(fx["used"]),
                              dropped=list(fx["dropped"]), age=_r(fx["age"]), chi2=_r(fx["chi2"], 2),
                              verified=bool(fx["verified"]))
            if fx["age"] < 0.3:
                row.update(fix_x=_r(fx["pos"][0]), fix_y=_r(fx["pos"][1]))
        nodes = {}
        for n, st in snap["nodes"].items():
            info = {k: (v if isinstance(v, (str, bool, int)) or v is None else _r(v, 4)) for k, v in st["info"].items()}
            fresh = st["meas_age"] is not None and st["meas_age"] < config.STALE_S
            nodes[n] = dict(age=_r(st["age"]), meas_age=_r(st["meas_age"]), bearing=_r(st["bearing"], 1),
                            sigma=_r(st["sigma"], 1), fresh=fresh, rate=_r(st["rate"], 1), n_msgs=st["n_msgs"],
                            n_valid=st["n_valid"], n_used=st["n_used"], n_gated=st["n_gated"],
                            n_stale=st["n_stale"], warn=st["warn"], info=info)
            if fresh:
                row[f"bearing_{n}"] = _r(st["bearing"], 1)
                row[f"sigma_{n}"] = _r(st["sigma"], 1)
            if st["age"] is not None and st["age"] < 2.0:
                row[f"snr_{n}"] = _r(st["info"].get("snr_db"), 1)
        out["nodes"] = nodes
        out["events"] = [[_r(now - t, 1), s] for t, s in snap["events"]][-30:]
        t_min = now - self.trail_s
        trail = [[_r(t), _r(p[0]), _r(p[1]), s] for t, p, _, s in eng.history if t >= t_min]
        if len(trail) > 400:
            trail = trail[::len(trail) // 400 + 1] + [trail[-1]]
        out["trail"] = trail
        out["fixes"] = [[_r(t), _r(p[0]), _r(p[1])] for t, p, _, _ in eng.fixes if t >= t_min][-200:]
        body = json.dumps(out, separators=(",", ":")).encode()
        with self.lock:
            self.state = body
            self.log.append([row[c] for c in self.cols])

    def series(self):
        with self.lock:
            rows = list(self.log)
        if rows:
            t_min = rows[-1][0] - SERIES_S
            rows = [r for r in rows if r[0] >= t_min]
        return json.dumps(dict(cols=self.cols, rows=rows), separators=(",", ":")).encode()

    def csv(self):
        with self.lock:
            rows = list(self.log)
        lines = [",".join(self.cols)]
        lines += [",".join("" if v is None else str(v) for v in r) for r in rows]
        return ("\n".join(lines) + "\n").encode()
