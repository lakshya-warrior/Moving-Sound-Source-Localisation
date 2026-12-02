"""
Web dashboard (week 9): live tracking, per-node GCC/SRP views, algorithm comparison, a guided
accuracy test, saved results and a full printable report - all in one website.

  uv run locate.py fuse --nodes A,B,C --web            # live hardware  -> http://localhost:8000
  uv run locate.py sim --traj circle --web             # no hardware (simulated room)

Standard library only (http.server).  Pages (dashboard/index.html + app.js + app.css) talk to:

  GET  /api/config            room, nodes, settings, security status          (static per run)
  GET  /api/state             track / fix / nodes / per-algorithm fixes        (~10 x per second)
  GET  /api/series            last 2 minutes of the session log (charts)
  GET  /api/history.csv       whole session log as CSV
  GET  /api/node/<N>          node N: latest GCC-PHAT and SRP-PHAT curves, bearing history per algorithm
  GET  /api/algos             GCC vs SRP vs combined vs tracker: fixes, stability, error vs truth
  GET  /api/runs              saved accuracy tests (runs/ folder)
  GET  /api/run/<id>          one test: every point, bearing errors, error-cause analysis
  GET  /api/report            everything above, aggregated for the report page
  GET  /api/layouts           node-layout study (layouts.py simulate): maps and table
  GET  /api/scenario/<name>   what-if studies (scenarios.py): height | speakers | levels
  GET  /runs/<id>/<file>      a test's report.html / figures
  GET  /api/test              state of the guided test
  POST /api/test/<action>     start | go | arrived | redo | skip | finish | cancel
  POST /api/run/<id>/skip     leave points out of a saved test and rebuild its report

Security (see SECURITY.md): requests from other machines need the token printed at start-up;
POSTs also need a same-origin JSON request; responses carry browser security headers; only
whitelisted files are served.
"""
import json
import math
import os
import re
import socket
import threading
import time
import traceback
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

import config
import fusion
import security

HERE = os.path.dirname(os.path.abspath(__file__))
STATIC = {"/": ("index.html", "text/html; charset=utf-8"), "/index.html": ("index.html", "text/html; charset=utf-8"),
          "/app.js": ("app.js", "text/javascript; charset=utf-8"), "/app.css": ("app.css", "text/css; charset=utf-8")}
RUNS_DIR = os.path.join(HERE, "runs")
RUN_ID = re.compile(r"^[A-Za-z0-9_\-]{1,64}$")
RUN_FILE = re.compile(r"^[A-Za-z0-9_\-]{1,64}\.(png|html)$")
PUBLISH_S = 0.1              # state is rebuilt at most this often (wall clock)
LOG_ROWS = 200000            # ~5.5 h at 10 rows/s
SERIES_S = 120.0             # history handed to a freshly loaded page
ALG_FRESH_S = 0.8            # a node's bearing older than this is not used for an algorithm's fix
ALGS = ("gcc", "srp", "combined", "tracker")
ALG_NAMES = {"gcc": "GCC-PHAT", "srp": "SRP-PHAT", "combined": "Combined (sent)", "tracker": "Kalman tracker"}
MAX_POST = 64 * 1024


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


def _circ_std(deg):
    if len(deg) < 2:
        return None
    z = np.exp(1j * np.radians(np.asarray(deg, float))).mean()
    return math.degrees(math.sqrt(max(-2.0 * math.log(max(abs(z), 1e-12)), 0.0)))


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


def _json(o):
    return json.dumps(o, separators=(",", ":"), allow_nan=False, default=_default).encode()


def _default(o):
    if isinstance(o, np.generic):
        v = o.item()
        return None if isinstance(v, float) and not math.isfinite(v) else v
    if isinstance(o, np.ndarray):
        return o.tolist()
    raise TypeError(type(o))


def _clean(o):
    """Replace NaN/inf (json cannot carry them) with None, recursively."""
    if isinstance(o, float):
        return o if math.isfinite(o) else None
    if isinstance(o, dict):
        return {k: _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    if isinstance(o, np.generic):
        return _clean(o.item())
    return o


# ======================================================================== guided test (web)
class TestRun:
    """The accuracy test of accuracy.py, driven from the Test page instead of the terminal."""

    def __init__(self, dash, plan, tile, secs, settle, label):
        import accuracy
        self.acc = accuracy
        self.dash, self.plan, self.tile = dash, plan, tile
        self.secs, self.settle, self.label = float(secs), float(settle), label
        self.sampler = accuracy.Sampler(dash.names)
        self.i, self.phase, self.t_end, self.t0 = 0, "ready", None, None
        self.samples, self.steps, self.last = None, [], None
        self.started = time.time()
        self.run_id, self.error = None, None

    # called by Dashboard.publish with the freshly built state (lock held)
    def tick(self, out):
        now = time.time()
        s = self.sampler.sample(out, now)
        if self.phase == "settle" and now >= self.t_end:
            self.samples = []
            if self.plan[self.i]["kind"] == "point":
                self.phase, self.t_end = "record", now + self.secs
            else:
                self.phase, self.t_end, self.t0 = "walk", None, now
        elif self.phase == "record":
            self.samples.append(s)
            if now >= self.t_end:
                self._finish_step(dict(step=self.plan[self.i], samples=self.samples))
        elif self.phase == "walk":
            self.samples.append(s)

    def _finish_step(self, rec):
        st = dict(rec["step"], t0=rec.get("t0"), t1=rec.get("t1"))
        try:
            self.last = dict(name=st["name"], text=self.acc.quick(st, rec["samples"]),
                             res=_clean(self._brief(self.acc.analyse_step(st, rec["samples"], {}, []))))
        except Exception as e:                                  # never break the test on a summary
            self.last = dict(name=st["name"], text=f"(summary failed: {e})", res=None)
        self.steps = [r for r in self.steps if r["step"]["name"] != st["name"]] + [rec]
        self.i += 1
        self.phase, self.t_end, self.samples = ("ready" if self.i < len(self.plan) else "end"), None, None

    @staticmethod
    def _brief(r):
        return {k: r.get(k) for k in ("kind", "name", "truth", "mean", "bias", "spread", "rmse", "median",
                                      "tracked_pct", "cross_rmse", "cross_max", "duration", "speed", "n")}

    def action(self, what):
        now = time.time()
        if what == "go":
            if self.phase != "ready":
                raise ValueError(f"cannot start a step now ({self.phase})")
            self.phase, self.t_end = "settle", now + self.settle
        elif what == "arrived":
            if self.phase != "walk":
                raise ValueError("not walking")
            self._finish_step(dict(step=self.plan[self.i], samples=self.samples, t0=self.t0, t1=now))
        elif what == "redo":
            if self.phase in ("settle", "record", "walk"):
                self.phase, self.samples, self.t_end = "ready", None, None
            elif self.phase in ("ready", "end") and self.i > 0:
                self.i -= 1
                name = self.plan[self.i]["name"]
                self.steps = [r for r in self.steps if r["step"]["name"] != name]
                self.phase = "ready"
        elif what == "skip":
            if self.phase in ("ready", "settle", "record", "walk") and self.i < len(self.plan):
                self.i += 1
                self.phase = "ready" if self.i < len(self.plan) else "end"
                self.samples, self.t_end = None, None
        elif what == "finish":
            if not self.steps:
                raise ValueError("no finished step to save")
            if self.phase == "saving":
                return
            self.phase = "saving"
            threading.Thread(target=self._save, daemon=True, name="test-save").start()
        else:
            raise ValueError(f"unknown action {what}")

    def _save(self):
        cfg = json.loads(self.dash.config)
        session = dict(started=self.started, config=cfg, plan=self.plan, steps=list(self.steps), label=self.label,
                       args=dict(tile=self.tile, secs=self.secs, settle=self.settle, walk_speed=0.25, hands_free=0,
                                 source="web"))
        rid = time.strftime("accuracy_%Y%m%d_%H%M%S", time.localtime(self.started))
        try:
            self.acc.write_outputs(session, os.path.join(RUNS_DIR, rid))
            self.run_id, self.phase = rid, "saved"
        except Exception as e:
            traceback.print_exc()
            self.error, self.phase = f"saving failed: {e}", "end"

    def state(self):
        now = time.time()
        step = self.plan[self.i] if self.i < len(self.plan) else None
        left = None if self.t_end is None else max(0.0, self.t_end - now)
        return _clean(dict(active=True, label=self.label, plan=self.plan, i=self.i, n=len(self.plan), phase=self.phase,
                           step=step, left=_r(left, 1), elapsed=_r(now - self.t0, 1) if self.phase == "walk" else None,
                           done=[r["step"]["name"] for r in self.steps], last=self.last, tile=self.tile,
                           secs=self.secs, settle=self.settle, run_id=self.run_id, error=self.error))


# ======================================================================== dashboard
class Dashboard:
    def __init__(self, names, nodes, mode="live", port=8000, calib=None, trail_s=config.TRAIL_S, title="",
                 truth=None):
        self.names, self.nodes, self.mode, self.port = list(names), nodes, mode, port
        self.trail_s = trail_s
        self.static_truth = truth
        self.lock = threading.Lock()
        self.state = b"{}"
        self.log = deque(maxlen=LOG_ROWS)
        self.cols = (["t", "wall", "state", "x", "y", "vx", "vy", "speed", "std", "fix_x", "fix_y", "err",
                      "truth_x", "truth_y"] + [f"bearing_{n}" for n in self.names] +
                     [f"sigma_{n}" for n in self.names] + [f"snr_{n}" for n in self.names])
        self._last = -math.inf
        self.t_start = time.time()
        self.httpd = None
        self.key = security.load_key() if mode == "live" else None
        self.token = security.dashboard_token(self.key)
        self.origin = {n: fusion.node_origin(nodes[n]) for n in self.names}
        # per node: latest diag + bearing history per algorithm, (wall, {alg: [world, sigma, ok, q]})
        self.diag = {n: None for n in self.names}
        self.alg_hist = {n: deque(maxlen=900) for n in self.names}
        self.src = {n: None for n in self.names}
        self.node_cal = {n: None for n in self.names}
        self.algo_fix = {a: deque(maxlen=3000) for a in ALGS}            # (wall, x, y, std) or (wall, None..)
        self.algo_now = {a: None for a in ALGS}
        self.truth_now = None
        self.test = None
        self._runs_cache = {}
        self.out = {}
        calib = calib or {}
        cfg_nodes = {}
        for n in self.names:
            c = nodes[n]
            ci = calib.get(n) or {}
            cfg_nodes[n] = dict(
                pos=[_r(v) for v in c["pos"]], heading=_r(c["heading_deg"], 1),
                origin=[_r(v) for v in self.origin[n]],
                mics=[[_r(v, 4) for v in p] for p in fusion.mics_world(c)],
                mics_local=[[_r(v, 4) for v in p] for p in c["mics"]],
                cal=[_r(v) for v in c.get("cal", [0, 0, 0])],
                cal_date=ci.get("date"), cal_angles=ci.get("angles"),
                cal_spread=[_r(v, 2) for v in ci.get("spread", [])] or None)
        ip = lan_ip()
        self.config = _json(dict(
            title=title or "Sound source tracker", mode=mode, names=self.names, nodes=cfg_nodes,
            room=config.ROOM, room_margin=config.ROOM_MARGIN, trail_s=trail_s, started=self.t_start,
            stale_s=config.STALE_S, algs=list(ALGS), alg_names=ALG_NAMES,
            security=dict(signing=security.describe(self.key), signed=self.key is not None,
                          key_id=security.fingerprint(self.key), remote_link=f"http://{ip}:{port}/?token={self.token}",
                          rate_limit=config.RATE_LIMIT_PER_S, skew_s=config.MAX_CLOCK_SKEW_S),
            dsp=dict(fs=config.FS, frame=config.FRAME, hop=config.FRAME_HOP, window_s=config.WINDOW_S,
                     update_s=config.UPDATE_S, fmin=config.FMIN, fmax=config.FMAX, c=round(config.C, 1),
                     method=config.METHOD, chunk=config.CHUNK, baud=config.BAUD),
            settings=[
                ["Sample rate", f"{config.FS} Hz per microphone"],
                ["Serial link", f"{config.BAUD} baud, {config.CHUNK} samples/frame"],
                ["DOA method", config.METHOD], ["Analysis band", f"{config.FMIN:.0f}–{config.FMAX:.0f} Hz"],
                ["FFT frame", f"{config.FRAME} samples ({1000 * config.FRAME / config.FS:.0f} ms), hop {config.FRAME_HOP}"],
                ["Analysis window", f"{config.WINDOW_S:.2f} s, new bearing every {config.UPDATE_S:.2f} s"],
                ["Activity threshold", f"rms > {config.MIN_RMS:.0f}"],
                ["Speed of sound", f"{config.C:.1f} m/s at {config.TEMP_C:.0f} °C"],
                ["Bearing gate", f"χ² < {config.CHI2_GATE:.0f}, sigma {config.SIGMA_FLOOR_DEG}–{config.SIGMA_MAX_DEG}°"],
                ["Snapshot fix", f"bearings within {config.SYNC_TOL_S} s, crossing ≥ {config.MIN_CROSS_DEG:.0f}°, "
                                 f"1σ ≤ {config.MAX_FIX_STD} m"],
                ["Track life", f"confirm after {config.CONFIRM_UPDATES} bearings, coast {config.COAST_S} s, "
                               f"expire {config.EXPIRE_S} s"],
                ["Process noise", f"{config.ACCEL_STD} m/s² (×{config.MANEUVER_GAIN:.0f} in a manoeuvre)"],
                ["Network security", security.describe(self.key)],
            ]))

    # ------------------------------------------------------------------ server
    def start(self):
        dash = self

        class H(BaseHTTPRequestHandler):
            server_version = "esw-dashboard"
            sys_version = ""

            def _send(self, body, ctype, code=200, extra=()):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                for k, v in security.SECURITY_HEADERS:
                    self.send_header(k, v)
                for k, v in extra:
                    self.send_header(k, v)
                self.end_headers()
                if self.command != "HEAD":
                    self.wfile.write(body)

            def _err(self, code, msg):
                self._send(_json(dict(error=msg)), "application/json", code)

            def _allowed(self, q):
                if security.is_local(self.client_address[0]):
                    return True
                tok = self.headers.get("X-Token") or (q.get("token") or [""])[0]
                import hmac
                return bool(tok) and hmac.compare_digest(tok.encode(), dash.token.encode())

            def do_HEAD(self):
                self.do_GET()

            def do_GET(self):
                u = urlparse(self.path)
                path, q = u.path, parse_qs(u.query)
                try:
                    # the script and style sheet hold no data and the browser fetches them without
                    # the token header, so only the page itself and the data need the token
                    if path not in ("/app.js", "/app.css") and not self._allowed(q):
                        if path in ("/", "/index.html"):
                            self._send(DENIED_PAGE, "text/html; charset=utf-8", 401)
                        else:
                            self._err(401, "token required: open the link printed by the fuse laptop")
                        return
                    if path in STATIC:
                        fn, ctype = STATIC[path]
                        with open(os.path.join(HERE, "dashboard", fn), "rb") as f:
                            self._send(f.read(), ctype)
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
                    elif path.startswith("/api/node/"):
                        n = path[len("/api/node/"):]
                        if n not in dash.names:
                            return self._err(404, "no such node")
                        self._send(_json(dash.node_view(n)), "application/json")
                    elif path == "/api/algos":
                        self._send(_json(dash.algos_view()), "application/json")
                    elif path == "/api/runs":
                        self._send(_json(dash.runs_list()), "application/json")
                    elif path.startswith("/api/run/"):
                        rid = path[len("/api/run/"):]
                        if not RUN_ID.match(rid):
                            return self._err(404, "no such run")
                        r = dash.run_view(rid)
                        if r is None:
                            return self._err(404, "no such run")
                        self._send(_json(r), "application/json")
                    elif path == "/api/layouts":
                        f = os.path.join(HERE, "layouts", "layouts.json")
                        if not os.path.isfile(f):
                            return self._err(404, "no layout study yet: run  uv run layouts.py simulate")
                        with open(f, "rb") as fh:
                            self._send(fh.read(), "application/json")
                    elif path in ("/api/scenario/height", "/api/scenario/speakers", "/api/scenario/levels"):
                        name = path.rsplit("/", 1)[1]
                        f = os.path.join(HERE, "scenarios", f"{name}.json")
                        if not os.path.isfile(f):
                            return self._err(404, f"no {name} study yet: run  uv run scenarios.py {name}")
                        with open(f, "rb") as fh:
                            self._send(fh.read(), "application/json")
                    elif path == "/api/report":
                        self._send(_json(dash.report_view()), "application/json")
                    elif path == "/api/test":
                        with dash.lock:
                            st = dash.test.state() if dash.test else dict(active=False)
                        self._send(_json(st), "application/json")
                    elif path.startswith("/runs/"):
                        parts = path.split("/")
                        if len(parts) != 4 or not RUN_ID.match(parts[2]) or not RUN_FILE.match(parts[3]):
                            return self._err(404, "not found")
                        f = os.path.join(dash.run_dir(parts[2]) or "", parts[3])
                        if not os.path.isfile(f):
                            return self._err(404, "not found")
                        with open(f, "rb") as fh:
                            self._send(fh.read(), "image/png" if f.endswith(".png") else "text/html; charset=utf-8")
                    else:
                        self._err(404, "not found")
                except (BrokenPipeError, ConnectionResetError):
                    pass
                except Exception as e:
                    traceback.print_exc()
                    try:
                        self._err(500, f"server error: {e}")
                    except OSError:
                        pass

            def do_POST(self):
                u = urlparse(self.path)
                try:
                    if not self._allowed(parse_qs(u.query)):
                        return self._err(401, "token required")
                    # CSRF guard: a JSON body (browsers cannot send that cross-site without CORS) from
                    # this same site
                    origin = self.headers.get("Origin")
                    if origin and urlparse(origin).netloc != self.headers.get("Host"):
                        return self._err(403, "cross-site request refused")
                    if (self.headers.get("Content-Type") or "").split(";")[0].strip() != "application/json":
                        return self._err(415, "JSON body required")
                    n = int(self.headers.get("Content-Length") or 0)
                    if n > MAX_POST:
                        return self._err(413, "request too large")
                    try:
                        body = json.loads(self.rfile.read(n) or b"{}")
                    except ValueError:
                        return self._err(400, "bad JSON")
                    if not isinstance(body, dict):
                        return self._err(400, "bad JSON")
                    if u.path.startswith("/api/test/"):
                        st = dash.test_action(u.path[len("/api/test/"):], body)
                        self._send(_json(st), "application/json")
                    elif u.path.startswith("/api/run/") and u.path.endswith("/skip"):
                        rid = u.path[len("/api/run/"):-len("/skip")]
                        if not RUN_ID.match(rid):
                            return self._err(404, "no such run")
                        self._send(_json(dash.run_skip(rid, body.get("skip"))), "application/json")
                    else:
                        self._err(404, "not found")
                except ValueError as e:
                    self._err(400, str(e))
                except (BrokenPipeError, ConnectionResetError):
                    pass
                except Exception as e:
                    traceback.print_exc()
                    self._err(500, f"server error: {e}")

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
        print(f"dashboard: http://localhost:{self.port}   (this laptop, no token needed)", flush=True)
        if ip != "127.0.0.1":
            print(f"           http://{ip}:{self.port}/?token={self.token}   (other laptops / phones: use this link)",
                  flush=True)

    def stop(self):
        if self.httpd is not None:
            self.httpd.shutdown()
            self.httpd.server_close()
            self.httpd = None

    # ------------------------------------------------------------------ input
    def ingest(self, m, src=None):
        """Every validated message (meas and diag) also comes here, for the per-node / per-algorithm views."""
        n = m.get("node")
        if n not in self.diag:
            return
        now = time.time()
        hd = self.nodes[n]["heading_deg"]
        with self.lock:
            self.src[n] = src
            if m.get("type") == "diag":
                d = {k: v for k, v in m.items() if k not in ("v", "type", "n")}
                d["wall"] = now
                self.diag[n] = d
                if isinstance(d.get("cal"), list):
                    self.node_cal[n] = d["cal"]
                return
            rec = {}
            for a, v in (m.get("alg") or {}).items():
                rec[a] = [(v[0] + hd) % 360.0, v[1], bool(v[2]), v[3] if len(v) > 3 else None]
            if m.get("valid") and isinstance(m.get("local"), (int, float)):
                rec["combined"] = [(m["local"] + hd) % 360.0, m["sigma"], True, None]
            elif m.get("valid"):
                rec["combined"] = [m["bearing"], m["sigma"], True, None]
            else:
                rec["combined"] = [None, None, False, None]
            self.alg_hist[n].append((now, rec, m.get("used"), m.get("snr_db"), self.truth_now))

    def _alg_fixes(self, now, snap):
        """Snapshot triangulation from each algorithm's freshest bearings (no tracker), + the tracker."""
        res = {}
        for a in ("gcc", "srp", "combined"):
            obs, bear = [], {}
            for n in self.names:
                h = self.alg_hist[n]
                if not h:
                    continue
                t, rec, _, _, _ = h[-1]
                v = rec.get(a)
                if v is None or v[0] is None:
                    continue
                fresh = now - t < ALG_FRESH_S
                bear[n] = [_r(v[0], 2), _r(v[1], 2), bool(v[2] and fresh)]
                if v[2] and fresh:
                    obs.append(dict(node=n, t=t, bearing=float(v[0]), sigma=max(float(v[1]), 0.5), origin=self.origin[n]))
            fix, why = fusion.triangulate(obs) if len(obs) >= 2 else (None, "fewer than 2 usable bearings")
            res[a] = dict(fix=None if fix is None else [_r(fix["pos"][0]), _r(fix["pos"][1]), _r(fix["std"])],
                          reason=None if fix else why, bearings=bear, n_used=len(fix["used"]) if fix else 0)
        tr = snap["track"]
        if tr is not None and tr["state"] in ("confirmed", "coasting"):
            p = tr["pos_now"]
            std = math.sqrt(max(float(np.linalg.eigvalsh(tr["cov_now"]).max()), 0.0))
            res["tracker"] = dict(fix=[_r(p[0]), _r(p[1]), _r(std)], reason=None, bearings={}, n_used=None)
        else:
            res["tracker"] = dict(fix=None, reason="no confirmed track", bearings={}, n_used=None)
        tr_ = self.truth_now
        for a, v in res.items():
            f = v["fix"]
            self.algo_fix[a].append((now, None, None, None, tr_) if f is None else (now, f[0], f[1], f[2], tr_))
        self.algo_now = res
        return res

    # ------------------------------------------------------------------ live state
    def publish(self, eng, snap, truth=None, force=False):
        """Build the JSON state from a FusionEngine snapshot.  Call with the engine lock held."""
        wall = time.monotonic()
        if not force and wall - self._last < PUBLISH_S:
            return
        self._last = wall
        if truth is None:
            truth = self.static_truth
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
        with self.lock:
            self.truth_now = None if truth is None else (float(truth[0]), float(truth[1]))
            out["algos"] = self._alg_fixes(time.time(), snap)
            if self.test is not None:
                self.test.tick(out)
                out["test"] = dict(phase=self.test.phase, i=self.test.i, n=len(self.test.plan))
            body = _json(_clean(out))
            self.state = body
            self.out = out
            self.log.append([row[c] for c in self.cols])

    def series(self):
        with self.lock:
            rows = list(self.log)
        if rows:
            t_min = rows[-1][0] - SERIES_S
            rows = [r for r in rows if r[0] >= t_min]
        return _json(_clean(dict(cols=self.cols, rows=rows)))

    def csv(self):
        with self.lock:
            rows = list(self.log)
        lines = [",".join(self.cols)]
        lines += [",".join("" if v is None else str(v) for v in r) for r in rows]
        return ("\n".join(lines) + "\n").encode()

    # ------------------------------------------------------------------ node page
    def node_view(self, n, span=60.0):
        now = time.time()
        with self.lock:
            d = dict(self.diag[n]) if self.diag[n] else None
            hist = [h for h in self.alg_hist[n] if h[0] >= now - span]
            nd = (self.out.get("nodes") or {}).get(n)
            truth = self.truth_now
        series = {a: [[_r(t - now, 2), _r(rec[a][0], 2), bool(rec[a][2])] for t, rec, _, _, _ in hist
                      if rec.get(a) and rec[a][0] is not None] for a in ("gcc", "srp", "combined")}
        stats = {}
        for a in ("gcc", "srp", "combined"):
            recent = [rec[a] for t, rec, _, _, _ in hist if t >= now - 10 and rec.get(a)]
            ok = [v[0] for v in recent if v[2] and v[0] is not None]
            stats[a] = dict(n=len(recent), valid_pct=_r(100.0 * len(ok) / len(recent), 0) if recent else None,
                            std=_r(_circ_std(ok), 2))
        used = {}
        for _, _, u, _, _ in hist:
            if u:
                used[u] = used.get(u, 0) + 1
        expect = None
        if truth is not None:
            o = self.origin[n]
            expect = _r(math.degrees(math.atan2(truth[1] - o[1], truth[0] - o[0])) % 360.0, 2)
        if d is not None:
            d["age"] = _r(now - d.pop("wall"), 2)
        return _clean(dict(name=n, diag=d, series=series, stats=stats, used=used, status=nd, expect=expect,
                           heading=self.nodes[n]["heading_deg"], node_cal=self.node_cal[n], src=self.src[n],
                           snr=[[_r(t - now, 2), s] for t, _, _, s, _ in hist if s is not None]))

    # ------------------------------------------------------------------ algorithm page
    def algos_view(self, span=60.0):
        now = time.time()
        with self.lock:
            fx = {a: [f for f in self.algo_fix[a] if f[0] >= now - span] for a in ALGS}
            cur = dict(self.algo_now)
            truth = self.truth_now
            hist = {n: [h for h in self.alg_hist[n] if h[0] >= now - span] for n in self.names}
        out = {}
        for a in ALGS:
            f = fx[a]
            last10 = [p for p in f if p[0] >= now - 10]
            pts = np.array([[p[1], p[2]] for p in last10 if p[1] is not None], float).reshape(-1, 2)
            stat = dict(avail=_r(100.0 * len(pts) / len(last10), 0) if last10 else None,
                        spread=_r(math.sqrt(np.mean(np.sum((pts - pts.mean(axis=0)) ** 2, axis=1))), 3) if len(pts) > 2 else None,
                        std=_r(np.mean([p[3] for p in last10 if p[3] is not None]), 3) if len(pts) else None)
            # error against the true position AT THE TIME of each fix (the source may be moving)
            e = np.array([math.hypot(p[1] - p[4][0], p[2] - p[4][1]) for p in last10 if p[1] is not None and p[4] is not None])
            if len(e):
                stat.update(err_median=_r(np.median(e), 3), err_rmse=_r(math.sqrt(np.mean(e ** 2)), 3))
            nb = {}
            if a != "tracker":
                for n in self.names:
                    rows = [(rec[a], tru) for t, rec, _, _, tru in hist[n] if t >= now - 10 and rec.get(a)]
                    vals = [v for v, _ in rows]
                    ok = [v[0] for v in vals if v[2] and v[0] is not None]
                    o = self.origin[n]
                    errs = [((v[0] - math.degrees(math.atan2(tru[1] - o[1], tru[0] - o[0])) + 180) % 360 - 180)
                            for v, tru in rows if v[2] and v[0] is not None and tru is not None]
                    e = _r(math.sqrt(np.mean(np.square(errs))), 2) if errs else None
                    nb[n] = dict(valid_pct=_r(100.0 * len(ok) / len(vals), 0) if vals else None,
                                 std=_r(_circ_std(ok), 2), rms_err=e)
            out[a] = dict(name=ALG_NAMES[a], now=cur.get(a), stats=stat, nodes=nb,
                          path=[[_r(p[0] - now, 2), p[1], p[2]] for p in f if p[1] is not None][-300:])
        bears = {n: {a: [[_r(t - now, 2), _r(rec[a][0], 2), bool(rec[a][2])] for t, rec, _, _, _ in hist[n]
                         if rec.get(a) and rec[a][0] is not None] for a in ("gcc", "srp", "combined")}
                 for n in self.names}
        return _clean(dict(algs=out, bearings=bears, truth=list(truth) if truth else None))

    # ------------------------------------------------------------------ test page
    def test_action(self, what, body):
        import accuracy
        if what == "start":
            tile = float(body.get("tile") or 0.3)
            if not (0.05 <= tile <= 2.0):
                raise ValueError("tile must be 0.05 - 2 m")
            secs = min(max(float(body.get("secs") or 15), 3), 120)
            settle = min(max(float(body.get("settle") or 3), 0), 30)
            kind = body.get("plan") or "default"
            cfg = json.loads(self.config)
            if kind == "default":
                plan = accuracy.default_plan(cfg, tile)
            elif kind == "range":
                with open(os.path.join(HERE, "plan_range.txt")) as f:
                    plan = accuracy.parse_plan(f.read(), tile, "plan_range.txt")
            elif kind == "custom":
                plan = accuracy.parse_plan(str(body.get("text") or "")[:20000], tile, "your plan")
            else:
                raise ValueError("plan must be default, range or custom")
            label = str(body.get("label") or kind)[:60]
            with self.lock:
                if self.test is not None and self.test.phase in ("settle", "record", "walk", "saving"):
                    raise ValueError("a test step is running; cancel it first")
                self.test = TestRun(self, plan, tile, secs, settle, label)
                return self.test.state()
        with self.lock:
            if what == "cancel":
                self.test = None
                return dict(active=False)
            if self.test is None:
                raise ValueError("no test running: start one first")
            self.test.action(what)
            return self.test.state()

    # ------------------------------------------------------------------ results / report
    def run_dir(self, rid):
        for base in (RUNS_DIR, HERE):
            p = os.path.join(base, rid)
            if os.path.isfile(os.path.join(p, "session.json")):
                return p
        return None

    def runs_list(self):
        out = []
        seen = set()
        for base in (RUNS_DIR, HERE):
            if not os.path.isdir(base):
                continue
            for rid in sorted(os.listdir(base)):
                p = os.path.join(base, rid)
                if rid in seen or not RUN_ID.match(rid) or not os.path.isfile(os.path.join(p, "summary.json")):
                    continue
                seen.add(rid)
                try:
                    with open(os.path.join(p, "summary.json")) as f:
                        sm = json.load(f)
                    meta = self._run_meta(p)
                except (OSError, ValueError):
                    continue
                out.append(dict(id=rid, overall=sm.get("overall"), bearing=sm.get("bearing"), **meta))
        out.sort(key=lambda r: r.get("started") or 0, reverse=True)
        return _clean(out)

    def _run_meta(self, p):
        """Small facts about a run, read from session.json (cached by modification time)."""
        f = os.path.join(p, "session.json")
        mt = os.path.getmtime(f)
        c = self._runs_cache.get(("meta", f))
        if c and c[0] == mt:
            return c[1]
        with open(f) as fh:
            s = json.load(fh)
        meta = dict(started=s.get("started"), mode=(s.get("config") or {}).get("mode"), label=s.get("label"),
                    skip=s.get("skip") or [], n_steps=len(s.get("steps") or []),
                    has_report=os.path.isfile(os.path.join(p, "report.html")))
        self._runs_cache[("meta", f)] = (mt, meta)
        return meta

    def run_view(self, rid):
        import accuracy
        p = self.run_dir(rid)
        if p is None:
            return None
        f = os.path.join(p, "session.json")
        mt = os.path.getmtime(f)
        c = self._runs_cache.get(("run", f))
        if c and c[0] == mt:
            return c[1]
        with open(f) as fh:
            s = json.load(fh)
        skip = s.get("skip") or []
        kept = dict(s, steps=[r for r in s["steps"] if r["step"]["name"] not in skip])
        res = accuracy.analyse(kept)
        causes = accuracy.cause_analysis(s, res)
        steps = []
        for r in res["steps"]:
            r = dict(r)
            if r.get("pts") and len(r["pts"]) > 300:
                r["pts"] = r["pts"][::len(r["pts"]) // 300 + 1]
            for v in (r.get("bearing") or {}).values():
                v.pop("errs", None)
            steps.append(r)
        errs = sorted(res["errors"])
        cdf = [errs[int(i)] for i in np.linspace(0, len(errs) - 1, min(len(errs), 200))] if errs else []
        figs = sorted(fn for fn in os.listdir(p) if fn.endswith(".png"))
        out = _clean(dict(id=rid, started=s.get("started"), label=s.get("label"), config=s["config"],
                          args=s.get("args"), plan=s.get("plan"), skip=skip,
                          all_steps=[r["step"]["name"] for r in s["steps"]],
                          steps=steps, overall=res["overall"], bearing=res["bearing"], causes=causes, cdf=cdf,
                          figures=figs, has_report=os.path.isfile(os.path.join(p, "report.html"))))
        self._runs_cache[("run", f)] = (mt, out)
        return out

    def run_skip(self, rid, skip):
        import accuracy
        p = self.run_dir(rid)
        if p is None:
            raise ValueError("no such run")
        if not isinstance(skip, list) or not all(isinstance(v, str) for v in skip) or len(skip) > 100:
            raise ValueError("skip must be a list of step names")
        with open(os.path.join(p, "session.json")) as fh:
            s = json.load(fh)
        names = {r["step"]["name"] for r in s["steps"]}
        bad = [v for v in skip if v not in names]
        if bad:
            raise ValueError(f"not in this run: {', '.join(bad)}")
        s["skip"] = skip
        accuracy.write_outputs(s, p)
        return self.run_view(rid)

    def report_view(self):
        runs = self.runs_list()
        detail = []
        for r in runs[:12]:
            v = self.run_view(r["id"])
            if v is not None:
                detail.append(v)
        with self.lock:
            st = json.loads(self.state or b"{}")
            node_cal = dict(self.node_cal)
        return _clean(dict(generated=time.time(), config=json.loads(self.config), state=st, algos=self.algos_view(),
                           runs=detail, node_cal=node_cal, uptime=time.time() - self.t_start))


DENIED_PAGE = b"""<!doctype html><html><head><meta charset="utf-8"><title>Access needed</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>body{font:16px/1.5 system-ui,sans-serif;background:#f5f4ec;color:#26281d;display:grid;place-items:center;
min-height:100vh;margin:0;padding:16px}div{max-width:460px}code{background:#e8e7da;padding:2px 6px;border-radius:4px}</style>
</head><body><div><h1>Access token needed</h1><p>This dashboard only answers other machines that have its link.
Open the link printed by the fuse laptop, the one ending in <code>?token=...</code>.</p></div></body></html>"""
