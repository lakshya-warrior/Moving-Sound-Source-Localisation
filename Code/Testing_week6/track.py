#!/usr/bin/env python3
"""
Moving-source tracker. Nodes stream audio continuously over Wi-Fi; every HOP seconds the host
runs SRP-PHAT on the last WIN seconds of each node, triangulates the bearings, and smooths the
fixes with a constant-velocity Kalman filter.

  python track.py --plot                 # live map, nodes A,B,C, update every 2 s
  python track.py --static --plot        # STATIONARY source: live map + x/y-vs-time, averaged estimate
  python track.py --static --plot --truth 0.6,1.8   # same, and show the error to the true position
  python track.py --nodes A,B --hop 2 --win 2
  python track.py --sim                  # no hardware: moving source through the whole pipeline
  python track.py --check --src 0.6,1.8  # known source position: every node's bearing vs expected
  python track.py --calib A --angle 90   # per-node cal offsets + wiring test (source at 90 deg from A)
  python track.py --calib A,B,C --src 0.6,1.8 --save   # calibrate all nodes at once, write calib.json
  (calib.json, if present, overrides cal / bias_deg in NODES.  --ignore-calib skips it.)

Fedora: sudo firewall-cmd --add-port=5006/tcp      (nodes connect back to this TCP port)
Needs : pip install numpy scipy matplotlib
"""
import argparse, json, math, os, socket, struct, threading, time
from collections import deque
import numpy as np
from scipy.signal import butter, sosfilt

FS, CHUNK = 16000, 256
UDP_PORT, TCP_PORT = 4210, 5006
MAGIC = b"\xDE\xAD\xBE\xEF"
PKT = 4 + 1 + 4 + CHUNK * 3 * 2          # magic | node u8 | seq u32 | 256x3 int16
C = 343.0                                # m/s (set from --temp at start-up)
FMIN, FMAX = 300.0, 3500.0
MIN_RMS = 120.0                          # frames quieter than this are ignored (int16 units)
FRAME = 4096                             # 0.256 s analysis frame (50 % overlap inside the window)
PAIRS = [(0, 1), (0, 2), (1, 2)]
STEP = 1                                 # steering grid, degrees
STATIC_MAX_SPREAD = 30.0                 # static mode: ignore a node's bearing if its peak is wider than this (deg)
OUTLIER_M = 0.35                         # drop a node whose ray misses the fix by more than this
SIGMA_A = 0.2                            # m/s^2, expected manoeuvring of the source
GATE = 11.8                              # Mahalanobis^2 gate (99.7 %, 2 DOF)
ID2NAME = {1: "A", 2: "B", 3: "C"}       # NODE_ID in the firmware -> name below

# ---------------- EDIT: your layout (metres) - same convention as locate.py ----------------
# mics = [Mic1, Mic2, Mic3] in the node frame; cal = per-channel sample offsets (np.roll by -cal)
NODES = {
    "A": dict(pos=(0.0, 0.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.14, 0.00), (0.14, -0.054)], cal=[0, 0, 0]),
    "B": dict(pos=(-1.80, 3.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, -0.063)], cal=[0, 6, 5]),
    "C": dict(pos=(1.2, 3.00), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, -0.063)], cal=[0, -1, 0]),
}
# optional per node:  bias_deg = constant bearing correction (deg), added to the measured bearing.
# cal may be fractional (e.g. 5.75) - it is applied as a phase shift, not a whole-sample roll.
CALIB_FILE = "calib.json"
# --------------------------------------------------------------------------------------------
SOS = butter(4, [FMIN, FMAX], btype="bandpass", fs=FS, output="sos")


def unit(deg):
    r = math.radians(deg)
    return np.array([math.cos(r), math.sin(r)])


def origin(cfg):
    """World position of the array centre (bearing rays start here, not at Mic1)."""
    th = math.radians(cfg["heading_deg"])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return np.array(cfg["pos"]) + R @ np.mean(np.asarray(cfg["mics"], float), axis=0)


def set_temp(t_c):
    """Speed of sound from air temperature (deg C). 1 deg C ~ 0.17 % ~ 0.1 deg bearing error."""
    global C
    C = 331.3 + 0.606 * t_c


def world_bearing(cfg, local):
    return (local + cfg["heading_deg"] + cfg.get("bias_deg", 0.0)) % 360


def load_calib(path=CALIB_FILE):
    if not os.path.exists(path):
        return
    with open(path) as fh:
        d = json.load(fh)
    for n, v in d.items():
        if n in NODES:
            NODES[n].update(v)
            print(f"calibration for {n} loaded from {path}: {v}")


def save_calib(new, path=CALIB_FILE):
    d = {}
    if os.path.exists(path):
        with open(path) as fh:
            d = json.load(fh)
    d.update(new)
    with open(path, "w") as fh:
        json.dump(d, fh, indent=2)
    print(f"  saved to {path} (loaded automatically next run)")


# ================================ streaming input ====================================
class NodeBuf:
    """Ring buffer of the last few seconds of one node; gaps from lost packets become silence."""
    def __init__(self, secs=8):
        self.q = deque(maxlen=int(secs * FS / CHUNK))
        self.lock = threading.Lock()
        self.last = None
        self.t = 0.0
        self.lost = 0

    def push(self, seq, arr, reset=False):
        with self.lock:
            if reset or self.last is None:
                self.q.clear()
            else:
                gap = (seq - self.last - 1) & 0xFFFFFFFF
                if gap > 250:
                    self.q.clear()
                elif gap > 0:
                    self.lost += gap
                    for _ in range(gap):
                        self.q.append(np.zeros((CHUNK, 3), np.int16))
            self.last = seq
            self.q.append(arr)
            self.t = time.time()

    def latest(self, n_chunks):
        with self.lock:
            if len(self.q) < n_chunks:
                return None, None
            return np.concatenate(list(self.q)[-n_chunks:]).astype(np.float64), time.time() - self.t


def recv_exact(conn, n):
    buf = bytearray()
    while len(buf) < n:
        c = conn.recv(n - len(buf))
        if not c:
            raise ConnectionError("closed")
        buf += c
    return bytes(buf)


def reader(conn, addr, bufs):
    conn.settimeout(5)
    first, name = True, "?"
    try:
        while True:
            pkt = recv_exact(conn, PKT)
            if pkt[:4] != MAGIC:
                raise ValueError("bad magic")
            name = ID2NAME.get(pkt[4])
            if name not in bufs:
                continue
            seq = struct.unpack_from("<I", pkt, 5)[0]
            arr = np.frombuffer(pkt[9:], dtype="<i2").reshape(CHUNK, 3)
            if first:
                print(f"node {name} connected from {addr[0]}")
            bufs[name].push(seq, arr, reset=first)
            first = False
    except Exception as e:
        print(f"node {name} ({addr[0]}) disconnected: {e}")
    finally:
        conn.close()


def serve(bufs):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", TCP_PORT))
    srv.listen(8)
    while True:
        conn, addr = srv.accept()
        threading.Thread(target=reader, args=(conn, addr, bufs), daemon=True).start()


def announce(bcast):
    """Broadcast 'TRACK' every second; disconnected nodes use it to find this host and reconnect."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    while True:
        s.sendto(b"TRACK", (bcast, UDP_PORT))
        time.sleep(1.0)


# ================================== SRP-PHAT ==========================================
class Srp:
    """Steered-response power over 0..360 deg for one node. Fractional delays are evaluated
    directly from the PHAT cross-spectrum (no integer-lag rounding)."""
    def __init__(self, mics):
        mics = np.asarray(mics, float)
        self.n, N = FRAME, 2 * FRAME
        f = np.fft.rfftfreq(N, 1 / FS)
        self.band = (f >= FMIN) & (f <= FMAX)
        fb = self.fb = f[self.band]
        self.ang = np.arange(0, 360, STEP)
        u = np.stack([np.cos(np.radians(self.ang)), np.sin(np.radians(self.ang))], axis=1)
        # plane wave from direction u: t_i - t_j = -(p_i - p_j).u / c
        self.E = [np.exp(2j * np.pi * np.outer(-(u @ (mics[i] - mics[j])) / C, fb)) for i, j in PAIRS]
        self.win = np.hanning(self.n)[:, None]

    def frame(self, f, cal=(0, 0, 0)):
        X = np.fft.rfft((f - f.mean(axis=0)) * self.win, 2 * self.n, axis=0)[self.band]
        # per-channel sample offset (may be fractional): y[n] = x[n + cal]  <=>  X * exp(+j 2 pi f cal / FS)
        X = X * np.exp(2j * np.pi * np.outer(self.fb, np.asarray(cal, float)) / FS)
        s = np.zeros(len(self.ang))
        for (i, j), E in zip(PAIRS, self.E):
            R = X[:, i] * np.conj(X[:, j])
            R /= np.abs(R) + 1e-9                       # PHAT
            s += np.real(E @ R)
        return s


def bearing(x, cfg, srp, max_frames=None):
    """x: (n,3) raw window. -> dict(bearing, spread, quality, used) or None."""
    y = sosfilt(SOS, x, axis=0)
    starts = list(range(0, len(y) - FRAME + 1, FRAME // 2))
    rms = np.array([np.sqrt(np.mean(y[s:s + FRAME] ** 2)) for s in starts])
    if len(rms) == 0 or rms.max() < MIN_RMS:
        return None
    keep = rms > max(MIN_RMS, 0.3 * rms.max())
    if max_frames and keep.sum() > max_frames:                 # keep only the loudest frames
        keep &= rms >= np.sort(rms)[-max_frames]
    spec = sum(srp.frame(y[s:s + FRAME], cfg["cal"]) for s, k in zip(starts, keep) if k) / keep.sum()

    b = int(np.argmax(spec))
    y0, y1, y2 = spec[(b - 1) % 360], spec[b], spec[(b + 1) % 360]
    den = y0 - 2 * y1 + y2
    off = 0.5 * (y0 - y2) / den if abs(den) > 1e-12 else 0.0        # parabolic sub-degree peak
    base = float(np.median(spec))
    if y1 - base < 1e-9:
        return None
    thr = base + 0.5 * (y1 - base)                                    # half-height width -> sigma
    L = R = 0
    while L + R < 358 and spec[(b - L - 1) % 360] > thr:
        L += 1
    while L + R < 358 and spec[(b + R + 1) % 360] > thr:
        R += 1
    spread = max((L + R + 1) * STEP / 2.355, 2.0)
    return dict(bearing=((b + off) * STEP) % 360, spread=spread,
                quality=float((y1 - base) / (abs(y1) + 1e-12)), used=int(keep.sum()))


# ============================ triangulation + tracking ================================
def triangulate(obs, min_s=3.0):
    """obs = [(name, pos, world_bearing_deg, spread_deg)] -> dict(pt, per, behind, rms) or None."""
    if len(obs) < 2:
        return None
    ds = [unit(o[2]) for o in obs]
    if not any(abs(ds[i][0] * ds[j][1] - ds[i][1] * ds[j][0]) >= 0.05
               for i in range(len(ds)) for j in range(i + 1, len(ds))):
        return None
    A, b = np.zeros((2, 2)), np.zeros(2)
    for o, d in zip(obs, ds):
        w = 1.0 / max(o[3], min_s) ** 2
        M = np.eye(2) - np.outer(d, d)
        A += w * M
        b += w * (M @ np.array(o[1]))
    try:
        pt = np.linalg.solve(A, b)
    except np.linalg.LinAlgError:
        return None
    per, behind = [], []
    for o, d in zip(obs, ds):
        v = pt - np.array(o[1])
        per.append((o[0], float(abs(d[0] * v[1] - d[1] * v[0]))))
        if float(d @ v) < 0:
            behind.append(o[0])
    return dict(pt=pt, per=per, behind=behind, rms=math.sqrt(np.mean([p[1] ** 2 for p in per])))


def robust_fix(obs, min_s=3.0):
    """Triangulate; with >=3 nodes, drop the one ray that disagrees. -> (res, used_obs, r_meas)."""
    res, used = triangulate(obs, min_s), obs
    if res is not None and len(obs) >= 3:
        worst = max(res["per"], key=lambda r: r[1])
        if worst[1] > OUTLIER_M and worst[1] > 2 * np.median([p[1] for p in res["per"]]):
            best = None
            for k in range(len(obs)):
                sub = obs[:k] + obs[k + 1:]
                r = triangulate(sub, min_s)
                if r and (best is None or r["rms"] < best[0]["rms"]):
                    best = (r, sub)
            if best and best[0]["rms"] < 0.5 * res["rms"]:
                res, used = best
    if res is None:
        return None, used, 0.0
    if len(used) == 2 and res["behind"]:
        return None, used, 0.0                      # rays diverge
    d = [np.linalg.norm(res["pt"] - np.array(o[1])) for o in used]
    ang = [d_i * math.radians(o[3]) for d_i, o in zip(d, used)]   # cross-range error per node
    r = math.sqrt(np.mean(np.square(ang)) / len(used) + res["rms"] ** 2)
    return res, used, max(r, 0.10)


class Track:
    """Constant-velocity Kalman filter on (x, y, vx, vy) with outlier gating."""
    def __init__(self):
        self.x = None
        self.rej = 0

    def step(self, z, r, dt):
        if self.x is None:
            if z is None:
                return None
            self.x = np.array([z[0], z[1], 0.0, 0.0])
            self.P = np.diag([r * r, r * r, 1.0, 1.0])
            return self.x[:2].copy()
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = SIGMA_A ** 2
        Q = q * np.array([[dt**4 / 4, 0, dt**3 / 2, 0], [0, dt**4 / 4, 0, dt**3 / 2],
                          [dt**3 / 2, 0, dt**2, 0], [0, dt**3 / 2, 0, dt**2]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        if z is not None:
            H = np.hstack([np.eye(2), np.zeros((2, 2))])
            S = H @ self.P @ H.T + r * r * np.eye(2)
            y = np.asarray(z) - H @ self.x
            if y @ np.linalg.solve(S, y) <= GATE:
                K = self.P @ H.T @ np.linalg.inv(S)
                self.x = self.x + K @ y
                self.P = (np.eye(4) - K @ H) @ self.P
                self.rej = 0
            else:
                self.rej += 1
                if self.rej >= 3:                   # lost it: restart on the new fix
                    self.x = None
                    return self.step(z, r, dt)
        return self.x[:2].copy()


# ===================================== display ========================================
class Live:
    def __init__(self, names):
        import matplotlib.pyplot as plt
        self.plt, self.names, self.raw, self.trk = plt, names, [], []
        plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(7, 7))

    def draw(self, used, fix, trk, t):
        ax = self.ax
        ax.clear()
        pts = [np.array(NODES[n]["pos"]) for n in self.names] + self.raw[-50:] + self.trk[-50:]
        pts = np.array(pts)
        lo, hi = pts.min(axis=0) - 0.8, pts.max(axis=0) + 0.8
        span, cen = max(max(hi - lo), 2.0), (lo + hi) / 2
        ax.set_xlim(cen[0] - span / 2, cen[0] + span / 2)
        ax.set_ylim(cen[1] - span / 2, cen[1] + span / 2)
        for k, n in enumerate(self.names):
            p = np.array(NODES[n]["pos"])
            ax.plot(*p, "ks", ms=9)
            ax.annotate(n, p, xytext=(7, 7), textcoords="offset points")
        for o in used:
            p, q = np.array(o[1]), np.array(o[1]) + 3 * span * unit(o[2])
            ax.plot([p[0], q[0]], [p[1], q[1]], "--", alpha=0.6)
        if fix is not None:
            self.raw.append(fix)
        if trk is not None:
            self.trk.append(trk)
        if self.raw:
            r = np.array(self.raw[-50:])
            ax.plot(r[:, 0], r[:, 1], ".", color="gray", alpha=0.5, label="raw fixes")
        if self.trk:
            k = np.array(self.trk[-50:])
            ax.plot(k[:, 0], k[:, 1], "-", color="tab:blue", lw=2, label="tracked path")
            ax.plot(k[-1, 0], k[-1, 1], "g*", ms=18, label="now")
        ax.set_aspect("equal")
        ax.grid(True, ls="--", alpha=0.5)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_title(f"t = {t:.0f} s")
        ax.legend(loc="upper right", fontsize=8)
        self.fig.canvas.draw_idle()
        self.plt.pause(0.01)


# ===================================== pipeline =======================================
def process(windows, srp, track, dt, t, live=None, truth=None):
    """windows: {name: (n,3) raw samples}. One update: bearings -> fix -> Kalman -> print."""
    obs, info = [], []
    for name, x in windows.items():
        cfg = NODES[name]
        e = bearing(x, cfg, srp[name])
        if e is None:
            info.append(f"{name}:--")
            continue
        world = world_bearing(cfg, e["bearing"])
        obs.append((name, origin(cfg), world, e["spread"]))
        info.append(f"{name}:{world:5.1f}±{e['spread']:.0f}")
    res, used, r = robust_fix(obs)
    fix = res["pt"] if res is not None else None
    trk = track.step(fix, r, dt)
    msg = f"t={t:5.1f}s  [{' '.join(info)}]  "
    msg += f"fix=({fix[0]:.2f},{fix[1]:.2f})  " if fix is not None else "fix=none        "
    msg += f"track=({trk[0]:.2f},{trk[1]:.2f}) m" if trk is not None else "track=none"
    if truth is not None and trk is not None:
        msg += f"   err fix {np.linalg.norm(fix - truth) if fix is not None else float('nan'):.2f} m, track {np.linalg.norm(trk - truth):.2f} m"
    print(msg)
    if live:
        live.draw(used, fix, trk, t)
    return fix, trk


def run_live(args):
    names = [s.strip() for s in args.nodes.split(",")]
    bufs = {n: NodeBuf() for n in names}
    srp = {n: Srp(NODES[n]["mics"]) for n in names}
    threading.Thread(target=serve, args=(bufs,), daemon=True).start()
    threading.Thread(target=announce, args=(args.bcast,), daemon=True).start()
    live = Live(names) if args.plot else None
    track, n_ch = Track(), int(args.win * FS / CHUNK)
    print(f"waiting for nodes {names} ... (update every {args.hop:.1f} s, window {args.win:.1f} s)")
    t0 = nxt = time.time() + args.win
    while True:
        while time.time() < nxt:
            (live.plt.pause(0.05) if live else time.sleep(0.05))
        nxt += args.hop
        windows = {}
        for n in names:
            x, age = bufs[n].latest(n_ch)
            if x is None or age > 1.0:
                print(f"  node {n}: no fresh data")
                continue
            windows[n] = x
        process(windows, srp, track, args.hop, nxt - t0, live)



# ============================== calibration & check ===================================
def angdiff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def expected_world(cfg, src):
    v = np.asarray(src, float) - origin(cfg)
    return math.degrees(math.atan2(v[1], v[0])) % 360


def levels(x):
    """Per-channel sanity: dead / clipped / identical channels."""
    ok = True
    for k in range(3):
        c = x[:, k]
        rms, peak = c.std(), np.abs(c).max()
        flag = ""
        if rms < 5:
            flag, ok = "  <- DEAD? check SD/VDD/GND/L-R pin", False
        elif 100 * np.mean(np.abs(c) >= 32767) > 0.1:
            flag, ok = "  <- clipping (raise GAIN_SHIFT to 16)", False
        print(f"    Mic{k+1}: rms {rms:7.1f}  peak {peak:6.0f}{flag}")
    for i, j in PAIRS:
        if np.array_equal(x[:, i], x[:, j]):
            print(f"    WARNING: Mic{i+1} and Mic{j+1} are IDENTICAL (same data line wired twice?)")
            ok = False
    return ok


def calib_delays(x, cfg, known_local, max_frames=12):
    """Source at a known angle -> predicted vs measured delay of ch0-ch1 and ch0-ch2 (raw data,
    cal ignored) -> integer per-channel sample offsets. Each pair is an independent constraint."""
    P = np.asarray(cfg["mics"], float)
    u = unit(known_local)
    y = sosfilt(SOS, x, axis=0)
    starts = list(range(0, len(y) - FRAME + 1, FRAME // 2))
    rms = np.array([np.sqrt(np.mean(y[s:s + FRAME] ** 2)) for s in starts])
    if len(rms) == 0 or rms.max() < MIN_RMS:
        return None
    keep = rms > max(MIN_RMS, 0.3 * rms.max())
    if keep.sum() > max_frames:
        keep &= rms >= np.sort(rms)[-max_frames]
    frames = [y[s:s + FRAME] * np.hanning(FRAME)[:, None] for s, k in zip(starts, keep) if k]
    f = np.fft.rfftfreq(2 * FRAME, 1 / FS)
    band = (f >= FMIN) & (f <= FMAX)
    X = [np.fft.rfft(fr - fr.mean(axis=0), 2 * FRAME, axis=0)[band] for fr in frames]
    off, rows = [0], []
    for k in (1, 2):
        d = P[0] - P[k]
        pred = -(u @ d) / C * FS                                   # expected t_0 - t_k, samples
        lim = np.linalg.norm(d) / C * FS + 8
        lags = np.arange(-int(lim * 16), int(lim * 16) + 1) / 16.0 # fine lag grid, samples
        E = np.exp(2j * np.pi * np.outer(lags / FS, f[band]))
        vals = []
        for Xf in X:
            R = Xf[:, 0] * np.conj(Xf[:, k])
            R /= np.abs(R) + 1e-9
            vals.append(lags[int(np.argmax(np.real(E @ R)))])
        meas = float(np.median(vals))
        off.append(round(-(meas - pred) * 4) / 4)      # 0.25-sample resolution
        rows.append((k, pred, meas, float(np.std(vals)), off[-1]))
    return off, rows


OFFSET_PLAUSIBLE = 2        # samples: real hardware offsets between channels are 0..2

def wiring_search(x, cfg, known_local):
    """For every channel->mic assignment (and mirrored y), the sample offsets that would be needed
    to explain the measured delays. The right mapping needs only small offsets (<= 2 samples)."""
    import itertools
    P0 = [tuple(p) for p in cfg["mics"]]
    rows = []
    for perm in itertools.permutations(range(3)):
        for mirror in (False, True):
            mics = [(P0[perm[k]][0], -P0[perm[k]][1] if mirror else P0[perm[k]][1]) for k in range(3)]
            r = calib_delays(x, dict(cfg, mics=mics), known_local)
            if r is not None:
                rows.append((max(abs(o) for o in r[0]), perm, mirror, r[0]))
    rows.sort(key=lambda r: r[0])
    return rows


def start_streams(names, bcast, secs):
    bufs = {n: NodeBuf() for n in names}
    threading.Thread(target=serve, args=(bufs,), daemon=True).start()
    threading.Thread(target=announce, args=(bcast,), daemon=True).start()
    need, t_end = int(secs * FS / CHUNK), time.time() + 60
    print(f"waiting for nodes {names} to connect ...")
    while time.time() < t_end and not all(bufs[n].latest(need)[0] is not None for n in names):
        time.sleep(0.5)
    return bufs


def capture(bufs, names, secs):
    input(f"\nStart a CONTINUOUS sound (speech / music / noise) at the known position, "
          f"keep it going for {secs:.0f} s, then press Enter... ")
    time.sleep(secs + 0.3)
    n_ch, out = int(secs * FS / CHUNK), {}
    for n in names:
        x, age = bufs[n].latest(n_ch)
        if x is None or age > 1.0:
            print(f"  node {n}: no fresh data")
        else:
            out[n] = x
    return out


def run_check(args):
    """Known source position -> every node's measured bearing vs expected, plus the fused fix."""
    names = [s.strip() for s in args.nodes.split(",")]
    src = np.array([float(v) for v in args.src.split(",")])
    bufs = start_streams(names, args.bcast, args.secs)
    srp = {n: Srp(NODES[n]["mics"]) for n in names}
    wins, obs = capture(bufs, names, args.secs), []
    print(f"\nCHECK: source at ({src[0]:.2f}, {src[1]:.2f}) m   (tolerance: max(6 deg, 2 x spread))")
    for n, x in wins.items():
        cfg = NODES[n]
        print(f"  node {n} levels:")
        levels(x)
        e = bearing(x, cfg, srp[n])
        if e is None:
            print(f"  node {n}: no usable sound (too quiet? lower MIN_RMS)")
            continue
        exp = expected_world(cfg, src)
        world = world_bearing(cfg, e["bearing"])
        err = angdiff(world, exp)
        ok = abs(err) <= max(6.0, 2 * e["spread"])
        print(f"  node {n}: expected {exp:6.1f}  measured {world:6.1f}  error {err:+6.1f}  "
              f"spread {e['spread']:.0f}  -> {'OK' if ok else 'FAIL'}")
        if not ok:
            if abs(err) > 150:
                print("           ~180 deg off: mirrored y / wrong mic order / sign. Run --calib to test wiring.")
            elif e["spread"] > 25:
                print("           scattered: sound too weak, tonal or echoey. Re-test with louder noise/speech.")
            else:
                print("           consistent offset: check cal (run --calib), heading_deg, node position, mic spacing.")
        obs.append((n, origin(cfg), world, e["spread"]))
    res, used, r = robust_fix(obs)
    if res is not None:
        print(f"\n  fused fix ({res['pt'][0]:.2f}, {res['pt'][1]:.2f}) m, "
              f"error {np.linalg.norm(res['pt'] - src):.2f} m, nodes used {[o[0] for o in used]}")
    else:
        print("\n  no fused fix (need 2+ good bearings)")


def calib_one(name, x, args):
    """Wiring test + per-channel offsets + bearing bias for one node. -> dict(cal, bias_deg) or None."""
    cfg = NODES[name]
    srp = Srp(cfg["mics"])
    if args.src:
        known_world = expected_world(cfg, [float(v) for v in args.src.split(",")])
    elif args.angle is not None:
        known_world = args.angle % 360
    else:
        raise SystemExit("--calib needs --angle DEG (world) or --src X,Y")
    known = (known_world - cfg["heading_deg"]) % 360
    print(f"\nCALIBRATION node {name}: source at world {known_world:.1f} deg  (node-local {known:.1f})")
    print("  levels:")
    levels(x)

    print(f"  1) wiring / mirror test (right mapping needs offsets <= {OFFSET_PLAUSIBLE} samples):")
    w = wiring_search(x, cfg, known)
    for mx, perm, mir, off in w[:5]:
        tag = "   <- CURRENT CONFIG" if perm == (0, 1, 2) and not mir else ""
        print(f"    ch0,ch1,ch2 = M{perm[0]+1},M{perm[1]+1},M{perm[2]+1} mirrored-y={str(mir):5s} "
              f"needs offsets {off}{tag}")
    plaus = [r for r in w if r[0] <= OFFSET_PLAUSIBLE]
    curw = next((r for r in w if r[1] == (0, 1, 2) and not r[2]), None)
    fits = ", ".join(f"M{p[1][0]+1}{p[1][1]+1}{p[1][2]+1}{'(mirrored)' if p[2] else ''}" for p in plaus[:6])
    if curw is not None and curw[0] <= OFFSET_PLAUSIBLE and len(plaus) == 1:
        print("    mapping consistent: only the current mapping fits with small offsets.")
    elif curw is not None and curw[0] <= OFFSET_PLAUSIBLE:
        print(f"    current mapping fits, but so do others at this angle ({fits}). Repeat with the source "
              "~90 deg away; a mapping that fits both runs is the right one.")
    elif plaus:
        print(f"    current mapping does NOT fit. Mappings that do: {fits}. Repeat with the source ~90 deg away "
              "and keep the one that fits both runs; then fix the 'mics' order (or L/R pins).")
    else:
        print("    no mapping fits with small offsets: check mic spacing, node geometry, or the known angle.")

    print("  2) per-channel sample offsets (0.25-sample resolution):")
    r = calib_delays(x, cfg, known)
    if r is None:
        print("    no usable sound (too quiet? lower MIN_RMS)")
        return None
    cal, rows = r
    cal = [round(float(v), 2) for v in cal]
    for k, pred, meas, jit, o in rows:
        print(f"    ch0-ch{k}: predicted {pred:+6.2f} smp, measured {meas:+6.2f} smp (jitter {jit:.2f}) -> offset {o:+.2f}")
        if jit > 0.5:
            print("             high jitter: sound too weak/tonal/echoey - repeat with louder broadband noise.")
    print(f'    -> NODES["{name}"]["cal"] = {cal}')

    print("  3) result with the new offsets:")
    e = bearing(x, dict(cfg, cal=cal), srp)
    if e is None:
        print("    no bearing")
        return None
    err = angdiff(e["bearing"], known)
    bias = round(-err, 1)
    print(f"    measured local {e['bearing']:.1f} deg, known {known:.1f} deg, error {err:+.1f} deg, spread {e['spread']:.0f}")
    if abs(err) <= max(4.0, e["spread"]):
        print("    OK: offsets and geometry are consistent.")
    else:
        print("    still off: check heading_deg, mic spacing, and that the sound really came from "
              f"{known_world:.0f} deg from the array centre (>=1 m away).")
    if abs(bias) >= 1.0:
        print(f'    residual bearing error -> optional NODES["{name}"]["bias_deg"] = {bias}  '
              "(only trust this if it repeats at a second source position)")
    else:
        bias = 0.0
    return dict(cal=cal, bias_deg=bias)


def run_calib(args):
    """Source at a known position/angle -> per-node cal offsets + wiring test (+ --save to calib.json).
    Several nodes at once:  --calib A,B,C --src X,Y"""
    names = [s.strip() for s in args.calib.split(",")]
    if len(names) > 1 and not args.src:
        raise SystemExit("calibrating several nodes needs --src X,Y (one --angle cannot fit them all)")
    bufs = start_streams(names, args.bcast, args.secs)
    data = capture(bufs, names, args.secs)
    out = {}
    for n in names:
        if n in data:
            r = calib_one(n, data[n], args)
            if r:
                out[n] = r
    if out and args.save:
        save_calib(out)
    elif out:
        print("\n  (add --save to write these to calib.json)")


# ============================== stationary source =====================================
class Static:
    """Estimator for a source that does NOT move. Instead of fixing every window alone, it keeps the
    last `keep` bearings of every node, averages them (circular, outlier-trimmed, spread-weighted) and
    triangulates the averages. Random bearing noise shrinks ~1/sqrt(n); the estimate settles."""
    def __init__(self, keep=40):
        self.keep = keep
        self.reset()

    def reset(self):
        self.h, self.org = {}, {}
        self.fixes, self.hist, self.est, self.r, self.used = [], [], None, 0.0, []

    def consensus(self, name):
        a = np.array([b for b, _ in self.h[name]], float)
        sp = np.array([q for _, q in self.h[name]], float)
        w = 1.0 / np.maximum(sp, 3.0) ** 2

        def mean(m):
            return math.degrees(math.atan2(np.sum((w * np.sin(np.radians(a)))[m]),
                                           np.sum((w * np.cos(np.radians(a)))[m])))
        ok = np.ones(len(a), bool)
        ref = mean(ok)
        for _ in range(3):
            res = (a - ref + 180) % 360 - 180
            mad = 1.4826 * np.median(np.abs(res - np.median(res)))
            ok = np.abs(res) <= max(3 * mad, 3.0)
            ref = mean(ok)
        n = int(ok.sum())
        res = ((a - ref + 180) % 360 - 180)[ok]
        se = float(np.sqrt(np.average(res ** 2, weights=w[ok])) / math.sqrt(n)) if n > 1 else float(sp[ok][0])
        return ref % 360, max(se, 0.3)

    def update(self, obs, t):
        for name, pos, brg, sp in obs:
            self.h.setdefault(name, deque(maxlen=self.keep)).append((brg, sp))
            self.org[name] = pos
        raw = None
        res, _, _ = robust_fix(obs)
        if res is not None:
            raw = res["pt"]
            self.fixes = (self.fixes + [raw])[-self.keep * 3:]
        avg = [(n, self.org[n], *self.consensus(n)) for n in self.h]
        res, used, r = robust_fix(avg, min_s=0.3)
        if res is not None:
            self.est, self.r, self.used = res["pt"], r, used
        self.hist.append((t, self.est if self.est is not None else np.full(2, np.nan),
                          raw if raw is not None else np.full(2, np.nan)))
        return raw, self.est

    def scatter(self):
        """Covariance of the recent raw fixes (outliers removed) or None."""
        if len(self.fixes) < 4:
            return None
        F = np.array(self.fixes[-self.keep:])
        d = np.linalg.norm(F - np.median(F, axis=0), axis=1)
        F = F[d <= max(3 * np.median(d), 0.15)]
        return np.cov(F.T) if len(F) >= 4 else None


class LiveStatic:
    """Left: map with nodes, bearing rays, raw fixes, estimate, 2-sigma scatter ellipse.
    Right: x(t) and y(t) of the raw fixes and the running estimate. Press 'r' to reset (source moved)."""
    def __init__(self, names, truth, st):
        import matplotlib.pyplot as plt
        from matplotlib.patches import Ellipse
        self.plt, self.Ellipse, self.names, self.truth, self.st = plt, Ellipse, names, truth, st
        plt.ion()
        self.fig = plt.figure(figsize=(12, 6))
        self.ax = self.fig.add_subplot(1, 2, 1)
        self.axx = self.fig.add_subplot(2, 2, 2)
        self.axy = self.fig.add_subplot(2, 2, 4)
        self.fig.canvas.mpl_connect("key_press_event", self.key)

    def key(self, e):
        if e.key == "r":
            self.st.reset()
            print("-- estimate reset --")

    def draw(self, t):
        st, ax = self.st, self.ax
        ax.clear()
        pts = [np.array(NODES[n]["pos"]) for n in self.names] + list(st.fixes[-100:])
        if st.est is not None:
            pts.append(st.est)
        if self.truth is not None:
            pts.append(self.truth)
        pts = np.array(pts)
        lo, hi = pts.min(axis=0) - 0.8, pts.max(axis=0) + 0.8
        span, cen = max(max(hi - lo), 2.0), (lo + hi) / 2
        ax.set_xlim(cen[0] - span / 2, cen[0] + span / 2)
        ax.set_ylim(cen[1] - span / 2, cen[1] + span / 2)
        for n in self.names:
            p = np.array(NODES[n]["pos"])
            ax.plot(*p, "ks", ms=9)
            ax.annotate(n, p, xytext=(7, 7), textcoords="offset points")
        for o in st.used:
            p, q = np.array(o[1]), np.array(o[1]) + 3 * span * unit(o[2])
            ax.plot([p[0], q[0]], [p[1], q[1]], "--", alpha=0.6)
        if st.fixes:
            F = np.array(st.fixes[-100:])
            ax.plot(F[:, 0], F[:, 1], ".", color="gray", alpha=0.5, label="raw fixes")
        if self.truth is not None:
            ax.plot(*self.truth, "kx", ms=14, mew=3, label="true position")
        txt = "waiting for a fix ..."
        if st.est is not None:
            cov = st.scatter()
            ax.plot(*st.est, "r*", ms=20, label="estimate")
            if cov is not None:
                v, V = np.linalg.eigh(cov)
                ang = math.degrees(math.atan2(V[1, 1], V[0, 1]))
                ax.add_patch(self.Ellipse(st.est, 4 * math.sqrt(max(v[1], 1e-8)), 4 * math.sqrt(max(v[0], 1e-8)),
                                          angle=ang, fill=False, color="r", ls="--", label="2$\\sigma$ scatter"))
            txt = f"x = {st.est[0]:+.2f} m\ny = {st.est[1]:+.2f} m"
            if cov is not None:
                txt += f"\n+-({math.sqrt(cov[0, 0]):.2f}, {math.sqrt(cov[1, 1]):.2f}) m  (1$\\sigma$)"
            if self.truth is not None:
                txt += f"\nerror {np.linalg.norm(st.est - self.truth):.2f} m"
        ax.text(0.02, 0.98, txt, transform=ax.transAxes, va="top", fontsize=11, family="monospace",
                bbox=dict(boxstyle="round", fc="white", alpha=0.85))
        ax.set_aspect("equal")
        ax.grid(True, ls="--", alpha=0.5)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_title(f"stationary source   t = {t:.0f} s   ({len(st.fixes)} fixes)   [r = reset]")
        ax.legend(loc="lower right", fontsize=8)
        if st.hist:
            T = np.array([h[0] for h in st.hist])
            E = np.array([h[1] for h in st.hist])
            Rw = np.array([h[2] for h in st.hist])
            for k, (a2, nm) in enumerate(((self.axx, "x"), (self.axy, "y"))):
                a2.clear()
                a2.plot(T, Rw[:, k], ".", color="gray", alpha=0.6, label="raw fix")
                a2.plot(T, E[:, k], "r-", lw=2, label="estimate")
                if self.truth is not None:
                    a2.axhline(self.truth[k], color="k", ls=":", label="true")
                a2.set_ylabel(f"{nm} (m)")
                a2.grid(True, ls="--", alpha=0.5)
            self.axy.set_xlabel("time (s)")
            self.axx.legend(loc="upper right", fontsize=8)
        self.fig.tight_layout()
        self.fig.canvas.draw_idle()
        self.plt.pause(0.01)


def static_update(windows, srp, st, t):
    obs, info = [], []
    for name, x in windows.items():
        cfg = NODES[name]
        e = bearing(x, cfg, srp[name])
        if e is None:
            info.append(f"{name}:--")
            continue
        world = world_bearing(cfg, e["bearing"])
        info.append(f"{name}:{world:5.1f}+-{e['spread']:.0f}")
        if e["spread"] <= STATIC_MAX_SPREAD:
            obs.append((name, origin(cfg), world, e["spread"]))
    raw, est = st.update(obs, t)
    msg = f"t={t:5.1f}s  [{' '.join(info)}]  "
    msg += f"fix=({raw[0]:.2f},{raw[1]:.2f})  " if raw is not None else "fix=none        "
    msg += f"ESTIMATE=({est[0]:.2f},{est[1]:.2f}) m" if est is not None else "ESTIMATE=none"
    return msg


def run_static(args):
    names = [s.strip() for s in args.nodes.split(",")]
    srp = {n: Srp(NODES[n]["mics"]) for n in names}
    truth = np.array([float(v) for v in args.truth.split(",")]) if args.truth else None
    st = Static(args.keep)
    live = LiveStatic(names, truth, st) if args.plot else None
    idle = (lambda: live.plt.pause(0.05)) if live else (lambda: time.sleep(0.05))

    def report(msg, t):
        if truth is not None and st.est is not None:
            msg += f"   err {np.linalg.norm(st.est - truth):.3f} m"
        print(msg)
        if live:
            live.draw(t)

    if args.sim:
        rng, src = np.random.default_rng(1), (truth if truth is not None else np.array([0.6, 1.8]))
        for k in range(20):
            win = {n: synth(NODES[n], src, args.win, rng, args.snr) for n in names}
            report(static_update(win, srp, st, k * args.hop), k * args.hop)
        if st.est is not None:
            print(f"\nsim: final estimate ({st.est[0]:.3f}, {st.est[1]:.3f}) m, source ({src[0]:.3f}, {src[1]:.3f}) m, "
                  f"error {np.linalg.norm(st.est - src):.3f} m")
        if live:
            live.plt.ioff()
            live.plt.show()
        return

    bufs = {n: NodeBuf() for n in names}
    threading.Thread(target=serve, args=(bufs,), daemon=True).start()
    threading.Thread(target=announce, args=(args.bcast,), daemon=True).start()
    n_ch = int(args.win * FS / CHUNK)
    print(f"STATIONARY mode: nodes {names}, update every {args.hop:.1f} s, window {args.win:.1f} s, "
          f"averaging last {args.keep} updates.  Plot: press 'r' to reset when you move the source.")
    t0 = nxt = time.time() + args.win
    while True:
        while time.time() < nxt:
            idle()
        nxt += args.hop
        windows = {}
        for n in names:
            x, age = bufs[n].latest(n_ch)
            if x is None or age > 1.0:
                print(f"  node {n}: no fresh data")
                continue
            windows[n] = x
        report(static_update(windows, srp, st, nxt - t0), nxt - t0)


# ================================== simulator =========================================
def synth(cfg, src, secs, rng, snr_db=20.0):
    """White-noise source at world position src; hardware offsets = node cal (as in locate.py)."""
    n = int(FS * secs)
    s = rng.standard_normal(n)
    mw = np.array(cfg["pos"]) + np.array(cfg["mics"])
    delay = np.linalg.norm(mw - np.array(src), axis=1) / C * FS + np.array(cfg["cal"], float)
    S, f = np.fft.rfft(s), np.fft.rfftfreq(n)
    x = np.stack([np.fft.irfft(S * np.exp(-2j * np.pi * f * d), n) for d in delay], axis=1)
    x *= 3000.0 / x[:, 0].std()
    return x + rng.standard_normal(x.shape) * 3000.0 / 10 ** (snr_db / 20)


def run_sim(args):
    rng = np.random.default_rng(1)
    names = [s.strip() for s in args.nodes.split(",")]
    srp = {n: Srp(NODES[n]["mics"]) for n in names}
    track, hops = Track(), 12
    p0, p1 = np.array([-0.8, 1.0]), np.array([0.9, 2.2])           # source walks this line
    errs = []
    for k in range(hops):
        src = p0 + (p1 - p0) * k / (hops - 1)
        win = {n: synth(NODES[n], src, args.win, rng, args.snr) for n in names}
        fix, trk = process(win, srp, track, args.hop, k * args.hop, truth=src)
        if trk is not None:
            errs.append(np.linalg.norm(trk - src))
    print(f"\nsim: mean tracked error {np.mean(errs):.3f} m, max {np.max(errs):.3f} m")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--nodes", default="A,B,C")
    ap.add_argument("--hop", type=float, default=2.0, help="seconds between position updates")
    ap.add_argument("--win", type=float, default=2.0, help="seconds of audio analysed per update")
    ap.add_argument("--bcast", default="255.255.255.255")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--sim", action="store_true", help="synthetic moving source, no hardware")
    ap.add_argument("--snr", type=float, default=20.0, help="sim only")
    ap.add_argument("--check", action="store_true", help="known source at --src: compare every node's bearing")
    ap.add_argument("--calib", metavar="NODE[,NODE..]", help="calibrate node(s): needs --src (or --angle for one node)")
    ap.add_argument("--save", action="store_true", help="--calib: write the result to calib.json")
    ap.add_argument("--ignore-calib", action="store_true", help="do not load calib.json")
    ap.add_argument("--temp", type=float, default=25.0, help="air temperature in deg C (speed of sound)")
    ap.add_argument("--static", action="store_true", help="source does not move: averaged estimate + live x/y graph")
    ap.add_argument("--keep", type=int, default=40, help="--static: number of updates averaged")
    ap.add_argument("--truth", help="--static: true source x,y (shows error)")
    ap.add_argument("--src", help="known source position x,y in metres")
    ap.add_argument("--angle", type=float, help="known source direction from the node, world degrees")
    ap.add_argument("--secs", type=float, default=4.0, help="capture length for --check / --calib")
    a = ap.parse_args()
    set_temp(a.temp)
    if not a.ignore_calib:
        load_calib()
    if a.static:
        run_static(a)
    elif a.check:
        if not a.src:
            raise SystemExit("--check needs --src X,Y")
        run_check(a)
    elif a.calib:
        run_calib(a)
    else:
        run_sim(a) if a.sim else run_live(a)
