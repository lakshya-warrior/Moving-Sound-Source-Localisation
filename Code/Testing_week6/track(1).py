#!/usr/bin/env python3
"""
Moving-source tracker: 3 nodes (ESP32 + 3 mics each), SRP-PHAT bearings, triangulation, IMM Kalman.

======================================================================================
SETUP  (3 laptops, one ESP32 on USB each, all laptops on the same Wi-Fi / LAN)
======================================================================================
   ESP32 --USB--> relay.py (one per laptop) --TCP 5006--> track.py (on ONE machine = the "host")

   laptop 1 (host): track.py  +  relay.py --name A
   laptop 2       : relay.py --name B --host <host-ip>
   laptop 3       : relay.py --name C --host <host-ip>

0. INSTALL (once)   pip install numpy scipy matplotlib pyserial
   Host firewall    sudo firewall-cmd --add-port=5006/tcp
1. FIRMWARE         node_usb.ino on all three boards (12 kHz, 921600 baud). FS below defaults to
                    12000; if you changed SAMPLE_RATE in the sketch run  TRACK_FS=16000 python track.py ...
2. LAYOUT           edit NODES below (metres). Measure node positions to ~1 cm.
3. START ORDER      host: python track.py ...     then each laptop: python relay.py --name X --host IP
                    (any order works - relays keep retrying until the host is up)
4. RECOMMENDED ORDER OF USE
   a) python track.py --sim --plot --srp-view      # maths + graphs, no hardware
   b) python track.py --single A --plot            # one node: levels, no clipping, no DEAD mic
   c) python track.py --self-test --src 0.6,1.8    # guided bring-up with pass/fail
   d) python track.py --calib A,B,C --src "0.6,1.8;1.5,0.5;-0.2,2.4" --save
                                                   # multi-position fit -> calib.json (loaded automatically)
   e) python track.py --check --src 0.6,1.8        # known point: per-node bearing vs expected
   f) python track.py --plot --srp-view --record rec --split    # the real thing
   Re-run (d) after moving a node or re-flashing a board.

MODES
  python track.py --plot                       # live map: path + current position (see "MAP VIEW")
  python track.py --srp-view                   # dashboard: SRP spectrum of every node + map + explanation
  python track.py --plot --srp-view            # both windows
  python track.py --plot --near-field          # 2-pass spherical SRP (source < ~1 m)
  python track.py --single A --plot            # one node: bearing dial + spectrum + waveform
  python track.py --static --plot [--truth X,Y]   # stationary source, averaged + x/y graphs
  python track.py --sim [--plot] [--srp-view]  # synthetic moving source, no hardware
  python track.py --check --src X,Y            # known point: per-node bearing vs expected + fix
  python track.py --calib A,B,C --src "X1,Y1;X2,Y2;X3,Y3" --save
  python track.py --self-test --src X,Y        # guided hardware bring-up

MAP VIEW  (the old fuse-plot style: node squares with mic dots, dashed bearing rays with +-spread
          wedges, grey raw fixes, blue tracked path, star = now)
  * the view is tied to the ROOM, not to the data: a stray fix can never zoom the plot out.
  * default "follow": a fixed-size window centred on the current position + a whole-room inset.
    --view room shows the whole room instead. Keys in the window: f = follow/room, c = clear trail.
  * fixes outside the room (--room x0,y0,x1,y1; default = node rectangle +-1.5 m) or NaN are IGNORED
    (printed), so they cannot reach the tracker either.

RECORDING   --record DIR  writes, per node and per run:
              node_A_<stamp>.wav       3-channel (ch1=Mic1, ch2=Mic2, ch3=Mic3)
              node_A_<stamp>.seq       chunk numbers (gaps = lost packets; the WAV holds silence there)
            --split also writes node_A_<stamp>_mic1.wav ... _mic3.wav  (9 mono files for 3 nodes)

OPTIONS
  --no-imm  --ignore-calib  --temp DEGC  --near-field  --nodes A,B,C  --win S  --hop S  --secs S  --keep N
  --truth X,Y   (shows the true position / expected bearings)

TEST SIGNALS   geometry/bearing: pink noise or speech. wiring/offsets: hand claps ~1 m away.
               Do NOT use a single pure tone for geometry checks (periodic -> ambiguous lags).

NOTES
  - FMAX is 2500 Hz: with ~0.14-0.15 m mic spacing, spatial aliasing starts near c/(2d) ~ 1.2 kHz.
    Broadband PHAT averaging tolerates some aliasing, but tonal sources will show grating lobes.
  - The mic triangle is thin in y (0.054-0.063 m): bearings near 0 and 180 deg (endfire of the
    long axis) are less precise and the reported spread will grow there.
  - A constant bearing bias cannot be estimated from a moving track; use known-position captures
    (--calib ... --src ...).
"""
import argparse, atexit, json, math, os, socket, struct, threading, time, wave
from collections import deque
import numpy as np
from scipy.signal import butter, sosfilt, sosfilt_zi

FS, CHUNK = int(os.environ.get("TRACK_FS", "12000")), 256   # must equal SAMPLE_RATE in node_usb.ino
UDP_PORT, TCP_PORT = 4210, 5006
MAGIC = b"\xDE\xAD\xBE\xEF"
PKT = 4 + 1 + 4 + CHUNK * 3 * 2
C = 343.0
FMIN, FMAX = 300.0, 2500.0
MIN_RMS = 120.0
FRAME = 4096
PAIRS = [(0, 1), (0, 2), (1, 2)]
STEP = 1
STATIC_MAX_SPREAD = 30.0
OUTLIER_M = 0.35
SIGMA_A = 0.2
GATE = 11.8
ID2NAME = {1: "A", 2: "B", 3: "C"}
BOUNDS_MARGIN = 1.5     # m beyond the node rectangle that still counts as "inside the room"
ROOM = None             # (x0, y0, x1, y1) from --room; default = node rectangle +- BOUNDS_MARGIN
RECORD_SPLIT = False    # --split: also one mono WAV per mic
LAST_EST = {}           # node -> latest bearing() result (read by the SRP dashboard)

# ----- EDIT: your layout (metres) -------------------------------------------------------
NODES = {
    "A": dict(pos=(0.0, 0.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.14, 0.00), (0.14, -0.054)], cal=[0, 0, 0]),
    "B": dict(pos=(-1.80, 3.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, -0.063)], cal=[0, 6, 5]),
    "C": dict(pos=(1.2, 3.00), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, -0.063)], cal=[0, -1, 0]),
}
CALIB_FILE = "calib.json"
OFFSET_PLAUSIBLE = 2
# ----------------------------------------------------------------------------------------
SOS = butter(4, [FMIN, FMAX], btype="bandpass", fs=FS, output="sos")
SOS_ZI = sosfilt_zi(SOS)          # (n_sections, 2) steady-state initial conditions

RECORDERS = {}


def bandpass(x):
    """Band-pass all channels identically. The filter state is initialised to the steady state
    for the first sample, so the window start does not produce a startup transient."""
    zi = SOS_ZI[:, :, None] * x[0][None, None, :]
    return sosfilt(SOS, x, axis=0, zi=zi)[0]


def unit(deg):
    r = math.radians(deg)
    return np.array([math.cos(r), math.sin(r)])


def as_R(r):
    if isinstance(r, np.ndarray) and r.shape == (2, 2):
        return r
    return np.eye(2) * float(r) ** 2


def origin(cfg):
    th = math.radians(cfg["heading_deg"])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return np.array(cfg["pos"]) + R @ np.mean(np.asarray(cfg["mics"], float), axis=0)


def set_temp(t_c):
    global C
    C = 331.3 + 0.606 * t_c


def world_bearing(cfg, local):
    return (local + cfg["heading_deg"] + cfg.get("bias_deg", 0.0)) % 360


def room_box():
    """(x0, y0, x1, y1): the area in which a fix is considered valid."""
    if ROOM is not None:
        return ROOM
    P = np.array([n["pos"] for n in NODES.values()], float)
    lo, hi = P.min(axis=0) - BOUNDS_MARGIN, P.max(axis=0) + BOUNDS_MARGIN
    return (float(lo[0]), float(lo[1]), float(hi[0]), float(hi[1]))


def in_room(p):
    x0, y0, x1, y1 = room_box()
    p = np.asarray(p, float)
    return bool(np.all(np.isfinite(p))) and x0 <= p[0] <= x1 and y0 <= p[1] <= y1


def gate_room(fix):
    """Drop NaN / out-of-room fixes (bad bearing, mirrored node, reflection) before they can reach
    the tracker or the plot."""
    if fix is None or in_room(fix):
        return fix
    print(f"  fix ({fix[0]:.1f}, {fix[1]:.1f}) m is outside the room "
          f"{tuple(round(v, 1) for v in room_box())} -> ignored")
    return None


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


# ============================ recording ==============================================
class Recorder:
    """Appends every chunk of one node to WAV files for the whole run:
         node_A_<stamp>.wav        3-channel  (ch1 = Mic1, ch2 = Mic2, ch3 = Mic3)
         node_A_<stamp>_mic1.wav   mono, one per mic (only with --split)
         node_A_<stamp>.seq        chunk number per line (gaps = lost packets)
    Lost chunks are written as silence so the files keep real time."""
    def __init__(self, name, outdir):
        os.makedirs(outdir, exist_ok=True)
        base = os.path.join(outdir, f"node_{name}_{time.strftime('%Y%m%d_%H%M%S')}")
        paths = [(base + ".wav", 3)] + ([(f"{base}_mic{k}.wav", 1) for k in (1, 2, 3)] if RECORD_SPLIT else [])
        self.wavs = []
        for path, ch in paths:
            w = wave.open(path, "wb")
            w.setnchannels(ch)
            w.setsampwidth(2)
            w.setframerate(FS)
            self.wavs.append(w)
        self.seq = open(base + ".seq", "w")
        self.name, self.last = name, None
        self.lock = threading.Lock()
        self.closed = False
        atexit.register(self.close)
        print(f"  recording {name} -> {base}.wav" + (" (+ _mic1/_mic2/_mic3.wav)" if RECORD_SPLIT else ""))

    def _put(self, a):
        self.wavs[0].writeframes(a.tobytes())
        for k in range(len(self.wavs) - 1):
            self.wavs[k + 1].writeframes(np.ascontiguousarray(a[:, k]).tobytes())

    def write(self, seq, arr):
        with self.lock:
            if self.closed:
                return
            if self.last is not None:
                gap = (seq - self.last - 1) & 0xFFFFFFFF
                if 0 < gap <= 250:
                    for _ in range(gap):
                        self._put(np.zeros((CHUNK, 3), "<i2"))
            self.last = seq
            self._put(arr.astype("<i2"))
            self.seq.write(f"{seq}\n")

    def close(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            for w in self.wavs:
                try:
                    w.close()
                except Exception:
                    pass
            try:
                self.seq.close()
            except Exception:
                pass


# ============================ streaming input ========================================
class NodeBuf:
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
    conn.settimeout(5)                              # a node silent for 5 s is dead: drop it, it will reconnect
    try:
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        conn.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
    except OSError:
        pass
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
            bufs[name].push(seq, arr, reset=False)   # a reconnect keeps the history; gaps become silence
            if name in RECORDERS:
                RECORDERS[name].write(seq, arr)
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
        try:
            conn, addr = srv.accept()
        except OSError:
            time.sleep(0.2)
            continue
        threading.Thread(target=reader, args=(conn, addr, bufs), daemon=True).start()


def announce(bcast):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    while True:
        try:
            s.sendto(b"TRACK", (bcast, UDP_PORT))
        except OSError:
            pass
        time.sleep(1.0)


def setup_streams(names, bcast, record_dir=None):
    RECORDERS.clear()
    if record_dir:
        for n in names:
            RECORDERS[n] = Recorder(n, record_dir)
    bufs = {n: NodeBuf() for n in names}
    threading.Thread(target=serve, args=(bufs,), daemon=True).start()
    threading.Thread(target=announce, args=(bcast,), daemon=True).start()
    return bufs


def start_streams(names, bcast, secs, record_dir=None):
    bufs = setup_streams(names, bcast, record_dir)
    need, t_end = int(secs * FS / CHUNK), time.time() + 60
    print(f"waiting for nodes {names} to connect ...")
    while time.time() < t_end and not all(bufs[n].latest(need)[0] is not None for n in names):
        time.sleep(0.5)
    return bufs


# ============================ SRP-PHAT ================================================
class Srp:
    """Steered-response power over 0..360 deg. Default is the plane-wave (far-field) steering
    vector; _E_near(r) builds an exact spherical-wave version for close sources."""
    def __init__(self, mics):
        mics = np.asarray(mics, float)
        self.n, N = FRAME, 2 * FRAME
        f = np.fft.rfftfreq(N, 1 / FS)
        self.band = (f >= FMIN) & (f <= FMAX)
        fb = self.fb = f[self.band]
        self.ang = np.arange(0, 360, STEP)
        u = self.u = np.stack([np.cos(np.radians(self.ang)),
                               np.sin(np.radians(self.ang))], axis=1)
        self.mics = mics
        self.ref = mics.mean(axis=0)
        self._E_far = self._build_E_far()
        self._E_near_cache = {}
        self.win = np.hanning(self.n)[:, None]

    def _build_E_far(self):
        return [np.exp(2j * np.pi * np.outer(-(self.u @ (self.mics[i] - self.mics[j])) / C, self.fb))
                for i, j in PAIRS]

    def _E_near(self, r):
        """Exact spherical delays for a source at distance r from the array centre along each
        candidate direction. Falls back to the cached far-field E when r is None or invalid."""
        if r is None or not np.isfinite(r) or r <= 0.05:
            return self._E_far
        key = round(float(r), 3)
        if key in self._E_near_cache:
            return self._E_near_cache[key]
        S = self.ref[None, :] + r * self.u                 # (Na, 2) candidate source positions
        D = np.linalg.norm(S[:, None, :] - self.mics[None, :, :], axis=2)   # (Na, 3)
        out = [np.exp(2j * np.pi * np.outer((D[:, i] - D[:, j]) / C, self.fb)) for i, j in PAIRS]
        if len(self._E_near_cache) > 64:
            self._E_near_cache.clear()
        self._E_near_cache[key] = out
        return out

    def frame(self, f, cal=(0, 0, 0), E=None):
        X = np.fft.rfft((f - f.mean(axis=0)) * self.win, 2 * self.n, axis=0)[self.band]
        X = X * np.exp(2j * np.pi * np.outer(self.fb, np.asarray(cal, float)) / FS)
        E = self._E_far if E is None else E
        s = np.zeros(len(self.ang))
        for (i, j), Eij in zip(PAIRS, E):
            R = X[:, i] * np.conj(X[:, j])
            R /= np.abs(R) + 1e-9
            s += np.real(Eij @ R)
        return s


def bearing(x, cfg, srp, max_frames=None, r=None):
    """x: (n,3) raw window. r: source range for near-field steering (None -> plane wave)."""
    y = bandpass(x)
    starts = list(range(0, len(y) - FRAME + 1, FRAME // 2))
    rms = np.array([np.sqrt(np.mean(y[s:s + FRAME] ** 2)) for s in starts])
    if len(rms) == 0 or rms.max() < MIN_RMS:
        return None
    keep = rms > max(MIN_RMS, 0.3 * rms.max())
    if max_frames and keep.sum() > max_frames:
        keep &= rms >= np.sort(rms)[-max_frames]
    if keep.sum() == 0:
        return None
    E = srp._E_near(r)
    spec = sum(srp.frame(y[s:s + FRAME], cfg["cal"], E=E) for s, k in zip(starts, keep) if k) / keep.sum()
    b = int(np.argmax(spec))
    y0, y1, y2 = spec[(b - 1) % 360], spec[b], spec[(b + 1) % 360]
    den = y0 - 2 * y1 + y2
    off = 0.5 * (y0 - y2) / den if abs(den) > 1e-12 else 0.0
    off = max(-0.5, min(0.5, off))   # clamp to one bin — avoids blow-up on flat SRP peaks
    base = float(np.median(spec))
    if y1 - base < 1e-9:
        return None
    thr = base + 0.5 * (y1 - base)
    L = R = 0
    while L + R < 358 and spec[(b - L - 1) % 360] > thr:
        L += 1
    while L + R < 358 and spec[(b + R + 1) % 360] > thr:
        R += 1
    spread = max((L + R + 1) * STEP / 2.355, 2.0)
    return dict(bearing=((b + off) * STEP) % 360, spread=spread,
                quality=float((y1 - base) / (abs(y1) + 1e-12)), used=int(keep.sum()),
                spec=spec, peak=float(y1), base=base)


# ============================ triangulation ==========================================
def triangulate(obs, min_s=3.0):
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
    """-> (res, used, R) with R a 2x2 covariance from cross-range ray intersection."""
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
        return None, used, np.eye(2) * 1.0
    if len(used) == 2 and res["behind"]:
        return None, used, np.eye(2) * 1.0
    Rinv = np.zeros((2, 2))
    for o in used:
        d = np.linalg.norm(res["pt"] - np.array(o[1]))
        sig = max(d * math.radians(o[3]), 0.05)
        u = unit(o[2])
        n = np.array([-u[1], u[0]])
        Rinv += np.outer(n, n) / (sig * sig)
    try:
        R = np.linalg.inv(Rinv)
    except np.linalg.LinAlgError:
        R = np.eye(2) * 1.0
    R = R + np.eye(2) * res["rms"] ** 2
    return res, used, R


# ============================ tracking ==============================================
class Track:
    """Constant-velocity Kalman filter with a chi-square gate. After every step(), self.lik holds
    the Gaussian measurement likelihood of the update (1.0 if no measurement, 1e-6 if the
    measurement was gated out). IMM uses it to weight the models."""
    def __init__(self):
        self.x = None
        self.P = None
        self.rej = 0
        self.q = SIGMA_A ** 2
        self.lik = 1.0

    def step(self, z, R, dt):
        R = as_R(R)
        self.lik = 1.0
        if self.x is None:
            if z is None:
                return None
            self.x = np.array([z[0], z[1], 0.0, 0.0])
            self.P = np.diag([R[0, 0], R[1, 1], 0.5, 0.5])
            return self.x[:2].copy()
        F = np.eye(4); F[0, 2] = F[1, 3] = dt
        q = self.q
        Q = q * np.array([[dt**4 / 4, 0, dt**3 / 2, 0], [0, dt**4 / 4, 0, dt**3 / 2],
                          [dt**3 / 2, 0, dt**2, 0], [0, dt**3 / 2, 0, dt**2]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        if z is not None:
            H = np.hstack([np.eye(2), np.zeros((2, 2))])
            S = H @ self.P @ H.T + R
            y = np.asarray(z) - H @ self.x
            d2 = float(y @ np.linalg.solve(S, y))
            if d2 <= GATE:
                self.lik = math.exp(-0.5 * d2) / math.sqrt((2 * math.pi) ** 2 * np.linalg.det(S))
                K = self.P @ H.T @ np.linalg.inv(S)
                self.x = self.x + K @ y
                self.P = (np.eye(4) - K @ H) @ self.P
                self.rej = 0
            else:
                self.lik = 1e-6
                self.rej += 1
                if self.rej >= 3:
                    # Too many consecutive gate rejections — reset and re-initialise from z.
                    self.x = None
                    self.P = None
                    self.rej = 0
                    if z is not None:
                        R2 = as_R(R)
                        self.x = np.array([z[0], z[1], 0.0, 0.0])
                        self.P = np.diag([R2[0, 0], R2[1, 1], 0.5, 0.5])
        return self.x[:2].copy() if self.x is not None else None


class IMM:
    """Interacting multiple model: model 0 = slow (q=0.01), model 1 = fast (q=1.0).
    Standard IMM cycle: mix -> per-model Kalman step -> update model probabilities from the
    measurement likelihoods -> output is the probability-weighted combination."""
    def __init__(self):
        self.mu = np.array([0.5, 0.5])
        self.Pt = np.array([[0.95, 0.05], [0.05, 0.95]])   # Pt[i, j] = P(i -> j)
        self.models = [Track(), Track()]
        self.models[0].q = 0.1 ** 2
        self.models[1].q = 1.0 ** 2

    def step(self, z, R, dt):
        R = as_R(R)
        c = self.Pt.T @ self.mu                             # predicted model probabilities
        if self.models[0].x is not None and self.models[1].x is not None:
            w = (self.Pt * self.mu[:, None]) / np.maximum(c, 1e-9)   # w[i, k] = P(i | k)
            xm = np.stack([m.x for m in self.models])
            Pm = [m.P.copy() for m in self.models]
            for k, m in enumerate(self.models):
                xk = w[:, k] @ xm
                Pk = sum(w[j, k] * (Pm[j] + np.outer(xm[j] - xk, xm[j] - xk)) for j in range(2))
                m.x, m.P = xk, 0.5 * (Pk + Pk.T)
        outs, lik = [], np.ones(2)
        for k, m in enumerate(self.models):
            outs.append(m.step(z, R, dt))
            lik[k] = m.lik
        mu = lik * c
        s = mu.sum()
        mu = mu / s if s > 0 else np.array([0.5, 0.5])
        self.mu = np.maximum(mu, 0.02)                      # keep both models alive
        self.mu /= self.mu.sum()
        if outs[0] is None or outs[1] is None:
            return next((o for o in outs if o is not None), None)
        return self.mu[0] * outs[0] + self.mu[1] * outs[1]


# ============================ display: live map ======================================
NODE_COLORS = ["tab:red", "tab:blue", "tab:orange", "tab:purple", "tab:brown", "tab:cyan"]


def mic_world(cfg):
    th = math.radians(cfg["heading_deg"])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return np.array(cfg["pos"]) + np.asarray(cfg["mics"], float) @ R.T


class Live:
    """Room map in the style of the old fuse plot: node squares with mic dots, dashed bearing rays
    with +-spread wedges, grey raw fixes, blue tracked path, star = current position.

    The view is tied to the ROOM, never to the data, so a stray fix cannot zoom the plot out:
      follow (default) : fixed-size window centred on the current position (kept inside the room),
                         plus a whole-room inset showing where the window is
      room             : the whole room
    Keys: f = toggle follow/room, c = clear the trail."""
    def __init__(self, names, fig=None, ax=None, truth=None, follow=True, zoom=None, trail=80):
        import matplotlib.pyplot as plt
        self.plt, self.names, self.truth, self.follow = plt, names, truth, follow
        self.raw, self.trk = deque(maxlen=trail * 2), deque(maxlen=trail)
        self.room = room_box()
        x0, y0, x1, y1 = self.room
        self.half = float(zoom) if zoom else max(1.5, 0.35 * max(x1 - x0, y1 - y0))
        self.own = ax is None
        if self.own:
            plt.ion()
            self.fig, self.ax = plt.subplots(figsize=(7.5, 7.5))
            self.fig.canvas.mpl_connect("key_press_event", self.key)
        else:
            self.fig, self.ax = fig, ax

    def key(self, e):
        if e.key == "f":
            self.follow = not self.follow
        elif e.key == "c":
            self.raw.clear()
            self.trk.clear()

    def view(self):
        x0, y0, x1, y1 = self.room
        sq = lambda cx, cy, h: ((cx - h, cx + h), (cy - h, cy + h))
        if not self.follow:
            return sq((x0 + x1) / 2, (y0 + y1) / 2, max(x1 - x0, y1 - y0) / 2)
        cur = self.trk[-1] if self.trk else (self.raw[-1] if self.raw else None)
        cx, cy = ((x0 + x1) / 2, (y0 + y1) / 2) if cur is None else cur
        h = self.half
        cx = min(max(cx, x0 + h), x1 - h) if x1 - x0 > 2 * h else (x0 + x1) / 2     # stay inside the room
        cy = min(max(cy, y0 + h), y1 - h) if y1 - y0 > 2 * h else (y0 + y1) / 2
        return sq(cx, cy, h)

    def draw(self, used, fix, trk, t):
        from matplotlib.patches import Rectangle
        from matplotlib.collections import LineCollection
        ax = self.ax
        ax.clear()
        if fix is not None and np.all(np.isfinite(fix)):
            self.raw.append(np.array(fix, float))
        if trk is not None and np.all(np.isfinite(trk)):
            self.trk.append(np.array(trk, float))
        (xl, xr), (yl, yr) = self.view()
        ax.set_xlim(xl, xr)
        ax.set_ylim(yl, yr)
        x0, y0, x1, y1 = self.room
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec="0.55", ls=":", lw=1.2))
        L = 4 * (xr - xl)
        cur = (self.trk[-1] if self.trk else (np.array(fix, float) if fix is not None else None))
        got = {o[0]: o for o in used}
        for k, n in enumerate(self.names):
            col, cfg = NODE_COLORS[k % len(NODE_COLORS)], NODES[n]
            p, mw = origin(cfg), mic_world(cfg)
            ax.scatter(mw[:, 0], mw[:, 1], s=10, color=col, zorder=4)
            ax.plot(*p, "s", color=col if n in got else "lightgray", ms=10, zorder=5)
            if n in got:
                _, _, brg, sp = got[n]
                ax.plot([p[0], p[0] + L * math.cos(math.radians(brg))],
                        [p[1], p[1] + L * math.sin(math.radians(brg))], "--", color=col, alpha=0.8)
                Lw = L if cur is None else 1.2 * float(np.linalg.norm(cur - p)) + 0.8
                w = np.array([p, p + Lw * unit(brg - sp), p + Lw * unit(brg + sp)])
                ax.fill(w[:, 0], w[:, 1], color=col, alpha=0.12)
                ax.annotate(f"{n} {brg:.0f}°±{sp:.0f}", p, xytext=(8, 8), textcoords="offset points", color=col)
            else:
                ax.annotate(f"{n} (no data)", p, xytext=(8, 8), textcoords="offset points", color="gray")
        if self.raw:
            Rw = np.array(self.raw)
            ax.plot(Rw[:, 0], Rw[:, 1], ".", color="gray", alpha=0.45, label="raw fixes")
        T = np.array(self.trk) if self.trk else np.zeros((0, 2))
        if len(T) > 1:
            seg = np.stack([T[:-1], T[1:]], axis=1)
            ax.add_collection(LineCollection(seg, colors=[(0.12, 0.47, 0.71, a) for a in np.linspace(0.2, 1, len(seg))],
                                             linewidths=2.8))
        if len(T):
            ax.plot(*T[-1], "g*", ms=20, zorder=6, label="now")
            ax.annotate(f"({T[-1][0]:.2f}, {T[-1][1]:.2f}) m", T[-1], xytext=(10, -16),
                        textcoords="offset points", color="green", fontweight="bold")
            if len(T) >= 3 and np.linalg.norm(T[-1] - T[-3]) > 0.15:
                d = (T[-1] - T[-3]) / np.linalg.norm(T[-1] - T[-3])
                ax.annotate("", xy=T[-1] + 0.35 * d, xytext=T[-1],
                            arrowprops=dict(arrowstyle="-|>", color="green", lw=2))
        if self.truth is not None:
            ax.plot(*self.truth, "kx", ms=13, mew=3, label="true position")
        ax.set_aspect("equal")
        ax.grid(True, ls="--", alpha=0.5)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_title(f"t = {t:.0f} s    {'follow' if self.follow else 'room'} view   [f: toggle, c: clear]", fontsize=10)
        ax.legend(loc="upper left", fontsize=8, markerscale=0.55)

        axi = ax.inset_axes([0.70, 0.02, 0.28, 0.28])                      # whole-room overview
        axi.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="0.96", ec="0.5"))
        h = max(x1 - x0, y1 - y0) / 2
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        axi.set_xlim(cx - h, cx + h)
        axi.set_ylim(cy - h, cy + h)
        for k, n in enumerate(self.names):
            axi.plot(*origin(NODES[n]), "s", color=NODE_COLORS[k % len(NODE_COLORS)], ms=5)
        if len(T) > 1:
            axi.plot(T[:, 0], T[:, 1], "-", color="tab:blue", lw=1)
        if len(T):
            axi.plot(*T[-1], "g*", ms=9)
        axi.add_patch(Rectangle((xl, yl), xr - xl, yr - yl, fill=False, ec="tab:red", lw=1.2))
        axi.set_xticks([])
        axi.set_yticks([])
        axi.set_aspect("equal")
        if self.own:
            self.fig.canvas.draw_idle()
            self.plt.pause(0.01)


# ============================ display: SRP dashboard =================================
class LiveSrp:
    """One window: the SRP-PHAT spectrum of every node (polar, world angles), the room map with
    the rays, and a text panel that explains what SRP-PHAT does with the live numbers."""
    EXPLAIN = (
        "WHAT SRP-PHAT DOES  (once per node, every update)\n"
        "1  The last 2 s of the 3 mics are cut into 0.34 s frames; quiet frames are skipped.\n"
        "2  PHAT whitening: for every mic pair only the PHASE of the cross-spectrum is kept\n"
        "   (300-2500 Hz). That phase is the arrival-time difference, so loudness and\n"
        "   room colouring no longer matter.\n"
        "3  Steering: for every angle 0-360 deg the code predicts, from the mic geometry,\n"
        "   the delay each pair WOULD see if the sound came from there, and adds up the\n"
        "   PHAT correlation found at those delays (3 pairs -> 1 number per angle).\n"
        "4  The curve in each polar plot is that number vs angle. Where all pairs agree\n"
        "   it peaks: that angle is the bearing; the peak width is the uncertainty (+-).\n"
        "5  Each node gives one ray; the least-squares crossing of the rays is the\n"
        "   position, and the IMM Kalman filter smooths the path.\n"
        "READ THE PLOTS: one tall narrow peak = confident. Broad or several equal peaks =\n"
        "echo / noise / tonal sound: that ray gets less weight. Dotted ring = half height\n"
        "(the width at this ring is what the grey wedge shows)."
    )

    def __init__(self, names, truth=None, follow=True, zoom=None):
        import matplotlib.pyplot as plt
        from matplotlib.gridspec import GridSpec
        self.plt, self.names, self.truth = plt, names, truth
        plt.ion()
        self.fig = plt.figure(figsize=(16, 9.5))
        gs = GridSpec(2, 6, figure=self.fig, height_ratios=[1.0, 1.05], left=0.04, right=0.98,
                      top=0.84, bottom=0.05, hspace=0.34, wspace=0.65)
        self.axp = [self.fig.add_subplot(gs[0, 2 * k:2 * k + 2], projection="polar") for k in range(len(names))]
        self.axm = self.fig.add_subplot(gs[1, 0:3])
        self.axt = self.fig.add_subplot(gs[1, 3:6])
        self.map = Live(names, fig=self.fig, ax=self.axm, truth=truth, follow=follow, zoom=zoom)
        self.fig.canvas.mpl_connect("key_press_event", self.map.key)

    def _polar(self, k, n):
        ax, col, cfg = self.axp[k], NODE_COLORS[k % len(NODE_COLORS)], NODES[n]
        ax.clear()
        ax.set_theta_zero_location("E")
        ax.set_theta_direction(1)
        e = LAST_EST.get(n)
        if e is None or "spec" not in e:
            ax.set_title(f"Node {n}: no signal", color="gray")
            ax.set_yticks([])
            return
        off = cfg["heading_deg"] + cfg.get("bias_deg", 0.0)
        sp = e["spec"]
        ang = (np.arange(len(sp)) * STEP + off) % 360                      # world angle of each steering direction
        o = np.argsort(ang)
        th = np.radians(ang[o])
        sn = ((sp - sp.min()) / (sp.max() - sp.min() + 1e-12))[o]
        ax.fill(np.append(th, th[0]), np.append(sn, sn[0]), color=col, alpha=0.25)
        ax.plot(np.append(th, th[0]), np.append(sn, sn[0]), color=col, lw=1.8)
        brg = world_bearing(cfg, e["bearing"])
        wedge = np.radians(np.linspace(brg - e["spread"], brg + e["spread"], 40))
        ax.fill_between(wedge, 0, 1.0, color="k", alpha=0.12)
        ax.plot([math.radians(brg)] * 2, [0, 1.0], color="k", lw=2.6)
        ax.plot(math.radians(brg), 1.0, "o", color="k", ms=8)
        ax.plot(np.linspace(0, 2 * math.pi, 200), np.full(200, 0.5), ":", color="gray", lw=0.9)
        if self.truth is not None:
            tr = math.radians(expected_world(cfg, self.truth))
            ax.plot([tr, tr], [0, 1.0], "--", color="tab:green", lw=2.2)
        ax.set_ylim(0, 1.1)
        ax.set_yticks([0.5, 1.0])
        ax.set_yticklabels(["½", "peak"], fontsize=7)
        ax.set_title(f"Node {n}:  {brg:.1f}° ± {e['spread']:.0f}°\nsharpness {e['quality']:.2f}   frames {e['used']}",
                     fontsize=10, color=col)

    def _text(self, trk):
        ax = self.axt
        ax.clear()
        ax.axis("off")
        rows = [f"{'node':<6}{'bearing':>9}{'+-':>6}{'sharp':>8}{'frames':>8}"]
        for n in self.names:
            e = LAST_EST.get(n)
            if e is None:
                rows.append(f"{n:<6}{'--':>9}")
            else:
                rows.append(f"{n:<6}{world_bearing(NODES[n], e['bearing']):9.1f}{e['spread']:6.0f}"
                            f"{e['quality']:8.2f}{e['used']:8d}")
        if trk is not None:
            rows.append(f"\nposition  x = {trk[0]:+.2f} m   y = {trk[1]:+.2f} m")
        if self.truth is not None:
            rows.append("green dashed line = expected bearing to --truth")
        ax.text(0.0, 1.0, self.EXPLAIN + "\n\nLIVE\n" + "\n".join(rows), va="top", ha="left",
                family="monospace", fontsize=8.6, transform=ax.transAxes)

    def draw(self, used, fix, trk, t):
        for k, n in enumerate(self.names):
            self._polar(k, n)
        self.map.draw(used, fix, trk, t)
        self._text(trk)
        self.fig.suptitle(f"SRP-PHAT  -  bearing of every node and fused position     t = {t:.0f} s", fontsize=13, y=0.985)
        self.fig.canvas.draw_idle()
        self.plt.pause(0.01)


class Multi:
    """Several windows driven by one draw() call."""
    def __init__(self, views):
        self.views = views
        self.plt = views[0].plt

    def draw(self, used, fix, trk, t):
        for v in self.views:
            v.draw(used, fix, trk, t)


# ============================ display: single node ==================================
class LiveSingle:
    def __init__(self, name, srp):
        import matplotlib.pyplot as plt
        from matplotlib.gridspec import GridSpec
        self.plt, self.name, self.srp = plt, name, srp
        self.hist = deque(maxlen=120)
        plt.ion()
        self.fig = plt.figure(figsize=(11, 7))
        gs = GridSpec(2, 2, figure=self.fig)
        self.axd = self.fig.add_subplot(gs[:, 0], projection="polar")
        self.axs = self.fig.add_subplot(gs[0, 1])
        self.axw = self.fig.add_subplot(gs[1, 1])
        self.axd.set_theta_zero_location("E")
        self.axd.set_theta_direction(1)

    def draw(self, x, e, t):
        cfg = NODES[self.name]
        ax = self.axd
        ax.clear()
        if e is not None:
            th = math.radians(e["bearing"])
            ax.plot([th, th], [0, 1], "-", color="tab:red", lw=3)
            ax.plot(th, 1, "o", color="tab:red", ms=10)
            self.hist.append(e["bearing"])
            if len(self.hist) > 1:
                h = np.radians(np.array(self.hist))
                ax.plot(h, np.ones(len(h)), ".", color="gray", alpha=0.4)
        for k, (mx, my) in enumerate(cfg["mics"]):
            ang = math.atan2(my, mx)
            ax.plot(ang, 1.15, "s", color=f"C{k}", ms=8)
            ax.text(ang, 1.30, f"M{k+1}", ha="center", va="center", fontsize=9)
        ax.set_ylim(0, 1.4); ax.set_yticks([])
        title = "no signal" if e is None else f"{e['bearing']:.1f}° ±{e['spread']:.0f}° q={e['quality']:.2f}"
        ax.set_title(title, fontsize=10)

        y = bandpass(x)
        n_spec = min(len(y), 2 * FRAME)
        ys = y[-n_spec:]
        f = np.fft.rfftfreq(n_spec, 1 / FS)
        band = (f >= FMIN) & (f <= FMAX)
        self.axs.clear()
        for k in range(3):
            S = np.abs(np.fft.rfft(ys[:, k] * np.hanning(n_spec))) ** 2
            self.axs.semilogy(f[band], S[band] + 1e-6, color=f"C{k}", lw=0.9, label=f"Mic{k+1}")
        self.axs.axvspan(FMIN, FMAX, color="tab:green", alpha=0.06)
        self.axs.set_xlabel("Hz"); self.axs.set_ylabel("|X|²")
        self.axs.set_title("spectrum (green = SRP band)")
        self.axs.grid(True, ls="--", alpha=0.4)
        self.axs.legend(loc="upper right", fontsize=8)

        n = min(len(y), FS // 4)
        tt = np.arange(n) / FS * 1000
        self.axw.clear()
        for k in range(3):
            self.axw.plot(tt, y[-n:, k] + (2 - k) * 4000, color=f"C{k}", lw=0.7)
        rms = [np.sqrt(np.mean(y[-n:, k] ** 2)) for k in range(3)]
        clip = [100 * np.mean(np.abs(x[:, k]) >= 32767) for k in range(3)]
        self.axw.set_xlabel("ms")
        self.axw.set_title(f"waveform  rms=[{rms[0]:.0f},{rms[1]:.0f},{rms[2]:.0f}]  "
                           f"clip%=[{clip[0]:.1f},{clip[1]:.1f},{clip[2]:.1f}]")
        self.axw.grid(True, ls="--", alpha=0.4)
        self.fig.suptitle(f"node {self.name}   t = {t:.0f} s", fontsize=11)
        self.fig.tight_layout()
        self.fig.canvas.draw_idle()
        self.plt.pause(0.01)


# ============================ display: static =======================================
class LiveStatic:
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
                ax.add_patch(self.Ellipse(st.est, 4 * math.sqrt(max(v[1], 1e-8)),
                                          4 * math.sqrt(max(v[0], 1e-8)),
                                          angle=ang, fill=False, color="r", ls="--",
                                          label="2$\\sigma$ scatter"))
            txt = f"x = {st.est[0]:+.2f} m\ny = {st.est[1]:+.2f} m"
            if cov is not None:
                txt += f"\n+-({math.sqrt(cov[0, 0]):.2f}, {math.sqrt(cov[1, 1]):.2f}) m  (1$\\sigma$)"
            if self.truth is not None:
                txt += f"\nerror {np.linalg.norm(st.est - self.truth):.2f} m"
        ax.text(0.02, 0.98, txt, transform=ax.transAxes, va="top", fontsize=11,
                family="monospace", bbox=dict(boxstyle="round", fc="white", alpha=0.85))
        ax.set_aspect("equal")
        ax.grid(True, ls="--", alpha=0.5)
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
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


# ============================ pipelines =============================================
def _obs_from(windows, srp, ranges=None):
    obs, info = [], []
    for name, x in windows.items():
        cfg = NODES[name]
        r = (ranges or {}).get(name)
        e = bearing(x, cfg, srp[name], r=r)
        LAST_EST[name] = e
        if e is None:
            info.append(f"{name}:--")
            continue
        w = world_bearing(cfg, e["bearing"])
        obs.append((name, origin(cfg), w, e["spread"]))
        info.append(f"{name}:{w:5.1f}±{e['spread']:.0f}")
    return obs, info


def _log(t, info, fix, trk, truth):
    msg = f"t={t:5.1f}s  [{' '.join(info)}]  "
    msg += f"fix=({fix[0]:.2f},{fix[1]:.2f})  " if fix is not None else "fix=none        "
    msg += f"track=({trk[0]:.2f},{trk[1]:.2f}) m" if trk is not None else "track=none"
    if truth is not None and trk is not None:
        msg += f"   err fix {np.linalg.norm(fix - truth) if fix is not None else float('nan'):.2f} m," \
               f" track {np.linalg.norm(trk - truth):.2f} m"
    print(msg)


def process(windows, srp, track, dt, t, live=None, truth=None):
    """Plane-wave pass. Fast; accurate for sources farther than ~1 m from every node."""
    obs, info = _obs_from(windows, srp)
    res, used, R = robust_fix(obs)
    fix = gate_room(res["pt"] if res is not None else None)
    trk = track.step(fix, R, dt)
    _log(t, info, fix, trk, truth)
    if live:
        live.draw(used, fix, trk, t)
    return fix, trk


def process_nf(windows, srp, track, dt, t, live=None, truth=None):
    """Two-pass: plane-wave fix gives a first range, then each node re-steers at that exact
    range and the fix is recomputed. Cost ~2x process(); only useful when the source is
    within about 1 m of a node."""
    obs1, info = _obs_from(windows, srp)
    res1, used1, R1 = robust_fix(obs1)
    if res1 is None:
        fix, used, R = None, used1, R1
    else:
        fix0 = res1["pt"]
        ranges = {n: float(np.linalg.norm(fix0 - origin(NODES[n]))) for n in windows}
        obs2, info = _obs_from(windows, srp, ranges=ranges)
        res2, used, R = robust_fix(obs2)
        fix = res2["pt"] if res2 is not None else fix0
    fix = gate_room(fix)
    trk = track.step(fix, R, dt)
    _log(t, info, fix, trk, truth)
    if live:
        live.draw(used, fix, trk, t)
    return fix, trk


def make_views(args, names):
    """--plot -> map window, --srp-view -> SRP dashboard (which contains its own map)."""
    truth = np.array([float(v) for v in args.truth.split(",")]) if getattr(args, "truth", None) else None
    follow = getattr(args, "view", "follow") == "follow"
    views = []
    if args.plot:
        views.append(Live(names, truth=truth, follow=follow, zoom=args.zoom))
    if args.srp_view:
        views.append(LiveSrp(names, truth=truth, follow=follow, zoom=args.zoom))
    return Multi(views) if views else None


def run_live(args):
    names = [s.strip() for s in args.nodes.split(",")]
    bufs = setup_streams(names, args.bcast, args.record)
    srp = {n: Srp(NODES[n]["mics"]) for n in names}
    live = make_views(args, names)
    track = IMM() if args.imm else Track()
    proc = process_nf if args.near_field else process
    n_ch = int(args.win * FS / CHUNK)
    idle = (lambda: live.plt.pause(0.05)) if live else (lambda: time.sleep(0.05))
    print(f"waiting for nodes {names} ... (update every {args.hop:.1f} s, window {args.win:.1f} s, "
          f"{'near-field' if args.near_field else 'plane-wave'})")
    t0 = nxt = time.time() + args.win
    hop_i = 0
    while True:
        while time.time() < nxt:
            idle()
        nxt += args.hop
        windows = {}
        for n in names:
            x, age = bufs[n].latest(n_ch)
            if x is None or age > 1.0:
                print(f"  node {n}: no fresh data"); continue
            windows[n] = x
        proc(windows, srp, track, args.hop, nxt - t0, live)
        hop_i += 1
        if hop_i % 5 == 0:                          # link health every 5 updates
            now = time.time()
            print("  links: " + " | ".join(
                f"{n} {'ok' if bufs[n].t and now - bufs[n].t < 1.0 else 'NO DATA'} (lost chunks {bufs[n].lost})"
                for n in names))


def run_single(args):
    name = args.single
    if name not in NODES:
        raise SystemExit(f"unknown node {name}")
    srp = Srp(NODES[name]["mics"])
    bufs = setup_streams([name], args.bcast, args.record)
    live = LiveSingle(name, srp) if args.plot else None
    n_ch = int(args.win * FS / CHUNK)
    idle = (lambda: live.plt.pause(0.05)) if live else (lambda: time.sleep(0.05))
    print(f"SINGLE-NODE mode: {name}, window {args.win:.1f} s, update every {args.hop:.1f} s")
    t0 = nxt = time.time() + args.win
    while True:
        while time.time() < nxt:
            idle()
        nxt += args.hop
        x, age = bufs[name].latest(n_ch)
        if x is None or age > 1.0:
            print(f"  node {name}: no fresh data"); continue
        e = bearing(x, NODES[name], srp)
        msg = f"t={nxt - t0:5.1f}s  "
        if e is not None:
            w = world_bearing(NODES[name], e["bearing"])
            msg += (f"local {e['bearing']:5.1f}°  world {w:5.1f}°  "
                    f"±{e['spread']:.0f}°  q={e['quality']:.2f}")
        else:
            msg += "no bearing (too quiet?)"
        print(msg)
        if live:
            live.draw(x, e, nxt - t0)


# ============================ calibration & check ===================================
def angdiff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def expected_world(cfg, src):
    v = np.asarray(src, float) - origin(cfg)
    return math.degrees(math.atan2(v[1], v[0])) % 360


def levels(x):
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
    P = np.asarray(cfg["mics"], float)
    u = unit(known_local)
    y = bandpass(x)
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
        pred = -(u @ d) / C * FS
        lim = np.linalg.norm(d) / C * FS + 8
        lags = np.arange(-int(lim * 16), int(lim * 16) + 1) / 16.0
        E = np.exp(2j * np.pi * np.outer(lags / FS, f[band]))
        vals = []
        for Xf in X:
            R = Xf[:, 0] * np.conj(Xf[:, k])
            R /= np.abs(R) + 1e-9
            vals.append(lags[int(np.argmax(np.real(E @ R)))])
        meas = float(np.median(vals))
        off.append(round(-(meas - pred) * 4) / 4)
        rows.append((k, pred, meas, float(np.std(vals)), off[-1]))
    return off, rows


def wiring_search(x, cfg, known_local):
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


def wiring_consensus(captures, cfg):
    plausible_sets = []
    for src, x in captures:
        known = (expected_world(cfg, src) - cfg["heading_deg"]) % 360
        rows = wiring_search(x, cfg, known)
        plausible_sets.append({(r[1], r[2]) for r in rows if r[0] <= OFFSET_PLAUSIBLE})
    if not plausible_sets:
        return None
    common = set.intersection(*plausible_sets)
    return common.pop() if len(common) == 1 else None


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
    names = [s.strip() for s in args.nodes.split(",")]
    src = np.array([float(v) for v in args.src.split(",")])
    bufs = start_streams(names, args.bcast, args.secs, args.record)
    srp = {n: Srp(NODES[n]["mics"]) for n in names}
    wins, obs = capture(bufs, names, args.secs), []
    print(f"\nCHECK: source at ({src[0]:.2f}, {src[1]:.2f}) m   "
          f"(tolerance: max(6 deg, 2 x spread))  [{'near-field' if args.near_field else 'plane-wave'}]")
    for n, x in wins.items():
        cfg = NODES[n]
        print(f"  node {n} levels:"); levels(x)
        r = float(np.linalg.norm(src - origin(cfg))) if args.near_field else None
        e = bearing(x, cfg, srp[n], r=r)
        if e is None:
            print(f"  node {n}: no usable sound (too quiet? lower MIN_RMS)"); continue
        exp = expected_world(cfg, src)
        world = world_bearing(cfg, e["bearing"])
        err = angdiff(world, exp)
        ok = abs(err) <= max(6.0, 2 * e["spread"])
        print(f"  node {n}: expected {exp:6.1f}  measured {world:6.1f}  error {err:+6.1f}  "
              f"spread {e['spread']:.0f}  -> {'OK' if ok else 'FAIL'}")
        if not ok:
            if abs(err) > 150:
                print("           ~180 deg off: mirrored y / wrong mic order / sign. Run --calib.")
            elif e["spread"] > 25:
                print("           scattered: sound too weak, tonal or echoey. Try louder noise.")
            else:
                print("           consistent offset: check cal, heading_deg, node position, spacing.")
        obs.append((n, origin(cfg), world, e["spread"]))
    res, used, R = robust_fix(obs)
    if res is not None:
        print(f"\n  fused fix ({res['pt'][0]:.2f}, {res['pt'][1]:.2f}) m, "
              f"error {np.linalg.norm(res['pt'] - src):.2f} m, nodes used {[o[0] for o in used]}")
    else:
        print("\n  no fused fix (need 2+ good bearings)")


def calib_one(name, x, args):
    cfg = NODES[name]
    srp = Srp(cfg["mics"])
    if args.src:
        src = np.array([float(v) for v in args.src.split(",")])
        known_world = expected_world(cfg, src)
        r_known = float(np.linalg.norm(src - origin(cfg)))
    elif args.angle is not None:
        known_world = args.angle % 360
        r_known = None
    else:
        raise SystemExit("--calib needs --angle DEG (world) or --src X,Y")
    known = (known_world - cfg["heading_deg"]) % 360
    print(f"\nCALIBRATION node {name}: source at world {known_world:.1f} deg (node-local {known:.1f})")
    print("  levels:"); levels(x)

    print(f"  1) wiring / mirror test (right mapping needs offsets <= {OFFSET_PLAUSIBLE} samples):")
    w = wiring_search(x, cfg, known)
    for mx, perm, mir, off in w[:5]:
        tag = "   <- CURRENT CONFIG" if perm == (0, 1, 2) and not mir else ""
        print(f"    ch0,ch1,ch2 = M{perm[0]+1},M{perm[1]+1},M{perm[2]+1} mirrored-y={str(mir):5s} "
              f"needs offsets {off}{tag}")
    plaus = [r for r in w if r[0] <= OFFSET_PLAUSIBLE]
    curw = next((r for r in w if r[1] == (0, 1, 2) and not r[2]), None)
    fits = ", ".join(f"M{p[1][0]+1}{p[1][1]+1}{p[1][2]+1}{'(m)' if p[2] else ''}" for p in plaus[:6])
    if curw is not None and curw[0] <= OFFSET_PLAUSIBLE and len(plaus) == 1:
        print("    mapping consistent: only the current mapping fits with small offsets.")
    elif curw is not None and curw[0] <= OFFSET_PLAUSIBLE:
        print(f"    current mapping fits, but so do others ({fits}). Repeat at ~90 deg away.")
    elif plaus:
        print(f"    current mapping does NOT fit. Mappings that do: {fits}. Repeat at ~90 deg.")
    else:
        print("    no mapping fits: check mic spacing, geometry, or the known angle.")

    print("  2) per-channel sample offsets (0.25-sample resolution):")
    r = calib_delays(x, cfg, known)
    if r is None:
        print("    no usable sound (too quiet? lower MIN_RMS)"); return None
    cal, rows = r
    cal = [round(float(v), 2) for v in cal]
    for k, pred, meas, jit, o in rows:
        print(f"    ch0-ch{k}: predicted {pred:+6.2f} smp, measured {meas:+6.2f} (jit {jit:.2f}) -> {o:+.2f}")
        if jit > 0.5:
            print("             high jitter: sound too weak/tonal/echoey.")
    print(f'    -> NODES["{name}"]["cal"] = {cal}')

    print("  3) result with the new offsets:")
    e = bearing(x, dict(cfg, cal=cal), srp, r=r_known)
    if e is None:
        print("    no bearing"); return None
    err = angdiff(e["bearing"], known)
    bias = round(-err, 1)
    print(f"    measured local {e['bearing']:.1f}, known {known:.1f}, err {err:+.1f}, spread {e['spread']:.0f}")
    if abs(err) <= max(4.0, e["spread"]):
        print("    OK: offsets and geometry are consistent.")
    else:
        print("    still off: check heading_deg, mic spacing, source position (>= 1 m away).")
    if abs(bias) >= 1.0:
        print(f'    residual bearing error -> optional NODES["{name}"]["bias_deg"] = {bias}')
    else:
        bias = 0.0
    return dict(cal=cal, bias_deg=bias)


def multi_calib(name, captures, cfg, srp):
    from scipy.optimize import minimize

    def residual(p):
        cal = [0.0, p[0], p[1]]; bias = p[2]
        rs = []
        for src_world, x, r in captures:
            e = bearing(x, dict(cfg, cal=cal), srp, r=r)
            if e is None:
                continue
            known = (src_world - cfg["heading_deg"]) % 360
            rs.append(angdiff(e["bearing"] + bias, known))
        return np.array(rs) if rs else np.array([180.0])

    p0 = np.array([cfg["cal"][1], cfg["cal"][2], cfg.get("bias_deg", 0.0)], float)
    r = minimize(lambda p: np.sum(residual(p) ** 2), p0, method="Nelder-Mead",
                 options=dict(xatol=1e-3, fatol=1e-4, maxiter=500))
    cal = [0.0, round(float(r.x[0]), 3), round(float(r.x[1]), 3)]
    bias = round(float(r.x[2]), 2)
    res = residual(r.x)
    rms = float(np.sqrt(np.mean(res ** 2)))
    print(f"    fit: cal={cal}, bias_deg={bias}, rms residual={rms:.2f}° over {len(res)} positions")
    if rms > 5.0:
        print("    WARNING: rms > 5°, geometry or a capture is wrong.")
    return dict(cal=cal, bias_deg=bias)


def run_calib(args):
    names = [s.strip() for s in args.calib.split(",")]
    if len(names) > 1 and not args.src:
        raise SystemExit("calibrating several nodes needs --src X,Y (or 'X1,Y1;X2,Y2;...')")
    positions = []
    if args.src:
        for tok in args.src.split(";"):
            positions.append(np.array([float(v) for v in tok.split(",")]))
    bufs = start_streams(names, args.bcast, args.secs, args.record)

    if len(positions) > 1:
        captures_all = []
        for src in positions:
            print(f"\n--- capture at ({src[0]:.2f}, {src[1]:.2f}) m ---")
            data = capture(bufs, names, args.secs)
            for n, x in data.items():
                captures_all.append((n, src, x))
        out = {}
        for n in names:
            cs = [(src, x) for nn, src, x in captures_all if nn == n]
            if not cs:
                continue
            print(f"\nnode {n}: wiring consensus over {len(cs)} positions:")
            w = wiring_consensus(cs, NODES[n])
            if w is None:
                print("  ambiguous wiring — add more positions 60°+ apart")
                continue
            if w != ((0, 1, 2), False):
                print(f"  -> fix 'mics' order to {w[0]}, mirror={w[1]}")
            else:
                print("  current mapping is consistent.")
            caps = [(expected_world(NODES[n], src), x,
                     float(np.linalg.norm(src - origin(NODES[n])))) for src, x in cs]
            r = multi_calib(n, caps, NODES[n], Srp(NODES[n]["mics"]))
            if r:
                out[n] = r
        if out and args.save:
            save_calib(out)
        elif out:
            print("\n  (add --save to write to calib.json)")
        return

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


# ============================ guided self-test ======================================
def run_self_test(args):
    if not args.src:
        raise SystemExit("--self-test needs --src X,Y for the final 'fix' stage")
    names = [s.strip() for s in args.nodes.split(",")]
    bufs = start_streams(names, args.bcast, args.win, args.record)
    stages = [
        ("levels",      "Play MUSIC/SPEECH at normal volume, source ~1 m away."),
        ("wiring",      "CLAP twice, sharply, ~1 m in front of each node."),
        ("bearing 0°",  "Point the source at world 0° from node A."),
        ("bearing 90°", "Point the source at world 90° from node A."),
        ("bearing 180°","Point the source at world 180° from node A."),
        ("fix",         f"Place the source at {args.src} m on the floor."),
    ]
    print("SELF-TEST: follow the prompts.")
    for stage, prompt in stages:
        print(f"\n[{stage}] {prompt}")
        data = capture(bufs, names, args.secs)
        if not data:
            print("  FAIL: no data"); continue
        if stage == "levels":
            for n, x in data.items():
                print(f"  node {n}:"); levels(x)
        elif stage == "wiring":
            for n, x in data.items():
                print(f"  node {n}: plausible mappings:")
                for r in wiring_search(x, NODES[n], 0.0)[:3]:
                    print(f"    {r[1]} mirror={r[2]} offsets {r[3]} (max {r[0]:.2f})")
        elif stage.startswith("bearing"):
            want = float(stage.split()[1].rstrip("°"))
            for n, x in data.items():
                e = bearing(x, NODES[n], Srp(NODES[n]["mics"]))
                if e is None:
                    print(f"  node {n}: no bearing"); continue
                w = world_bearing(NODES[n], e["bearing"])
                ok = abs(angdiff(w, want)) < max(10, 2 * e["spread"])
                print(f"  node {n}: {w:6.1f}° (want ~{want:.0f}°, ±{e['spread']:.0f}°) "
                      f"{'OK' if ok else 'FAIL'}")
        elif stage == "fix":
            src = np.array([float(v) for v in args.src.split(",")])
            obs = []
            for n, x in data.items():
                cfg = NODES[n]
                r = float(np.linalg.norm(src - origin(cfg))) if args.near_field else None
                e = bearing(x, cfg, Srp(cfg["mics"]), r=r)
                if e:
                    obs.append((n, origin(cfg), world_bearing(cfg, e["bearing"]), e["spread"]))
            res, used, R = robust_fix(obs)
            if res is None:
                print("  FAIL: no fix")
            else:
                err = np.linalg.norm(res["pt"] - src)
                print(f"  fix ({res['pt'][0]:.2f}, {res['pt'][1]:.2f}) err {err:.2f} m  "
                      f"({'OK' if err < 0.4 else 'CHECK GEOMETRY/CAL'})")


# ============================ stationary source =====================================
class Static:
    def __init__(self, keep=40):
        self.keep = keep
        self.reset()

    def reset(self):
        self.h, self.org = {}, {}
        self.fixes, self.hist, self.est, self.r, self.used = [], [], None, None, []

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
        if res is not None and in_room(res["pt"]):
            raw = res["pt"]
            self.fixes = (self.fixes + [raw])[-self.keep * 3:]
        avg = [(n, self.org[n], *self.consensus(n)) for n in self.h]
        res, used, r = robust_fix(avg, min_s=0.3)
        if res is not None and in_room(res["pt"]):
            self.est, self.r, self.used = res["pt"], r, used
        self.hist.append((t, self.est if self.est is not None else np.full(2, np.nan),
                          raw if raw is not None else np.full(2, np.nan)))
        return raw, self.est

    def scatter(self):
        if len(self.fixes) < 4:
            return None
        F = np.array(self.fixes[-self.keep:])
        d = np.linalg.norm(F - np.median(F, axis=0), axis=1)
        F = F[d <= max(3 * np.median(d), 0.15)]
        return np.cov(F.T) if len(F) >= 4 else None


def static_update(windows, srp, st, t, near=False):
    ranges = {}
    if near and st.est is not None:
        ranges = {n: float(np.linalg.norm(st.est - origin(NODES[n]))) for n in windows}
    obs, info = _obs_from(windows, srp, ranges=ranges)
    obs = [o for o in obs if o[3] <= STATIC_MAX_SPREAD]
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
        rng = np.random.default_rng(1)
        src = truth if truth is not None else np.array([0.6, 1.8])
        for k in range(20):
            win = {n: synth(NODES[n], src, args.win, rng, args.snr) for n in names}
            report(static_update(win, srp, st, k * args.hop, near=args.near_field), k * args.hop)
        if st.est is not None:
            print(f"\nsim: final ({st.est[0]:.3f}, {st.est[1]:.3f}) m, source "
                  f"({src[0]:.3f}, {src[1]:.3f}) m, err {np.linalg.norm(st.est - src):.3f} m")
        if live:
            live.plt.ioff(); live.plt.show()
        return

    bufs = setup_streams(names, args.bcast, args.record)
    n_ch = int(args.win * FS / CHUNK)
    print(f"STATIONARY mode: nodes {names}, update every {args.hop:.1f} s, window {args.win:.1f} s, "
          f"averaging last {args.keep} updates. Press 'r' to reset.")
    t0 = nxt = time.time() + args.win
    while True:
        while time.time() < nxt:
            idle()
        nxt += args.hop
        windows = {}
        for n in names:
            x, age = bufs[n].latest(n_ch)
            if x is None or age > 1.0:
                print(f"  node {n}: no fresh data"); continue
            windows[n] = x
        report(static_update(windows, srp, st, nxt - t0, near=args.near_field), nxt - t0)


# ============================ simulator =============================================
def synth(cfg, src, secs, rng, snr_db=20.0):
    n = int(FS * secs)
    s = rng.standard_normal(n)
    # Rotate mic positions by heading_deg before adding to node origin, matching origin().
    th = math.radians(cfg["heading_deg"])
    Rot = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    mw = np.array(cfg["pos"]) + (Rot @ np.asarray(cfg["mics"], float).T).T
    delay = np.linalg.norm(mw - np.array(src), axis=1) / C * FS + np.array(cfg["cal"], float)
    S, f = np.fft.rfft(s), np.fft.rfftfreq(n)
    x = np.stack([np.fft.irfft(S * np.exp(-2j * np.pi * f * d), n) for d in delay], axis=1)
    x *= 3000.0 / x[:, 0].std()
    return x + rng.standard_normal(x.shape) * 3000.0 / 10 ** (snr_db / 20)


def run_sim(args):
    rng = np.random.default_rng(1)
    names = [s.strip() for s in args.nodes.split(",")]
    srp = {n: Srp(NODES[n]["mics"]) for n in names}
    track, hops = (IMM() if args.imm else Track()), 12
    p0, p1 = np.array([-0.8, 1.0]), np.array([0.9, 2.2])
    proc = process_nf if args.near_field else process
    live = make_views(args, names)
    errs = []
    for k in range(hops):
        src = p0 + (p1 - p0) * k / (hops - 1)
        win = {n: synth(NODES[n], src, args.win, rng, args.snr) for n in names}
        fix, trk = proc(win, srp, track, args.hop, k * args.hop, live=live, truth=src)
        if trk is not None:
            errs.append(np.linalg.norm(trk - src))
    print(f"\nsim: mean tracked error {np.mean(errs):.3f} m, max {np.max(errs):.3f} m "
          f"({'near-field' if args.near_field else 'plane-wave'})")
    if live:
        live.plt.ioff()
        live.plt.show()


# ============================ main ==================================================
if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Moving sound-source tracker (see the header of this file for usage)")
    ap.add_argument("--nodes", default="A,B,C")
    ap.add_argument("--hop", type=float, default=2.0)
    ap.add_argument("--win", type=float, default=2.0)
    ap.add_argument("--bcast", default="255.255.255.255")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--snr", type=float, default=20.0)
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--single", metavar="NODE", help="one node: bearing dial + spectrum + waveform")
    ap.add_argument("--calib", metavar="NODE[,NODE..]")
    ap.add_argument("--save", action="store_true")
    ap.add_argument("--ignore-calib", action="store_true")
    ap.add_argument("--temp", type=float, default=25.0)
    ap.add_argument("--static", action="store_true")
    ap.add_argument("--keep", type=int, default=40)
    ap.add_argument("--truth")
    ap.add_argument("--src", help="X,Y or 'X1,Y1;X2,Y2;...' for multi-position calibration")
    ap.add_argument("--angle", type=float)
    ap.add_argument("--secs", type=float, default=4.0)
    ap.add_argument("--record", metavar="DIR", help="also save raw 3ch WAV per node")
    ap.add_argument("--self-test", action="store_true", help="guided hardware bring-up")
    ap.add_argument("--no-imm", dest="imm", action="store_false",
                    help="use simple CV Kalman instead of IMM")
    ap.add_argument("--near-field", action="store_true",
                    help="2-pass spherical-wave SRP (source < ~1 m). Costs ~2x CPU.")
    ap.add_argument("--srp-view", action="store_true",
                    help="dashboard: SRP spectrum of every node + map + explanation")
    ap.add_argument("--view", choices=["follow", "room"], default="follow",
                    help="map view: follow the source (default) or show the whole room")
    ap.add_argument("--zoom", type=float, help="follow view: half-size of the window in metres")
    ap.add_argument("--room", help="x0,y0,x1,y1 of the valid area in metres; fixes outside are ignored "
                                   "(default: node rectangle +- 1.5 m)")
    ap.add_argument("--split", action="store_true", help="--record: also write one mono WAV per mic")
    ap.set_defaults(imm=True)
    a = ap.parse_args()
    RECORD_SPLIT = a.split
    if a.room:
        ROOM = tuple(float(v) for v in a.room.split(","))

    set_temp(a.temp)
    if not a.ignore_calib:
        load_calib()

    if a.self_test:
        run_self_test(a)
    elif a.single:
        run_single(a)
    elif a.static:
        run_static(a)
    elif a.check:
        if not a.src:
            raise SystemExit("--check needs --src X,Y")
        run_check(a)
    elif a.calib:
        run_calib(a)
    elif a.sim:
        run_sim(a)
    else:
        run_live(a)