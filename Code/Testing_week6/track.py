#!/usr/bin/env python3
"""
Moving-source tracker. Nodes stream audio continuously over Wi-Fi; every HOP seconds the host
runs SRP-PHAT on the last WIN seconds of each node, triangulates the bearings, and smooths the
fixes with an interacting-multiple-model (IMM) Kalman filter that handles slow drift and fast
turns.

======================================================================================
HOW TO RUN  (step by step)
======================================================================================
0. INSTALL (once)
     pip install numpy scipy matplotlib
   Fedora only: open the TCP port the nodes connect to
     sudo firewall-cmd --add-port=5006/tcp
   The host and all nodes must be on the same Wi-Fi / subnet. The host broadcasts "TRACK" on
   UDP 4210 every second; each node then connects to the host on TCP 5006.

1. FIRMWARE MUST MATCH THIS FILE
   - Sample rate: the node firmware must stream at FS = 16000 Hz (the serial test sketch
     uses 32000; if the streaming firmware also runs at 32 kHz, change FS below to 32000
     AND re-check FMIN/FMAX, FRAME and every calibration value).
   - Packet: MAGIC(4) + node id(1: 1=A, 2=B, 3=C) + seq u32 LE(4) + 256 samples x 3 channels
     x int16 LE (channel order = Mic1, Mic2, Mic3 as in NODES[..]["mics"]).

2. EDIT THE LAYOUT  (NODES dict below, metres)
   pos = node origin in the room, heading_deg = rotation of the node, mics = mic positions
   in the node's own frame. Measure node positions to ~1 cm; a 5 cm error is several degrees.

3. RECOMMENDED ORDER
   a) python track.py --sim                       # maths only, no hardware. Expect err < ~0.2 m
   b) python track.py --single A --plot           # one node: check levels, no clipping, no DEAD mic
   c) python track.py --self-test --src 0.6,1.8   # guided bring-up with pass/fail
   d) python track.py --check --src 0.6,1.8       # known point: per-node bearing vs expected
   e) python track.py --calib A,B,C --src "0.6,1.8;1.5,0.5;-0.2,2.4" --save
                                                  # multi-position fit -> writes calib.json
                                                  # (sources should be >= 60 deg apart seen
                                                  #  from each node; keep sound CONTINUOUS)
   f) python track.py --plot                      # live moving-source map
      python track.py --static --plot --truth 0.6,1.8   # stationary source, averaged

   Re-run step (e) after ANY reboot/re-flash of a node: the integer-sample offset between
   the two I2S peripherals can change between boots.

MODES
  python track.py --plot                              # live map, nodes A,B,C
  python track.py --plot --near-field                 # 2-pass spherical SRP (source < ~1 m)
  python track.py --single A --plot                   # one node: bearing dial + spectrum + waveform
  python track.py --static --plot                     # stationary source, averaged + x/y graphs
  python track.py --static --plot --truth 0.6,1.8
  python track.py --sim                               # synthetic moving source, no hardware
  python track.py --sim --near-field                  # shows the far-field bias removed
  python track.py --check --src 0.6,1.8               # known point: per-node bearing vs expected + fix
  python track.py --calib A,B,C --src "0.6,1.8;1.5,0.5;-0.2,2.4" --save   # multi-position fit
  python track.py --calib B --angle 90 --save         # single node, source at world 90 deg
  python track.py --self-test --src 0.6,1.8           # guided hardware bring-up with pass/fail

OPTIONS
  --record DIR      also write raw 3-channel WAV per node (node_<name>_<stamp>.wav + .seq)
  --no-imm          fall back to simple constant-velocity Kalman (default is IMM)
  --ignore-calib    do not load calib.json
  --temp DEGC       air temperature (default 25; speed of sound ~ 0.17%/degC)
  --near-field      exact spherical-wave SRP steering (cost ~2x CPU; only useful < ~1 m)
  --nodes A,B,C     which nodes to use (default all three)
  --win S / --hop S analysis window / update period in seconds (default 2.0 / 2.0)
  --secs S          capture length for --check / --calib / --self-test (default 4.0)
  --keep N          number of updates averaged in --static (default 40)

RECOMMENDED TEST SIGNALS
  wiring/offsets : hand claps / finger snaps ~1 m from the array, at 0 and 90 deg
  bearing/geom   : pink noise or speech from a phone speaker
  moving source  : speech + music, walk the source along a known line
  do NOT use a single pure tone for geometry checks (periodic -> ambiguous lags)
  a pure tone is fine only to verify packets flow

NOTES
  - FMAX is 2500 Hz: with ~0.14-0.15 m mic spacing, spatial aliasing starts near c/(2d) ~ 1.2 kHz.
    Broadband PHAT averaging tolerates some aliasing, but tonal sources will show grating lobes.
    Raise FMAX only if your source is broadband and the bearing spread stays small.
  - The mic triangle is thin in y (0.054-0.063 m): bearings near 0 and 180 deg (endfire of the
    long axis) are less precise and the reported spread will grow there.
  - The old "--calib --moving" bias fit was removed: a constant bearing bias does not change
    the smoothness of a bearing track, so it cannot be estimated that way. Use known-position
    captures (--calib ... --src ...) instead.
"""
import argparse, atexit, json, math, os, socket, struct, threading, time, wave
from collections import deque
import numpy as np
from scipy.signal import butter, sosfilt, sosfilt_zi

FS, CHUNK = 16000, 256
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

# ----- EDIT: your layout (metres) -------------------------------------------------------
NODES = {
    "A": dict(pos=(-0.88, 0.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.14, 0.00), (0.14, -0.054)], cal=[0, 0, 0]),
    "B": dict(pos=(0.0,0.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, -0.063)], cal=[0, -1, 0.25]),
    "C": dict(pos=(-1.1945, 2.87), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, -0.063)], cal=[0, 0, 0]),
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
    """Appends every chunk to a WAV file, one per node per run; .seq sidecar records gaps."""
    def __init__(self, name, outdir):
        os.makedirs(outdir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        base = os.path.join(outdir, f"node_{name}_{stamp}")
        self.wav = wave.open(base + ".wav", "wb")
        self.wav.setnchannels(3)
        self.wav.setsampwidth(2)
        self.wav.setframerate(FS)
        self.seq = open(base + ".seq", "w")
        self.name = name
        self.lock = threading.Lock()
        self.closed = False
        atexit.register(self.close)
        print(f"  recording {name} -> {base}.wav")

    def write(self, seq, arr):
        with self.lock:
            if self.closed:
                return
            self.wav.writeframes(arr.astype("<i2").tobytes())
            self.seq.write(f"{seq}\n")

    def close(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            try:
                self.wav.close()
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
        conn, addr = srv.accept()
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
                quality=float((y1 - base) / (abs(y1) + 1e-12)), used=int(keep.sum()))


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
        for n in self.names:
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
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
        ax.set_title(f"t = {t:.0f} s")
        ax.legend(loc="upper right", fontsize=8)
        self.fig.canvas.draw_idle()
        self.plt.pause(0.01)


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
    fix = res["pt"] if res is not None else None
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
    trk = track.step(fix, R, dt)
    _log(t, info, fix, trk, truth)
    if live:
        live.draw(used, fix, trk, t)
    return fix, trk


def run_live(args):
    names = [s.strip() for s in args.nodes.split(",")]
    bufs = setup_streams(names, args.bcast, args.record)
    srp = {n: Srp(NODES[n]["mics"]) for n in names}
    live = Live(names) if args.plot else None
    track = IMM() if args.imm else Track()
    proc = process_nf if args.near_field else process
    n_ch = int(args.win * FS / CHUNK)
    idle = (lambda: live.plt.pause(0.05)) if live else (lambda: time.sleep(0.05))
    print(f"waiting for nodes {names} ... (update every {args.hop:.1f} s, window {args.win:.1f} s, "
          f"{'near-field' if args.near_field else 'plane-wave'})")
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
        proc(windows, srp, track, args.hop, nxt - t0, live)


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
    errs = []
    for k in range(hops):
        src = p0 + (p1 - p0) * k / (hops - 1)
        win = {n: synth(NODES[n], src, args.win, rng, args.snr) for n in names}
        fix, trk = proc(win, srp, track, args.hop, k * args.hop, truth=src)
        if trk is not None:
            errs.append(np.linalg.norm(trk - src))
    print(f"\nsim: mean tracked error {np.mean(errs):.3f} m, max {np.max(errs):.3f} m "
          f"({'near-field' if args.near_field else 'plane-wave'})")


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
    ap.set_defaults(imm=True)
    a = ap.parse_args()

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