"""
Simulator: moving source -> realistic 3-channel audio per node.

Propagation is spherical (true distances, no far-field assumption), time-varying delays are
rendered with a windowed-sinc fractional delay, walls are modelled with image sources
(rectangular ROOM, reflection coefficient beta), amplitude falls as 1/r, every mic gets its own
noise, optional gain mismatch and hardware timing offsets.  SNR is specified at 1 m from the
source, so far sources are genuinely weaker.
"""
import math

import numpy as np

import config

_TAPS = 16                              # half-length of the fractional-delay sinc


# ------------------------------------------------------------------ trajectories
def _polyline(points, speed, pingpong=False, closed=False):
    P = np.asarray(points, float)
    if closed:
        P = np.vstack([P, P[:1]])
    seg = np.diff(P, axis=0)
    L = np.linalg.norm(seg, axis=1)
    cum = np.concatenate([[0], np.cumsum(L)])
    total = cum[-1]

    def f(t):
        s = np.asarray(t, float) * speed
        if total == 0:
            return np.broadcast_to(P[0], s.shape + (2,)).copy()
        if pingpong:
            s = s % (2 * total)
            s = np.where(s > total, 2 * total - s, s)
        else:
            s = s % total if closed else np.clip(s, 0, total)
        k = np.clip(np.searchsorted(cum, s, side="right") - 1, 0, len(L) - 1)
        frac = (s - cum[k]) / np.maximum(L[k], 1e-12)
        return P[k] + seg[k] * frac[..., None]
    return f


def trajectory(kind, speed=0.5, center=(0.0, 1.6), size=1.0, p0=None, p1=None, point=None):
    """Returns f(t) -> (..., 2) world positions.  kinds: static, line, circle, ellipse, zigzag, tour."""
    cx, cy = center
    if kind == "static":
        q = np.array(point if point is not None else center, float)
        return lambda t: np.broadcast_to(q, np.shape(t) + (2,)).copy()
    if kind == "line":
        a = p0 if p0 is not None else (cx - size, cy)
        b = p1 if p1 is not None else (cx + size, cy)
        return _polyline([a, b], speed, pingpong=True)
    if kind in ("circle", "ellipse"):
        ax, ay = (size, size) if kind == "circle" else (size * 1.4, size * 0.7)
        circ = math.pi * (3 * (ax + ay) - math.sqrt((3 * ax + ay) * (ax + 3 * ay)))   # Ramanujan
        w = 2 * math.pi * speed / circ

        def f(t):
            t = np.asarray(t, float)
            return np.stack([cx + ax * np.cos(w * t), cy + ay * np.sin(w * t)], axis=-1)
        return f
    if kind == "zigzag":                  # sharp 90+ deg turns
        pts = [(cx - size, cy - 0.5 * size), (cx - 0.33 * size, cy + 0.5 * size),
               (cx + 0.33 * size, cy - 0.5 * size), (cx + size, cy + 0.5 * size)]
        return _polyline(pts, speed, pingpong=True)
    if kind == "tour":                    # visits different parts of the room
        r = config.ROOM
        pts = [(r["xmin"] + 0.8, r["ymin"] + 1.6), (r["xmax"] - 0.8, r["ymin"] + 1.4),
               (r["xmax"] - 1.0, r["ymax"] - 1.0), (0.0, 1.5), (r["xmin"] + 1.0, r["ymax"] - 1.2)]
        return _polyline(pts, speed, closed=True)
    raise ValueError(f"unknown trajectory {kind}")


# ------------------------------------------------------------------ signals
def source_signal(kind, n, fs, rng):
    """Emitted waveform, unit rms while 'on'.  kinds: noise, pink, speech, tone, harmonic, clicks."""
    t = np.arange(n) / fs
    if kind in ("noise", "speech", "clicks"):
        s = rng.standard_normal(n)
    elif kind == "pink":
        X = np.fft.rfft(rng.standard_normal(n))
        f = np.fft.rfftfreq(n, 1 / fs)
        X[1:] /= np.sqrt(f[1:] / 100.0)
        X[0] = 0
        s = np.fft.irfft(X, n)
    elif kind == "tone":
        s = np.sin(2 * np.pi * 1000.0 * t)
    elif kind == "harmonic":                       # buzzy 220 Hz voice-like source with vibrato
        ph = 2 * np.pi * np.cumsum(220.0 * (1 + 0.02 * np.sin(2 * np.pi * 5 * t))) / fs
        s = sum(np.sin(k * ph) / k for k in range(1, 16))
    else:
        raise ValueError(f"unknown signal {kind}")
    # keep it band limited so the sinc interpolation is exact
    X = np.fft.rfft(s)
    f = np.fft.rfftfreq(n, 1 / fs)
    X[(f < 80) | (f > 0.42 * fs)] = 0
    s = np.fft.irfft(X, n)
    if kind == "speech":                           # syllable-like bursts with pauses
        env = np.clip(np.sin(2 * np.pi * 3.0 * t + rng.uniform(0, 6)), 0, None) ** 2
        gate = (np.sin(2 * np.pi * 0.35 * t + rng.uniform(0, 6)) > -0.5).astype(float)
        s *= env * gate
    elif kind == "clicks":
        env = np.zeros(n)
        for k in range(0, n, int(0.25 * fs)):
            env[k:k + int(0.03 * fs)] = np.exp(-np.arange(min(int(0.03 * fs), n - k)) / (0.006 * fs))
        s *= env
    on = np.abs(s) > 0
    r = math.sqrt(np.mean(s[on] ** 2)) if on.any() else 1.0
    return s / r


def _image_paths(traj, order, room):
    """List of (amplitude factor exponent, f(t)->pos) for direct path + wall images."""
    if order <= 0:
        return [(0, traj)]
    x0, x1, y0, y1 = room["xmin"], room["xmax"], room["ymin"], room["ymax"]
    Lx, Ly = x1 - x0, y1 - y0
    out = []
    for i in range(-order, order + 1):
        for j in range(-order, order + 1):
            if abs(i) + abs(j) > order:
                continue

            def f(t, i=i, j=j):
                p = traj(t)
                x, y = p[..., 0] - x0, p[..., 1] - y0
                xi = i * Lx + x if i % 2 == 0 else (i + 1) * Lx - x
                yj = j * Ly + y if j % 2 == 0 else (j + 1) * Ly - y
                return np.stack([xi + x0, yj + y0], axis=-1)
            out.append((abs(i) + abs(j), f))
    return out


def _frac_delay(s, pos):
    """s evaluated at fractional sample positions pos (windowed sinc)."""
    k0 = np.floor(pos).astype(np.int64)
    fr = pos - k0
    out = np.zeros(len(pos))
    n = len(s)
    for k in range(-_TAPS + 1, _TAPS + 1):
        idx = k0 + k
        x = fr - k
        w = np.sinc(x) * (0.5 + 0.5 * np.cos(np.pi * x / _TAPS))
        valid = (idx >= 0) & (idx < n)
        out[valid] += w[valid] * s[idx[valid]]
    return out


def mic_world(cfg):
    th = math.radians(cfg["heading_deg"])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return np.asarray(cfg["pos"], float) + np.asarray(cfg["mics"], float) @ R.T


def render_node(cfg, traj, secs, sig, fs=config.FS, c=config.C, snr_db=20.0, noise_rms=8.0,
                reverb_order=1, beta=0.5, offsets=(0, 0, 0), gains=(1, 1, 1), t0=0.0, rng=None,
                room=None, height=0.0):
    """3-channel int16-valued audio a node records; sample n is captured at time t0 + n/fs.
    height = how far the source is above (or below) the plane of the microphones, in metres."""
    rng = rng or np.random.default_rng(0)
    room = room or config.ROOM
    n = int(secs * fs)
    t = t0 + np.arange(n) / fs
    M = mic_world(cfg)
    amp = noise_rms * 10 ** (snr_db / 20.0)              # source rms at 1 m
    pad = int(0.1 * fs)                                   # history so early samples have a past
    # sig is indexed by emission time: sig[k] emitted at time (k - pad)/fs (+ global origin 0)
    y = np.zeros((n, 3))
    for refl, f in _image_paths(traj, reverb_order, room):
        p = f(t)                                          # (n, 2)
        for k in range(3):
            r = np.sqrt(np.sum((p - M[k]) ** 2, axis=1) + height ** 2)
            pos = (t - r / c) * fs + pad - offsets[k]
            y[:, k] += gains[k] * amp * beta ** refl / np.maximum(r, 0.1) * _frac_delay(sig, pos)
    y += rng.standard_normal(y.shape) * noise_rms
    return np.clip(np.rint(y), -32768, 32767)


def emission_signal(kind, secs, fs=config.FS, rng=None, t_start=0.0):
    """Emitted signal covering times [-0.1 s, t_start + secs + 0.1 s] (index = (t + 0.1) * fs)."""
    rng = rng or np.random.default_rng(0)
    return source_signal(kind, int((t_start + secs + 0.3) * fs), fs, rng)


def array_center(cfg):
    return mic_world(cfg).mean(axis=0)


def true_bearing(cfg, p):
    """World bearing (deg) from the node's array centre (the ray origin used by fusion) to p."""
    p = np.asarray(p, float)
    d = p - array_center(cfg)
    return np.degrees(np.arctan2(d[..., 1], d[..., 0])) % 360.0
