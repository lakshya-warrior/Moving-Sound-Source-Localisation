#!/usr/bin/env python3
"""
N nodes x 3 mics -> 2-D sound source position.
(uv run reads the header above and installs the packages automatically)

NODE  (one per ESP32; every flag below can be combined with --plot)
  uv run locate.py node --name A --port /dev/cu.usbserial-110 --baud 1000000 --send 10.0.0.5:5005
  uv run locate.py node --name A --port /dev/cu.usbserial-110 --plot   
  uv run locate.py node --name C --port /dev/cu.usbserial-110 --plot               # live 4-panel view
  uv run locate.py node --name A --port COM5 --plot --diag           # + print diagnostics
  uv run locate.py node --name A --port /dev/cu.usbserial-110 --calib 90 --plot --diag  # calibration + wiring test
  uv run locate.py node --name A --port /dev/cu.usbserial-110 --save rec              # save WAVs of every recording
  uv run locate.py node --name A --replay rec_A_123_all.wav --plot --diag  # re-analyse, no hardware

  --save rec writes, per recording (raw, before calibration, 16-bit):
     rec_A_<slot>_all.wav    3-channel WAV (ch1=Mic1, ch2=Mic2, ch3=Mic3)  <- use this with --replay
     rec_A_<slot>_mic1.wav   mono WAV of Mic1
     rec_A_<slot>_mic2.wav   mono WAV of Mic2
     rec_A_<slot>_mic3.wav   mono WAV of Mic3

FUSE  (any number of nodes)
  uv run locate.py fuse --listen 5005 --nodes A,B --plot
  uv run locate.py fuse --listen 5005 --nodes A,B,C --plot --trail 20

  uv run locate.py node --name A --port /dev/cu.usbserial-110 --baud 1000000 --send 172.22.104.58:5005 --plot

SIM   (no hardware: checks geometry / accuracy)
  uv run locate.py sim --src 1.0,1.5 --nodes A,B --plot
  uv run locate.py sim --src 1.0,1.5 --offset 0,-1,-1 --snr 15
"""
import argparse, itertools, json, math, socket, struct, sys, time, wave
import numpy as np

C = 343.0            # speed of sound (m/s)
PERIOD = 8.0         # s; all nodes start recording at the same wall-clock slot (PCs need NTP)
FRAME_S = 0.25       # analysis frame length
FMIN, FMAX = 300.0, 3500.0   # band used for GCC-PHAT
MIN_RMS = 120.0      # ignore frames quieter than this (int16 units)
PAIRS = [(0, 1), (0, 2), (1, 2)]

# ------------------------- EDIT THIS: your geometry -------------------------
NODES = {
    "A": dict(pos=(0.0, 0.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.14, 0.00), (0.14, -0.054)], cal=[0, 0, 0]),
    "B": dict(pos=(-1.80, 3.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, -0.063)], cal=[0, 6, 5]),
    "C": dict(pos=(1.2, 3.00), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, -0.063)], cal=[0, -1, 0]),
}
# -----------------------------------------------------------------------------
COLORS = ["tab:red", "tab:blue", "tab:orange", "tab:purple", "tab:brown", "tab:cyan"]

plt = None
def init_plt():
    global plt
    import matplotlib.pyplot as _plt
    plt = _plt
    plt.ion()

def show_blocking():
    plt.ioff()
    plt.show()

def unit(deg):
    r = math.radians(deg)
    return np.array([math.cos(r), math.sin(r)])

def angdiff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


# ---------------------------- serial recording -------------------------------
def read_exact(ser, n):
    buf = bytearray()
    while len(buf) < n:
        c = ser.read(n - len(buf))
        if not c:
            raise TimeoutError("serial timeout")
        buf += c
    return bytes(buf)

END_MAGIC = b"\xca\xfe\xba\xbe"
def record(ser):
    ser.reset_input_buffer()
    ser.write(b"R")
    magic, win = b"\xde\xad\xbe\xef", bytearray()
    while True:
        b = ser.read(1)
        if not b:
            raise TimeoutError("no header")
        win += b
        if len(win) > 4:
            del win[0]
        if bytes(win) == magic:
            break
    n, fs, ch = struct.unpack("<IHB", read_exact(ser, 7))
    raw = read_exact(ser, n * ch * 2)
    tail = read_exact(ser, 8)
    lost = struct.unpack("<I", tail[4:])[0] if tail[:4] == END_MAGIC else 0
    x = np.frombuffer(raw, dtype="<i2").reshape(n, ch).astype(np.float64)
    return x, fs, lost


# ------------------------------- WAV I/O -------------------------------------
def _write_wav(path, data, fs):
    data = np.clip(np.rint(data), -32768, 32767).astype("<i2")
    if data.ndim == 1:
        data = data[:, None]
    with wave.open(path, "wb") as w:
        w.setnchannels(data.shape[1])
        w.setsampwidth(2)
        w.setframerate(int(fs))
        w.writeframes(data.tobytes())


def save_wav(base, x, fs):
    """x: (n, 3) int16-valued. Writes <base>_all.wav (3 ch) + <base>_mic1/2/3.wav (mono)."""
    files = [f"{base}_all.wav"]
    _write_wav(files[0], x, fs)
    for k in range(x.shape[1]):
        files.append(f"{base}_mic{k+1}.wav")
        _write_wav(files[-1], x[:, k], fs)
    return files


def load_wav(path):
    """Read the 3-channel WAV written by --save. Returns (x float64 (n,3), fs)."""
    with wave.open(path, "rb") as w:
        ch, sw, fs, n = w.getnchannels(), w.getsampwidth(), w.getframerate(), w.getnframes()
        raw = w.readframes(n)
    if sw != 2:
        sys.exit(f"{path}: need 16-bit WAV")
    if ch != 3:
        sys.exit(f"{path}: has {ch} channel(s); --replay needs the 3-channel *_all.wav file")
    return np.frombuffer(raw, dtype="<i2").reshape(-1, ch).astype(np.float64), fs


# ------------------------------- DSP -----------------------------------------
def gcc(a, b, fs, max_tau, interp=16):
    """GCC-PHAT curve. lags[s] = t_a - t_b (positive: sound reaches a AFTER b)."""
    a, b = a - a.mean(), b - b.mean()
    n = 2 * len(a)
    R = np.fft.rfft(a, n) * np.conj(np.fft.rfft(b, n))
    R /= np.abs(R) + 1e-9
    f = np.fft.rfftfreq(n, 1 / fs)
    R[(f < FMIN) | (f > FMAX)] = 0
    cc = np.fft.irfft(R, n * interp)              # zero-padded -> sub-sample resolution
    ms = min(int(math.ceil(interp * fs * max_tau)) + interp, len(cc) // 2 - 1)
    cc = np.concatenate((cc[-ms:], cc[:ms + 1]))
    lags = np.arange(-ms, ms + 1) / (fs * interp)
    return lags, cc

def gcc_phat(a, b, fs, max_tau, interp=16):
    lags, cc = gcc(a, b, fs, max_tau, interp)
    return lags[int(np.argmax(cc))]

def apply_cal(x, cal):
    y = x.copy()
    for k, s in enumerate(cal):
        y[:, k] = np.roll(y[:, k], -int(s))
    return y

def good_frames(x, fs):
    """-> (loud frames, their rms, rms of every frame)"""
    fl = int(FRAME_S * fs)
    nfr = len(x) // fl
    if nfr == 0:
        return [], np.array([]), np.array([])
    fr = [x[i * fl:(i + 1) * fl] for i in range(nfr)]
    rms = np.array([np.sqrt(np.mean((f - f.mean(axis=0)) ** 2)) for f in fr])
    keep = rms > max(MIN_RMS, 0.5 * rms.max())
    return [f for f, k in zip(fr, keep) if k], rms[keep], rms


def estimate(x, fs, cfg, mics=None, cal=None):
    """Far-field plane-wave DOA from 3 TDOAs per frame. Returns dict or None.
    mics/cal override cfg (used by the wiring test)."""
    P = np.array(cfg["mics"] if mics is None else mics)
    x = apply_cal(x, cfg["cal"] if cal is None else cal)
    frames, w, rms_all = good_frames(x, fs)
    angs, ws, taus, resid, rej = [], [], [], [], 0
    for f, wi in zip(frames, w):
        A, b, tt = [], [], []
        for i, j in PAIRS:
            d = P[i] - P[j]
            tau = gcc_phat(f[:, i], f[:, j], fs, np.linalg.norm(d) / C)
            A.append(d)
            b.append(-C * tau)                    # u . (p_i - p_j) = -c * tau_ij
            tt.append(tau)
        A, b = np.array(A), np.array(b)
        u = np.linalg.lstsq(A, b, rcond=None)[0]
        if 0.5 < np.linalg.norm(u) < 1.3:         # reject inconsistent frames
            angs.append(math.atan2(u[1], u[0]))
            ws.append(wi)
            taus.append(tt)
            resid.append(np.linalg.norm(A @ u - b) / C * fs)   # fit error in samples
        else:
            rej += 1
    if not angs:
        return None
    angs, ws = np.array(angs), np.array(ws)
    z = np.sum(ws * np.exp(1j * angs))
    R = abs(z) / ws.sum()
    spread = math.degrees(math.sqrt(max(0.0, -2 * math.log(max(R, 1e-6)))))
    return dict(bearing=math.degrees(np.angle(z)), spread=spread, n=len(angs),
                nframes=len(frames), rejected=rej, angs=angs, ws=ws,
                taus=np.array(taus), resid=np.array(resid))


def calibrate(x, fs, cfg, angle_deg):
    """Source at known local angle -> per-channel sample offsets (uses raw data, cal ignored)."""
    P = np.array(cfg["mics"])
    u = unit(angle_deg)
    frames, _, _ = good_frames(x, fs)
    if not frames:
        print("  calib: no loud frames (too quiet? lower MIN_RMS / play louder)")
        return None
    off = [0]
    print(f"  calib: known source angle {angle_deg:.1f} deg (node-local)")
    for k in (1, 2):
        d = P[0] - P[k]
        pred = -(u @ d) / C
        vals = np.array([gcc_phat(f[:, 0], f[:, k], fs, np.linalg.norm(d) / C + 8 / fs)
                         for f in frames]) * fs
        meas = float(np.median(vals))
        off.append(int(round(-(meas - pred * fs))))
        print(f"    ch0-ch{k}: predicted {pred*fs:+6.2f} smp, measured {meas:+6.2f} smp "
              f"(jitter {np.std(vals):.2f})  -> offset {off[-1]:+d}")
    print(f'  set NODES["{cfg.get("name","?")}"]["cal"] = {off}')
    return off


# ------------------------------ diagnostics ----------------------------------
def diagnose(x, fs, cfg, est, known=None):
    P = np.array(cfg["mics"])
    frames, _, rms_all = good_frames(x, fs)
    loud = rms_all.max() if len(rms_all) else 0
    print(f"  [diag] loud frames {len(frames)}/{len(rms_all)}   loudest frame rms {loud:.0f}  (MIN_RMS {MIN_RMS:.0f})")
    rms = x.std(axis=0)
    for k in range(x.shape[1]):
        c = x[:, k]
        clip = 100 * np.mean(np.abs(c) >= 32767)
        flags = []
        if rms[k] < 5:
            flags.append("<- DEAD? check SD/VDD/GND/L-R pin")
        if clip > 0.1:
            flags.append(f"<- clipping {clip:.1f}% (raise GAIN_SHIFT)")
        print(f"  [diag] ch{k} (Mic{k+1}): rms {rms[k]:7.1f}  dc {c.mean():8.1f}  peak {np.abs(c).max():6.0f} {' '.join(flags)}")
    if rms.min() > 0 and rms.max() / rms.min() > 4:
        print("  [diag] WARNING: mic levels differ by >4x (blocked hole / bad solder / one mic far from source)")
    for i, j in PAIRS:
        if np.array_equal(x[:, i], x[:, j]):
            print(f"  [diag] WARNING: ch{i} and ch{j} are IDENTICAL (same data line wired twice?)")
    dmax = max(np.linalg.norm(P[i] - P[j]) for i, j in PAIRS)
    print(f"  [diag] spatial aliasing above ~{C / (2 * dmax):.0f} Hz: use claps/speech/noise, NOT a pure tone")
    if est is None:
        print("  [diag] no bearing: too quiet, or every frame rejected (inconsistent delays -> geometry/cal/channel order)")
        return
    print(f"  [diag] frames used {est['n']}/{est['nframes']} (rejected {est['rejected']}), "
          f"spread {est['spread']:.1f} deg, mean fit residual {est['resid'].mean():.2f} smp")
    for idx, (i, j) in enumerate(PAIRS):
        d = np.linalg.norm(P[i] - P[j])
        mx = d / C * fs
        t = est["taus"][:, idx] * fs
        mad = np.median(np.abs(t - np.median(t)))
        over = 100 * np.mean(np.abs(t) > mx)
        hint = ""
        if over > 30:
            hint = "<- delays beyond physical limit: cal offset / mic spacing / channel order wrong"
        elif mad > 0.7:
            hint = "<- jittery: reverb, tonal or too-quiet sound"
        print(f"  [diag] M{i+1}-M{j+1}: baseline {d*100:5.1f} cm, limit ±{mx:4.2f} smp | "
              f"median {np.median(t):+5.2f}, MAD {mad:4.2f} | beyond limit {over:3.0f}% {hint}")
    if est["resid"].mean() > 0.8:
        print("  [diag] WARNING: the 3 delays disagree with each other -> run --calib N --diag (wiring test)")
    if est["spread"] > 25:
        print("  [diag] WARNING: bearing scatters between frames -> sound too weak/tonal/echoey, or geometry/cal wrong")
    if known is not None:
        print(f"  [diag] known {known:.1f} deg, measured {est['bearing']:.1f} deg, error {angdiff(est['bearing'], known):+.1f} deg")


def permutation_search(x, fs, cfg, known, cal):
    """Try every channel->mic assignment (and mirrored y); the right one points at the known angle."""
    P0 = [tuple(p) for p in cfg["mics"]]
    rows = []
    for perm in itertools.permutations(range(3)):
        for mirror in (False, True):
            mics = [(P0[perm[k]][0], -P0[perm[k]][1] if mirror else P0[perm[k]][1]) for k in range(3)]
            est = estimate(x, fs, cfg, mics=mics, cal=cal)
            if est is None:
                continue
            rows.append((abs(angdiff(est["bearing"], known)), perm, mirror,
                         est["bearing"], est["spread"], est["resid"].mean()))
    rows.sort(key=lambda r: r[0])
    print(f"  [wiring] hypotheses ranked by error to known {known:.0f} deg (cal={list(cal)}):")
    for err, perm, mirror, brg, sp, rs in rows[:6]:
        tag = "  <- CURRENT CONFIG" if (perm == (0, 1, 2) and not mirror) else ""
        print(f"    ch0,ch1,ch2 = M{perm[0]+1},M{perm[1]+1},M{perm[2]+1}  mirrored-y={str(mirror):5s} "
              f"bearing {brg:7.1f}  err {err:5.1f}  spread {sp:4.1f}  fit {rs:4.2f}{tag}")
    if rows:
        best = rows[0]
        cur = next((r for r in rows if r[1] == (0, 1, 2) and not r[2]), None)
        if cur is not None and best is not cur and best[0] < 0.5 * cur[0]:
            print(f"  [wiring] LIKELY WRONG MAPPING: channels behave like "
                  f"ch0,ch1,ch2 = M{best[1][0]+1},M{best[1][1]+1},M{best[1][2]+1}"
                  f"{' with y mirrored' if best[2] else ''}. Fix the 'mics' list order in NODES "
                  f"(or the L/R pins), then re-run --calib. Ignore the cal values printed above until then.")
        elif cur is not None:
            print("  [wiring] current mapping is the best fit (no channel/mirror problem found)")


# --------------------------------- plots -------------------------------------
def pair_curves(x, fs, P, extra=0.0):
    frames, _, _ = good_frames(x, fs)
    if not frames:
        frames = [x[: int(FRAME_S * fs)]] if len(x) >= int(FRAME_S * fs) else [x]
    out = []
    for i, j in PAIRS:
        d = np.linalg.norm(P[i] - P[j])
        acc = None
        for f in frames:
            lags, cc = gcc(f[:, i], f[:, j], fs, d / C + extra)
            acc = cc if acc is None else acc + cc
        acc = acc / (np.abs(acc).max() + 1e-12)
        out.append((lags * fs, acc, d / C * fs))
    return out


class NodeView:
    """4 panels: geometry+arrow | polar histogram of per-frame bearings | GCC-PHAT per pair | levels."""
    def __init__(self, name):
        self.name = name
        self._new()

    def _new(self):
        self.fig = plt.figure(figsize=(11, 8))
        try:
            self.fig.canvas.manager.set_window_title(f"Node {self.name}")
        except Exception:
            pass

    def draw(self, x, fs, cfg, est, known=None, extra=0.0, title=""):
        if not plt.fignum_exists(self.fig.number):
            self._new()
        fig = self.fig
        fig.clf()
        P = np.array(cfg["mics"])
        gs = fig.add_gridspec(2, 2)

        ax = fig.add_subplot(gs[0, 0])
        ax.scatter(P[:, 0], P[:, 1], c="k", s=50, zorder=3)
        for k, (px, py) in enumerate(P):
            ax.annotate(f"M{k+1}", (px, py), xytext=(6, 6), textcoords="offset points")
        c = P.mean(axis=0)
        L = max(0.15, 3 * float(np.ptp(P, axis=0).max()))
        if est is not None:
            ax.annotate("", xy=c + L * unit(est["bearing"]), xytext=c,
                        arrowprops=dict(arrowstyle="-|>", color="tab:blue", lw=2))
        if known is not None:
            ax.annotate("", xy=c + L * unit(known), xytext=c,
                        arrowprops=dict(arrowstyle="-|>", color="tab:green", lw=2, ls="--"))
        ax.set_xlim(c[0] - 1.2 * L, c[0] + 1.2 * L)
        ax.set_ylim(c[1] - 1.2 * L, c[1] + 1.2 * L)
        ax.set_aspect("equal")
        ax.grid(True, ls="--", alpha=0.5)
        ax.set_xlabel("x (m, node frame)")
        ax.set_ylabel("y (m)")
        ax.set_title("blue = estimated" + (", green = known" if known is not None else ""))

        ap = fig.add_subplot(gs[0, 1], projection="polar")
        if est is not None:
            h, edges = np.histogram(est["angs"], bins=36, range=(-math.pi, math.pi), weights=est["ws"])
            ap.bar(edges[:-1] + math.pi / 36, h, width=2 * math.pi / 36, alpha=0.6)
            top = max(h.max(), 1e-9) * 1.05
            b = math.radians(est["bearing"])
            ap.plot([b, b], [0, top], color="tab:blue", lw=2)
            if known is not None:
                k = math.radians(known)
                ap.plot([k, k], [0, top], color="tab:green", lw=2, ls="--")
        ap.set_title("per-frame bearings\n(narrow = consistent)")

        ac = fig.add_subplot(gs[1, 0])
        pcols = ["tab:red", "tab:purple", "tab:orange"]
        for idx, ((i, j), (lags, cc, mx)) in enumerate(zip(PAIRS, pair_curves(x, fs, P, extra))):
            off = idx * 1.3
            ac.plot(lags, cc + off, color=pcols[idx], label=f"M{i+1}-M{j+1}")
            ac.fill_betweenx([off, off + 1.05], -mx, mx, color="gray", alpha=0.15)
            if est is not None:
                p = -(unit(est["bearing"]) @ (P[i] - P[j])) / C * fs
                ac.vlines(p, off, off + 1.05, colors="k", linestyles="--")
            if known is not None:
                p = -(unit(known) @ (P[i] - P[j])) / C * fs
                ac.vlines(p, off, off + 1.05, colors="tab:green", linestyles=":", lw=2)
        ac.set_xlabel("delay (samples)   gray = physical limit, black -- = estimate"
                      + (", green : = known" if known is not None else ""))
        ac.set_yticks([])
        ac.legend(loc="upper right", fontsize=8)
        ac.set_title("GCC-PHAT (peak should sit on the dashed line)")

        al = fig.add_subplot(gs[1, 1])
        fl = int(0.05 * fs)
        m = len(x) // fl
        if m > 0:
            env = np.sqrt((x[: m * fl].reshape(m, fl, -1) ** 2).mean(axis=1))
            t = np.arange(m) * 0.05
            for k in range(env.shape[1]):
                al.plot(t, env[:, k], label=f"Mic{k+1}")
            al.axhline(MIN_RMS, color="k", ls=":", lw=1)
        al.set_xlabel("time (s)   dotted = MIN_RMS")
        al.set_ylabel("rms")
        al.legend(fontsize=8)
        al.set_title("levels (all 3 should rise together)")

        fig.suptitle(title or f"Node {self.name}")
        fig.tight_layout()
        fig.canvas.draw_idle()
        plt.pause(0.01)


class FusePlot:
    """Room map: all nodes, bearing rays with uncertainty wedges, fused source and trail."""
    def __init__(self, names, trail):
        self.names, self.trail_n, self.trail = names, trail, []
        self._new()

    def _new(self):
        self.fig, self.ax = plt.subplots(figsize=(7.5, 7.5))
        try:
            self.fig.canvas.manager.set_window_title("Fused map")
        except Exception:
            pass

    def draw(self, slot, obs, res, truth=None):
        if not plt.fignum_exists(self.fig.number):
            self._new()
        ax = self.ax
        ax.clear()
        got = {o[0]: o for o in obs}
        pts = [np.array(NODES[n]["pos"]) for n in self.names]
        if res is not None:
            pts.append(res["pt"])
        pts += self.trail
        if truth is not None:
            pts.append(np.array(truth))
        pts = np.array(pts)
        lo, hi = pts.min(axis=0) - 0.8, pts.max(axis=0) + 0.8
        span = max(hi - lo)
        cen = (lo + hi) / 2
        span = max(span, 2.0)
        ax.set_xlim(cen[0] - span / 2, cen[0] + span / 2)
        ax.set_ylim(cen[1] - span / 2, cen[1] + span / 2)
        L = 2 * span
        for idx, n in enumerate(self.names):
            col = COLORS[idx % len(COLORS)]
            p = np.array(NODES[n]["pos"])
            th = math.radians(NODES[n]["heading_deg"])
            Rm = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
            mw = p + np.array(NODES[n]["mics"]) @ Rm.T
            ax.scatter(mw[:, 0], mw[:, 1], s=8, color=col, zorder=4)
            if n in got:
                _, _, brg, sp = got[n]
                ax.plot(*p, "s", color=col, ms=10, zorder=5)
                ax.plot([p[0], p[0] + L * math.cos(math.radians(brg))],
                        [p[1], p[1] + L * math.sin(math.radians(brg))], "--", color=col, alpha=0.8)
                w = [p, p + L * unit(brg - sp), p + L * unit(brg + sp)]
                ax.fill([q[0] for q in w], [q[1] for q in w], color=col, alpha=0.12)
                ax.annotate(f"{n} {brg:.0f}°±{sp:.0f}", p, xytext=(8, 8), textcoords="offset points", color=col)
            else:
                ax.plot(*p, "s", color="lightgray", ms=10, zorder=5)
                ax.annotate(f"{n} (no data)", p, xytext=(8, 8), textcoords="offset points", color="gray")
        for q in self.trail:
            ax.plot(*q, "o", color="gray", alpha=0.35, ms=5)
        title = f"slot {slot}"
        if res is not None:
            self.trail = (self.trail + [res["pt"]])[-self.trail_n:]
            ax.plot(*res["pt"], "g*", ms=18, zorder=6)
            ax.annotate(f"({res['pt'][0]:.2f}, {res['pt'][1]:.2f}) m", res["pt"], xytext=(10, -14),
                        textcoords="offset points", color="green", fontweight="bold")
            title += f"   fit rms {res['rms']:.2f} m"
        else:
            title += "   no intersection"
        if truth is not None:
            ax.plot(*truth, "kx", ms=12, mew=2, zorder=6)
            title += "   (x = true)"
        ax.set_aspect("equal")
        ax.grid(True, ls="--", alpha=0.5)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_title(title)
        self.fig.canvas.draw_idle()
        plt.pause(0.01)


# ------------------------------ triangulation --------------------------------
def triangulate(obs):
    """obs = [(name, pos, world_bearing_deg, spread_deg), ...] (>=2).
    Weighted least-squares point closest to all rays."""
    if len(obs) < 2:
        return None
    ds = [unit(o[2]) for o in obs]
    if not any(abs(ds[i][0] * ds[j][1] - ds[i][1] * ds[j][0]) >= 0.05
               for i in range(len(ds)) for j in range(i + 1, len(ds))):
        return None                                # all rays (nearly) parallel
    A, b = np.zeros((2, 2)), np.zeros(2)
    for o, d in zip(obs, ds):
        w = 1.0 / max(o[3], 3.0) ** 2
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
        t, perp = float(d @ v), float(abs(d[0] * v[1] - d[1] * v[0]))
        per.append((o[0], perp))
        if t < 0:
            behind.append(o[0])
    return dict(pt=pt, per=per, behind=behind, rms=math.sqrt(np.mean([p[1] ** 2 for p in per])))


def report_fuse(slot, obs, res, truth=None):
    names = " ".join(f"{o[0]}={o[2]:.0f}°" for o in obs)
    if res is None:
        print(f"slot {slot}: bearings {names} do not intersect (parallel / noise)")
        return None
    if len(obs) == 2 and res["behind"]:
        print(f"slot {slot}: bearings {names}: rays diverge (source 'behind' {res['behind']}) -> ignored")
        return None
    s = f"slot {slot}: SOURCE x={res['pt'][0]:.2f} m, y={res['pt'][1]:.2f} m   ({names})"
    if len(obs) > 2:
        s += "   miss-distance " + " ".join(f"{n}:{p:.2f}m" for n, p in res["per"])
    if truth is not None:
        s += f"   error {np.linalg.norm(res['pt'] - np.array(truth)):.2f} m"
    print(s)
    if len(obs) > 2:
        worst = max(res["per"], key=lambda r: r[1])
        if worst[1] > 0.3 and worst[1] > 2 * np.median([p[1] for p in res["per"]]):
            print(f"          node {worst[0]} disagrees most ({worst[1]:.2f} m): check its calibration / geometry")
    if res["behind"]:
        print(f"          note: source is behind the ray of {res['behind']} (that node may be mirrored/rotated)")
    return res


# ------------------------------ node mode ------------------------------------
def wait_until(t, live):
    while True:
        dt = t - time.time()
        if dt <= 0:
            return
        if live:
            plt.pause(min(dt, 0.1))
        else:
            time.sleep(min(dt, 0.5))


def run_node(a):
    if not a.port and not a.replay:
        sys.exit("need --port (or --replay FILE)")
    cfg = dict(NODES[a.name], name=a.name)
    view = None
    if a.plot:
        init_plt()
        view = NodeView(a.name)
    ser = None
    if not a.replay:
        import serial
        ser = serial.Serial(a.port, a.baud, timeout=5)
        time.sleep(2)                             # ESP32 resets when port opens
    sock = dest = None
    if a.send:
        h, p = a.send.split(":")
        dest, sock = (h, int(p)), socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    while True:
        slot, lost = 0, 0
        if a.replay:
            x, fs = load_wav(a.replay)
        else:
            if a.calib is None:
                nxt = (math.floor(time.time() / PERIOD) + 1) * PERIOD
                wait_until(nxt, view is not None)
                slot = int(nxt / PERIOD)
            try:
                x, fs, lost = record(ser)
            except Exception as e:
                print("record failed:", e)
                continue
            if lost:
                print(f"[{a.name}] warning: {lost} chunk(s) lost")
                if lost > 3:
                    continue
            if a.save:
                base = f"{a.save}_{a.name}_{slot or int(time.time())}"
                files = save_wav(base, x, fs)
                print(f"  saved {', '.join(files)}")

        # ---------------- calibration (+ wiring test) ----------------
        if a.calib is not None:
            off = calibrate(x, fs, cfg, a.calib)
            zero = [0, 0, 0]
            if a.diag or a.plot:
                est0 = estimate(x, fs, cfg, cal=zero)
                if a.diag:
                    diagnose(x, fs, cfg, est0, known=a.calib)
                    permutation_search(x, fs, cfg, a.calib, zero)
                if view is not None:
                    view.draw(x, fs, cfg, est0, known=a.calib, extra=8 / fs,
                              title=f"Node {a.name} CALIBRATION (raw, cal=0)  suggested cal={off}")
                    show_blocking()
            return

        # ---------------- normal operation ----------------
        est = estimate(x, fs, cfg)
        if est is None:
            _, _, rms_all = good_frames(x, fs)
            loud = rms_all.max() if len(rms_all) else 0
            print(f"[{a.name}] slot {slot}: no usable sound (loudest frame rms {loud:.0f}, MIN_RMS {MIN_RMS:.0f})")
        else:
            local, spread, n = est["bearing"], est["spread"], est["n"]
            world = (local + cfg["heading_deg"]) % 360
            print(f"[{a.name}] slot {slot}: bearing {world:6.1f} deg  (spread {spread:4.1f}, {n} frames)")
            if sock:
                msg = dict(node=a.name, slot=slot, bearing=world, spread=spread, n=n, lost=lost)
                sock.sendto(json.dumps(msg).encode(), dest)
        if a.diag:
            diagnose(x, fs, cfg, est)
        if view is not None:
            ttl = (f"Node {a.name}  slot {slot}  bearing {est['bearing']:.1f}° (local)  spread {est['spread']:.1f}°"
                   if est else f"Node {a.name}  slot {slot}  no usable sound")
            view.draw(apply_cal(x, cfg["cal"]), fs, cfg, est, title=ttl)
        if a.replay:
            if view is not None:
                show_blocking()
            return


# ------------------------------ fuse mode ------------------------------------
def run_fuse(a):
    expected = [s.strip() for s in a.nodes.split(",")]
    for n in expected:
        if n not in NODES:
            sys.exit(f"unknown node {n}; NODES has {list(NODES)}")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", a.listen))
    sock.settimeout(0.25)
    view = None
    if a.plot:
        init_plt()
        view = FusePlot(expected, a.trail)
        view.draw("-", [], None)
    pending = {}
    print(f"waiting for bearings from nodes {expected} ...")
    while True:
        try:
            m = json.loads(sock.recvfrom(4096)[0])
            if m.get("node") in expected:
                e = pending.setdefault(m["slot"], dict(t0=time.time(), msgs={}))
                e["msgs"][m["node"]] = m
        except socket.timeout:
            pass
        except (ValueError, KeyError):
            continue
        now = time.time()
        for slot in sorted(pending):
            e = pending[slot]
            got = e["msgs"]
            if not (all(n in got for n in expected) or now - e["t0"] > a.wait):
                continue
            del pending[slot]
            obs = [(n, NODES[n]["pos"], got[n]["bearing"], got[n]["spread"]) for n in expected if n in got]
            missing = [n for n in expected if n not in got]
            if len(obs) < 2:
                print(f"slot {slot}: only {[o[0] for o in obs]} reported (missing {missing})")
                continue
            if missing:
                print(f"slot {slot}: (missing {missing}, using the rest)")
            res = report_fuse(slot, obs, res=triangulate(obs))
            if view is not None:
                view.draw(slot, obs, res)
        if view is not None:
            plt.pause(0.05)


# ------------------------------ simulator ------------------------------------
def mic_world(cfg):
    th = math.radians(cfg["heading_deg"])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return np.array(cfg["pos"]) + np.array(cfg["mics"]) @ R.T


def simulate(cfg, src, fs=16000, secs=2.0, snr_db=25.0, offset=(0, 0, 0), rng=None):
    """White-noise source at world position src; channel k delayed by `offset[k]` extra samples."""
    n = int(fs * secs)
    s = rng.standard_normal(n)
    dist = np.linalg.norm(mic_world(cfg) - np.array(src), axis=1)
    delay = dist / C * fs + np.array(offset, float)
    S, f = np.fft.rfft(s), np.fft.rfftfreq(n)
    x = np.stack([np.fft.irfft(S * np.exp(-2j * np.pi * f * d), n) for d in delay], axis=1)
    x *= 3000.0 / x[:, 0].std()
    x += rng.standard_normal(x.shape) * 3000.0 / 10 ** (snr_db / 20)
    return x


def run_sim(a):
    rng = np.random.default_rng(a.seed)
    src = np.array([float(v) for v in a.src.split(",")])
    names = [s.strip() for s in a.nodes.split(",")]
    obs = []
    for n in names:
        cfg = dict(NODES[n], name=n)
        off = [float(v) for v in a.offset.split(",")] if a.offset else cfg["cal"]
        x = simulate(cfg, src, snr_db=a.snr, offset=off, rng=rng)
        est = estimate(x, 16000, cfg)
        true = math.degrees(math.atan2(src[1] - cfg["pos"][1], src[0] - cfg["pos"][0])) % 360
        if est is None:
            print(f"[{n}] no estimate")
            continue
        world = (est["bearing"] + cfg["heading_deg"]) % 360
        print(f"[{n}] true bearing {true:6.1f}  estimated {world:6.1f}  error {angdiff(world, true):+5.1f} deg  "
              f"(spread {est['spread']:.1f})")
        obs.append((n, cfg["pos"], world, est["spread"]))
    res = report_fuse("sim", obs, triangulate(obs), truth=src)
    if a.plot:
        init_plt()
        FusePlot(names, 1).draw("sim", obs, res, truth=src)
        show_blocking()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="mode", required=True)

    n = sub.add_parser("node")
    n.add_argument("--name", choices=NODES, required=True)
    n.add_argument("--port")
    n.add_argument("--baud", type=int, default=1000000)
    n.add_argument("--send", help="host:port of the fuse process")
    n.add_argument("--calib", type=float, help="known source angle (node-local, deg)")
    n.add_argument("--plot", action="store_true", help="live 4-panel view (works with --send/--calib/--diag/--replay)")
    n.add_argument("--diag", action="store_true", help="print diagnostics (with --calib: wiring/channel-order test)")
    n.add_argument("--save", metavar="PREFIX",
                   help="save every raw recording as WAV: PREFIX_<node>_<slot>_all.wav (3 ch) + _mic1/_mic2/_mic3.wav")
    n.add_argument("--replay", metavar="FILE", help="analyse a saved *_all.wav (3 ch) instead of using the serial port")

    f = sub.add_parser("fuse")
    f.add_argument("--listen", type=int, default=5005)
    f.add_argument("--nodes", default="A,B", help="comma list of nodes to fuse, e.g. A,B,C")
    f.add_argument("--wait", type=float, default=3.0, help="s to wait for the other nodes of a slot")
    f.add_argument("--trail", type=int, default=15, help="past estimates kept on the map")
    f.add_argument("--plot", action="store_true", help="live room map with all rays")

    s = sub.add_parser("sim")
    s.add_argument("--src", default="1.0,1.5", help="true source x,y (m)")
    s.add_argument("--nodes", default="A,B")
    s.add_argument("--snr", type=float, default=25.0)
    s.add_argument("--offset", default=None,
                   help="extra per-channel delay in samples, same for all nodes (default: each node's own cal, "
                        "i.e. hardware offsets exactly match your calibration)")
    s.add_argument("--seed", type=int, default=1)
    s.add_argument("--plot", action="store_true")

    args = ap.parse_args()
    {"node": run_node, "fuse": run_fuse, "sim": run_sim}[args.mode](args)