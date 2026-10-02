#!/usr/bin/env python3
"""
2 nodes x 3 mics -> 2-D sound source position.   pip install numpy pyserial

  python locate.py node --name A --port COM5 --baud 1000000 --send 192.168.1.50:5005
  python locate.py node --name B --port COM7 --baud 460800  --send 192.168.1.50:5005
  python locate.py fuse --listen 5005

  # calibration (see notes): play a sound from a KNOWN local angle, then
  python locate.py node --name A --port COM5 --baud 1000000 --calib 90
  uv run locate.py node --name A --port /dev/cu.usbserial-110 --baud 1000000 --calib 90
  uv run locate.py node --name B --port /dev/cu.usbserial-110 --baud 2000000 --calib 90
  uv run locate.py node --name B --port /dev/cu.usbserial-10 --baud 1000000 --plot
  uv run locate.py node --name A --port /dev/cu.usbserial-110 --baud 1000000 --plot
"""
import argparse, json, math, socket, struct, time
import numpy as np
import serial
import matplotlib.pyplot as plt

C = 343.0            # speed of sound (m/s)
PERIOD = 8.0         # s; both nodes start recording at the same wall-clock slot (PCs need NTP)
FRAME_S = 0.25       # analysis frame length
FMIN, FMAX = 300.0, 3500.0   # band used for GCC-PHAT
MIN_RMS = 120.0       # ignore frames quieter than this (int16 units)
PAIRS = [(0, 1), (0, 2), (1, 2)]

# ------------------------- EDIT THIS: your geometry -------------------------
# World frame: metres, x/y plane, angles CCW from +x.
# 'mics' = positions in the node's own frame; channel order = Mic1, Mic2, Mic3.
# 'heading_deg' = rotation of the node's local x-axis relative to world x-axis.
# 'cal' = per-channel sample offsets from --calib (leave 0 at first).
NODES = {
    "A": dict(pos=(0.0, 0.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, 0.063)], cal=[0, -1, 1]),
    "B": dict(pos=(-2.1, 2.1), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, -0.063)], cal=[0, -1, 1]),
}
# -----------------------------------------------------------------------------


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


# ------------------------------- DSP -----------------------------------------
def gcc_phat(a, b, fs, max_tau, interp=16):
    """Returns tau = t_a - t_b (s): positive if the sound reaches a AFTER b."""
    a, b = a - a.mean(), b - b.mean()
    n = 2 * len(a)
    R = np.fft.rfft(a, n) * np.conj(np.fft.rfft(b, n))
    R /= np.abs(R) + 1e-9
    R[(np.fft.rfftfreq(n, 1 / fs) < FMIN) | (np.fft.rfftfreq(n, 1 / fs) > FMAX)] = 0
    cc = np.fft.irfft(R, n * interp)              # zero-padded -> sub-sample resolution
    ms = min(int(math.ceil(interp * fs * max_tau)) + interp, len(cc) // 2 - 1)
    cc = np.concatenate((cc[-ms:], cc[:ms + 1]))
    return (int(np.argmax(cc)) - ms) / (fs * interp)


def good_frames(x, fs):
    fl = int(FRAME_S * fs)
    fr = [x[i * fl:(i + 1) * fl] for i in range(len(x) // fl)]
    rms = np.array([np.sqrt(np.mean(f ** 2)) for f in fr])
    keep = rms > max(MIN_RMS, 0.5 * rms.max())
    return [f for f, k in zip(fr, keep) if k], rms[keep]


def estimate(x, fs, cfg):
    """Far-field plane-wave DOA from 3 TDOAs. Returns (local_bearing_deg, spread_deg, n_frames)."""
    P = np.array(cfg["mics"])
    x = x.copy()
    for k, s in enumerate(cfg["cal"]):
        x[:, k] = np.roll(x[:, k], -int(s))
    frames, w = good_frames(x, fs)
    angs, ws = [], []
    for f, wi in zip(frames, w):
        A, b = [], []
        for i, j in PAIRS:
            d = P[i] - P[j]
            tau = gcc_phat(f[:, i], f[:, j], fs, np.linalg.norm(d) / C)
            A.append(d)
            b.append(-C * tau)                    # u . (p_i - p_j) = -c * tau_ij
        u = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)[0]
        if 0.5 < np.linalg.norm(u) < 1.3:         # reject inconsistent frames
            angs.append(math.atan2(u[1], u[0]))
            ws.append(wi)
    if not angs:
        return None
    z = np.sum(np.array(ws) * np.exp(1j * np.array(angs)))
    R = abs(z) / sum(ws)
    spread = math.degrees(math.sqrt(max(0.0, -2 * math.log(max(R, 1e-6)))))
    return math.degrees(np.angle(z)), spread, len(angs)


def calibrate(x, fs, cfg, angle_deg):
    """Source at known local angle -> per-channel sample offsets (run with cal = 0)."""
    P = np.array(cfg["mics"])
    u = np.array([math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))])
    frames, _ = good_frames(x, fs)
    off = [0]
    for k in (1, 2):
        d = P[0] - P[k]
        pred = -(u @ d) / C
        meas = np.median([gcc_phat(f[:, 0], f[:, k], fs, np.linalg.norm(d) / C + 8 / fs)
                          for f in frames])
        off.append(int(round(-(meas - pred) * fs)))
    print(f'  set NODES["{cfg.get("name","?")}"]["cal"] = {off}')


# ------------------------------ node mode ------------------------------------
def run_node(a):
    cfg = dict(NODES[a.name], name=a.name)
    ser = serial.Serial(a.port, a.baud, timeout=3)
    time.sleep(2)                                 # ESP32 resets when port opens
    sock = dest = None
    if a.send:
        h, p = a.send.split(":")
        dest, sock = (h, int(p)), socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    while True:
        slot = 0
        if a.calib is None:
            nxt = (math.floor(time.time() / PERIOD) + 1) * PERIOD
            time.sleep(max(0, nxt - time.time()))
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
        if a.calib is not None:
            calibrate(x, fs, cfg, a.calib)
            return
        r = estimate(x, fs, cfg)
        if r is None:
            print(f"[{a.name}] slot {slot}: no usable sound")
            continue
        local, spread, n = r
        world = (local + cfg["heading_deg"]) % 360
        print(f"[{a.name}] slot {slot}: bearing {world:6.1f} deg  (spread {spread:4.1f}, {n} frames)")
        if sock:
            msg = dict(node=a.name, slot=slot, bearing=world, spread=spread, n=n)
            sock.sendto(json.dumps(msg).encode(), dest)


# ------------------------------ fuse mode ------------------------------------
def intersect(pA, aA, pB, aB):
    dA = np.array([math.cos(math.radians(aA)), math.sin(math.radians(aA))])
    dB = np.array([math.cos(math.radians(aB)), math.sin(math.radians(aB))])
    M = np.column_stack((dA, -dB))
    if abs(np.linalg.det(M)) < 0.05:              # rays nearly parallel
        return None
    s, t = np.linalg.solve(M, np.array(pB) - np.array(pA))
    if s < 0 or t < 0:                            # rays diverge
        return None
    return np.array(pA) + s * dA


def run_fuse(a):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", a.listen))
    pending = {}
    print("waiting for bearings from nodes A and B ...")
    while True:
        m = json.loads(sock.recvfrom(4096)[0])
        pending.setdefault(m["slot"], {})[m["node"]] = m
        for old in [s for s in pending if s < m["slot"] - 5]:
            del pending[old]
        d = pending[m["slot"]]
        if "A" in d and "B" in d:
            p = intersect(NODES["A"]["pos"], d["A"]["bearing"], NODES["B"]["pos"], d["B"]["bearing"])
            if p is None:
                print(f"slot {m['slot']}: bearings A={d['A']['bearing']:.0f} B={d['B']['bearing']:.0f} "
                      "do not intersect (parallel / noise)")
            else:
                print(f"slot {m['slot']}: SOURCE at x={p[0]:.2f} m, y={p[1]:.2f} m   "
                      f"(A={d['A']['bearing']:.0f} deg, B={d['B']['bearing']:.0f} deg)")
            del pending[m["slot"]]


if __name__ == "__main__":import argparse, json, math, socket, struct, time
import numpy as np
import serial
import matplotlib.pyplot as plt

C = 343.0            # speed of sound (m/s)
PERIOD = 8.0         # s; both nodes start recording at the same wall-clock slot (PCs need NTP)
FRAME_S = 0.25       # analysis frame length
FMIN, FMAX = 300.0, 3500.0   # band used for GCC-PHAT
MIN_RMS = 120.0       # ignore frames quieter than this (int16 units)
PAIRS = [(0, 1), (0, 2), (1, 2)]

# ------------------------- EDIT THIS: your geometry -------------------------
NODES = {
    "A": dict(pos=(0.0, 0.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, 0.063)], cal=[0, 0, -4]),
    "B": dict(pos=(-2.1, 2.1), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, -0.063)], cal=[0, -1, 1]),
}
# -----------------------------------------------------------------------------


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


# ------------------------------- DSP -----------------------------------------
def gcc_phat(a, b, fs, max_tau, interp=16):
    """Returns tau = t_a - t_b (s): positive if the sound reaches a AFTER b."""
    a, b = a - a.mean(), b - b.mean()
    n = 2 * len(a)
    R = np.fft.rfft(a, n) * np.conj(np.fft.rfft(b, n))
    R /= np.abs(R) + 1e-9
    R[(np.fft.rfftfreq(n, 1 / fs) < FMIN) | (np.fft.rfftfreq(n, 1 / fs) > FMAX)] = 0
    cc = np.fft.irfft(R, n * interp)              # zero-padded -> sub-sample resolution
    ms = min(int(math.ceil(interp * fs * max_tau)) + interp, len(cc) // 2 - 1)
    cc = np.concatenate((cc[-ms:], cc[:ms + 1]))
    return (int(np.argmax(cc)) - ms) / (fs * interp)


def good_frames(x, fs):
    fl = int(FRAME_S * fs)
    fr = [x[i * fl:(i + 1) * fl] for i in range(len(x) // fl)]
    rms = np.array([np.sqrt(np.mean(f ** 2)) for f in fr])
    keep = rms > max(MIN_RMS, 0.5 * rms.max())
    return [f for f, k in zip(fr, keep) if k], rms[keep]


def estimate(x, fs, cfg):
    """Far-field plane-wave DOA from 3 TDOAs. Returns (local_bearing_deg, spread_deg, n_frames)."""
    P = np.array(cfg["mics"])
    x = x.copy()
    for k, s in enumerate(cfg["cal"]):
        x[:, k] = np.roll(x[:, k], -int(s))
    frames, w = good_frames(x, fs)
    angs, ws = [], []
    for f, wi in zip(frames, w):
        A, b = [], []
        for i, j in PAIRS:
            d = P[i] - P[j]
            tau = gcc_phat(f[:, i], f[:, j], fs, np.linalg.norm(d) / C)
            A.append(d)
            b.append(-C * tau)                    # u . (p_i - p_j) = -c * tau_ij
        u = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)[0]
        if 0.5 < np.linalg.norm(u) < 1.3:         # reject inconsistent frames
            angs.append(math.atan2(u[1], u[0]))
            ws.append(wi)
    if not angs:
        return None
    z = np.sum(np.array(ws) * np.exp(1j * np.array(angs)))
    R = abs(z) / sum(ws)
    spread = math.degrees(math.sqrt(max(0.0, -2 * math.log(max(R, 1e-6)))))
    return math.degrees(np.angle(z)), spread, len(angs)


def calibrate(x, fs, cfg, angle_deg):
    """Source at known local angle -> per-channel sample offsets (run with cal = 0)."""
    P = np.array(cfg["mics"])
    u = np.array([math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))])
    frames, _ = good_frames(x, fs)
    off = [0]
    for k in (1, 2):
        d = P[0] - P[k]
        pred = -(u @ d) / C
        meas = np.median([gcc_phat(f[:, 0], f[:, k], fs, np.linalg.norm(d) / C + 8 / fs)
                          for f in frames])
        off.append(int(round(-(meas - pred) * fs)))
    print(f'  set NODES["{cfg.get("name","?")}"]["cal"] = {off}')


# ------------------------------ node mode ------------------------------------
def run_node(a):
    cfg = dict(NODES[a.name], name=a.name)
    ser = serial.Serial(a.port, a.baud, timeout=3)
    time.sleep(2)                                 # ESP32 resets when port opens
    sock = dest = None
    if a.send:
        h, p = a.send.split(":")
        dest, sock = (h, int(p)), socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    # Initialize live plot if --plot flag is active
    if a.plot:
        plt.ion()
        fig, ax = plt.subplots(figsize=(6, 6))

    while True:
        slot = 0
        if a.calib is None:
            nxt = (math.floor(time.time() / PERIOD) + 1) * PERIOD
            time.sleep(max(0, nxt - time.time()))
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
        if a.calib is not None:
            calibrate(x, fs, cfg, a.calib)
            return
        r = estimate(x, fs, cfg)
        if r is None:
            print(f"[{a.name}] slot {slot}: no usable sound")
            continue
        local, spread, n = r
        world = (local + cfg["heading_deg"]) % 360
        print(f"[{a.name}] slot {slot}: bearing {world:6.1f} deg  (spread {spread:4.1f}, {n} frames)")
        
        # Render dynamic direction vector plot
        if a.plot:
            ax.clear()

            # Plot Microphones
            mics = np.array(cfg["mics"])
            ax.scatter(mics[:, 0], mics[:, 1], color='red', s=60, label='Mics', zorder=3)
            for idx, (mx, my) in enumerate(mics):
                ax.annotate(f"M{idx+1}", (mx, my), textcoords="offset points", xytext=(6, 6), ha='left')

            # Direction Vector (Length = 0.4 meters)
            rad = math.radians(local)
            vec_len = 0.4
            dx = vec_len * math.cos(rad)
            dy = vec_len * math.sin(rad)

            ax.quiver(0, 0, dx, dy, angles='xy', scale_units='xy', scale=1, color='blue', width=0.012, label=f'Angle: {local:.1f}°')

            # Formatting
            ax.set_xlim(-0.3, 0.5)
            ax.set_ylim(-0.3, 0.5)
            ax.set_aspect('equal')
            ax.grid(True, linestyle='--', alpha=0.6)
            ax.legend(loc='upper left')
            ax.set_title(f"Node {a.name} Direction Vector | Slot {slot}\nBearing: {local:.1f}° (Spread: {spread:.1f}°)")
            ax.set_xlabel("X Axis (m)")
            ax.set_ylabel("Y Axis (m)")

            plt.draw()
            plt.pause(0.01)

        if sock:
            msg = dict(node=a.name, slot=slot, bearing=world, spread=spread, n=n)
            sock.sendto(json.dumps(msg).encode(), dest)


# ------------------------------ fuse mode ------------------------------------
def intersect(pA, aA, pB, aB):
    dA = np.array([math.cos(math.radians(aA)), math.sin(math.radians(aA))])
    dB = np.array([math.cos(math.radians(aB)), math.sin(math.radians(aB))])
    M = np.column_stack((dA, -dB))
    if abs(np.linalg.det(M)) < 0.05:              # rays nearly parallel
        return None
    s, t = np.linalg.solve(M, np.array(pB) - np.array(pA))
    if s < 0 or t < 0:                            # rays diverge
        return None
    return np.array(pA) + s * dA


def run_fuse(a):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", a.listen))
    pending = {}
    print("waiting for bearings from nodes A and B ...")
    while True:
        m = json.loads(sock.recvfrom(4096)[0])
        pending.setdefault(m["slot"], {})[m["node"]] = m
        for old in [s for s in pending if s < m["slot"] - 5]:
            del pending[old]
        d = pending[m["slot"]]
        if "A" in d and "B" in d:
            p = intersect(NODES["A"]["pos"], d["A"]["bearing"], NODES["B"]["pos"], d["B"]["bearing"])
            if p is None:
                print(f"slot {m['slot']}: bearings A={d['A']['bearing']:.0f} B={d['B']['bearing']:.0f} "
                      "do not intersect (parallel / noise)")
            else:
                print(f"slot {m['slot']}: SOURCE at x={p[0]:.2f} m, y={p[1]:.2f} m   "
                      f"(A={d['A']['bearing']:.0f} deg, B={d['B']['bearing']:.0f} deg)")
            del pending[m["slot"]]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="mode", required=True)
    n = sub.add_parser("node")
    n.add_argument("--name", choices=NODES, required=True)
    n.add_argument("--port", required=True)
    n.add_argument("--baud", type=int, required=True)
    n.add_argument("--send", help="host:port of the fuse process")
    n.add_argument("--calib", type=float, help="known source angle (node-local, deg)")
    n.add_argument("--plot", action="store_true", help="Display live direction vector graph")
    f = sub.add_parser("fuse")
    f.add_argument("--listen", type=int, default=5005)
    args = ap.parse_args()
    run_node(args) if args.mode == "node" else run_fuse(args)