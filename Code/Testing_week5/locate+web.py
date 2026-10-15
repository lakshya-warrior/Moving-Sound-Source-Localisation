#!/usr/bin/env python3
"""
N nodes x 3 mics -> 2-D sound source position (Web Dashboard Edition).

NODE  (one per ESP32)
  python locate+web.py node --name B --port /dev/cu.usbserial-110 --baud 1000000 --send 127.0.0.1:5005
  uv run locate+web.py node --name A --port /dev/cu.usbserial-110 --baud 1000000 --send 127.0.0.1:5005

FUSE  (Central web server)
  uv run locate+web.py fuse --listen 5005 --nodes A,B,C 
  -> Open http://127.0.0.1:5005 in your browser
"""
import argparse, itertools, json, math, struct, sys, time, wave, threading, os
import numpy as np

try:
    from flask import Flask, jsonify, request, send_file, send_from_directory
    import requests
except ImportError:
    sys.exit("Missing web libraries. Run: pip install flask requests numpy")

C = 343.0            # speed of sound (m/s)
PERIOD = 8.0         # s; all nodes start recording at the same wall-clock slot
FRAME_S = 0.25       # analysis frame length
FMIN, FMAX = 300.0, 3500.0   # band used for GCC-PHAT
MIN_RMS = 120.0      # ignore frames quieter than this
PAIRS = [(0, 1), (0, 2), (1, 2)]

# ------------------------- EDIT THIS: your geometry -------------------------
NODES = {
    "A": dict(pos=(0.0, 0.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.14, 0.00), (0.14, -0.054)], cal=[0, -1, -1]),
    "B": dict(pos=(-1.80, 3.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, -0.063)], cal=[0, -1, 0]),
    "C": dict(pos=(1.2, 3.00), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, -0.063)], cal=[0, -1, 0]),   
}
# -----------------------------------------------------------------------------

# Global state for the web server
app_state = {
    "expected": [],
    "nodes": {k: {"pos": v["pos"], "heading": v["heading_deg"], "mics": v["mics"], "age": None} for k, v in NODES.items()},
    "trail": [],
    "fused": None,
    "log": ["System initialized. Waiting for nodes..."],
    "period": PERIOD,
    "now": time.time()
}
node_details = {}
pending_slots = {}
state_lock = threading.Lock()

def log_event(msg):
    with state_lock:
        app_state["log"].append(f"[{time.strftime('%H:%M:%S')}] {msg}")
        if len(app_state["log"]) > 50:
            app_state["log"].pop(0)
    print(msg)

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
        if not c: raise TimeoutError("serial timeout")
        buf += c
    return bytes(buf)

END_MAGIC = b"\xca\xfe\xba\xbe"
def record(ser):
    ser.reset_input_buffer()
    ser.write(b"R")
    magic, win = b"\xde\xad\xbe\xef", bytearray()
    while True:
        b = ser.read(1)
        if not b: raise TimeoutError("no header")
        win += b
        if len(win) > 4: del win[0]
        if bytes(win) == magic: break
    n, fs, ch = struct.unpack("<IHB", read_exact(ser, 7))
    raw = read_exact(ser, n * ch * 2)
    tail = read_exact(ser, 8)
    lost = struct.unpack("<I", tail[4:])[0] if tail[:4] == END_MAGIC else 0
    x = np.frombuffer(raw, dtype="<i2").reshape(n, ch).astype(np.float64)
    return x, fs, lost

# ------------------------------- DSP -----------------------------------------
def gcc(a, b, fs, max_tau, interp=16):
    a, b = a - a.mean(), b - b.mean()
    n = 2 * len(a)
    R = np.fft.rfft(a, n) * np.conj(np.fft.rfft(b, n))
    R /= np.abs(R) + 1e-9
    f = np.fft.rfftfreq(n, 1 / fs)
    R[(f < FMIN) | (f > FMAX)] = 0
    cc = np.fft.irfft(R, n * interp)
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
    fl = int(FRAME_S * fs)
    nfr = len(x) // fl
    if nfr == 0: return [], np.array([]), np.array([])
    fr = [x[i * fl:(i + 1) * fl] for i in range(nfr)]
    rms = np.array([np.sqrt(np.mean((f - f.mean(axis=0)) ** 2)) for f in fr])
    keep = rms > max(MIN_RMS, 0.5 * rms.max())
    return [f for f, k in zip(fr, keep) if k], rms[keep], rms

def estimate(x, fs, cfg):
    P = np.array(cfg["mics"])
    x = apply_cal(x, cfg["cal"])
    frames, w, rms_all = good_frames(x, fs)
    angs, ws, taus, resid, rej = [], [], [], [], 0
    for f, wi in zip(frames, w):
        A, b, tt = [], [], []
        for i, j in PAIRS:
            d = P[i] - P[j]
            tau = gcc_phat(f[:, i], f[:, j], fs, np.linalg.norm(d) / C)
            A.append(d)
            b.append(-C * tau)
            tt.append(tau)
        A, b = np.array(A), np.array(b)
        u = np.linalg.lstsq(A, b, rcond=None)[0]
        if 0.5 < np.linalg.norm(u) < 1.3:
            angs.append(math.atan2(u[1], u[0]))
            ws.append(wi)
            taus.append(tt)
            resid.append(np.linalg.norm(A @ u - b) / C * fs)
        else:
            rej += 1
    if not angs: return None
    angs, ws = np.array(angs), np.array(ws)
    z = np.sum(ws * np.exp(1j * angs))
    R = abs(z) / ws.sum()
    spread = math.degrees(math.sqrt(max(0.0, -2 * math.log(max(R, 1e-6)))))
    return dict(bearing=math.degrees(np.angle(z)), spread=spread, n=len(angs),
                nframes=len(frames), rejected=rej, angs=angs, ws=ws,
                taus=np.array(taus), resid=np.array(resid))

# ------------------------------ Data Extraction for Web ----------------------------------
def downsample_wave(arr, bins=200):
    if len(arr) == 0: return []
    splits = np.array_split(arr, bins)
    return [float(np.max(s)) for s in splits], [float(np.min(s)) for s in splits]

def generate_payload(node_name, x, fs, cfg, est, slot, lost):
    """Packages raw audio and DSP metrics into the rich JSON payload the dashboard expects."""
    payload = {
        "node": node_name, "slot": slot, "lost": lost, "ver": time.time(),
        "fs": fs, "fmin": FMIN, "fmax": FMAX, "min_rms": MIN_RMS, "diag": []
    }
    
    # 1. Bearings
    if est:
        payload["bearing"] = (est["bearing"] + cfg["heading_deg"]) % 360
        payload["local"] = est["bearing"]
        payload["spread"] = est["spread"]
        payload["n"] = est["n"]
        payload["nframes"] = est["nframes"]
        payload["resid"] = float(est["resid"].mean())
        
        # Polar histogram data
        h, _ = np.histogram(est["angs"], bins=36, range=(-math.pi, math.pi), weights=est["ws"])
        payload["polar"] = h.tolist()
    
    # 2. Mic Stats
    rms = x.std(axis=0)
    payload["stats"] = []
    max_rms = max(rms) if max(rms) > 0 else 1
    for k in range(x.shape[1]):
        c = x[:, k]
        clip = 100 * np.mean(np.abs(c) >= 32767)
        status = "ok"
        if rms[k] < 5 or clip > 0.1: status = "warn"
        payload["stats"].append({
            "status": status, "rms": float(rms[k]), "dc": float(c.mean()), 
            "peak": float(np.abs(c).max()), "clip": float(clip), "rel": float((rms[k]/max_rms)*100)
        })
    
    # 3. Waveform (downsampled) & Spectrum
    frames, _, _ = good_frames(x, fs)
    if not frames: frames = [x[: int(FRAME_S * fs)]] if len(x) >= int(FRAME_S * fs) else [x]
    
    payload["wave"] = {"dur": float(len(x)/fs), "mx": [], "mn": []}
    payload["spec"] = []
    
    for k in range(x.shape[1]):
        mx, mn = downsample_wave(x[:, k])
        payload["wave"]["mx"].append(mx)
        payload["wave"]["mn"].append(mn)
        
        # FFT for the first active frame
        f_data = frames[0][:, k] if frames else x[:, k]
        spec = 20 * np.log10(np.abs(np.fft.rfft(f_data * np.hanning(len(f_data)))) + 1e-9)
        payload["spec"].append(downsample_wave(spec, bins=100)[0]) # Just need peaks for spec

    # 4. GCC-PHAT curves
    payload["pairs"] = []
    P = np.array(cfg["mics"])
    for idx, (i, j) in enumerate(PAIRS):
        d = np.linalg.norm(P[i] - P[j])
        acc = None
        for f in frames:
            lags, cc = gcc(f[:, i], f[:, j], fs, d / C + 8/fs)
            acc = cc if acc is None else acc + cc
        if acc is not None:
            acc = acc / (np.abs(acc).max() + 1e-12)
            payload["pairs"].append({
                "name": f"M{i+1}-M{j+1}",
                "base_cm": float(d * 100),
                "limit": float(d / C * fs),
                "lags": (lags * fs).tolist(),
                "cc": acc.tolist(),
                "pred": float(-(unit(est["bearing"]) @ (P[i] - P[j])) / C * fs) if est else None,
                "median": float(np.median(est["taus"][:, idx] * fs)) if est else None,
                "mad": float(np.median(np.abs((est["taus"][:, idx] * fs) - np.median(est["taus"][:, idx] * fs)))) if est else 0.0
            })

    return payload

# ------------------------------ triangulation --------------------------------
def triangulate(obs):
    if len(obs) < 2: return None
    ds = [unit(o[2]) for o in obs]
    if not any(abs(ds[i][0] * ds[j][1] - ds[i][1] * ds[j][0]) >= 0.05 for i in range(len(ds)) for j in range(i + 1, len(ds))):
        return None
    A, b = np.zeros((2, 2)), np.zeros(2)
    for o, d in zip(obs, ds):
        w = 1.0 / max(o[3], 3.0) ** 2
        M = np.eye(2) - np.outer(d, d)
        A += w * M
        b += w * (M @ np.array(o[1]))
    try: pt = np.linalg.solve(A, b)
    except np.linalg.LinAlgError: return None
    
    per, behind = [], []
    for o, d in zip(obs, ds):
        v = pt - np.array(o[1])
        t, perp = float(d @ v), float(abs(d[0] * v[1] - d[1] * v[0]))
        per.append((o[0], perp))
        if t < 0: behind.append(o[0])
    return dict(pt=pt.tolist(), per=per, behind=behind, rms=math.sqrt(np.mean([p[1] ** 2 for p in per])))

def process_slot(slot):
    with state_lock:
        got = pending_slots.pop(slot, {}).get("msgs", {})
        obs = [(n, NODES[n]["pos"], got[n]["bearing"], got[n]["spread"]) for n in app_state["expected"] if n in got and "bearing" in got[n]]
        
        if len(obs) < 2:
            log_event(f"Slot {slot}: Insufficient nodes for fix (Got {len(obs)})")
            return
            
        res = triangulate(obs)
        if res is None:
            log_event(f"Slot {slot}: Bearings do not intersect")
            app_state["fused"] = None
        elif len(obs) == 2 and res["behind"]:
            log_event(f"Slot {slot}: Rays diverge (source behind {res['behind']})")
            app_state["fused"] = None
        else:
            names = " ".join(f"{o[0]}={o[2]:.0f}°" for o in obs)
            log_event(f"Slot {slot}: SOURCE x={res['pt'][0]:.2f}, y={res['pt'][1]:.2f} ({names})")
            app_state["fused"] = {
                "pt": res["pt"], "slot": slot, "t": time.time(), "rms": res["rms"],
                "obs": [{"node": o[0], "bearing": o[2], "spread": o[3]} for o in obs],
                "per": res["per"]
            }
            app_state["trail"] = (app_state["trail"] + [res["pt"]])[-15:]

# ------------------------------ node mode ------------------------------------
def run_node(a):
    import serial
    ser = serial.Serial(a.port, a.baud, timeout=5)
    time.sleep(2)
    cfg = dict(NODES[a.name], name=a.name)
    
    while True:
        nxt = (math.floor(time.time() / PERIOD) + 1) * PERIOD
        time.sleep(max(0, nxt - time.time()))
        slot = int(nxt / PERIOD)
        
        try:
            x, fs, lost = record(ser)
            est = estimate(x, fs, cfg)
            
            if est:
                world = (est["bearing"] + cfg["heading_deg"]) % 360
                print(f"[{a.name}] slot {slot}: bearing {world:6.1f} deg")
            else:
                print(f"[{a.name}] slot {slot}: no usable sound")

            if a.send:
                payload = generate_payload(a.name, x, fs, cfg, est, slot, lost)
                try:
                    # HTTP POST to the central fuse server
                    requests.post(f"http://{a.send}/api/report", json=payload, timeout=2.0)
                except requests.exceptions.RequestException as e:
                    print(f"Network error pushing to fuse: {e}")

        except Exception as e:
            print("Record failed:", e)

# ------------------------------ fuse mode ------------------------------------
def run_fuse(a):
    expected = [s.strip() for s in a.nodes.split(",")]
    app_state["expected"] = expected
    
    app = Flask(__name__, static_folder='.')

    @app.route("/")
    def index():
        return send_file("dashboard.html")

    @app.route("/api/state")
    def get_state():
        with state_lock:
            app_state["now"] = time.time()
            for n, meta in app_state["nodes"].items():
                if meta.get("last_seen"):
                    meta["age"] = time.time() - meta["last_seen"]
            return jsonify(app_state)

    @app.route("/api/node/<name>")
    def get_node(name):
        with state_lock:
            return jsonify(node_details.get(name, {}))

    @app.route("/api/report", methods=["POST"])
    def report():
        data = request.json
        if not data or "node" not in data:
            return jsonify({"error": "invalid payload"}), 400
            
        n = data["node"]
        slot = data["slot"]
        
        with state_lock:
            app_state["nodes"][n]["ver"] = data["ver"]
            app_state["nodes"][n]["last_seen"] = time.time()
            if "bearing" in data:
                app_state["nodes"][n]["bearing"] = data["bearing"]
                app_state["nodes"][n]["spread"] = data["spread"]
            
            node_details[n] = data
            
            e = pending_slots.setdefault(slot, dict(t0=time.time(), msgs={}))
            e["msgs"][n] = data
            
            # Check if we have all expected nodes for this slot
            if all(node in e["msgs"] for node in app_state["expected"]):
                threading.Thread(target=process_slot, args=(slot,)).start()

        return jsonify({"status": "ok"})

    log_event(f"Web dashboard running on http://0.0.0.0:{a.listen}")
    app.run(host="0.0.0.0", port=a.listen, threaded=True)

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="mode", required=True)

    n = sub.add_parser("node")
    n.add_argument("--name", choices=NODES, required=True)
    n.add_argument("--port", required=True)
    n.add_argument("--baud", type=int, default=2000000)
    n.add_argument("--send", help="host:port of the fuse web server (e.g. 192.168.1.5:5005)")

    f = sub.add_parser("fuse")
    f.add_argument("--listen", type=int, default=5005)
    f.add_argument("--nodes", default="A,B", help="comma list of nodes to fuse, e.g. A,B,C")

    args = ap.parse_args()
    if args.mode == "node":
        run_node(args)
    elif args.mode == "fuse":
        run_fuse(args)