#!/usr/bin/env python3
# /// script
# requires-python = ">=3.9"
# dependencies = ["numpy>=1.22", "matplotlib>=3.5", "pyserial>=3.5"]
# ///
"""
Moving sound-source localisation: N nodes x (ESP32 + 3 INMP441) -> live 2-D track.
(`uv run locate.py ...` installs the dependencies listed above automatically.)

NODE  (one per laptop + ESP32; every option combines with --plot / --diag)
  uv run locate.py ports                                              # list serial ports
  uv run locate.py link-test --port /dev/cu.usbserial-110             # verify the USB link (no mics needed)
  uv run locate.py node --name A --port /dev/cu.usbserial-110 --send 192.168.1.20:5005
  uv run locate.py node --name A --port /dev/cu.usbserial-110 --plot --diag
  uv run locate.py node --name A --port COM5 --method srp --send 192.168.1.20:5005
  uv run locate.py node --name A --port /dev/cu.usbserial-110 --calib 90            # single angle
  uv run locate.py node --name A --port /dev/cu.usbserial-110 --calib 0,90,180,270 --diag   # multi-angle
  uv run locate.py node --name A --port /dev/cu.usbserial-110 --save rec --send ...  # + continuous WAV
  uv run locate.py node --name A --replay rec_A_20261029_101500_all.wav --plot --diag  # no hardware

FUSE  (one machine; any number of nodes)
  uv run locate.py fuse --nodes A,B,C --plot
  uv run locate.py fuse --nodes A,B,C --plot --log run1.csv --truth 0.6,1.8

WEB DASHBOARD (week 8; add --web [PORT] to fuse, sim or offline, then open http://localhost:8000)
  uv run locate.py fuse --nodes A,B,C --web
  uv run locate.py sim --traj circle --center 1.5,-1.0 --size 0.7 --secs 120 --web     # no hardware

OFFLINE (re-run DOA + fusion on WAVs recorded with --save on all nodes)
  uv run locate.py offline --files rec_A_..._all.wav,rec_B_..._all.wav,rec_C_..._all.wav --plot

SIMULATION / TESTS (no hardware)
  uv run locate.py sim --traj zigzag --plot                 # live animated end-to-end simulation
  uv run locate.py sim --traj circle --snr 3 --method srp
  uv run locate.py bench                                    # full scenario matrix, all 3 methods
  uv run --with-requirements requirements.txt pytest -q tests
"""
import argparse
import json
import math
import os
import queue
import signal
import sys
import threading
import time

import numpy as np

import config

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_PATH = os.path.join(HERE, config.CALIB_FILE)


# ------------------------------------------------------------------ configuration helpers
def load_calib():
    if not os.path.exists(CALIB_PATH):
        return {}
    try:
        with open(CALIB_PATH) as f:
            d = json.load(f)
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError) as e:
        print(f"warning: ignoring unreadable {CALIB_PATH}: {e}")
        return {}


def node_cfg(name, use_calib=True):
    if name not in config.NODES:
        sys.exit(f"unknown node {name!r}; config.NODES has {list(config.NODES)}")
    cfg = dict(config.NODES[name])
    cfg["cal"] = list(cfg.get("cal", [0, 0, 0]))
    if use_calib:
        c = load_calib().get(name)
        if c and isinstance(c.get("cal"), list) and len(c["cal"]) == 3:
            cfg["cal"] = [float(v) for v in c["cal"]]
    return cfg


def all_nodes(use_calib=True):
    return {n: node_cfg(n, use_calib) for n in config.NODES}


def parse_xy(s, what="point"):
    try:
        x, y = (float(v) for v in s.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError(f"{what} must be x,y in metres (got {s!r})")
    if not (math.isfinite(x) and math.isfinite(y)):
        raise argparse.ArgumentTypeError(f"{what} must be finite")
    return (x, y)


def parse_names(s):
    names = [n.strip() for n in s.split(",") if n.strip()]
    bad = [n for n in names if n not in config.NODES]
    if bad or not names:
        raise argparse.ArgumentTypeError(f"unknown node(s) {bad}; config.NODES has {list(config.NODES)}")
    if len(set(names)) != len(names):
        raise argparse.ArgumentTypeError("duplicate node names")
    return names


def pos_float(s):
    v = float(s)
    if not (v > 0 and math.isfinite(v)):
        raise argparse.ArgumentTypeError("must be > 0")
    return v


def install_sigint(stop):
    def h(*_):
        if stop.is_set():
            raise KeyboardInterrupt
        print("\nstopping ...")
        stop.set()
    signal.signal(signal.SIGINT, h)


# ------------------------------------------------------------------ diagnostics
def diag_report(name, proc, src, net):
    import dsp
    out = []
    lv = list(proc.levels)[-int(2 * config.FS / config.CHUNK):]
    if lv:
        L = np.array([b for _, b in lv])
        rms = L.mean(axis=0)
        out.append("levels rms  " + "  ".join(f"Mic{k+1} {rms[k]:6.0f}" for k in range(3)) +
                   f"   (MIN_RMS {proc.doa.min_rms:.0f}, noise floor {proc.doa.noise_rms or 0:.0f})")
        for k in range(3):
            if rms[k] < 3:
                out.append(f"  ! Mic{k+1} looks DEAD (check SD / VDD / GND / L-R pin)")
        if rms.min() > 0 and rms.max() / rms.min() > 4:
            out.append("  ! mic levels differ by > 4x (blocked port hole, bad solder, wrong L/R)")
    ps = src.parser.stats
    out.append(f"link  {proc.fps:5.1f} frames/s  crc_err {ps['crc_err']}  bad_hdr {ps['bad_hdr']}  junk {ps['junk_bytes']}"
               f"  gaps {proc.seqs.gaps} (lost {proc.seqs.lost_chunks} chunks)  board_dropped {proc.board_dropped}"
               f"  host_drops {src.host_drops}  reopens {src.reopens}  clip_chunks {proc.n_clip}")
    exp = config.FS / config.CHUNK
    if proc.fps and proc.fps < 0.97 * exp:
        out.append(f"  ! frame rate {proc.fps:.1f}/s < expected {exp:.1f}/s: link too slow -> lower FS or raise BAUD")
    if net is not None:
        off, err = net.sync.get()
        out.append(f"net   sent {net.sent}  send_err {net.send_err}  clock offset "
                   f"{'NOT SYNCED (fuse not reachable?)' if off is None else f'{off:+.4f}s ±{err*1000:.1f}ms'}")
    e = proc.est
    if e is None:
        return out
    if not e.get("res"):
        out.append(f"DOA   no bearing: {e.get('reason')}  (active sub-frames {e.get('n_active')}/{e.get('n_sub')})")
        return out
    s, g = e.get("srp"), e.get("gcc")
    m = proc.doa.m
    if s:
        out.append(f"SRP   {s['b']:6.1f} deg  coherence {s['coh']:.2f}  side lobe {s['side']:.2f}  "
                   f"sigma {s['sigma']:.1f}  ok {s['ok']}")
    if g:
        out.append(f"GCC   {g['b']:6.1f} deg  |u| {g['norm_u']:.2f}  fit resid {g['resid']:.2f} smp  "
                   f"sigma {g['sigma']:.1f}  ok {g['ok']}")
        for p, (i, j) in enumerate(dsp.PAIRS):
            mx = m.maxlag[p] * m.fs
            t = g["taus"][p] * m.fs
            flag = "  <- beyond physical limit: cal / spacing / channel order" if abs(t) > mx + 0.3 else ""
            out.append(f"      M{i+1}-M{j+1}: lag {t:+5.2f} smp (limit ±{mx:.2f}){flag}")
    if s and g:
        d = dsp.angdiff(g["b"], s["b"])
        if abs(d) > 10:
            out.append(f"  ! GCC and SRP disagree by {d:.0f} deg (reverb / tonal sound / calibration)")
    out.append(f"out   {'%.1f deg ±%.1f via %s' % (e['bearing'], e['sigma'], e.get('used')) if e.get('valid') else 'INVALID: ' + e.get('reason', '')}"
               f"   snr {e.get('snr_db', 0):.0f} dB  active {e.get('n_active')}/{e.get('n_sub')}")
    act = [r for r in proc.doa.subs if r.get("active")]
    if len(act) >= 3:
        scan = dsp.port_offset_scan(sum(r["S"] for r in act), m)
        best = max(scan, key=lambda r: r[1])
        cur = next(r for r in scan if r[0] == 0)
        if best[0] != 0 and best[1] > cur[1] + 0.08:
            out.append(f"  ! Mic3 (I2S1) looks offset by {best[0]:+d} extra samples (coherence {best[1]:.2f} vs "
                       f"{cur[1]:.2f}): re-run --calib")
    return out


def permutation_search(x, cfg, known):
    """Try every channel->mic assignment (and mirrored y); the right one points at the known angle."""
    import dsp
    import itertools
    P0 = [tuple(p) for p in cfg["mics"]]
    rows = []
    for perm in itertools.permutations(range(3)):
        for mirror in (False, True):
            mics = [(P0[perm[k]][0], -P0[perm[k]][1] if mirror else P0[perm[k]][1]) for k in range(3)]
            es = [e for e in dsp.analyse_block(x, mics, method="srp") if e.get("res")]
            if not es:
                continue
            b, sp = dsp.circ_mean_std([e["srp"]["b"] for e in es])
            coh = float(np.median([e["srp"]["coh"] for e in es]))
            rows.append((abs(dsp.angdiff(b, known)), perm, mirror, b % 360, sp, coh))
    rows.sort(key=lambda r: r[0])
    print(f"  [wiring] hypotheses ranked by error to the known {known:.0f} deg (cal = 0):")
    for err, perm, mirror, b, sp, coh in rows[:6]:
        tag = "  <- CURRENT CONFIG" if (perm == (0, 1, 2) and not mirror) else ""
        print(f"    ch0,ch1,ch2 = M{perm[0]+1},M{perm[1]+1},M{perm[2]+1}  mirrored-y={str(mirror):5s} "
              f"bearing {b:6.1f}  err {err:5.1f}  spread {sp:4.1f}  coherence {coh:.2f}{tag}")
    if rows:
        best = rows[0]
        cur = next((r for r in rows if r[1] == (0, 1, 2) and not r[2]), None)
        if cur is not None and best is not cur and best[0] < 0.5 * cur[0] and cur[0] > 10:
            print(f"  [wiring] LIKELY WRONG MAPPING: channels behave like ch0,ch1,ch2 = "
                  f"M{best[1][0]+1},M{best[1][1]+1},M{best[1][2]+1}{' with y mirrored' if best[2] else ''}. "
                  f"Fix the 'mics' order in config.NODES (or the L/R pins), then calibrate again.")
        elif cur is not None:
            print("  [wiring] current mapping is the best fit (no channel/mirror problem found)")


# ------------------------------------------------------------------ node mode
def capture(q, proc, secs, stop):
    """Collect secs of raw audio from the frame queue (calibration) as a list of gap-free
    segments.  A lost chunk only splits the recording: no audio is thrown away, and each
    segment is analysed on its own, so a lossy USB link no longer makes calibration fail."""
    import protocol
    seqs = protocol.SeqTracker()
    segs, cur = [], []
    need = int(secs * config.FS)
    got = lost = 0
    t_end = time.monotonic() + secs * 3 + 5
    while got < need and not stop.is_set() and time.monotonic() < t_end:
        try:
            f = q.get(timeout=0.5)
        except queue.Empty:
            continue
        d = seqs.check(f.seq)
        if d < 0:
            continue
        if d > 0 and cur:
            lost += d
            segs.append(cur)
            cur = []
        cur.append(f.x)
        got += len(f.x)
    if cur:
        segs.append(cur)
    segs = [np.concatenate(c).astype(np.float64) for c in segs]
    segs = [x for x in segs if len(x) >= config.FRAME]
    if lost:
        print(f"  note: {lost} chunk(s) lost during this capture ({lost * config.CHUNK / config.FS * 1000:.0f} ms); "
              f"used {len(segs)} gap-free pieces. Many losses = USB link problem (run link-test).")
    return segs or None


def run_calibration(a, cfg, q, src, stop):
    import dsp
    angles = [float(v) for v in a.calib.split(",")]
    if any(not math.isfinite(v) for v in angles):
        sys.exit("--calib angles must be numbers (node-local degrees)")
    results, last_x = [], None
    for ang in angles:
        print(f"\nCALIBRATION: place a broadband source (noise / speech / claps) ~1-2 m away at node-local "
              f"angle {ang:.0f} deg (0 = +x of the node frame, 90 = +y).")
        if len(angles) > 1 or not a.yes:
            try:
                input("  press Enter to record ... ")
            except EOFError:
                pass
        while not q.empty():
            q.get_nowait()
        segs = capture(q, None, a.secs, stop)
        if segs is None:
            sys.exit("no audio captured (is the board streaming? try `link-test`)")
        x = max(segs, key=len)                     # longest gap-free piece: for the checks below
        last_x = x
        d, txt, raw = dsp.calibrate(segs, cfg["mics"], ang, frac=not a.int_cal)
        print("  " + txt.replace("\n", "\n  "))
        if raw is not None:
            results.append(raw)
        if a.diag:
            permutation_search(x, cfg, ang)
    if not results:
        sys.exit("calibration failed: no usable recordings")
    cal, spread, info = dsp.combine_calibrations(results, frac=not a.int_cal)
    if info["dropped"]:
        print(f"\n  ! angle(s) {info['dropped']} disagreed with the others by > 0.5 sample (echo or speaker "
              f"misplaced) and were left out; using {info['angles']}")
    print(f"\nresult for node {a.name}: cal = {cal}" +
          (f"   (spread across angles {np.round(spread, 2).tolist()} smp)" if len(results) > 1 else ""))
    if len(results) > 1 and spread.max() > 0.2:
        print("  ! the offsets depend on the angle -> mic coordinates in config.NODES are probably off; "
              "re-measure the array (the mean is still saved)")
    if len(results) == 1:
        print("  tip: --calib 0,90,180,270 averages 4 angles and checks the geometry")
    calib = load_calib()
    old = calib.get(a.name, {}).get("cal")
    calib[a.name] = dict(cal=cal, angles=angles, spread=[float(v) for v in spread],
                         fs=config.FS, date=time.strftime("%Y-%m-%d %H:%M:%S"))
    if not a.dry_run:
        with open(CALIB_PATH, "w") as f:
            json.dump(calib, f, indent=1)
        print(f"  written to {CALIB_PATH} (previous value {old})")
    cfg2 = dict(cfg, cal=cal)
    es = [e for e in dsp.analyse_block(last_x, cfg2["mics"], cal=cal) if e.get("valid")]
    if es:
        b, sp = dsp.circ_mean_std([e["bearing"] for e in es])
        print(f"  check with the new calibration on the last recording: {b % 360:.1f} deg "
              f"(known {angles[-1]:.0f}, spread {sp:.1f})")
    if a.plot:
        import viz
        viz.init_plt()
        d = dsp.StreamingDOA(cfg2["mics"], cal=cal, keep_curves=True)
        d.push(last_x, 0)
        ests = d.poll()
        e = next((e for e in reversed(ests) if e.get("res")), None)
        v = viz.NodeView(a.name, cfg2, d.m)
        v.update(dict(est=e, now=0.0, levels=[], bearings=[], text=f"calibration result cal={cal}"),
                 known=angles[-1])
        viz.plt.ioff()
        viz.plt.show()
    return cal


def run_node(a):
    import node
    if not a.port and not a.replay and not a.wifi:
        sys.exit("need --wifi (week 10), --port (USB) or --replay FILE")
    cfg = node_cfg(a.name, not a.no_calib)
    stop = threading.Event()
    install_sigint(stop)
    q = queue.Queue(maxsize=500)
    if a.replay:
        src = node.ReplaySource(a.replay, q, stop, realtime=not a.fast)
    elif a.wifi:
        import wifi_source
        src = wifi_source.WifiSource(a.name, q, stop, board_ip=a.board_ip, board_port=a.board_port)
    else:
        src = node.SerialSource(a.name, a.port, a.baud, q, stop)
    print(f"node {a.name}: mics {cfg['mics']}  cal {cfg['cal']}  method {a.method}  fs {config.FS}  "
          f"window {config.WINDOW_S}s  update {config.UPDATE_S}s")
    src.start()
    net = rec = None
    try:
        if a.calib is not None:
            cal = run_calibration(a, cfg, q, src, stop)
            if not a.run:
                return
            # keep going in the SAME process: the port is not re-opened, so the board cannot
            # reboot between this calibration and the run that uses it
            cfg = dict(cfg, cal=cal)
            while not q.empty():
                q.get_nowait()
            print(f"\nnode {a.name}: running with the calibration just measured, cal {cal}")
        if a.send:
            net = node.NetClient(a.name, a.send, stop)
            net.start()
        if a.save:
            rec = node.Recorder(a.save, a.name, config.FS)
            print(f"recording to {rec.path}")
        last_print = [-math.inf]

        def console(m, e):
            now = time.monotonic()
            if now - last_print[0] < a.print_every:
                return
            last_print[0] = now
            if m["valid"]:
                print(f"[{a.name}] bearing {m['bearing']:6.1f} deg world ({m['local']:6.1f} local) "
                      f"±{m['sigma']:4.1f}  via {m.get('used')}  level {m['rms']:5.0f} ({m['snr_db']:+3.0f} dB vs floor)", flush=True)
            else:
                print(f"[{a.name}] no bearing ({m.get('reason')}), rms {m['rms']:.0f}", flush=True)

        proc = node.NodeProcessor(a.name, cfg, method=a.method, net=net, recorder=rec,
                                  keep_curves=a.plot, sink=None if a.quiet else console)

        def worker():
            next_diag = time.monotonic() + 3.0
            while not stop.is_set():
                try:
                    f = q.get(timeout=0.2)
                except queue.Empty:
                    if a.replay and src.done.is_set():
                        stop.set()
                    continue
                try:
                    proc.handle(f)
                except Exception as ex:                       # never let one bad frame kill the node
                    import traceback
                    traceback.print_exc()
                    print(f"[{a.name}] processing error: {ex}")
                if a.diag and time.monotonic() >= next_diag:
                    next_diag = time.monotonic() + 2.0
                    print("\n".join(f"  [diag {a.name}] {l}" for l in diag_report(a.name, proc, src, net)), flush=True)

        w = threading.Thread(target=worker, daemon=True, name="process")
        w.start()
        if a.levels and not a.replay:
            def ask_levels():
                while not stop.wait(1.0):
                    src.command("L")
            threading.Thread(target=ask_levels, daemon=True).start()
        if a.plot:
            import viz
            viz.init_plt()
            view = viz.NodeView(a.name, cfg, proc.doa.m)
            while not stop.is_set() and viz.window_open(view.fig):
                with proc.lock:
                    snap = dict(est=proc.est, now=time.monotonic(), levels=list(proc.levels),
                                bearings=list(proc.bearings))
                off = net.sync.get()[0] if net else None
                snap["text"] = (f"frames/s {proc.fps:4.1f}  lost {proc.seqs.lost_chunks}  crc {src.parser.stats['crc_err']}"
                                f"  board_dropped {proc.board_dropped}  sync {'-' if off is None else 'ok'}"
                                f"  {'connected' if src.connected else 'DISCONNECTED'}")
                view.update(snap)
                viz.plt.pause(1.0 / 6)
            stop.set()
        else:
            while not stop.wait(0.5):
                pass
    finally:
        stop.set()
        src.join(timeout=2.0)
        if net:
            net.join(timeout=1.0)
            net.close()
        if rec:
            files = rec.close()
            print("saved " + ", ".join(files))
        try:
            import viz
            if viz.plt is not None:
                viz.plt.close("all")
        except Exception:
            pass


# ------------------------------------------------------------------ fuse mode
def run_fuse(a):
    import socket
    import fusion
    import protocol
    import security
    names = a.nodes
    key = security.load_key()
    guard, limiter = security.ReplayGuard(), security.RateLimiter()
    nodes = all_nodes()
    stop = threading.Event()
    install_sigint(stop)
    lock = threading.Lock()
    eng = fusion.FusionEngine(names, nodes=nodes, log=lambda s: print(f"[fuse] {s}", flush=True))
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("0.0.0.0", a.listen))
    except OSError as e:
        sys.exit(f"cannot listen on UDP {a.listen}: {e} (already running?)")
    sock.settimeout(0.2)
    bad = {}
    shared = {"snap": None}
    csv = open(a.log, "w") if a.log else None
    if csv:
        csv.write("t,wall,state,x,y,vx,vy,std,fix_x,fix_y,fix_nodes\n")
    print(f"fuse: listening on UDP {a.listen} for nodes {names}  (ctrl-c to stop)")
    print(f"fuse: network {security.describe(key)}")
    dash = start_dashboard(a, names, nodes, "live")
    for n in names:
        o = fusion.node_origin(nodes[n])
        print(f"  {n}: array centre ({o[0]:+.2f}, {o[1]:+.2f}) m, heading {nodes[n]['heading_deg']:.0f} deg")

    def rx():
        while not stop.is_set():
            try:
                raw, addr = sock.recvfrom(config.MAX_DATAGRAM + 64)
            except socket.timeout:
                continue
            except OSError:
                if stop.is_set():
                    break
                continue
            t1 = time.monotonic()
            if not limiter.allow(addr[0]):
                bad["rate limit"] = bad.get("rate limit", 0) + 1
                if bad["rate limit"] in (1, 1000):
                    print(f"[fuse] {addr[0]} sends too fast (> {config.RATE_LIMIT_PER_S}/s): dropping the excess")
                continue
            try:
                body, signed = security.unwrap(key, raw)
                m = protocol.parse_msg(body, known_nodes=None)
                if signed:
                    guard.check(m.get("node", addr[0]), m.get("n"))
            except ValueError as e:
                k = str(e)[:60]
                bad[k] = bad.get(k, 0) + 1
                if bad[k] in (1, 100):
                    print(f"[fuse] rejected datagram from {addr[0]}: {e}")
                continue
            if m["type"] == "sync_req":
                try:
                    sock.sendto(security.sign(key, protocol.encode(dict(v=config.MSG_VERSION, type="sync_resp",
                                                                        t0=m["t0"], t1=t1, t2=time.monotonic()))), addr)
                except OSError:
                    pass
                continue
            if m["node"] not in names:
                k = f"node {m['node']} not in --nodes"
                bad[k] = bad.get(k, 0) + 1
                if bad[k] == 1:
                    print(f"[fuse] ignoring node {m['node']} (not in --nodes {names})")
                continue
            if dash:
                dash.ingest(m, addr[0])
            if m["type"] == "diag":
                continue
            if isinstance(m.get("local"), (int, float)) and m.get("valid"):
                mine = fusion.world_bearing(nodes[m["node"]], m["local"])
                if abs(((m["bearing"] - mine + 180) % 360) - 180) > 0.5 and bad.get("hdg" + m["node"], 0) == 0:
                    bad["hdg" + m["node"]] = 1
                    print(f"[fuse] note: node {m['node']} uses a different heading_deg than this machine; "
                          f"using this machine's config.NODES")
            with lock:
                eng.add(m, t1)

    expect = truth_bearings(nodes, names, a.truth) if a.truth else {}
    errs = {n: [] for n in names}
    seen = {n: None for n in names}
    if a.truth:
        print("  expected bearings to --truth " + "  ".join(f"{n}:{expect[n]:.1f}" for n in names))

    def step():
        last_print = -math.inf
        while not stop.wait(0.02):
            now = time.monotonic()
            with lock:
                eng.step(now)
                snap = eng.snapshot(now)
                if dash:
                    dash.publish(eng, snap, a.truth)
                for n in names:                       # every new bearing vs. the known source
                    lv = eng.status[n].last_valid
                    if a.truth and lv is not None and lv["t"] != seen[n]:
                        seen[n] = lv["t"]
                        errs[n].append(((lv["bearing"] - expect[n] + 180) % 360) - 180)
            shared["snap"] = snap
            if now - last_print >= a.print_every:
                last_print = now
                print_status(snap, a.truth, expect)
            if csv:
                tr, fx = snap["track"], snap["fix"]
                if tr is not None or (fx is not None and fx["age"] < 0.05):
                    std = math.sqrt(max(np.linalg.eigvalsh(tr["cov_now"]).max(), 0)) if tr else float("nan")
                    csv.write(",".join(str(v) for v in (
                        f"{now:.3f}", f"{time.time():.3f}", tr["state"] if tr else "none",
                        *(f"{v:.3f}" for v in (tr["pos_now"] if tr else (np.nan, np.nan))),
                        *(f"{v:.3f}" for v in (tr["vel"] if tr else (np.nan, np.nan))), f"{std:.3f}",
                        *(f"{v:.3f}" for v in (fx["pos"] if fx else (np.nan, np.nan))),
                        "+".join(fx["used"]) if fx else "")) + "\n")

    ts = [threading.Thread(target=rx, daemon=True), threading.Thread(target=step, daemon=True)]
    for t in ts:
        t.start()
    try:
        if a.plot:
            import viz
            viz.init_plt()
            view = viz.FuseView(names, nodes, trail_s=a.trail, title="Fusion - live")
            while not stop.is_set() and viz.window_open(view.fig):
                if shared["snap"] is not None:
                    view.update(shared["snap"], truth=a.truth)
                viz.plt.pause(1.0 / config.PLOT_FPS)
            stop.set()
        else:
            while not stop.wait(0.5):
                pass
    finally:
        stop.set()
        for t in ts:
            t.join(timeout=1.0)
        sock.close()
        if dash:
            dash.stop()
        if csv:
            csv.close()
            print(f"track log written to {a.log}")
        if bad:
            print(f"rejected datagrams: {bad}")
        if a.truth:
            print_truth_summary(errs, expect, {n: nodes[n]["heading_deg"] for n in names})


def start_dashboard(a, names, nodes, mode):
    """Start the web dashboard if --web was given; returns it (or None)."""
    if getattr(a, "web", None) is None:
        return None
    import web
    dash = web.Dashboard(names, nodes, mode=mode, port=a.web, calib=load_calib() if mode != "simulation" else {},
                         trail_s=max(a.trail, 20.0), truth=getattr(a, "truth", None))
    dash.start()
    return dash


def truth_bearings(nodes, names, truth):
    """World bearing from each node's array centre to a known point."""
    import fusion
    out = {}
    for n in names:
        o = fusion.node_origin(nodes[n])
        out[n] = math.degrees(math.atan2(truth[1] - o[1], truth[0] - o[0])) % 360
    return out


def print_truth_summary(errs, expect, headings):
    """Per-node bearing error statistics for a static source at --truth, with a likely cause."""
    wrap = lambda d: ((d + 180) % 360) - 180  # noqa: E731
    print("\nbearing error per node (measured - expected), source at --truth:")
    for n, e in errs.items():
        if not e:
            print(f"  {n}: no valid bearings")
            continue
        e = np.array(e)
        med = float(np.median(e))
        good = 100 * np.mean(np.abs(e) <= 5)
        iqr = float(np.subtract(*np.percentile(e, [75, 25])))
        print(f"  {n}: expected {expect[n]:6.1f} deg | {len(e):4d} bearings | median error {med:+6.1f} deg | "
              f"within 5 deg: {good:3.0f} % | spread (IQR) {iqr:.1f} deg")
        mirrored = (2 * headings[n] - expect[n]) % 360          # what a y-mirrored array would read
        if abs(wrap(expect[n] + med - mirrored)) < 8 and abs(med) > 8:
            print(f"     -> reads like a MIRRORED array (~{mirrored:.0f} deg): Mic3 is on the other side; "
                  "flip the sign of the mics' y values or check wiring, then re-calibrate")
        elif abs(med) > 150:
            print("     -> about 180 deg off: board turned around? add 180 to heading_deg")
        elif good < 60:
            print("     -> unstable: reflections, speaker facing away from this node, or music with pauses/tones")
        elif abs(med) > 4:
            print(f"     -> steady offset: change heading_deg of {n} by {-med:+.1f}")
        else:
            print("     -> OK")


def print_status(snap, truth=None, expect=None):
    tr = snap["track"]
    parts = []
    for n, st in snap["nodes"].items():
        if st["age"] is None:
            parts.append(f"{n}:--")
        elif st["meas_age"] is not None and st["meas_age"] < config.STALE_S:
            parts.append(f"{n}:{st['bearing']:5.1f}±{st['sigma']:.0f}" +
                         (f"(err {((st['bearing'] - expect[n] + 180) % 360) - 180:+.0f})" if expect and n in expect else ""))
        else:
            parts.append(f"{n}:quiet")
    if tr is not None:
        p, v = tr["pos_now"], tr["vel"]
        s = (f"{tr['state']:9s} x={p[0]:+.2f} y={p[1]:+.2f} m  v=({v[0]:+.2f},{v[1]:+.2f}) m/s")
        if truth is not None:
            s += f"  err {math.hypot(p[0] - truth[0], p[1] - truth[1]):.2f} m"
    else:
        s = f"no track ({snap['fix_reason']})"
    print(f"[fuse] {s}   | " + "  ".join(parts), flush=True)


# ------------------------------------------------------------------ simulation modes
def build_traj(a):
    import sim
    if a.traj == "static":
        return sim.trajectory("static", point=a.src)
    if a.traj == "line":
        return sim.trajectory("line", a.speed, p0=(-1.6, 1.2), p1=(1.8, 1.8))
    return sim.trajectory(a.traj, a.speed, center=a.center, size=a.size)


def play(names, msgs, traj, secs, nodes, plot, trail, pace=1.0, title="Simulation", dash=None):
    """Run FusionEngine in virtual time, optionally animated at wall-clock pace."""
    import fusion
    eng = fusion.FusionEngine(names, nodes=nodes, log=lambda s: print(f"[fuse] {s}"))
    allm = sorted((r, i, m) for n in names for i, (r, m) in enumerate(msgs[n]))
    view = None
    if plot:
        import viz
        viz.init_plt()
        view = viz.FuseView(names, nodes, trail_s=trail, title=title)
    k, now, t_wall0 = 0, 0.0, time.monotonic()
    errs = []
    next_draw, next_print = 0.0, 0.0
    while now < secs:
        while k < len(allm) and allm[k][0] <= now:
            if dash is not None:
                dash.ingest(allm[k][2], "sim")
            if allm[k][2].get("type") != "diag":
                eng.add(allm[k][2], allm[k][0])
            k += 1
        eng.step(now)
        truth = traj(np.array(now)) if traj is not None else None
        if eng.trk.active and truth is not None and eng.trk.state != eng.trk.TENTATIVE:
            errs.append(float(np.linalg.norm(eng.trk.predicted(now)[0] - truth)))
        if view is not None and now >= next_draw:
            next_draw = now + 1.0 / config.PLOT_FPS
            if not viz.window_open(view.fig):
                break
            view.update(eng.snapshot(now), truth=truth)
            dt = t_wall0 + now / pace - time.monotonic()
            viz.plt.pause(max(dt, 0.001))
        if dash is not None:
            dash.publish(eng, eng.snapshot(now), truth)
            if view is None:                           # no plot window: the dashboard sets the pace
                dt = t_wall0 + now / pace - time.monotonic()
                if dt > 0:
                    time.sleep(dt)
        if now >= next_print:
            next_print = now + 1.0
            print_status(eng.snapshot(now), truth)
        now += 0.02
    if errs:
        e = np.array(errs)
        print(f"\ntrack error vs truth: median {np.median(e):.3f} m, RMSE {math.sqrt(np.mean(e**2)):.3f} m, "
              f"95% {np.percentile(e, 95):.3f} m over {len(e)} steps")
    if dash is not None:
        dash.publish(eng, eng.snapshot(now), truth, force=True)
    if view is not None:
        viz.plt.ioff()
        viz.plt.show()
    elif dash is not None:
        print("run finished - the dashboard keeps showing the final state (ctrl-c to quit)")
        try:
            while True:
                time.sleep(0.5)
        except KeyboardInterrupt:
            pass
    if dash is not None:
        dash.stop()
    return eng


def run_sim(a):
    import bench
    names = a.nodes
    traj = build_traj(a)
    nodes = all_nodes(use_calib=False)
    off = {n: tuple(a.offset) for n in names} if a.offset else None
    if not a.plot and a.web is None:
        print(bench.HEAD)
        bench.scenario(f"sim {a.traj}", names, traj, secs=a.secs, signal=a.signal, snr_db=a.snr,
                       reverb_order=a.reverb, beta=a.beta, hw_offsets=off, methods=a.methods,
                       drop=a.drop, latency=(a.latency / 1000.0, a.latency / 3000.0), seed=a.seed, nodes=nodes)
        return
    print("rendering audio ...")
    audio = bench.render_scene(names, traj, a.secs, a.signal, a.snr, a.reverb, a.beta, off, a.seed, nodes=nodes)
    msgs = {}
    for n in names:
        x, t0 = audio[n]
        msgs[n], st = bench.node_messages(n, x, t0, a.methods[0], drop=a.drop, seed=a.seed,
                                          latency=(a.latency / 1000.0, a.latency / 3000.0), nodes=nodes, min_rms=10.0,
                                          diag=a.web is not None)
        be, _ = bench.bearing_errors(msgs[n], nodes[n], traj)
        print(f"  node {n}: {len(be)} valid bearings, median error {np.median(be) if len(be) else float('nan'):.2f} deg, "
              f"cpu {np.median(st['proc_ms']):.2f} ms/update")
    play(names, msgs, traj, a.secs, nodes, a.plot, a.trail, title=f"Simulation: {a.traj}, {a.methods[0]}",
         dash=start_dashboard(a, names, nodes, "simulation"))


def run_bench(a):
    import bench
    rows = bench.run_bench(quick=a.quick, methods=a.methods, only=a.only)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(rows, f, indent=1)
        print(f"results written to {a.json}")


def run_offline(a):
    import bench
    import node
    files = [f.strip() for f in a.files.split(",") if f.strip()]
    nodes = all_nodes()
    msgs, names, t0s = {}, [], {}
    for p in files:
        x, fs, meta = node.load_wav(p)
        n = meta.get("node") or a.name_map.get(os.path.basename(p))
        if n not in nodes:
            sys.exit(f"{p}: unknown node {n!r} (sidecar JSON missing? use --names A,B,C in file order)")
        if fs != config.FS:
            sys.exit(f"{p}: recorded at {fs} Hz but config.FS = {config.FS}")
        t0 = meta.get("t_first_fuse")
        if t0 is None:
            print(f"  ! {p}: no fusion-clock start time (node was not synced); assuming it started with the others")
        t0s[n] = t0
        names.append(n)
        msgs[n] = (x, nodes[n]["cal"])
    base = min(v for v in t0s.values() if v is not None) if any(v is not None for v in t0s.values()) else 0.0
    secs = 0.0
    for n in names:
        x, cal = msgs[n]
        t0 = (t0s[n] - base) if t0s[n] is not None else 0.0
        msgs[n], _ = bench.node_messages(n, x, t0, a.method, cal=cal, latency=(0.03, 0.0), nodes=nodes)
        secs = max(secs, t0 + len(x) / config.FS)
        print(f"  {n}: {len(x) / config.FS:.1f} s, {sum(m['valid'] for _, m in msgs[n])} valid bearings")
    truth = None
    if a.truth:
        q = np.array(a.truth)
        truth = lambda t: q  # noqa: E731
    play(names, msgs, truth, secs, nodes, a.plot, a.trail, pace=1.0 if not a.fast else 50.0,
         title="Offline replay", dash=start_dashboard(a, names, nodes, "offline"))


def run_link_test(a):
    import node
    import protocol
    ser = node.open_serial(a.port, a.baud)
    print(f"opened {a.port} @ {a.baud}; waiting for boot ...")
    time.sleep(2.0)
    ser.reset_input_buffer()
    ser.write(b"X")
    time.sleep(0.1)
    ser.write(b"I")
    ser.write(b"P")
    ser.write(b"S")
    p = protocol.FrameParser()
    seqs = protocol.SeqTracker()
    n_ok = n_bad = nbytes = 0
    first_t = None
    pat = None
    t_end = time.monotonic() + a.secs
    try:
        while time.monotonic() < t_end:
            data = ser.read(65536)
            nbytes += len(data)
            for f in p.feed(data):
                if first_t is None:
                    first_t = time.monotonic()
                seqs.check(f.seq)
                pat = bool(f.flags & protocol.F_PATTERN)
                if pat:
                    k = f.seq * len(f.x) + np.arange(len(f.x), dtype=np.int64)
                    exp = np.stack([k & 0x7FFF, (k * 3) & 0x7FFF, -(k & 0x3FFF)], axis=1)
                    if np.array_equal(f.x.astype(np.int64), exp):
                        n_ok += 1
                    else:
                        n_bad += 1
                else:
                    n_ok += 1
            for l in list(p.lines):
                print("  board:", l)
            p.lines.clear()
    finally:
        ser.write(b"P")                      # pattern off again (toggle)
        ser.write(b"X")
        ser.close()
    dt = time.monotonic() - (first_t or time.monotonic())
    fr = p.stats["frames"]
    exp_fps = config.FS / config.CHUNK
    print(f"\nframes {fr} in {dt:.1f} s = {fr / max(dt, 1e-9):.1f}/s (expected {exp_fps:.1f}/s), "
          f"{nbytes / max(dt, 1e-9) / 1000:.1f} kB/s on the wire")
    print(f"pattern check: {n_ok} ok, {n_bad} wrong{'' if pat else ' (pattern flag not seen - old firmware?)'}")
    print(f"crc errors {p.stats['crc_err']}, bad headers {p.stats['bad_hdr']}, gaps {seqs.gaps} "
          f"(lost {seqs.lost_chunks} chunks)")
    good = fr > 0 and n_bad == 0 and seqs.lost_chunks == 0 and p.stats["crc_err"] == 0 and fr / max(dt, 1e-9) > 0.97 * exp_fps
    print("LINK OK" if good else "LINK PROBLEM: see README 'link budget' (lower FS or use a faster USB-UART)")


def run_ports(a):
    from serial.tools import list_ports
    ps = list(list_ports.comports())
    if not ps:
        print("no serial ports found (driver for CP210x / CH340 installed? cable is data-capable?)")
    for p in ps:
        print(f"{p.device:28s} {p.description}  [{p.hwid}]")


# ------------------------------------------------------------------ CLI
def run_keygen(a):
    import security
    p = security.make_key(a.force)
    print(f"wrote {p}  (key id {security.fingerprint(security.load_key())})")
    print("Copy this file into Testing_week9 on EVERY laptop (USB stick / AirDrop; do not commit or post it).")
    print("Every laptop prints the same key id when it starts if the copies match.")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="mode", required=True)
    methods = ["gcc", "srp", "combined"]

    n = sub.add_parser("node", help="run one node (ESP32 on a serial port, or --replay WAV)")
    n.add_argument("--name", required=True, choices=list(config.NODES))
    n.add_argument("--port")
    n.add_argument("--wifi", action="store_true", help="board streams over Wi-Fi (mic_node_wifi.ino) instead of USB")
    n.add_argument("--board-ip", help="with --wifi: the board's IP if broadcast discovery does not work")
    n.add_argument("--board-port", type=int, help="with --wifi: the board's UDP port (default config.WIFI_PORT; tests)")
    n.add_argument("--baud", type=int, default=config.BAUD)
    n.add_argument("--send", metavar="HOST:PORT", help="fuse host, e.g. 192.168.1.20:5005")
    n.add_argument("--method", choices=methods, default=config.METHOD)
    n.add_argument("--plot", action="store_true", help="live diagnostic view")
    n.add_argument("--diag", action="store_true", help="print diagnostics every 2 s (with --calib: wiring test)")
    n.add_argument("--calib", metavar="DEG[,DEG..]", help="calibrate with a source at these node-local angles")
    n.add_argument("--secs", type=pos_float, default=5.0, help="seconds recorded per calibration angle")
    n.add_argument("--int-cal", action="store_true", help="round calibration offsets to whole samples")
    n.add_argument("--run", action="store_true",
                   help="with --calib: keep running as a node afterwards without re-opening the port")
    n.add_argument("--dry-run", action="store_true", help="calibrate but do not write calib.json")
    n.add_argument("--yes", action="store_true", help="single-angle calibration starts without Enter")
    n.add_argument("--no-calib", action="store_true", help="ignore calib.json")
    n.add_argument("--save", metavar="PREFIX", help="record continuous WAV PREFIX_<node>_<time>_all.wav (+json, mono)")
    n.add_argument("--replay", metavar="FILE", help="process a recorded *_all.wav instead of the serial port")
    n.add_argument("--fast", action="store_true", help="replay as fast as possible")
    n.add_argument("--levels", action="store_true", help="ask the board for its own mic levels every second")
    n.add_argument("--print-every", type=pos_float, default=0.5)
    n.add_argument("--quiet", action="store_true")

    f = sub.add_parser("fuse", help="fusion host: receives bearings, tracks, plots")
    f.add_argument("--nodes", type=parse_names, default=parse_names("A,B,C"))
    f.add_argument("--listen", type=int, default=config.FUSE_PORT)
    f.add_argument("--plot", action="store_true")
    f.add_argument("--trail", type=pos_float, default=config.TRAIL_S, help="seconds of trail")
    f.add_argument("--log", metavar="CSV", help="write the track to a CSV file")
    f.add_argument("--truth", type=lambda s: parse_xy(s, "--truth"), help="known static source x,y (prints error)")
    f.add_argument("--print-every", type=pos_float, default=0.5)
    f.add_argument("--web", type=int, nargs="?", const=8000, metavar="PORT", help="serve the web dashboard on this port (default 8000)")

    s = sub.add_parser("sim", help="end-to-end simulation (no hardware)")
    s.add_argument("--nodes", type=parse_names, default=parse_names("A,B,C"))
    s.add_argument("--traj", choices=["static", "line", "circle", "ellipse", "zigzag", "tour"], default="circle")
    s.add_argument("--speed", type=pos_float, default=0.6, help="m/s")
    s.add_argument("--center", type=lambda v: parse_xy(v, "--center"), default=(0.0, 1.6))
    s.add_argument("--size", type=pos_float, default=0.9, help="radius / half-length (m)")
    s.add_argument("--src", type=lambda v: parse_xy(v, "--src"), default=(1.0, 1.5), help="static source x,y")
    s.add_argument("--secs", type=pos_float, default=12.0)
    s.add_argument("--signal", choices=["noise", "pink", "speech", "harmonic", "tone", "clicks"], default="noise")
    s.add_argument("--snr", type=float, default=20.0, help="dB at 1 m from the source")
    s.add_argument("--reverb", type=int, default=1, choices=[0, 1, 2], help="image-source order")
    s.add_argument("--beta", type=float, default=0.5, help="wall reflection coefficient")
    s.add_argument("--offset", type=lambda v: [float(t) for t in v.split(",")],
                   help="uncalibrated per-channel delay (samples), e.g. 0,0,1")
    s.add_argument("--drop", type=float, default=0.0, help="fraction of node messages lost")
    s.add_argument("--latency", type=float, default=30.0, help="mean network latency (ms)")
    s.add_argument("--method", choices=methods + ["all"], default="all",
                   help="gcc | srp | combined | all (default all; --plot uses combined unless one is given)")
    s.add_argument("--seed", type=int, default=1)
    s.add_argument("--plot", action="store_true", help="animate in real time")
    s.add_argument("--trail", type=pos_float, default=config.TRAIL_S)
    s.add_argument("--web", type=int, nargs="?", const=8000, metavar="PORT", help="serve the web dashboard on this port (default 8000)")

    b = sub.add_parser("bench", help="run the benchmark scenario matrix")
    b.add_argument("--quick", action="store_true")
    b.add_argument("--only", help="run scenarios whose name contains this text")
    b.add_argument("--methods", type=lambda v: v.split(","), default=methods)
    b.add_argument("--json", help="write results to this file")

    o = sub.add_parser("offline", help="DOA + fusion on WAVs recorded with node --save")
    o.add_argument("--files", required=True)
    o.add_argument("--method", choices=methods, default=config.METHOD)
    o.add_argument("--plot", action="store_true")
    o.add_argument("--fast", action="store_true")
    o.add_argument("--trail", type=pos_float, default=config.TRAIL_S)
    o.add_argument("--truth", type=lambda v: parse_xy(v, "--truth"))
    o.add_argument("--web", type=int, nargs="?", const=8000, metavar="PORT", help="serve the web dashboard on this port (default 8000)")
    o.add_argument("--names", help="node names in file order (only if the .json sidecars are missing)")

    lt = sub.add_parser("link-test", help="check the USB serial link with the firmware's test pattern")
    lt.add_argument("--port", required=True)
    lt.add_argument("--baud", type=int, default=config.BAUD)
    lt.add_argument("--secs", type=pos_float, default=10.0)

    sub.add_parser("ports", help="list serial ports")
    kg = sub.add_parser("keygen", help="create secret.key for signed node -> fuse messages (copy it to every laptop)")
    kg.add_argument("--force", action="store_true", help="replace an existing key")

    a = ap.parse_args(argv)
    if a.mode == "sim":
        a.methods = (["combined", "srp", "gcc"] if (a.plot or a.web is not None) else methods) \
            if a.method == "all" else [a.method]
        if not (0 <= a.drop < 1):
            ap.error("--drop must be in [0, 1)")
        if a.offset is not None and len(a.offset) != 3:
            ap.error("--offset needs 3 values")
    if a.mode == "bench" and any(m not in methods for m in a.methods):
        ap.error(f"--methods must be from {methods}")
    if a.mode == "offline":
        a.name_map = {}
        if a.names:
            files = [p.strip() for p in a.files.split(",")]
            nm = parse_names(a.names)
            if len(nm) != len(files):
                ap.error("--names needs one name per file")
            a.name_map = {os.path.basename(p): n for p, n in zip(files, nm)}
    if getattr(a, "listen", 1) and not (0 < getattr(a, "listen", 1) < 65536):
        ap.error("--listen must be a UDP port number")
    if getattr(a, "web", None) is not None and not (0 < a.web < 65536):
        ap.error("--web must be a TCP port number")
    {"node": run_node, "fuse": run_fuse, "sim": run_sim, "bench": run_bench, "offline": run_offline,
     "link-test": run_link_test, "ports": run_ports, "keygen": run_keygen}[a.mode](a)


if __name__ == "__main__":
    main()
