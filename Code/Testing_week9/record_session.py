#!/usr/bin/env python3
"""
Guided RECORDING session: tells you exactly where every node and the speaker go, records what the
system measured, and keeps everything needed to re-analyse it later (study.py):

  sessions/<date>_<label>/
    session.json        everything: node geometry + calibration used, plan, step times, samples
    nodes.csv           where each node was (Mic1, heading, height, array centre, calibration)
    steps.csv           each speaker position (x, y, z) and its recording window (fusion clock)
    samples.csv         every tracker / bearing sample (~10 per second)
    report.html + PNG   the accuracy report (same as accuracy.py)
    audio/              the raw 3-mic WAVs of every node (copied in with --attach, see below)

HOW TO RUN (fuse laptop; nodes as usual but with --save so they record raw audio):

  node laptops:  uv run locate.py node --name A --port ... --calib 90 --int-cal --secs 5 --run \\
                     --save rec --send <fuse-IP>:5005
  fuse laptop:   uv run locate.py fuse --nodes A,B,C --web
                 uv run record_session.py --label baseline
                 uv run record_session.py --label baseline --plan range           # outside the triangle
                 uv run record_session.py --label raisedC --node-z A=0,B=0,C=0.5  # nodes at other heights
  afterwards:    copy each node laptop's rec_<node>_..._all.wav AND _all.json to the fuse laptop, then
                 uv run record_session.py --attach sessions/<folder> path/to/rec_A_..._all.wav ...

Heights (--node-z, --source-z) are only recorded, not used live (the tracker is 2-D); study.py
uses them to compare sessions.
"""
import argparse
import csv
import json
import math
import os
import shutil
import sys
import time
import urllib.request

import accuracy

HERE = os.path.dirname(os.path.abspath(__file__))


def get(base, path):
    with urllib.request.urlopen(base + path, timeout=3) as r:
        return json.loads(r.read().decode())


def parse_z(s, names):
    z = {n: 0.0 for n in names}
    for part in (s or "").split(","):
        if part.strip():
            k, _, v = part.partition("=")
            if k.strip() not in z:
                sys.exit(f"--node-z: unknown node {k.strip()!r}")
            z[k.strip()] = float(v)
    return z


def placement(cfg, tile, node_z):
    """Where each node goes, in metres and in tile corners."""
    print("\nNODE PLACEMENT (put the Mic1 HOLE exactly on this point; Mic1 -> Mic2 pointing along the heading)")
    for n in cfg["names"]:
        c = cfg["nodes"][n]
        x, y = c["pos"]
        t = f"tile corner ({x / tile:+.2f}, {y / tile:+.2f})" if tile not in (0, 1) else ""
        hd = c["heading"]
        d = {0: "+x (along the tile rows, to the right)", 90: "+y", 180: "-x", 270: "-y"}.get(int(round(hd)) % 360, f"{hd:.0f} deg")
        print(f"  Node {n}: Mic1 at ({x:+.2f}, {y:+.2f}) m  {t}  | Mic1->Mic2 towards {d} | height {node_z[n]:.2f} m"
              f" | array centre ({c['origin'][0]:+.2f}, {c['origin'][1]:+.2f}) m")


def write_tables(session, out):
    cfg = session["config"]
    with open(os.path.join(out, "nodes.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["node", "mic1_x", "mic1_y", "z", "heading_deg", "centre_x", "centre_y", "mic1_wx", "mic1_wy",
                    "mic2_wx", "mic2_wy", "mic3_wx", "mic3_wy", "cal_mic1", "cal_mic2", "cal_mic3", "cal_source"])
        for n in cfg["names"]:
            c = cfg["nodes"][n]
            g = session["geometry"][n]
            w.writerow([n, c["pos"][0], c["pos"][1], g["z"], c["heading"], c["origin"][0], c["origin"][1],
                        *[v for p in c["mics"] for v in p], *g["cal"], g["cal_source"]])
    with open(os.path.join(out, "steps.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["step", "kind", "x", "y", "z", "x_end", "y_end", "t_start_fuse", "t_end_fuse", "seconds", "samples"])
        for r in session["steps"]:
            s, ts = r["step"], [v["now"] for v in r["samples"] if v.get("now") is not None]
            a = s["xy"] if s["kind"] == "point" else s["a"]
            b = ["", ""] if s["kind"] == "point" else s["b"]
            w.writerow([s["name"], s["kind"], a[0], a[1], session["source_z"], b[0], b[1],
                        min(ts) if ts else "", max(ts) if ts else "", round(max(ts) - min(ts), 2) if ts else "",
                        len(r["samples"])])


def attach(folder, files):
    """Copy node WAVs (+ their .json) into folder/audio and check they cover every step."""
    with open(os.path.join(folder, "session.json")) as f:
        session = json.load(f)
    adir = os.path.join(folder, "audio")
    os.makedirs(adir, exist_ok=True)
    cover = {}
    for p in files:
        side = p[:-4] + ".json" if p.endswith(".wav") else None
        if not side or not os.path.exists(side):
            sys.exit(f"{p}: needs its sidecar {side} (copy both files from the node laptop)")
        with open(side) as f:
            meta = json.load(f)
        shutil.copy2(p, adir)
        shutil.copy2(side, adir)
        n, t0 = meta.get("node"), meta.get("t_first_fuse")
        if t0 is None:
            print(f"  ! {os.path.basename(p)}: no fusion-clock time (the node was not connected to fuse when it "
                  "started recording) - study.py cannot cut it into steps")
            continue
        cover.setdefault(n, []).append((t0, t0 + meta.get("samples", 0) / meta.get("fs", 12000)))
        print(f"  copied {os.path.basename(p)} (node {n}, {meta.get('samples', 0) / meta.get('fs', 12000):.0f} s)")
    print("\ncoverage (which steps have audio from which node):")
    names = session["config"]["names"]
    for r in session["steps"]:
        ts = [v["now"] for v in r["samples"] if v.get("now") is not None]
        if not ts:
            continue
        a, b = min(ts), max(ts)
        have = [n for n in names if any(s <= a and b <= e for s, e in cover.get(n, []))]
        print(f"  {r['step']['name']:<8} {'all nodes' if len(have) == len(names) else 'MISSING ' + ','.join(sorted(set(names) - set(have)))}")
    print(f"\nnext:  uv run study.py {folder}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--label", default="session", help="short name, e.g. baseline, range, raisedC")
    ap.add_argument("--plan", default="default", help="default | range | path to a plan file (see accuracy.py)")
    ap.add_argument("--tile", type=float, default=0.30)
    ap.add_argument("--secs", type=float, default=15.0, help="recording time per fixed point")
    ap.add_argument("--settle", type=float, default=3.0)
    ap.add_argument("--walk-speed", type=float, default=0.25)
    ap.add_argument("--hands-free", type=float, default=0.0, metavar="SEC")
    ap.add_argument("--node-z", help="node heights in m above the floor, e.g. A=0,B=0,C=0.5 (default all 0)")
    ap.add_argument("--source-z", type=float, default=0.0, help="speaker height above the nodes' level (m)")
    ap.add_argument("--notes", default="", help="free text stored with the session")
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--web", type=int, default=8000)
    ap.add_argument("--out", help="output folder (default sessions/<date>_<time>_<label>)")
    ap.add_argument("--attach", metavar="FOLDER", help="copy node WAV files into FOLDER/audio and check coverage")
    ap.add_argument("files", nargs="*", help="with --attach: rec_<node>_..._all.wav files")
    a = ap.parse_args()

    if a.attach:
        if not a.files:
            sys.exit("--attach FOLDER needs the WAV files after it")
        return attach(a.attach, a.files)

    base = f"http://{a.host}:{a.web}"
    try:
        cfg = get(base, "/api/config")
    except Exception as e:
        sys.exit(f"cannot reach the dashboard at {base} ({e}). Start fuse first: uv run locate.py fuse --nodes A,B,C --web")
    names = cfg["names"]
    node_z = parse_z(a.node_z, names)
    if a.plan == "default":
        plan = accuracy.default_plan(cfg, a.tile)
    elif a.plan == "range":
        plan = accuracy.read_plan(os.path.join(HERE, "plan_range.txt"), a.tile)
    else:
        plan = accuracy.read_plan(a.plan, a.tile)

    placement(cfg, a.tile, node_z)
    print(f"\nSPEAKER: white noise, speaker {a.source_z:+.2f} m relative to the nodes' level, pointing up.")
    accuracy.print_plan(plan, cfg, a.tile)

    # calibration each node is actually using (sent by week 9 nodes in their diag messages)
    geometry = {}
    for n in names:
        try:
            nv = get(base, f"/api/node/{n}")
        except Exception:
            nv = {}
        cal = nv.get("node_cal")
        src = "node" if cal else "fuse calib.json"
        geometry[n] = dict(z=node_z[n], cal=cal or cfg["nodes"][n]["cal"], cal_source=src)
        if not cal:
            print(f"  ! node {n}: no live calibration received yet (is it running and hearing sound?); "
                  f"storing this laptop's calib.json value {cfg['nodes'][n]['cal']}")
    print("REMINDER: every node must be running with --save, or there will be no raw audio to re-analyse.\n")

    started = time.time()
    steps = []
    try:
        accuracy.run_test(a, base, cfg, plan, steps)
    except (KeyboardInterrupt, EOFError):
        print("\nstopped early - saving the steps that finished")
    if not steps:
        sys.exit("no step recorded - nothing written")
    # refresh the calibration: it may have arrived after the start
    for n in names:
        try:
            cal = get(base, f"/api/node/{n}").get("node_cal")
            if cal:
                geometry[n].update(cal=cal, cal_source="node")
        except Exception:
            pass
    out = a.out or os.path.join(HERE, "sessions", time.strftime("%Y%m%d_%H%M%S", time.localtime(started)) + "_" +
                                "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in a.label))
    session = dict(started=started, label=a.label, notes=a.notes, config=cfg, plan=plan, steps=steps,
                   geometry=geometry, source_z=a.source_z,
                   args=dict(tile=a.tile, secs=a.secs, settle=a.settle, walk_speed=a.walk_speed,
                             hands_free=a.hands_free, source="record_session"))
    accuracy.write_outputs(session, out)          # session.json, samples.csv, summary.json, report
    write_tables(session, out)
    os.makedirs(os.path.join(out, "audio"), exist_ok=True)
    with open(os.path.join(out, "audio", "README.txt"), "w") as f:
        f.write("Copy each node laptop's rec_<node>_<time>_all.wav and _all.json here with\n"
                f"  uv run record_session.py --attach {out} <files>\n")
    print(f"\nsaved: {out}\nnext: copy the nodes' rec_*_all.wav + rec_*_all.json files, then\n"
          f"  uv run record_session.py --attach {out} <the files>")


if __name__ == "__main__":
    main()
