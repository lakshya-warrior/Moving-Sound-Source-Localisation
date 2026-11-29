#!/usr/bin/env python3
"""
Offline studies on recorded sessions (made with record_session.py + node --save):

  uv run study.py sessions/20261201_150000_baseline
  uv run study.py sessions/A sessions/B                 # + compare sessions (e.g. nodes at other heights)
  uv run study.py sessions/A --only nodes,two           # just some studies

Studies (results in <session>/study/study.md, CSV files and PNG figures):

  nodes    3 vs 2 nodes: the SAME recorded audio, located with all three nodes and with every pair
  scale    scalability: measured CPU per node on these recordings -> how many nodes one laptop and
           the network can carry; and simulated accuracy with 2-6 nodes around the same test points
  two      two speakers at once: the recordings of two different points are added together (sound
           adds linearly, so this is what the mics would hear with two speakers playing), then
           each node looks for two peaks in its SRP-PHAT power and two positions are solved
  algos    GCC-PHAT vs SRP-PHAT vs MUSIC vs Combined: the SAME recorded audio run through each method,
           bearing error per node, how often each gives a bearing, position error with all nodes,
           per-point winners and CPU cost
  height   nodes / speaker at different heights: compares the recorded sessions you give (their
           --node-z / --source-z), plus a simulation of the same test points with height offsets

Everything is computed from the raw audio with the same DSP as the live system; positions here
come from snapshot triangulation of each 0.17 s window (no Kalman tracker), so they are slightly
noisier than the live track.
"""
import argparse
import csv
import glob
import itertools
import json
import math
import os
import sys
import time

import numpy as np

import config
import dsp
import fusion
import node
import sim

ALL = ("nodes", "scale", "two", "height", "algos")
METHODS = ("gcc", "srp", "music", "combined")
METHOD_NAMES = {"gcc": "GCC-PHAT", "srp": "SRP-PHAT", "music": "MUSIC", "combined": "Combined (srp+gcc+music)"}


# ======================================================================== loading
class Session:
    def __init__(self, folder):
        self.folder = folder
        with open(os.path.join(folder, "session.json")) as f:
            s = json.load(f)
        self.s = s
        self.label = s.get("label") or os.path.basename(folder)
        cfg = s["config"]
        self.names = cfg["names"]
        self.room = cfg.get("room") or config.ROOM
        geo = s.get("geometry") or {}
        self.nodes = {}
        for n in self.names:
            c = cfg["nodes"][n]
            g = geo.get(n) or {}
            self.nodes[n] = dict(pos=c["pos"], heading_deg=c["heading"], mics=c.get("mics_local") or config.NODES[n]["mics"],
                                 origin=np.array(c["origin"], float), cal=g.get("cal") or c.get("cal") or [0, 0, 0],
                                 z=float(g.get("z", 0.0)))
        self.source_z = float(s.get("source_z", 0.0))
        skip = set(s.get("skip") or [])
        self.points = []
        for r in s["steps"]:
            st = r["step"]
            ts = [v["now"] for v in r["samples"] if v.get("now") is not None]
            if st["kind"] != "point" or st["name"] in skip or len(ts) < 5:
                continue
            self.points.append(dict(name=st["name"], truth=np.array(st["xy"], float), t0=min(ts), t1=max(ts)))
        self.audio = {}
        for p in sorted(glob.glob(os.path.join(folder, "audio", "*_all.wav"))):
            x, fs, meta = node.load_wav(p)
            if meta.get("t_first_fuse") is None or meta.get("node") not in self.nodes:
                print(f"  skipping {os.path.basename(p)}: no node name or fusion-clock time")
                continue
            if fs != config.FS:
                sys.exit(f"{p}: {fs} Hz but config.FS = {config.FS}")
            self.audio.setdefault(meta["node"], []).append((meta["t_first_fuse"], x))

    def segment(self, n, t0, t1):
        for start, x in self.audio.get(n, []):
            i0, i1 = int(round((t0 - start) * config.FS)), int(round((t1 - start) * config.FS))
            if i0 >= 0 and i1 <= len(x) and i1 - i0 > config.FS:
                return x[i0:i1]
        return None

    def segments(self, pt):
        segs = {n: self.segment(n, pt["t0"], pt["t1"]) for n in self.names}
        if any(v is None for v in segs.values()):
            return None
        L = min(len(v) for v in segs.values())
        return {n: v[:L] for n, v in segs.items()}

    def usable(self):
        return [p for p in self.points if self.segments(p) is not None]

    def world(self, n, local):
        return (local + self.nodes[n]["heading_deg"]) % 360.0

    def true_bearing(self, n, xy):
        o = self.nodes[n]["origin"]
        return math.degrees(math.atan2(xy[1] - o[1], xy[0] - o[0])) % 360.0


def doa(sess, n, x, keep_curves=False):
    c = sess.nodes[n]
    return dsp.analyse_block(x, c["mics"], cal=c["cal"], keep_curves=keep_curves)


def fix_from(obs, room):
    f, _ = fusion.triangulate(obs, room=room) if len(obs) >= 2 else (None, "")
    return None if f is None else f["pos"]


def obs_of(sess, n, bearing_world, sigma, k):
    return dict(node=n, t=0.17 * k, bearing=float(bearing_world), sigma=max(float(sigma), 1.0), origin=sess.nodes[n]["origin"])


def stats(err):
    e = np.asarray([v for v in err if v is not None], float)
    if not len(e):
        return dict(n=0, median=None, p95=None)
    return dict(n=len(e), median=float(np.median(e)), p95=float(np.percentile(e, 95)))


def cm(v):
    return "–" if v is None else f"{100 * v:.0f}"


# ======================================================================== 1. 3 vs 2 nodes
def study_nodes(sess, out):
    pts = sess.usable()
    subsets = [tuple(sess.names)] + [c for c in itertools.combinations(sess.names, 2)]
    rows, per = [], {s: [] for s in subsets}
    avail = {s: [0, 0] for s in subsets}
    cpu = {n: [0.0, 0.0] for n in sess.names}
    ests = {}
    for p in pts:
        segs = sess.segments(p)
        e = {}
        for n in sess.names:
            t = time.perf_counter()
            e[n] = doa(sess, n, segs[n])
            cpu[n][0] += time.perf_counter() - t
            cpu[n][1] += len(segs[n]) / config.FS
        ests[p["name"]] = e
        K = min(len(v) for v in e.values())
        for s in subsets:
            errs = []
            for k in range(K):
                obs = [obs_of(sess, n, sess.world(n, e[n][k]["bearing"]), e[n][k]["sigma"], k) for n in s if e[n][k].get("valid")]
                f = fix_from(obs, sess.room)
                avail[s][1] += 1
                if f is not None:
                    avail[s][0] += 1
                    errs.append(float(np.linalg.norm(f - p["truth"])))
            st = stats(errs)
            per[s].extend(errs)
            rows.append(dict(point=p["name"], nodes="+".join(s), median_cm=cm(st["median"]), p95_cm=cm(st["p95"]),
                             fixes=st["n"], windows=K))
    _csv(os.path.join(out, "nodes_per_point.csv"), rows)
    summ = []
    for s in subsets:
        st = stats(per[s])
        summ.append(dict(nodes="+".join(s), count=len(s), median=st["median"], p95=st["p95"],
                         avail=100.0 * avail[s][0] / max(1, avail[s][1])))
    md = ["## 1. Three nodes vs two nodes", "",
          f"Same audio ({len(pts)} fixed points), located with all nodes and with each pair. One fix per 0.17 s window.", "",
          "| Nodes | Median error | 95 % within | Windows with a fix |", "|---|---|---|---|"]
    md += [f"| {r['nodes']} | {cm(r['median'])} cm | {cm(r['p95'])} cm | {r['avail']:.0f} % |" for r in summ]
    md += ["", "Per point (median error, cm):", "", "| Point | " + " | ".join("+".join(s) for s in subsets) + " |",
           "|---|" + "---|" * len(subsets)]
    for p in pts:
        md.append(f"| {p['name']} | " + " | ".join(next(r["median_cm"] for r in rows if r["point"] == p["name"] and r["nodes"] == "+".join(s))
                                                 for s in subsets) + " |")
    md += ["", "Two nodes give a fix only where their two bearing lines cross at a good angle; on or near the line "
           "joining the two nodes the lines are almost parallel and the fix fails or is far off. The third node "
           "removes those blind zones and lets the solver reject one bad bearing.", ""]
    _bar(os.path.join(out, "nodes.png"), [r["nodes"] for r in summ], [100 * (r["median"] or 0) for r in summ],
         [100 * (r["p95"] or 0) for r in summ], "position error (cm)", "3 nodes vs 2 nodes (same recordings)")
    return md, cpu, ests


# ======================================================================== 2. scalability
def study_scale(sess, out, cpu, ests, sim_secs):
    md = ["## 2. Scalability", ""]
    tot_cpu = sum(v[0] for v in cpu.values())
    tot_audio = sum(v[1] for v in cpu.values())
    per_node = tot_cpu / max(tot_audio, 1e-9)           # CPU seconds per second of one node's audio
    rms = [e.get("rms") for es in ests.values() for v in es.values() for e in v if e.get("valid")]
    snr_db = 20.0      # the nodes' own SNR figure compares with a learned noise floor, which a continuous
                       # source raises, so it is not a usable input here; 20 dB at 1 m matches our tests
    md += ["**Measured on these recordings** (this laptop):", "",
           f"- DSP load: {100 * per_node:.1f} % of one CPU core per node ({config.METHOD} method, {config.FS} Hz).",
           f"- So one laptop core could process about **{int(0.7 / max(per_node, 1e-6))} nodes** in real time "
           f"(keeping 30 % headroom); the fusion itself is negligible.",
           "- Network per node: about 6 bearing messages/s (~300 B) + 2 curve messages/s (~5 kB) = about 12 kB/s; "
           "bearings alone are under 2 kB/s, so a network carries dozens of nodes.",
           f"- Median mic level in the recordings: rms {np.median(rms):.0f}." if rms else "", ""]
    # simulated: N nodes evenly on a circle around the same centre, same mic geometry
    O = np.array([sess.nodes[n]["origin"] for n in sess.names])
    G = O.mean(axis=0)
    R = float(np.mean(np.linalg.norm(O - G, axis=1)))
    mics = sess.nodes[sess.names[0]]["mics"]
    pts = [p["truth"] for p in sess.points] or [G]
    rows = []
    rng = np.random.default_rng(3)
    for N in range(2, 7):
        ang = np.radians(90 + np.arange(N) * 360.0 / N)
        cfgs = []
        for k in range(N):
            ctr = G + R * np.array([math.cos(ang[k]), math.sin(ang[k])])
            off = np.mean(np.asarray(mics, float), axis=0)
            cfgs.append(dict(pos=tuple(ctr - off), heading_deg=0.0, mics=mics))
        errs, nfix, nwin = [], 0, 0
        for q in pts:
            traj = sim.trajectory("static", point=tuple(q))
            sig = sim.emission_signal("noise", sim_secs, rng=rng)
            E = []
            for k, c in enumerate(cfgs):
                x = sim.render_node(c, traj, sim_secs, sig, snr_db=snr_db, rng=np.random.default_rng(int(rng.integers(1 << 30))))
                E.append((c, dsp.analyse_block(x, c["mics"])))
            K = min(len(e) for _, e in E)
            for w in range(K):
                obs = [dict(node=str(i), t=0.0, bearing=float(e[w]["bearing"]), sigma=max(float(e[w]["sigma"]), 1.0),
                            origin=fusion.node_origin(c)) for i, (c, e) in enumerate(E) if e[w].get("valid")]
                f = fix_from(obs, sess.room)
                nwin += 1
                if f is not None:
                    nfix += 1
                    errs.append(float(np.linalg.norm(f - q)))
        st = stats(errs)
        rows.append(dict(nodes=N, median_cm=cm(st["median"]), p95_cm=cm(st["p95"]), fix_pct=round(100 * nfix / max(nwin, 1)),
                         cpu_core_pct=round(100 * N * per_node, 1)))
    _csv(os.path.join(out, "scale.csv"), rows)
    md += [f"**Simulated accuracy with more nodes** ({len(pts)} test points of this session, nodes evenly on a circle "
           f"of radius {R:.2f} m around the same centre, {snr_db:.0f} dB, room echo on):", "",
           "| Nodes | Median error | 95 % within | Windows with a fix | Laptop CPU (one core) |", "|---|---|---|---|---|"]
    md += [f"| {r['nodes']} | {r['median_cm']} cm | {r['p95_cm']} cm | {r['fix_pct']} % | {r['cpu_core_pct']} % |" for r in rows]
    md += ["", "More nodes mean more bearing lines crossing at good angles: fewer blind zones and smaller errors, "
           "with diminishing returns after about 4. Adding a node = same firmware + one entry in config.py + "
           "`--nodes A,B,C,D` on the fuse laptop.", ""]
    _line(os.path.join(out, "scale.png"), [r["nodes"] for r in rows],
          [float(r["median_cm"]) if r["median_cm"] != "–" else np.nan for r in rows],
          [float(r["p95_cm"]) if r["p95_cm"] != "–" else np.nan for r in rows], "number of nodes", "position error (cm)",
          "Simulated accuracy vs number of nodes")
    return md


# ======================================================================== 3. two speakers
def two_peaks(curve, step, min_sep=20.0):
    c = np.asarray(curve, float)
    n = len(c)
    loc = [i for i in range(n) if c[i] >= c[(i - 1) % n] and c[i] >= c[(i + 1) % n]]
    loc.sort(key=lambda i: -c[i])
    if not loc:
        return []
    out = [loc[0]]
    for i in loc[1:]:
        if abs(dsp.angdiff(i * step, out[0] * step)) >= min_sep:
            out.append(i)
            break
    return [(i * step, float(c[i])) for i in out]


def study_two(sess, out, max_pairs):
    pts = sess.usable()
    pairs = [(a, b) for a, b in itertools.combinations(pts, 2) if np.linalg.norm(a["truth"] - b["truth"]) >= 0.6]
    pairs.sort(key=lambda ab: -np.linalg.norm(ab[0]["truth"] - ab[1]["truth"]))
    pairs = pairs[:max_pairs]
    rows = []
    example = None
    for a, b in pairs:
        sa, sb = sess.segments(a), sess.segments(b)
        L = min(min(len(v) for v in sa.values()), min(len(v) for v in sb.values()))
        E = {n: doa(sess, n, sa[n][:L] + sb[n][:L], keep_curves=True) for n in sess.names}
        K = min(len(v) for v in E.values())
        both_seen, both_tot, single_near, single_tot = 0, 0, {"a": 0, "b": 0, "none": 0}, 0
        e2a, e2b, ok2 = [], [], 0
        for k in range(K):
            peaks = {}
            for n in sess.names:
                e = E[n][k]
                if e.get("srp_curve") is None:
                    continue
                pk = two_peaks(e["srp_curve"], 360.0 / len(e["srp_curve"]))
                if len(pk) == 2:
                    peaks[n] = [sess.world(n, d) for d, _ in pk]
                    ta, tb = sess.true_bearing(n, a["truth"]), sess.true_bearing(n, b["truth"])
                    got = lambda t: any(abs(dsp.angdiff(p, t)) < 10 for p in peaks[n])  # noqa: E731
                    both_tot += 1
                    both_seen += got(ta) and got(tb)
            # what the normal (single-source) system reports
            obs = [obs_of(sess, n, sess.world(n, E[n][k]["bearing"]), E[n][k]["sigma"], k) for n in sess.names if E[n][k].get("valid")]
            f = fix_from(obs, sess.room)
            single_tot += 1
            if f is None:
                single_near["none"] += 1
            else:
                da, db = np.linalg.norm(f - a["truth"]), np.linalg.norm(f - b["truth"])
                single_near["a" if da < db else "b"] += 1 if min(da, db) < 0.5 else 0
                single_near["none"] += 0 if min(da, db) < 0.5 else 1
            # two-source solve.  Each node offers its two strongest directions; it may give a different one to
            # each speaker, or the same one to both (two speakers too close in angle for that node to
            # separate).  Each speaker needs a fix from at least 2 nodes, and the two fixes must be distinct.
            if len(peaks) >= 2:
                best = None
                opts = {n: [(i, j) for i in range(2) for j in range(2)] for n in peaks}
                for choice in itertools.product(*[opts[n] for n in peaks]):
                    o1 = [obs_of(sess, n, peaks[n][c[0]], 3.0, k) for n, c in zip(peaks, choice)]
                    o2 = [obs_of(sess, n, peaks[n][c[1]], 3.0, k) for n, c in zip(peaks, choice)]
                    if all(c[0] == c[1] for c in choice):
                        continue                                    # one source only
                    f1, f2 = fusion.triangulate(o1, room=sess.room)[0], fusion.triangulate(o2, room=sess.room)[0]
                    if f1 is None or f2 is None or np.linalg.norm(f1["pos"] - f2["pos"]) < 0.4:
                        continue
                    sc = (f1["chi2"] + f2["chi2"]) / max(1, len(f1["used"]) + len(f2["used"]) - 4) - 0.5 * (len(f1["used"]) + len(f2["used"]))
                    if best is None or sc < best[0]:
                        best = (sc, f1["pos"], f2["pos"])
                if best is not None:
                    p1, p2 = best[1], best[2]
                    m1 = np.linalg.norm(p1 - a["truth"]) + np.linalg.norm(p2 - b["truth"])
                    m2 = np.linalg.norm(p2 - a["truth"]) + np.linalg.norm(p1 - b["truth"])
                    if m2 < m1:
                        p1, p2 = p2, p1
                    e2a.append(float(np.linalg.norm(p1 - a["truth"])))
                    e2b.append(float(np.linalg.norm(p2 - b["truth"])))
                    ok2 += (e2a[-1] < 0.3 and e2b[-1] < 0.3)
                    if example is None or (a["name"], b["name"]) == example[0]:
                        example = ((a["name"], b["name"]), a["truth"], b["truth"], (example[3] if example else []) + [(p1, p2)])
        sa_, sb_ = stats(e2a), stats(e2b)
        rows.append(dict(pair=f"{a['name']}+{b['name']}", sep_m=round(float(np.linalg.norm(a["truth"] - b["truth"])), 2),
                         both_peaks_pct=round(100 * both_seen / max(both_tot, 1)),
                         two_found_pct=round(100 * ok2 / max(K, 1)),
                         err_a_cm=cm(sa_["median"]), err_b_cm=cm(sb_["median"]),
                         single_at_a_pct=round(100 * single_near["a"] / max(single_tot, 1)),
                         single_at_b_pct=round(100 * single_near["b"] / max(single_tot, 1)),
                         single_lost_pct=round(100 * single_near["none"] / max(single_tot, 1))))
    _csv(os.path.join(out, "two_speakers.csv"), rows)
    md = ["## 3. Two speakers at once", "",
          f"Pairs of recorded points (at least 0.6 m apart) added together: {len(rows)} pairs. "
          "Both speakers equally loud (same white-noise speaker, different moments, so the two signals are independent).", "",
          "| Pair | Apart | Nodes see both directions | Both speakers within 30 cm | Median error speaker 1 | Median error speaker 2 | Normal system: at 1 / at 2 / lost |",
          "|---|---|---|---|---|---|---|"]
    md += [f"| {r['pair']} | {r['sep_m']} m | {r['both_peaks_pct']} % | {r['two_found_pct']} % | {r['err_a_cm']} cm | "
           f"{r['err_b_cm']} cm | {r['single_at_a_pct']} / {r['single_at_b_pct']} / {r['single_lost_pct']} % |" for r in rows]
    md += ["", "*Nodes see both directions*: share of node-windows whose SRP-PHAT power has its two biggest peaks "
           "within 10° of the two true directions. *Both speakers within 30 cm*: windows where the two-speaker solver "
           "(each node gives one of its two strongest directions to each speaker, each speaker fixed from 2+ nodes) put "
           "BOTH positions within 30 cm of the truth. *Normal system*: where the existing single-source "
           "pipeline puts its fix (within 50 cm of speaker 1, of speaker 2, or neither).", ""]
    if example:
        _two_map(os.path.join(out, "two_speakers.png"), sess, example)
    return md


# ======================================================================== 4. heights
def study_height(sessions, out, sim_secs):
    md = ["## 4. Nodes and speaker at different heights", ""]
    if len(sessions) > 1 or any(s.source_z or any(c["z"] for c in s.nodes.values()) for s in sessions):
        md += ["**Recorded sessions:**", "", "| Session | Node heights (m) | Speaker height (m) | Median error | 95 % within | Windows with a fix |",
               "|---|---|---|---|---|---|"]
        for s in sessions:
            errs, nfix, nwin = [], 0, 0
            for p in s.usable():
                segs = s.segments(p)
                E = {n: doa(s, n, segs[n]) for n in s.names}
                K = min(len(v) for v in E.values())
                for k in range(K):
                    obs = [obs_of(s, n, s.world(n, E[n][k]["bearing"]), E[n][k]["sigma"], k) for n in s.names if E[n][k].get("valid")]
                    f = fix_from(obs, s.room)
                    nwin += 1
                    if f is not None:
                        nfix += 1
                        errs.append(float(np.linalg.norm(f - p["truth"])))
            st = stats(errs)
            md.append(f"| {s.label} | " + ", ".join(f"{n}={c['z']:.2f}" for n, c in s.nodes.items()) +
                      f" | {s.source_z:.2f} | {cm(st['median'])} cm | {cm(st['p95'])} cm | {100 * nfix / max(nwin, 1):.0f} % |")
        md.append("")
    else:
        md += ["Only one session, all at the same height: record another session with "
               "`record_session.py --node-z A=0,B=0,C=0.5` (or `--source-z 0.5`) and run "
               "`study.py <session1> <session2>` to compare.", ""]
    s = sessions[0]
    pts = [p["truth"] for p in s.points] or [np.mean([c["origin"] for c in s.nodes.values()], axis=0)]
    cases = [("all at the same height", {n: 0.0 for n in s.names}),
             ("speaker 0.5 m above the nodes", {n: 0.5 for n in s.names}),
             ("speaker 1.0 m above the nodes", {n: 1.0 for n in s.names}),
             (f"node {s.names[-1]} 0.5 m higher than the others", {n: (-0.5 if n == s.names[-1] else 0.0) for n in s.names}),
             ("nodes at 0 / 0.3 / 0.6 m", {n: -0.3 * i for i, n in enumerate(s.names)})]
    rows = []
    rng = np.random.default_rng(5)
    for label, h in cases:
        errs, berr, nfix, nwin = [], [], 0, 0
        for q in pts:
            traj = sim.trajectory("static", point=tuple(q))
            sig = sim.emission_signal("noise", sim_secs, rng=rng)
            E = {}
            for n in s.names:
                c = s.nodes[n]
                cfg = dict(pos=c["pos"], heading_deg=c["heading_deg"], mics=c["mics"])
                x = sim.render_node(cfg, traj, sim_secs, sig, snr_db=20.0, height=h[n], rng=np.random.default_rng(int(rng.integers(1 << 30))))
                E[n] = dsp.analyse_block(x, c["mics"])
                tb = s.true_bearing(n, q)
                berr += [abs(dsp.angdiff(s.world(n, e["bearing"]), tb)) for e in E[n] if e.get("valid")]
            K = min(len(v) for v in E.values())
            for k in range(K):
                obs = [obs_of(s, n, s.world(n, E[n][k]["bearing"]), E[n][k]["sigma"], k) for n in s.names if E[n][k].get("valid")]
                f = fix_from(obs, s.room)
                nwin += 1
                if f is not None:
                    nfix += 1
                    errs.append(float(np.linalg.norm(f - q)))
        st = stats(errs)
        rows.append(dict(case=label, bearing_med_deg=round(float(np.median(berr)), 2) if berr else None,
                         median_cm=cm(st["median"]), p95_cm=cm(st["p95"]), fix_pct=round(100 * nfix / max(nwin, 1))))
    _csv(os.path.join(out, "heights_sim.csv"), rows)
    md += ["**Simulated** (this session's node layout and test points, 20 dB, room echo on; height = source "
           "above a node's mic plane):", "",
           "| Case | Median bearing error | Median position error | 95 % within | Windows with a fix |", "|---|---|---|---|---|"]
    md += [f"| {r['case']} | {r['bearing_med_deg']}° | {r['median_cm']} cm | {r['p95_cm']} cm | {r['fix_pct']} % |" for r in rows]
    md += ["", "Each node's three mics lie in one plane, so it measures the horizontal direction only. A height "
           "difference shrinks all the delays by cos(elevation); SRP-PHAT searches elevations 0–50°, so the "
           "horizontal bearing stays nearly right until the elevation gets large (close and steep). Height itself "
           "cannot be measured without a mic outside the plane.", ""]
    return md


# ======================================================================== output helpers
def _csv(path, rows):
    if not rows:
        return
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": "#e6e5d8",
                         "font.size": 10, "axes.titlelocation": "left", "axes.titleweight": "bold"})
    return plt


def _bar(path, labels, med, p95, ylabel, title):
    plt = _plt()
    fig, ax = plt.subplots(figsize=(6.5, 3.2))
    x = np.arange(len(labels))
    ax.bar(x, med, width=0.55, color="#5d6c2b", zorder=3, label="median")
    ax.plot(x, p95, "_", ms=26, mew=2.5, color="#22251a", zorder=4, label="95 % of fixes within")
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel(ylabel)
    ax.set_title(title)
    ax.legend(frameon=False)
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def _line(path, x, med, p95, xlabel, ylabel, title):
    plt = _plt()
    fig, ax = plt.subplots(figsize=(6.5, 3.2))
    ax.plot(x, med, "o-", color="#5d6c2b", lw=2, label="median")
    ax.plot(x, p95, "s--", color="#22251a", lw=1.5, label="95 % within")
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.set_title(title)
    ax.set_xticks(x)
    ax.legend(frameon=False)
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def _two_map(path, sess, ex):
    plt = _plt()
    (na, nb), ta, tb, fixes = ex
    fig, ax = plt.subplots(figsize=(5.5, 5))
    for i, n in enumerate(sess.names):
        o = sess.nodes[n]["origin"]
        ax.plot(*o, "s", ms=10, color=["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#6250d6", "#e87ba4"][i % 6])
        ax.annotate(n, o, xytext=(6, 6), textcoords="offset points", weight="bold")
    P1 = np.array([f[0] for f in fixes])
    P2 = np.array([f[1] for f in fixes])
    ax.plot(P1[:, 0], P1[:, 1], ".", color="#6250d6", alpha=0.4, label=f"found: speaker 1 ({na})")
    ax.plot(P2[:, 0], P2[:, 1], ".", color="#c98500", alpha=0.4, label=f"found: speaker 2 ({nb})")
    ax.plot(*ta, "+", ms=16, mew=2.5, color="#22251a", label="true positions")
    ax.plot(*tb, "+", ms=16, mew=2.5, color="#22251a")
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("Two speakers at once: positions found")
    ax.legend(frameon=False, fontsize=8, loc="best")
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)


# ======================================================================== 5. algorithm comparison
def study_algos(sess, out):
    pts = sess.usable()
    bear = {m: {n: [] for n in sess.names} for m in METHODS}       # |bearing error| per window, valid only
    wins = {m: {n: [0, 0] for n in sess.names} for m in METHODS}    # [valid, total]
    perr = {m: [] for m in METHODS}                                 # position errors (all nodes)
    pavail = {m: [0, 0] for m in METHODS}
    cpu = {m: [0.0, 0.0] for m in METHODS}                          # [seconds, audio seconds]
    per_point = []
    for p in pts:
        segs = sess.segments(p)
        tb = {n: sess.true_bearing(n, p["truth"]) for n in sess.names}
        row = dict(point=p["name"])
        for m in METHODS:
            E = {}
            for n in sess.names:
                t = time.perf_counter()
                E[n] = doa_method(sess, n, segs[n], m)
                cpu[m][0] += time.perf_counter() - t
                cpu[m][1] += len(segs[n]) / config.FS
            K = min(len(v) for v in E.values())
            errs = []
            for k in range(K):
                obs = []
                for n in sess.names:
                    e = E[n][k]
                    wins[m][n][1] += 1
                    if e.get("valid"):
                        wins[m][n][0] += 1
                        wb = sess.world(n, e["bearing"])
                        bear[m][n].append(abs(dsp.angdiff(wb, tb[n])))
                        obs.append(obs_of(sess, n, wb, e["sigma"], k))
                f = fix_from(obs, sess.room)
                pavail[m][1] += 1
                if f is not None:
                    pavail[m][0] += 1
                    errs.append(float(np.linalg.norm(f - p["truth"])))
            perr[m].extend(errs)
            st = stats(errs)
            row[m] = st["median"]
        per_point.append(row)
    summ = []
    for m in METHODS:
        allb = [v for n in sess.names for v in bear[m][n]]
        sb, sp = stats(allb), stats(perr[m])
        nv = sum(wins[m][n][0] for n in sess.names)
        nt = max(1, sum(wins[m][n][1] for n in sess.names))
        summ.append(dict(method=m, bearing_median_deg=sb["median"], bearing_p95_deg=sb["p95"], bearing_valid_pct=100.0 * nv / nt,
                         pos_median=sp["median"], pos_p95=sp["p95"], fix_pct=100.0 * pavail[m][0] / max(1, pavail[m][1]),
                         cpu_ms_per_s=1000.0 * cpu[m][0] / max(cpu[m][1], 1e-9)))
    _csv(os.path.join(out, "algos.csv"), [dict(method=r["method"], bearing_median_deg=r["bearing_median_deg"],
                                              bearing_p95_deg=r["bearing_p95_deg"], bearing_valid_pct=round(r["bearing_valid_pct"], 1),
                                              pos_median_m=r["pos_median"], pos_p95_m=r["pos_p95"], fix_pct=round(r["fix_pct"], 1),
                                              cpu_ms_per_audio_s=round(r["cpu_ms_per_s"], 1)) for r in summ])
    _csv(os.path.join(out, "algos_per_point.csv"), [dict(point=r["point"], **{m: r[m] for m in METHODS}) for r in per_point])
    f1 = lambda v: "–" if v is None else f"{v:.1f}"
    md = ["## 5. Algorithm comparison: GCC-PHAT vs SRP-PHAT vs MUSIC vs Combined", "",
          f"The same recorded audio ({len(pts)} fixed points, every node) run through each method. The true bearing of "
          "each node is computed from the true speaker position, so this is the error of the direction itself, before "
          "triangulation. 'Combined' is the live estimator: SRP primary, checked by GCC and MUSIC.", "",
          "**Bearing error (all nodes, windows with a valid bearing) and availability:**", "",
          "| Method | Median bearing error | 95 % within | Windows with a valid bearing |", "|---|---|---|---|"]
    md += [f"| {METHOD_NAMES[r['method']]} | {f1(r['bearing_median_deg'])}° | {f1(r['bearing_p95_deg'])}° | {r['bearing_valid_pct']:.0f} % |" for r in summ]
    md += ["", f"**Bearing error per node (median, deg; valid %):**", "",
           "| Method | " + " | ".join(f"Node {n}" for n in sess.names) + " |", "|---|" + "---|" * len(sess.names)]
    for m in METHODS:
        cells = []
        for n in sess.names:
            v, t = wins[m][n]
            cells.append(f"{f1(float(np.median(bear[m][n])) if bear[m][n] else None)}° ({100 * v / max(1, t):.0f} %)")
        md.append(f"| {METHOD_NAMES[m]} | " + " | ".join(cells) + " |")
    md += ["", "**Position error with all nodes (one fix per 0.17 s window):**", "",
           "| Method | Median error | 95 % within | Windows with a fix | CPU (ms per second of one node's audio) |", "|---|---|---|---|---|"]
    md += [f"| {METHOD_NAMES[r['method']]} | {cm(r['pos_median'])} cm | {cm(r['pos_p95'])} cm | {r['fix_pct']:.0f} % | {r['cpu_ms_per_s']:.0f} |" for r in summ]
    md += ["", "**Per point (median position error, cm; best method in bold):**", "",
           "| Point | " + " | ".join(METHOD_NAMES[m] for m in METHODS) + " |", "|---|" + "---|" * len(METHODS)]
    wincount = {m: 0 for m in METHODS}
    for r in per_point:
        vals = {m: r[m] for m in METHODS if r[m] is not None}
        best = min(vals, key=vals.get) if vals else None
        if best:
            wincount[best] += 1
        md.append(f"| {r['point']} | " + " | ".join(("**" + cm(r[m]) + "**") if m == best else cm(r[m]) for m in METHODS) + " |")
    md += ["", "Best method at the most points: " + ", ".join(f"{METHOD_NAMES[m]} {wincount[m]}" for m in METHODS) + ".", "",
           "How to read it: GCC-PHAT decides each mic pair's delay on its own and is cheapest. SRP-PHAT and MUSIC use all "
           "pairs at once; MUSIC works on the signal subspace of the 3-mic covariance and tends to give sharper peaks when "
           "the source is clean, but it is the most expensive and assumes one source. Combined takes SRP as the main "
           "estimate and uses the other two to catch or flag bad windows, so it should have the highest availability of "
           "trusted bearings. Differences smaller than the point-to-point scatter are not significant with this few points.", ""]
    plt = _plt()
    cols = {"gcc": "#c98500", "srp": "#6250d6", "music": "#0e8fa6", "combined": "#008300"}
    fig, axes = plt.subplots(1, 2, figsize=(9.5, 3.4))
    x = np.arange(len(METHODS))
    for ax, key, p95, lab, ttl in ((axes[0], "bearing_median_deg", "bearing_p95_deg", "bearing error (deg)", "Bearing error per node"),
                                   (axes[1], "pos_median", "pos_p95", "position error (cm)", "Position error (all nodes)")):
        k = 1.0 if key.startswith("bearing") else 100.0
        ax.bar(x, [k * (r[key] or 0) for r in summ], width=0.55, color=[cols[m] for m in METHODS], zorder=3, label="median")
        ax.plot(x, [k * (r[p95] or 0) for r in summ], "_", ms=26, mew=2.5, color="#22251a", zorder=4, label="95 % within")
        ax.set_xticks(x)
        ax.set_xticklabels([METHOD_NAMES[m].split(" ")[0] for m in METHODS])
        ax.set_ylabel(lab)
        ax.set_title(ttl)
    axes[0].legend(frameon=False)
    fig.savefig(os.path.join(out, "algos.png"), dpi=150, bbox_inches="tight")
    plt.close(fig)
    return md


def doa_method(sess, n, x, method):
    c = sess.nodes[n]
    return dsp.analyse_block(x, c["mics"], cal=c["cal"], method=method)


# ======================================================================== main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sessions", nargs="+", help="session folders (record_session.py); the first one is studied in full")
    ap.add_argument("--only", default=",".join(ALL), help="comma list of: " + ", ".join(ALL))
    ap.add_argument("--max-pairs", type=int, default=8, help="two-speaker study: how many point pairs")
    ap.add_argument("--sim-secs", type=float, default=3.0, help="seconds of simulated audio per point")
    a = ap.parse_args()
    which = [w.strip() for w in a.only.split(",") if w.strip()]
    bad = [w for w in which if w not in ALL]
    if bad:
        sys.exit(f"--only: unknown {bad}; choose from {ALL}")
    sessions = [Session(f) for f in a.sessions]
    s = sessions[0]
    pts = s.usable()
    print(f"{s.label}: {len(s.points)} fixed points, {len(pts)} with audio from every node "
          f"({', '.join(f'{n}: {len(s.audio.get(n, []))} file(s)' for n in s.names)})")
    if not pts:
        sys.exit("no point has audio from every node: run record_session.py --attach first (and check the coverage list)")
    out = os.path.join(s.folder, "study")
    os.makedirs(out, exist_ok=True)
    md = [f"# Offline study: {s.label}", "",
          f"Session `{os.path.basename(s.folder)}`, {len(pts)} fixed points with audio from all nodes. "
          f"Generated {time.strftime('%d %b %Y %H:%M')} by study.py.", "",
          "Nodes: " + "; ".join(f"{n} at ({c['pos'][0]:.2f}, {c['pos'][1]:.2f}) m, height {c['z']:.2f} m, cal {c['cal']}"
                                for n, c in s.nodes.items()), ""]
    cpu, ests = None, None
    if "nodes" in which or "scale" in which:
        print("study 1: 3 vs 2 nodes ...")
        m, cpu, ests = study_nodes(s, out)
        if "nodes" in which:
            md += m
    if "scale" in which:
        print("study 2: scalability (simulating 2-6 nodes) ...")
        md += study_scale(s, out, cpu, ests, a.sim_secs)
    if "two" in which:
        print("study 3: two speakers ...")
        md += study_two(s, out, a.max_pairs)
    if "algos" in which:
        print("study 5: GCC vs SRP vs MUSIC vs Combined ...")
        md += study_algos(s, out)
    if "height" in which:
        print("study 4: heights ...")
        md += study_height(sessions, out, a.sim_secs)
    with open(os.path.join(out, "study.md"), "w") as f:
        f.write("\n".join(md) + "\n")
    print("\n".join(md))
    print(f"\nwritten: {out}/study.md (+ CSV and PNG files)")


if __name__ == "__main__":
    main()
