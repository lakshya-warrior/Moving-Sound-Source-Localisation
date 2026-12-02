#!/usr/bin/env python3
"""
What-if studies for the CURRENT node setup (config.NODES), simulated with rendered audio, the live
DSP and the live triangulation.  Same style as layouts.py (node arrangements):

  uv run scenarios.py height       sound source at different heights above the nodes
  uv run scenarios.py speakers     two or three speakers playing at the same time
  uv run scenarios.py levels       nodes not on the same level: different heights, tilted boards
  uv run scenarios.py all
  uv run scenarios.py replot       redraw the PNGs from scenarios/*.json

Each writes scenarios/<study>.json (dashboard pages Height / Speakers / Levels), <study>.md
(tables + findings), <study>.csv and <study>_*.png.  About 1-4 min each (uses every CPU core).

Model: sim.py extended to 3-D, today's DSP (SRP-PHAT + GCC-PHAT check, Testing_week9).  Every mic and the source have a height, a node's board can be
tilted about a horizontal axis, walls are image sources (order 1, reflection 0.5), every mic has its
own noise, 20 dB SNR at 1 m, white-noise source.  Each test spot gets 1.5 s of audio (about 7 bearings
per node); every 0.17 s window's bearings are triangulated exactly like the live system (snapshot
fix, outlier rejection, crossing-angle / geometry / room checks).  Not modelled: floor and ceiling
reflections, the speaker's directivity, the Kalman tracker (it would smooth the numbers a little).

Hardware check: `record_session.py --source-z 1.0` / `--node-z A=0,B=0,C=0.5` on the points in
layouts/plan_points.txt, then `study.py <flat session> <other session>` (its "height" study).
"""
import argparse
import csv
import itertools
import json
import math
import os
import sys
import time
import zlib
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import config
import dsp
import fusion
import sim

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "scenarios")
NAMES = list(config.NODES)
CFG = {n: dict(pos=tuple(c["pos"]), heading_deg=float(c["heading_deg"]), mics=c["mics"]) for n, c in config.NODES.items()}
ORIG = {n: fusion.node_origin(c) for n, c in CFG.items()}
CENTRE = np.mean(list(ORIG.values()), axis=0)

TILE = 0.30
# the same known test points as layouts.py / layouts/plan_points.txt (tile corners)
POINTS = [("P11", (2, 1)), ("P12", (4, 1)), ("P13", (6, 1)), ("P21", (2, 3)), ("P22", (4, 3)), ("P23", (6, 3)),
          ("P31", (2, 5)), ("P32", (4, 5)), ("P33", (6, 5)), ("FAR1", (4, 9)), ("FAR2", (10, 5))]
EXTENT = (-1.5, 3.6, -2.1, 3.0)          # evaluated floor area around today's triangle
STEP = 0.30
NEAR = 0.35                              # map cells this close to a node are left out (as layouts.py)

SNR_DB, NOISE_RMS, BETA = 20.0, 8.0, 0.5
SECS = 1.5
_PAD = int(0.1 * config.FS)


def seed(*a):
    """Stable random seed from any values (Python's hash() of strings changes per run)."""
    return zlib.crc32(repr(a).encode()) & 0x3FFFFFFF


# ======================================================================== 3-D rendering
def mic_xyz(n, z=0.0, tilt=None):
    """World mic positions (3, 3) of node n with its mic plane at height z.  tilt = (deg, axis_deg):
    the board is rotated by deg about a horizontal axis through the array centre that points at world
    azimuth axis_deg (right-hand rule)."""
    M = sim.mic_world(CFG[n])
    P = np.column_stack([M, np.full(len(M), float(z))])
    if tilt and tilt[0]:
        th, a = math.radians(tilt[0]), math.radians(tilt[1])
        k = np.array([math.cos(a), math.sin(a), 0.0])
        c0 = P.mean(axis=0)
        v = P - c0
        P = c0 + v * math.cos(th) + np.cross(k, v) * math.sin(th) + np.outer(v @ k, k) * (1 - math.cos(th))
    return P


def render(P, src, secs, sig, gain_db=0.0, noise=True, rng=None):
    """3-channel audio at mics P (3x3 world m) from a static source src = (x, y, z); same physics as
    sim.render_node (spherical spreading, wall images, fractional delays) with true 3-D distances."""
    n = int(secs * config.FS)
    t = np.arange(n) / config.FS
    amp = NOISE_RMS * 10 ** ((SNR_DB + gain_db) / 20.0)
    traj = sim.trajectory("static", point=(float(src[0]), float(src[1])))
    y = np.zeros((n, 3))
    for refl, f in sim._image_paths(traj, 1, config.ROOM):
        p = f(np.zeros(1))[0]
        for k in range(3):
            r = math.sqrt((p[0] - P[k, 0]) ** 2 + (p[1] - P[k, 1]) ** 2 + (src[2] - P[k, 2]) ** 2)
            y[:, k] += amp * BETA ** refl / max(r, 0.1) * sim._frac_delay(sig, (t - r / config.C) * config.FS + _PAD)
    if noise:
        y += rng.standard_normal(y.shape) * NOISE_RMS
    return y


def analyse(x, n, flat=False, curves=False):
    kw = dict(elevations_deg=(0,)) if flat else {}
    return dsp.analyse_block(np.clip(np.rint(x), -32768, 32767), CFG[n]["mics"], keep_curves=curves, **kw)


def world(n, local):
    return (float(local) + CFG[n]["heading_deg"]) % 360.0


def true_bearing(n, q):
    d = np.asarray(q[:2], float) - ORIG[n]
    return math.degrees(math.atan2(d[1], d[0])) % 360.0


def obs(n, bearing, sigma):
    return dict(node=n, t=0.0, bearing=float(bearing), sigma=max(float(sigma), 1.0), origin=ORIG[n])


def fix(ob):
    f = fusion.triangulate(ob)[0] if len(ob) >= 2 else None
    return None if f is None else f


# ======================================================================== single-source worker
def eval_point(task):
    """One source position under one scenario.  task: q (x, y), zs, zn {node: z}, tilt {node: (deg, axis)},
    seed.  Returns per-window errors (None = no fix) and per-node bearing errors / valid rate."""
    rng = np.random.default_rng(task["seed"])
    q = np.asarray(task["q"], float)
    sig = sim.emission_signal("noise", SECS, rng=rng)
    E = {}
    for n in NAMES:
        P = mic_xyz(n, task["zn"].get(n, 0.0), task.get("tilt", {}).get(n))
        E[n] = analyse(render(P, (q[0], q[1], task["zs"]), SECS, sig, rng=rng), n)
    K = min(len(v) for v in E.values())
    errs, berr, val = [], {n: [] for n in NAMES}, {n: 0 for n in NAMES}
    for k in range(K):
        ob = []
        for n in NAMES:
            e = E[n][k]
            if not e.get("valid"):
                continue
            val[n] += 1
            b = world(n, e["bearing"])
            berr[n].append(abs(dsp.angdiff(b, true_bearing(n, q))))
            ob.append(obs(n, b, e["sigma"]))
        f = fix(ob)
        errs.append(None if f is None else float(np.linalg.norm(f["pos"] - q)))
    return dict(errs=errs, berr=berr, valid={n: val[n] / max(K, 1) for n in NAMES})


def eval_single_node(task):
    """One node (A) only: bearing error and valid rate for a source at azimuth/elevation/distance,
    optional tilt and flat-only DSP.  Used for the elevation and tilt sweeps."""
    rng = np.random.default_rng(task["seed"])
    n = task.get("node", NAMES[0])
    o = ORIG[n]
    d, az, el = task["d"], math.radians(task["az"]), math.radians(task["el"])
    q = (o[0] + d * math.cos(az), o[1] + d * math.sin(az), d * math.tan(el))
    sig = sim.emission_signal("noise", SECS, rng=rng)
    P = mic_xyz(n, 0.0, task.get("tilt"))
    E = analyse(render(P, q, SECS, sig, rng=rng), n, flat=task.get("flat", False))
    tb = true_bearing(n, q)
    errs = [abs(dsp.angdiff(world(n, e["bearing"]), tb)) for e in E if e.get("valid")]
    return dict(errs=errs, valid=len(errs) / max(len(E), 1))


def pool_map(fn, tasks, label):
    t0 = time.time()
    with ProcessPoolExecutor() as ex:
        out = list(ex.map(fn, tasks, chunksize=max(1, len(tasks) // (8 * (os.cpu_count() or 4)))))
    print(f"  {label}: {len(tasks)} simulations in {time.time() - t0:.0f} s", flush=True)
    return out


# ======================================================================== map studies (height, levels)
def grid():
    xs = np.round(np.arange(EXTENT[0], EXTENT[1] + 1e-9, STEP), 3)
    ys = np.round(np.arange(EXTENT[2], EXTENT[3] + 1e-9, STEP), 3)
    cells = [(i, j, (float(x), float(y))) for i, y in enumerate(ys) for j, x in enumerate(xs)
             if min(np.hypot(x - o[0], y - o[1]) for o in ORIG.values()) >= NEAR]
    return xs, ys, cells


def summarise(errs):
    e = [v for v in errs if v is not None]
    return (float(np.median(e)) if e else float("nan")), len(e) / max(1, len(errs))


def _single_task(c, q, sd):
    return dict(q=q, zs=c["zs"], zn=c["zn"], tilt=c.get("tilt", {}), seed=sd)


def run_cases(cases, label, fn=eval_point, make=_single_task, reps=3):
    """cases: list of dict(id, text, ...).  For every case, make(case, q, seed) -> a task for worker fn at
    every map cell q and every known point (reps times).  Error map + known points for each case."""
    xs, ys, cells = grid()
    pts = [(k, (tx * TILE, ty * TILE)) for k, (tx, ty) in POINTS]
    tasks, index = [], []
    for ci, c in enumerate(cases):
        for i, j, q in cells:
            tasks.append(make(c, q, seed(ci, i, j)))
            index.append((ci, "cell", (i, j)))
        for pi, (k, q) in enumerate(pts):
            for rep in range(reps):
                tasks.append(make(c, q, seed(ci, k, rep, 7)))
                index.append((ci, "pt", k))
    res = pool_map(fn, tasks, label)
    out, maps = [], {}
    for ci, c in enumerate(cases):
        med = np.full((len(ys), len(xs)), np.nan)
        rate = np.zeros_like(med)
        per_errs = {k: [] for k, _ in POINTS}
        berr = {n: [] for n in NAMES}
        valid = {n: [] for n in NAMES}
        outcome = dict(at1=0, at2=0, ghost=0, none=0)
        for (cj, kind, key), r in zip(index, res):
            if cj != ci:
                continue
            if kind == "cell":
                m, rr = summarise(r["errs"])
                med[key], rate[key] = m, rr
                for o in outcome:
                    outcome[o] += r.get(o, 0)
                for n in NAMES:
                    berr[n] += r["berr"][n]
                    valid[n].append(r["valid"][n])
            else:
                per_errs[key] += r["errs"]
        per = {k: summarise(v) for k, v in per_errs.items()}
        known = [v[0] for v in per.values() if not np.isnan(v[0])]
        inner = [per[k][0] for k in per if k.startswith("P") and not np.isnan(per[k][0])]
        all_cells = med[rate >= 0.5]
        out.append(dict(layout=c["id"], text=c["text"], zs=c.get("zs", 0.0), zn=c.get("zn", {}), tilt=c.get("tilt", {}),
                        area15=round(float(np.sum((med < 0.15) & (rate >= 0.8)) * STEP ** 2), 1),
                        area30=round(float(np.sum((med < 0.30) & (rate >= 0.8)) * STEP ** 2), 1),
                        nofix=round(float(np.sum(rate < 0.5)) * STEP ** 2, 1),
                        area_total=round(len(cells) * STEP ** 2, 1),
                        map_med_cm=round(100 * float(np.median(all_cells)), 1) if len(all_cells) else None,
                        inner_med_cm=round(100 * float(np.median(inner)), 1) if inner else None,
                        worst_known_cm=round(100 * max(known)) if known else None,
                        fixed_known=sum(1 for v in per.values() if v[1] >= 0.8), n_known=len(per),
                        bearing_med_deg={n: round(float(np.median(v)), 2) if v else None for n, v in berr.items()},
                        bearing_p95_deg={n: round(float(np.percentile(v, 95)), 1) if v else None for n, v in berr.items()},
                        node_valid_pct={n: round(100 * float(np.mean(v))) if v else None for n, v in valid.items()},
                        per={k: (None if np.isnan(v[0]) else round(100 * v[0], 1), round(100 * v[1])) for k, v in per.items()}))
        tot = sum(outcome.values())
        if tot:
            out[-1]["outcome_pct"] = {o: round(100 * v / tot) for o, v in outcome.items()}
        for k in ("gain_db", "same", "group"):
            if k in c:
                out[-1][k] = c[k]
        maps[c["id"]] = (med, rate)
        r = out[-1]
        print(f"    {c['id']:<14} area<15cm {r['area15']:5.1f} m²  <30cm {r['area30']:5.1f} m²  no-fix {r['nofix']:4.1f} m²  "
              f"inner {r['inner_med_cm']} cm  bearing {r['bearing_med_deg']}", flush=True)
    return out, maps, xs, ys


def grid_json(maps, xs, ys):
    cmg = {}
    for name, (med, rate) in maps.items():
        g = np.where(rate >= 0.5, np.round(100 * med, 1), np.nan)
        cmg[name] = [[None if np.isnan(v) else float(v) for v in row] for row in g]
    return dict(x0=float(xs[0]), y0=float(ys[0]), step=STEP, nx=len(xs), ny=len(ys), cm=cmg)


def base_json(cases_out, maps, xs, ys):
    return dict(simulated=True, generated=time.time(), tile=TILE, points=POINTS,
                nodes={n: dict(pos=list(CFG[n]["pos"]), heading=CFG[n]["heading_deg"], origin=[round(float(v), 3) for v in ORIG[n]])
                       for n in NAMES},
                origins={r["layout"]: {n: [round(float(v), 3) for v in ORIG[n]] for n in NAMES} for r in cases_out},
                snr_db=SNR_DB, secs=SECS, elevations=list(config.SRP_ELEVATIONS_DEG),
                results=cases_out, grid=grid_json(maps, xs, ys))


# ======================================================================== study 1: source height
HEIGHTS = [0.0, 0.3, 0.6, 1.0, 1.5, 2.0]


def study_height():
    print("source height: error maps ...", flush=True)
    cases = [dict(id=f"h{int(round(100 * h)):03d}", text=f"source {h:.1f} m above the nodes" if h else "source at node height",
                  zs=h, zn={n: 0.0 for n in NAMES}) for h in HEIGHTS]
    res, maps, xs, ys = run_cases(cases, "height maps")
    print("source height: elevation sweep (one node, live DSP vs no elevation search) ...", flush=True)
    els = list(range(0, 85, 5))
    tasks = [dict(d=1.5, az=az, el=el, flat=flat, seed=seed(az, el, flat))
             for flat in (False, True) for el in els for az in range(10, 360, 30)]
    r = pool_map(eval_single_node, tasks, "elevation sweep")
    sweep = {}
    for flat in (False, True):
        rows = []
        for el in els:
            sel = [x for t, x in zip(tasks, r) if t["flat"] == flat and t["el"] == el]
            e = [v for x in sel for v in x["errs"]]
            rows.append(dict(el=el, med=round(float(np.median(e)), 2) if e else None,
                             p95=round(float(np.percentile(e, 95)), 1) if e else None,
                             valid=round(100 * float(np.mean([x["valid"] for x in sel])))))
        sweep["flat" if flat else "live"] = rows
    D = base_json(res, maps, xs, ys)
    D.update(study="height", heights=HEIGHTS, sweep=dict(d=1.5, rows=sweep))
    _write("height", D)
    _md_height(D)
    _map_png("height", D, maps, xs, ys, "Position error vs source height (simulated, nodes level at 0 m)")
    _sweep_png(D)
    return D


# ======================================================================== study 3: node levels and tilt
def study_levels():
    z0 = {n: 0.0 for n in NAMES}
    A, B, C = NAMES[:3]
    cases = [
        dict(id="level", text="all nodes and the source at one level (baseline)", zs=0.0, zn=dict(z0), group="height"),
        dict(id=f"{C}_up_0.3", text=f"node {C} 0.3 m higher", zs=0.0, zn={**z0, C: 0.3}, group="height"),
        dict(id=f"{C}_up_0.6", text=f"node {C} 0.6 m higher", zs=0.0, zn={**z0, C: 0.6}, group="height"),
        dict(id=f"{C}_up_1.0", text=f"node {C} 1.0 m higher", zs=0.0, zn={**z0, C: 1.0}, group="height"),
        dict(id="steps_0.3", text=f"steps: {A} 0, {B} 0.3, {C} 0.6 m; source 0.3 m", zs=0.3, zn={A: 0.0, B: 0.3, C: 0.6}, group="height"),
        dict(id="steps_0.5", text=f"steps: {A} 0, {B} 0.5, {C} 1.0 m; source 0.5 m", zs=0.5, zn={A: 0.0, B: 0.5, C: 1.0}, group="height"),
        dict(id="table_floor", text=f"{A}, {B} on 0.75 m tables, {C} on the floor; source 0.75 m", zs=0.75,
             zn={A: 0.75, B: 0.75, C: 0.0}, group="height"),
        dict(id=f"{C}_tilt_10", text=f"node {C} tilted 10°", zs=0.0, zn=dict(z0), tilt={C: (10, 45)}, group="tilt"),
        dict(id=f"{C}_tilt_20", text=f"node {C} tilted 20°", zs=0.0, zn=dict(z0), tilt={C: (20, 45)}, group="tilt"),
        dict(id="all_tilt_10", text="every node tilted 10° (different directions)", zs=0.0, zn=dict(z0),
             tilt={A: (10, 0), B: (10, 120), C: (10, 240)}, group="tilt"),
        dict(id="tilt_10_src_0.6", text="every node tilted 10°, source 0.6 m above", zs=0.6, zn=dict(z0),
             tilt={A: (10, 0), B: (10, 120), C: (10, 240)}, group="tilt"),
    ]
    print("node levels: error maps ...", flush=True)
    res, maps, xs, ys = run_cases(cases, "level maps")
    for r, c in zip(res, cases):
        r["group"] = c["group"]
    print("node levels: tilt sweep (one node) ...", flush=True)
    tilts = [0, 5, 10, 15, 20, 30]
    tasks = [dict(d=1.5, az=az, el=el, tilt=(tl, 0), seed=seed(az, el, tl, 3))
             for el in (0, 30) for tl in tilts for az in range(0, 360, 20)]
    r = pool_map(eval_single_node, tasks, "tilt sweep")
    sweep = {}
    for el in (0, 30):
        rows = []
        for tl in tilts:
            sel = [x for t, x in zip(tasks, r) if t["el"] == el and t["tilt"][0] == tl]
            e = [v for x in sel for v in x["errs"]]
            # bias per azimuth (median per azimuth, then the worst one) = what calibration cannot remove
            per_az = [float(np.median(x["errs"])) for x in sel if x["errs"]]
            rows.append(dict(tilt=tl, med=round(float(np.median(e)), 2) if e else None,
                             worst_dir=round(max(per_az), 1) if per_az else None,
                             theory=round(tilt_theory(tl, el), 2),
                             valid=round(100 * float(np.mean([x["valid"] for x in sel])))))
        sweep[f"el{el}"] = rows
    D = base_json(res, maps, xs, ys)
    D.update(study="levels", sweep=dict(d=1.5, rows=sweep))
    _write("levels", D)
    _md_levels(D)
    _map_png("levels", D, maps, xs, ys, "Position error when the nodes are not level (simulated)")
    _tilt_png(D)
    return D


def tilt_theory(tilt_deg, el_deg):
    """Worst azimuth error (deg) over all directions of a board tilted by tilt_deg, source at elevation
    el_deg: the node reports the azimuth of the source direction seen in its own (tilted) frame."""
    th = math.radians(tilt_deg)
    Rx = np.array([[1, 0, 0], [0, math.cos(th), -math.sin(th)], [0, math.sin(th), math.cos(th)]])
    worst = 0.0
    for az in np.radians(np.arange(0, 360, 2)):
        u = np.array([math.cos(math.radians(el_deg)) * math.cos(az), math.cos(math.radians(el_deg)) * math.sin(az),
                      math.sin(math.radians(el_deg))])
        v = Rx.T @ u
        worst = max(worst, abs(dsp.angdiff(math.degrees(math.atan2(v[1], v[0])), math.degrees(az))))
    return worst


# ======================================================================== study 2: several speakers
# Today's system (SRP-PHAT + GCC-PHAT check per node, one bearing per node, one fix) with more than one
# speaker playing.  Speaker 1 is the one we want to track; speaker 2 (or 3) is an extra sound source.
S1 = (1.2, 0.9)                       # speaker 1 in the error maps: test point P22, inside the triangle


def eval_multi(task):
    """Several speakers at once.  task: srcs [(x, y, gain_db)] (the first = speaker 1), same (one signal
    through every speaker), seed.  Per window: today's fix and where it lands (at speaker 1 / at another
    speaker / ghost = at none of them / no fix); errs = distance of the fix from speaker 1."""
    rng = np.random.default_rng(task["seed"])
    srcs = task["srcs"]
    T = [np.array(s[:2], float) for s in srcs]
    secs = task.get("secs", SECS)
    sigs = [sim.emission_signal("noise", secs, rng=rng)]
    for _ in srcs[1:]:
        sigs.append(sigs[0] if task.get("same") else sim.emission_signal("noise", secs, rng=rng))
    E = {}
    for n in NAMES:
        P = mic_xyz(n)
        x = sum(render(P, (s[0], s[1], 0.0), secs, sigs[i], gain_db=s[2], noise=(i == 0), rng=rng) for i, s in enumerate(srcs))
        E[n] = analyse(x, n)
    W = min(len(v) for v in E.values())
    out = dict(win=W, at1=0, at2=0, ghost=0, none=0, errs=[], fixes=[], berr={n: [] for n in NAMES},
               valid={n: 0.0 for n in NAMES})
    for k in range(W):
        ob = []
        for n in NAMES:
            e = E[n][k]
            if not e.get("valid"):
                continue
            out["valid"][n] += 1 / W
            b = world(n, e["bearing"])
            out["berr"][n].append(abs(dsp.angdiff(b, true_bearing(n, T[0]))))
            ob.append(obs(n, b, e["sigma"]))
        f = fix(ob)
        if f is None:
            out["none"] += 1
            out["errs"].append(None)
            continue
        p = f["pos"]
        out["fixes"].append([round(float(p[0]), 3), round(float(p[1]), 3)])
        d = [float(np.linalg.norm(p - t)) for t in T]
        out["errs"].append(d[0])
        i = int(np.argmin(d))
        if d[i] >= 0.5:
            out["ghost"] += 1
        elif i == 0:
            out["at1"] += 1
        else:
            out["at2"] += 1
    return out


def _pair(c, sep, ang, g2=0.0):
    u = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
    a, b = np.asarray(c) - u * sep / 2, np.asarray(c) + u * sep / 2
    return [(float(a[0]), float(a[1]), 0.0), (float(b[0]), float(b[1]), g2)]


def _ok_srcs(srcs):
    return all(min(np.hypot(s[0] - o[0], s[1] - o[1]) for o in ORIG.values()) >= 0.4 for s in srcs)


def _agg(rows):
    W = sum(r["win"] for r in rows)
    e1 = [v for r in rows for v in r["errs"] if v is not None]
    return dict(windows=W, configs=len(rows),
                at1_pct=round(100 * sum(r["at1"] for r in rows) / max(W, 1)),
                at2_pct=round(100 * sum(r["at2"] for r in rows) / max(W, 1)),
                ghost_pct=round(100 * sum(r["ghost"] for r in rows) / max(W, 1)),
                none_pct=round(100 * sum(r["none"] for r in rows) / max(W, 1)),
                err1_med_cm=round(100 * float(np.median(e1)), 1) if e1 else None)


def _speaker_task(c, q, sd):
    srcs = [(S1[0], S1[1], 0.0), (float(q[0]), float(q[1]), c["gain_db"])]
    return dict(srcs=srcs, same=c.get("same", False), seed=sd)


def study_speakers():
    # ---- maps: speaker 1 fixed at P22; the map colour at each spot = where today's fix lands when a
    # SECOND speaker stands on that spot (distance of the fix from speaker 1)
    cases = [dict(id="one", text="only speaker 1 (baseline: speaker 2 off)", gain_db=-200.0),
             dict(id="eq", text="speaker 2 as loud as speaker 1", gain_db=0.0),
             dict(id="m3", text="speaker 2 3 dB quieter", gain_db=-3.0),
             dict(id="m6", text="speaker 2 6 dB quieter", gain_db=-6.0),
             dict(id="m10", text="speaker 2 10 dB quieter", gain_db=-10.0),
             dict(id="m20", text="speaker 2 20 dB quieter", gain_db=-20.0),
             dict(id="same", text="speaker 2 plays the SAME sound, as loud", gain_db=0.0, same=True)]
    print("speakers: error maps (speaker 1 fixed, speaker 2 moved over the floor) ...", flush=True)
    res, maps, xs, ys = run_cases(cases, "speaker maps", fn=eval_multi, make=_speaker_task, reps=2)
    # ---- curves: two equal speakers vs separation; quieter second speaker vs level; 1-3 speakers
    T = lambda tx, ty: (tx * TILE, ty * TILE)  # noqa: E731
    centres = [tuple(np.round(CENTRE, 3)), T(2, 3), T(5, 2)]
    angles = [0, 45, 90, 135]
    seps = [0.3, 0.6, 0.9, 1.2, 1.8, 2.4]
    gains = [0, -3, -6, -10, -15, -20, -30]
    tA, tB, tC = [], [], []
    for sep in seps:
        for c in centres:
            for ang in angles:
                for same in (False, True):
                    sr = _pair(c, sep, ang)
                    if _ok_srcs(sr):
                        tA.append(dict(srcs=sr, sep=sep, same=same, secs=2.0, seed=seed(sep, c, ang)))
    for g in gains:
        for c in centres:
            for ang in angles:
                sr = _pair(c, 1.2, ang, g)
                if _ok_srcs(sr):
                    tB.append(dict(srcs=sr, g=g, secs=2.0, seed=seed(g, c, ang, 1)))
    for K in (1, 2, 3):
        for c in centres:
            for rot in (0, 40, 80):
                sr = [(c[0], c[1], 0.0)] if K == 1 else [
                    (c[0] + 0.75 * math.cos(math.radians(rot + 360 * i / K)), c[1] + 0.75 * math.sin(math.radians(rot + 360 * i / K)), 0.0)
                    for i in range(K)]
                if _ok_srcs(sr):
                    tC.append(dict(srcs=sr, K=K, secs=2.0, seed=seed(K, c, rot, 2)))
    print("speakers: separation / loudness / count curves ...", flush=True)
    r = pool_map(eval_multi, tA + tB + tC, "speaker curves")
    rA, rB, rC = r[:len(tA)], r[len(tA):len(tA) + len(tB)], r[len(tA) + len(tB):]
    sepr = [dict(sep=sep, same=same, **_agg([x for t, x in zip(tA, rA) if t["sep"] == sep and t["same"] == same]))
            for same in (False, True) for sep in seps]
    loud = [dict(gain_db=g, **_agg([x for t, x in zip(tB, rB) if t["g"] == g])) for g in gains]
    count = [dict(speakers=K, **_agg([x for t, x in zip(tC, rC) if t["K"] == K])) for K in (1, 2, 3)]
    for row in count:       # with K speakers "at speaker 2" means at any speaker other than speaker 1
        row["at_any_pct"] = row["at1_pct"] + row["at2_pct"]
    exs = []
    for name, sep, g in (("equal", 1.2, 0.0), ("quieter", 1.2, -10.0)):
        t = dict(srcs=_pair(tuple(CENTRE), sep, 0, g), seed=11, secs=3.0)
        x = eval_multi(t)
        exs.append(dict(name=name, sep=sep, gain_db=g, truths=[list(s[:2]) for s in t["srcs"]], fixes=x["fixes"],
                        windows=x["win"], **{k: x[k] for k in ("at1", "at2", "ghost", "none")}))
    D = base_json(res, maps, xs, ys)
    D.update(study="speakers", speaker1=list(S1), separation=sepr, loudness=loud, count=count, examples=exs,
             centres=[list(c) for c in centres])
    _write("speakers", D)
    _md_speakers(D)
    _map_png("speakers", D, maps, xs, ys, "Tracking speaker 1 (black star) while speaker 2 stands at each spot "
             "(colour = how far today's fix lands from speaker 1)", star=S1)
    _speakers_png(D)
    return D


# ======================================================================== outputs
def _write(name, D):
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, f"{name}.json"), "w") as f:
        json.dump(D, f, default=lambda o: o.tolist() if isinstance(o, np.ndarray) else float(o))


def _csv(name, rows):
    if not rows:
        return
    keys = list(rows[0])
    with open(os.path.join(OUT, f"{name}.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: (json.dumps(v) if isinstance(v, (dict, list)) else v) for k, v in r.items()})


def _map_rows(D):
    rows = []
    for r in D["results"]:
        rows.append({"case": r["layout"], "description": r["text"], "source_z_m": r["zs"],
                     "node_z_m": r["zn"], "tilt": r["tilt"], "area_lt15cm_m2": r["area15"], "area_lt30cm_m2": r["area30"],
                     "no_fix_m2": r["nofix"], "map_median_cm": r["map_med_cm"], "inner9_median_cm": r["inner_med_cm"],
                     "worst_known_cm": r["worst_known_cm"], "known_fixed": f"{r['fixed_known']}/{r['n_known']}",
                     "bearing_median_deg": r["bearing_med_deg"], "node_valid_pct": r["node_valid_pct"],
                     **{f"{k}_cm": v[0] for k, v in r["per"].items()}})
    return rows


def _table(D):
    md = ["| Case | Area <15 cm | Area <30 cm | No-fix area | Median over map | Inner 9 points | Worst test point | "
          "Points with a fix | Bearing error (median, " + "/".join(NAMES) + ") | Node bearings valid |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    for r in D["results"]:
        md.append(f"| {r['text']} | {r['area15']} m² | {r['area30']} m² | {r['nofix']} m² | {r['map_med_cm']} cm | "
                  f"{r['inner_med_cm']} cm | {r['worst_known_cm']} cm | {r['fixed_known']}/{r['n_known']} | "
                  + " / ".join(f"{v}°" for v in r["bearing_med_deg"].values()) + " | "
                  + " / ".join(f"{v} %" for v in r["node_valid_pct"].values()) + " |")
    return md


def _header(title, D):
    return [f"# {title}", "", f"Simulated {time.strftime('%d %b %Y')} by `scenarios.py` for the node setup in config.py: "
            + "; ".join(f"{n} centre ({o['origin'][0]:.2f}, {o['origin'][1]:.2f}) m" for n, o in D["nodes"].items())
            + f". White-noise source, {SNR_DB:.0f} dB SNR at 1 m, wall echoes, {SECS} s of audio per spot, "
            "live DSP + live triangulation. Areas are counted in the "
            f"{EXTENT[1] - EXTENT[0]:.1f} m × {EXTENT[3] - EXTENT[2]:.1f} m square around the nodes "
            f"(cells closer than {NEAR} m to a node left out).", ""]


def _md_height(D):
    md = _header("What happens when the sound source is at a different height", D)
    md += ["## Error over the floor for each source height", "", *_table(D), ""]
    md += ["## One node: bearing error vs elevation angle", "",
           f"Source {D['sweep']['d']} m from node A (horizontal), 12 directions, raised until it is seen at the given elevation. "
           "*Live* = the DSP as it runs now (SRP-PHAT also searches tilts 0–50°); *no elevation search* = the same DSP "
           "searching only the flat plane.", "",
           "| Elevation | Source height at 1.5 m | Live: median error | Live: 95 % | Live: bearings valid | "
           "No elevation search: median | 95 % | valid |", "|---|---|---|---|---|---|---|---|"]
    for a, b in zip(D["sweep"]["rows"]["live"], D["sweep"]["rows"]["flat"]):
        md.append(f"| {a['el']}° | {1.5 * math.tan(math.radians(a['el'])):.2f} m | {a['med']}° | {a['p95']}° | {a['valid']} % | "
                  f"{b['med']}° | {b['p95']}° | {b['valid']} % |")
    md += ["", "## Why", "",
           "- Each node's three mics lie in one flat plane, so a node measures only the horizontal direction. A source "
           "above the plane at elevation φ shortens every mic-pair delay by cos φ (cos 30° = 0.87, cos 60° = 0.5).",
           "- SRP-PHAT searches tilts of 0–50°, so it absorbs that shrink and keeps the horizontal bearing right; "
           "GCC-PHAT's direction fit rejects itself when the delays fall below 0.6× the flat value (about 53°).",
           "- So what matters is the elevation angle seen by each node, φ = atan(height difference / horizontal distance). "
           "A source 1 m up is at 34° from 1.5 m away (fine) but 63° from 0.5 m away (outside the search): around every "
           "node there is a 'cone' of radius ≈ height / tan 50° ≈ 0.84 × height where that node fails, and the fix "
           "then rests on the other two nodes.",
           "- Above and below are mirror images for a flat array (identical delays), so a source 1 m below the nodes "
           "behaves exactly like one 1 m above. The system reports x, y only; height cannot be measured with 3 mics in a plane.",
           "- Not modelled: floor/ceiling echoes (they come from the same horizontal direction, so they mainly cost a little "
           "coherence) and the speaker's directivity (a speaker pointing at the ceiling sends less sound to the nodes).", ""]
    with open(os.path.join(OUT, "height.md"), "w") as f:
        f.write("\n".join(md) + "\n")
    _csv("height", _map_rows(D))
    print("\n".join(md))


def _md_levels(D):
    md = _header("What happens when the nodes are not on the same level", D)
    md += ["## Error over the floor", "", "Heights are of each node's mic plane and of the source, in metres; node x, y stay "
           "where config.py says (measure them straight below the board).", "", *_table(D), ""]
    md += ["## One tilted node: bearing error vs tilt", "",
           f"Node A tilted about the x axis, source {D['sweep']['d']} m away in 18 directions. *Worst direction* = the largest "
           "median error over the 18 directions, i.e. the bias calibration at one angle cannot remove. *Theory* = worst "
           "error of the direction seen in the tilted frame.", "",
           "| Tilt | Source level: median | worst direction | theory | Source at 30° elevation: median | worst direction | theory |",
           "|---|---|---|---|---|---|---|"]
    for a, b in zip(D["sweep"]["rows"]["el0"], D["sweep"]["rows"]["el30"]):
        md.append(f"| {a['tilt']}° | {a['med']}° | {a['worst_dir']}° | {a['theory']}° | {b['med']}° | {b['worst_dir']}° | {b['theory']}° |")
    md += ["", "## Why", "",
           "- **Different heights:** fusion works on the floor plan, and each node reports a horizontal bearing, so a "
           "node that is higher or lower simply sees the source at an elevation angle. The DSP searches 0–50° of "
           "elevation, so this costs almost nothing until the source is steeply above or below that node "
           "(horizontal distance less than about 0.84 × the height difference), where that node drops out.",
           "- **Tilted (not levelled) boards** are worse per degree: the mic plane no longer matches the plane the DSP "
           "assumes, so a source in one direction is reported a few degrees off, and the error changes with direction "
           "(calibration at one angle cannot remove it). It is small when the source is level with the board "
           "(≈ tilt²/115 degrees: 10° tilt → under 1°) but grows quickly when the source is also above or below "
           "(≈ tilt × tan(elevation): 10° tilt at 30° elevation → about 5–6°).",
           "- Practical rule: keep each board level to within about 5° (a phone level app), measure every node's x, y "
           "at the floor directly below its Mic1, and keep the source within about ±45° elevation of every node "
           "(horizontal distance ≥ height difference).", ""]
    with open(os.path.join(OUT, "levels.md"), "w") as f:
        f.write("\n".join(md) + "\n")
    _csv("levels", _map_rows(D))
    print("\n".join(md))


def _md_speakers(D):
    md = ["# What happens with more than one speaker", "",
          f"Simulated {time.strftime('%d %b %Y')} by `scenarios.py` with today's system (Testing_week9: SRP-PHAT with a "
          "GCC-PHAT check at every node, one bearing per node, one snapshot fix). Independent white-noise speakers "
          f"unless stated, {SNR_DB:.0f} dB SNR at 1 m, wall echoes, live DSP + live triangulation.", "",
          "Where today's fix lands, per 0.17 s window: **at speaker 1** (within 50 cm), **at speaker 2**, "
          "**ghost** (a fix, but within 50 cm of no speaker), or **no fix** (the system refused).", "",
          f"## Error maps: speaker 1 fixed at ({S1[0]}, {S1[1]}) m, speaker 2 at every spot of the floor", "",
          "Colour = median distance of the fix from speaker 1; *Area <30 cm* = floor area where speaker 2 can stand "
          "without disturbing the tracking of speaker 1.", "",
          "| Case | Area <15 cm | Area <30 cm | No-fix area | Fix at speaker 1 / 2 / ghost / none (whole map) | "
          "Bearing error to speaker 1 (" + "/".join(NAMES) + ") |", "|---|---|---|---|---|---|"]
    for r in D["results"]:
        o = r.get("outcome_pct", {})
        md.append(f"| {r['text']} | {r['area15']} m² | {r['area30']} m² | {r['nofix']} m² | "
                  f"{o.get('at1')} / {o.get('at2')} / {o.get('ghost')} / {o.get('none')} % | "
                  + " / ".join(f"{v}°" for v in r["bearing_med_deg"].values()) + " |")
    md += ["", "## Two equal speakers: how far apart (3 centres × 4 orientations)", "",
           "| Apart | Different sounds: at 1 / at 2 / ghost / none | Same sound: at 1 / at 2 / ghost / none |", "|---|---|---|"]
    for sep in sorted({r["sep"] for r in D["separation"]}):
        a = next(r for r in D["separation"] if r["sep"] == sep and not r["same"])
        b = next(r for r in D["separation"] if r["sep"] == sep and r["same"])
        md.append(f"| {sep} m | {a['at1_pct']} / {a['at2_pct']} / {a['ghost_pct']} / {a['none_pct']} % | "
                  f"{b['at1_pct']} / {b['at2_pct']} / {b['ghost_pct']} / {b['none_pct']} % |")
    md += ["", "## Second speaker quieter (1.2 m apart)", "",
           "| Speaker 2 level | At speaker 1 | At speaker 2 | Ghost | No fix | Median distance from speaker 1 |", "|---|---|---|---|---|---|"]
    for r in D["loudness"]:
        md.append(f"| {r['gain_db']} dB | {r['at1_pct']} % | {r['at2_pct']} % | {r['ghost_pct']} % | {r['none_pct']} % | {r['err1_med_cm']} cm |")
    md += ["", "## One, two, three equal speakers (on a 0.75 m circle)", "",
           "| Speakers | Fix at one of them | Ghost | No fix |", "|---|---|---|---|"]
    for r in D["count"]:
        md.append(f"| {r['speakers']} | {r['at_any_pct']} % | {r['ghost_pct']} % | {r['none_pct']} % |")
    md += ["", "## Why", "",
           "- The system assumes ONE source. Each node sends its single strongest direction. PHAT whitening makes "
           "every frequency vote for whichever speaker is stronger *at that node*, so each node locks onto its "
           "nearest (or loudest) speaker.",
           "- When the nodes lock onto different speakers their bearing lines disagree. With 3 nodes the outlier "
           "test drops one bearing and the fix lands on the speaker the other two agree on; if no two agree, or the "
           "lines cross badly, there is no fix (most common) or a fix where nobody stands (a ghost).",
           "- A second speaker hurts most when it is about as loud as speaker 1 and closer than speaker 1 to one "
           "or more nodes. About 6–10 dB quieter (half the loudness or less) and the system simply follows "
           "speaker 1; standing next to speaker 1 just pulls the fix toward the middle of the two.",
           "- The same sound through two speakers behaves like one source with a strong echo: the nodes see a "
           "blend of both directions, so the fix lands between them or is rejected.",
           "- Tracking several speakers at once needs a different algorithm (several directions per node and a "
           "matching step in fusion); it is not part of the week 9 system.", ""]
    with open(os.path.join(OUT, "speakers.md"), "w") as f:
        f.write("\n".join(md) + "\n")
    rows = [dict(experiment="map", setting=r["text"], area_lt30cm_m2=r["area30"], no_fix_m2=r["nofix"], **r.get("outcome_pct", {}))
            for r in D["results"]]
    rows += [dict(experiment="separation_same_sound" if r["same"] else "separation", setting=r["sep"], at1=r["at1_pct"],
                  at2=r["at2_pct"], ghost=r["ghost_pct"], none=r["none_pct"]) for r in D["separation"]]
    rows += [dict(experiment="speaker2_db", setting=r["gain_db"], at1=r["at1_pct"], at2=r["at2_pct"], ghost=r["ghost_pct"],
                  none=r["none_pct"]) for r in D["loudness"]]
    rows += [dict(experiment="speakers", setting=r["speakers"], at1=r["at_any_pct"], ghost=r["ghost_pct"], none=r["none_pct"])
             for r in D["count"]]
    keys = ["experiment", "setting", "area_lt30cm_m2", "no_fix_m2", "at1", "at2", "ghost", "none"]
    _csv("speakers", [{k: r.get(k) for k in keys} for r in rows])
    print("\n".join(md))


# ---------------------------------------------------------------- figures
def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False, "font.size": 9,
                         "axes.titlelocation": "left"})
    return plt


def _map_png(name, D, maps, xs, ys, title, star=None):
    plt = _plt()
    from matplotlib.colors import LinearSegmentedColormap
    cmap = LinearSegmentedColormap.from_list("olive", ["#f4f3ea", "#c9d08f", "#8a9a3c", "#4b5a1c", "#1f260a"])
    cmap.set_bad("#bdbcb4")
    res = D["results"]
    cols = 4
    rows = math.ceil(len(res) / cols)
    fig, axs = plt.subplots(rows, cols, figsize=(3.8 * cols, 3.9 * rows), squeeze=False)
    for ax in axs.flat[len(res):]:
        ax.axis("off")
    im = None
    for ax, r in zip(axs.flat, res):
        med, rate = maps[r["layout"]]
        img = np.where(rate >= 0.5, np.clip(100 * med, 0, 50), np.nan)
        im = ax.imshow(img, origin="lower", extent=(xs[0] - STEP / 2, xs[-1] + STEP / 2, ys[0] - STEP / 2, ys[-1] + STEP / 2),
                       cmap=cmap, vmin=0, vmax=50, interpolation="nearest")
        for i, n in enumerate(NAMES):
            o = ORIG[n]
            ax.plot(*o, "s", ms=7, color=["#2a78d6", "#eb6834", "#1baf7a"][i % 3], mec="white", mew=1.1)
            z = r["zn"].get(n, 0.0)
            tl = r["tilt"].get(n)
            lab = n + (f" {z:+.2f} m" if z else "") + (f" tilt {tl[0]}°" if tl else "")
            ax.annotate(lab, o, xytext=(5, 5), textcoords="offset points", fontsize=7, weight="bold")
        for k, (tx, ty) in POINTS:
            ax.plot(tx * TILE, ty * TILE, "+", ms=6, mew=1.2, color="#c43b3b")
        if star is not None:
            ax.plot(*star, "*", ms=13, color="#111", mec="white", mew=0.8)
        import textwrap
        ax.set_title("\n".join(textwrap.wrap(r["text"], 42)), fontsize=8)
        ax.set_aspect("equal")
        ax.tick_params(labelsize=7)
        ax.text(0.02, 0.02, f"<15 cm: {r['area15']} m²\n<30 cm: {r['area30']} m²", transform=ax.transAxes, fontsize=7,
                va="bottom", bbox=dict(fc="white", ec="none", alpha=0.8))
    fig.colorbar(im, ax=axs, shrink=0.6, label="median position error (cm); grey = no reliable fix")
    fig.suptitle(title + ". Squares = nodes, red + = test points", fontsize=10)
    fig.savefig(os.path.join(OUT, f"{name}_maps.png"), dpi=120, bbox_inches="tight")
    plt.close(fig)


def _sweep_png(D):
    plt = _plt()
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.4))
    for key, col, lab in (("live", "#5d6c2b", "live DSP (searches 0–50°)"), ("flat", "#c43b3b", "no elevation search")):
        rows = D["sweep"]["rows"][key]
        ax[0].plot([r["el"] for r in rows], [r["med"] if r["med"] is not None else np.nan for r in rows], "o-", color=col, label=lab)
        ax[1].plot([r["el"] for r in rows], [r["valid"] for r in rows], "o-", color=col, label=lab)
    for a in ax:
        a.axvspan(0, 50, color="#e4e7cf", alpha=0.5, lw=0)
        a.set_xlabel("elevation of the source seen from the node (°)")
    ax[0].set_ylabel("median bearing error (°)")
    ax[1].set_ylabel("bearings valid (%)")
    ax[0].set_title("Bearing error vs elevation (one node, 1.5 m)")
    ax[1].set_title("How often the node gives a bearing")
    ax[0].legend(frameon=False)
    fig.savefig(os.path.join(OUT, "height_elevation.png"), dpi=140, bbox_inches="tight")
    plt.close(fig)


def _tilt_png(D):
    plt = _plt()
    fig, ax = plt.subplots(figsize=(6, 3.4))
    for key, col, lab in (("el0", "#5d6c2b", "source level with the node"), ("el30", "#c98500", "source at 30° elevation")):
        rows = D["sweep"]["rows"][key]
        ax.plot([r["tilt"] for r in rows], [r["worst_dir"] for r in rows], "o-", color=col, label=lab + ": worst direction")
        ax.plot([r["tilt"] for r in rows], [r["theory"] for r in rows], "--", color=col, alpha=0.7, label=lab + ": theory")
    ax.set_xlabel("board tilt (°)")
    ax.set_ylabel("bearing error (°)")
    ax.set_title("Tilted node: bearing error")
    ax.legend(frameon=False, fontsize=7)
    fig.savefig(os.path.join(OUT, "levels_tilt.png"), dpi=140, bbox_inches="tight")
    plt.close(fig)


def _speakers_png(D):
    plt = _plt()
    fig, ax = plt.subplots(1, 3, figsize=(15, 3.8))
    cols = dict(at1="#2a78d6", at2="#eb6834", ghost="#c43b3b", none="#999999")
    labs = dict(at1="at speaker 1", at2="at speaker 2", ghost="ghost (at nobody)", none="no fix")
    for a_, rows, key, xl, title in ((ax[0], [r for r in D["separation"] if not r["same"]], "sep", "distance between the speakers (m)",
                                      "Two equal speakers (different sounds)"),
                                     (ax[1], D["loudness"], "gain_db", "speaker 2 level relative to speaker 1 (dB)",
                                      "Speaker 2 quieter (1.2 m apart)")):
        x = np.arange(len(rows))
        bottom = np.zeros(len(rows))
        for o in ("at1", "at2", "ghost", "none"):
            v = np.array([r[f"{o}_pct"] for r in rows], float)
            a_.bar(x, v, bottom=bottom, color=cols[o], label=labs[o], width=0.7)
            bottom += v
        a_.set_xticks(x)
        a_.set_xticklabels([str(r[key]) for r in rows])
        a_.set_xlabel(xl)
        a_.set_ylabel("% of windows")
        a_.set_title(title)
    ax[0].legend(frameon=False, fontsize=7, loc="upper left", bbox_to_anchor=(0, -0.2), ncol=4)
    ex = D["examples"][0]
    for i, n in enumerate(NAMES):
        ax[2].plot(*D["nodes"][n]["origin"], "s", ms=8, color=["#2a78d6", "#eb6834", "#1baf7a"][i % 3])
    for p in ex["fixes"]:
        ax[2].plot(*p, "o", color="#c43b3b", alpha=0.5, ms=5)
    for i, t in enumerate(ex["truths"]):
        ax[2].plot(*t, "+", ms=14, mew=2.2, color="#22251a")
        ax[2].annotate(f"speaker {i + 1}", t, xytext=(6, -12), textcoords="offset points", fontsize=8)
    ax[2].set_aspect("equal")
    ax[2].set_title(f"Example: two equal speakers {ex['sep']} m apart, red = today's fixes")
    fig.savefig(os.path.join(OUT, "speakers.png"), dpi=140, bbox_inches="tight")
    plt.close(fig)


# ======================================================================== main
def replot():
    """Redraw every PNG from the saved scenarios/*.json (no simulation)."""
    for name in ("height", "speakers", "levels"):
        p = os.path.join(OUT, f"{name}.json")
        if not os.path.isfile(p):
            continue
        with open(p) as f:
            D = json.load(f)
        g = D["grid"]
        xs = np.round(g["x0"] + g["step"] * np.arange(g["nx"]), 3)
        ys = np.round(g["y0"] + g["step"] * np.arange(g["ny"]), 3)
        maps = {}
        for k, cmg in g["cm"].items():
            a = np.array([[np.nan if v is None else v / 100 for v in row] for row in cmg])
            maps[k] = (a, np.where(np.isnan(a), 0.0, 1.0))
        if name == "height":
            _map_png("height", D, maps, xs, ys, "Position error vs source height (simulated, nodes level at 0 m)")
            _sweep_png(D)
        elif name == "levels":
            _map_png("levels", D, maps, xs, ys, "Position error when the nodes are not level (simulated)")
            _tilt_png(D)
        else:
            _map_png("speakers", D, maps, xs, ys, "Tracking speaker 1 (black star) while speaker 2 stands at each spot "
                     "(colour = how far today's fix lands from speaker 1)", star=D["speaker1"])
            _speakers_png(D)
        print(f"redrawn: {name}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("study", choices=["height", "speakers", "levels", "all", "replot"])
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    if a.study == "replot":
        return replot()
    todo = ["height", "speakers", "levels"] if a.study == "all" else [a.study]
    for s in todo:
        t0 = time.time()
        dict(height=study_height, speakers=study_speakers, levels=study_levels)[s]()
        print(f"\n{s}: done in {time.time() - t0:.0f} s -> {OUT}/{s}.json, {s}.md, {s}.csv, PNGs\n", flush=True)


if __name__ == "__main__":
    sys.exit(main())
