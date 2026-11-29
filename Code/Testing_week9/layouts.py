#!/usr/bin/env python3
"""
Which node layout works best?  Compares node arrangements (current triangle, small, large, straight
line, right angle, flat triangle, very close) on the SAME known test points.

  uv run layouts.py simulate              # prediction now: maps + table in layouts/  (about 2 min)
  uv run layouts.py show line             # where to put the nodes for one layout + config.py lines
  uv run layouts.py compare sessions/*    # real recordings, one session per layout (see below)

Hardware procedure for each layout:
  1. `uv run layouts.py show <layout>`: put each node's Mic1 hole on the printed tile corner,
     Mic1->Mic2 along +x, and paste the printed NODES lines into config.py on the FUSE laptop (node
     laptops only need their mics/heading, which do not change).
  2. Restart fuse; calibrate and start the nodes as usual with --save rec.
  3. `uv run record_session.py --label <layout> --plan layouts/plan_points.txt`, then attach the WAVs.
  4. After all layouts: `uv run layouts.py compare sessions/<...>` (one folder per layout).

Simulation model: each node's bearing = true direction + a fixed per-node bias (±1.5°, like our
calibrated hardware) + random noise (2.5° std, our measured jitter is 0.2–3°), fused with the real
triangulation code (same outlier and geometry rules as the live system).  A second, slower check
renders actual audio (room echo, noise) at the test points and runs the full DSP.
"""
import argparse
import csv
import json
import math
import os
import sys
import time

import numpy as np

import config
import dsp
import fusion
import sim

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "layouts")
TILE = 0.30
G = np.array([1.2, 0.9])                 # common centre (tile corner 4, 3), the centre of today's triangle
MICS = config.NODES["A"]["mics"]          # same board geometry for every layout


def snap(p):
    return [round(round(v / TILE) * TILE, 2) for v in p]


def ring(r):
    """3 nodes evenly on a circle of radius r around G (equilateral), snapped to tile corners."""
    return [snap(G + r * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])) for a in (210, 90, 330)]


# Mic1 positions (m).  Every layout keeps heading 0 (Mic1->Mic2 along +x).
LAYOUTS = {
    "current":    dict(nodes=[[0.0, 0.0], [0.9, 2.1], [2.1, 0.9]], text="today's triangle, sides 1.7–2.3 m"),
    "small":      dict(nodes=ring(0.6), text="equilateral, sides ≈1 m"),
    "very_close": dict(nodes=ring(0.3), text="all within ≈0.5 m"),
    "large":      dict(nodes=ring(2.4), text="equilateral, sides ≈4 m"),
    "line":       dict(nodes=[[-0.6, 0.9], [1.2, 0.9], [3.0, 0.9]], text="straight line, 1.8 m apart"),
    "right_angle": dict(nodes=[[0.0, -0.3], [0.0, 2.1], [2.4, -0.3]], text="L shape, 2.4 m legs"),
    "flat":       dict(nodes=[[-0.6, 0.6], [1.2, 1.2], [3.0, 0.6]], text="very obtuse triangle (almost a line)"),
}
NAMES = ["A", "B", "C"]

# Known test points (tile corners), the same for every layout: a 3 x 3 grid around the centre plus
# two farther ones.  Shown in metres and tiles in plan_points.txt.
POINTS = [("P11", (2, 1)), ("P12", (4, 1)), ("P13", (6, 1)), ("P21", (2, 3)), ("P22", (4, 3)), ("P23", (6, 3)),
          ("P31", (2, 5)), ("P32", (4, 5)), ("P33", (6, 5)), ("FAR1", (4, 9)), ("FAR2", (10, 5))]
SIGMA, BIAS = 2.5, 1.5
EXTENT = (-1.8, 4.2, -2.1, 3.9)              # evaluated area: 6 m x 6 m around the centre
STEP = 0.15


def node_cfgs(layout):
    return {n: dict(pos=tuple(p), heading_deg=0.0, mics=MICS) for n, p in zip(NAMES, LAYOUTS[layout]["nodes"])}


def origins(layout):
    return {n: fusion.node_origin(c) for n, c in node_cfgs(layout).items()}


def fix_errors(O, q, bias, rng, draws):
    """Errors (m) of `draws` simulated fixes of a source at q; None = no fix (rejected)."""
    out = []
    for _ in range(draws):
        obs = []
        for n, o in O.items():
            d = q - o
            if np.hypot(*d) < 0.3:
                continue
            b = math.degrees(math.atan2(d[1], d[0])) + bias[n] + rng.normal(0, SIGMA)
            obs.append(dict(node=n, t=0.0, bearing=b % 360, sigma=SIGMA, origin=o))
        f = fusion.triangulate(obs)[0] if len(obs) >= 2 else None
        out.append(None if f is None else float(np.linalg.norm(f["pos"] - q)))
    return out


def summarise(errs):
    e = [v for v in errs if v is not None]
    return (float(np.median(e)) if e else np.nan), len(e) / max(1, len(errs))


def simulate(draws, audio_secs):
    os.makedirs(OUT, exist_ok=True)
    xs = np.arange(EXTENT[0], EXTENT[1] + 1e-9, STEP)
    ys = np.arange(EXTENT[2], EXTENT[3] + 1e-9, STEP)
    pts = {k: np.array(v) * TILE for k, v in POINTS}
    results, maps = [], {}
    for name, L in LAYOUTS.items():
        t0 = time.time()
        O = origins(name)
        rng = np.random.default_rng(7)
        bias = {n: float(v) for n, v in zip(NAMES, rng.uniform(-BIAS, BIAS, 3))}
        med = np.full((len(ys), len(xs)), np.nan)
        rate = np.zeros_like(med)
        for i, y in enumerate(ys):
            for j, x in enumerate(xs):
                q = np.array([x, y])
                if min(np.linalg.norm(q - o) for o in O.values()) < 0.35:
                    continue
                m, r = summarise(fix_errors(O, q, bias, rng, draws))
                med[i, j], rate[i, j] = m, r
        good15 = np.nansum((med < 0.15) & (rate >= 0.8)) * STEP ** 2
        good30 = np.nansum((med < 0.30) & (rate >= 0.8)) * STEP ** 2
        nofix = np.nansum(rate < 0.5) * STEP ** 2
        per = {}
        for k, q in pts.items():
            per[k] = summarise(fix_errors(O, q, bias, rng, max(draws, 60)))
        known = [v[0] for v in per.values() if not np.isnan(v[0])]
        inner = [per[k][0] for k in per if k.startswith("P") and not np.isnan(per[k][0])]
        sides = sorted(np.linalg.norm(O[a] - O[b]) for a, b in (("A", "B"), ("B", "C"), ("A", "C")))
        results.append(dict(layout=name, text=L["text"], sides=f"{sides[0]:.1f}/{sides[1]:.1f}/{sides[2]:.1f}",
                            area15=round(good15, 1), area30=round(good30, 1), nofix=round(nofix, 1),
                            inner_med_cm=round(100 * np.median(inner), 1) if inner else None,
                            worst_known_cm=round(100 * max(known), 0) if known else None,
                            fixed_known=sum(1 for v in per.values() if v[1] >= 0.8), n_known=len(per),
                            per={k: (None if np.isnan(v[0]) else round(100 * v[0], 1), round(100 * v[1])) for k, v in per.items()}))
        maps[name] = (med, rate)
        print(f"  {name:<12} done in {time.time() - t0:4.0f} s: area <15 cm {good15:.1f} m², <30 cm {good30:.1f} m²", flush=True)
    audio = audio_check(audio_secs) if audio_secs > 0 else {}
    for r in results:
        r["audio_med_cm"] = audio.get(r["layout"])
    write_outputs(results, maps, xs, ys, pts)
    return results


def audio_check(secs):
    """Full simulation: rendered audio (room echo, noise) at the known points -> real DSP -> triangulation."""
    print("audio-level check (renders sound at each known point for each layout) ...", flush=True)
    out = {}
    for name in LAYOUTS:
        cfgs = node_cfgs(name)
        O = origins(name)
        rng = np.random.default_rng(11)
        errs, nwin = [], 0
        for _, (tx, ty) in POINTS[:9]:
            q = np.array([tx, ty]) * TILE
            traj = sim.trajectory("static", point=tuple(q))
            sig = sim.emission_signal("noise", secs, rng=rng)
            E = {}
            for n, c in cfgs.items():
                x = sim.render_node(c, traj, secs, sig, snr_db=20.0, rng=np.random.default_rng(int(rng.integers(1 << 30))))
                E[n] = dsp.analyse_block(x, c["mics"])
            K = min(len(v) for v in E.values())
            for k in range(K):
                obs = [dict(node=n, t=0.0, bearing=float(E[n][k]["bearing"]), sigma=max(float(E[n][k]["sigma"]), 1.0),
                            origin=O[n]) for n in NAMES if E[n][k].get("valid") and np.linalg.norm(q - O[n]) > 0.3]
                f = fusion.triangulate(obs)[0] if len(obs) >= 2 else None
                nwin += 1
                if f is not None:
                    errs.append(float(np.linalg.norm(f["pos"] - q)))
        out[name] = (f"{100 * float(np.median(errs)):.1f} cm, fix {100 * len(errs) / max(nwin, 1):.0f} %") if errs else "no fix"
        print(f"  {name:<12} audio-level: median error {out[name]}", flush=True)
    return out


def write_outputs(results, maps, xs, ys, pts):
    with open(os.path.join(OUT, "layouts.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["layout", "description", "sides_m", "area_err_lt15cm_m2", "area_err_lt30cm_m2", "area_no_fix_m2",
                    "inner_points_median_cm", "worst_known_point_cm", "known_points_fixed", "audio_check_inner_points"] +
                   [f"{k}_cm" for k, _ in POINTS])
        for r in results:
            w.writerow([r["layout"], r["text"], r["sides"], r["area15"], r["area30"], r["nofix"], r["inner_med_cm"],
                        r["worst_known_cm"], f"{r['fixed_known']}/{r['n_known']}", r["audio_med_cm"]] +
                       [r["per"][k][0] for k, _ in POINTS])
    with open(os.path.join(OUT, "plan_points.txt"), "w") as f:
        f.write("# Known test points for the layout comparison (tile corners, 30 cm tiles).\n"
                "# uv run record_session.py --label <layout> --plan layouts/plan_points.txt\n")
        for k, (tx, ty) in POINTS:
            f.write(f"point {k} {tx} {ty}\n")
    grids = {}
    for name, (med, rate) in maps.items():
        g = np.where(rate >= 0.5, np.round(100 * med, 1), np.nan)
        grids[name] = [[None if np.isnan(v) else float(v) for v in row] for row in g]
    with open(os.path.join(OUT, "layouts.json"), "w") as f:
        json.dump(dict(simulated=True, generated=time.time(), layouts=LAYOUTS, points=POINTS, tile=TILE,
                       origins={k: {n: [round(float(v), 3) for v in o] for n, o in origins(k).items()} for k in LAYOUTS},
                       sigma_deg=SIGMA, bias_deg=BIAS, results=results,
                       grid=dict(x0=float(xs[0]), y0=float(ys[0]), step=STEP, nx=len(xs), ny=len(ys), cm=grids)), f)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap
    cmap = LinearSegmentedColormap.from_list("olive", ["#f4f3ea", "#c9d08f", "#8a9a3c", "#4b5a1c", "#1f260a"])
    cmap.set_bad("#bdbcb4")
    n = len(results)
    cols = 4
    rows = math.ceil(n / cols)
    fig, axs = plt.subplots(rows, cols, figsize=(4.0 * cols, 4.1 * rows), squeeze=False)
    node_col = ["#2a78d6", "#eb6834", "#1baf7a"]
    for ax in axs.flat[n:]:
        ax.axis("off")
    for ax, r in zip(axs.flat, results):
        med, rate = maps[r["layout"]]
        img = np.where(rate >= 0.5, np.clip(100 * med, 0, 50), np.nan)
        im = ax.imshow(img, origin="lower", extent=(xs[0] - STEP / 2, xs[-1] + STEP / 2, ys[0] - STEP / 2, ys[-1] + STEP / 2),
                       cmap=cmap, vmin=0, vmax=50, interpolation="nearest")
        ax.contour(xs, ys, np.where(np.isnan(med), 9, med), levels=[0.15, 0.30], colors=["#ffffff", "#22251a"], linewidths=1.0)
        for i, (nm, o) in enumerate(origins(r["layout"]).items()):
            ax.plot(*o, "s", ms=8, color=node_col[i], mec="white", mew=1.2)
        for k, q in pts.items():
            ax.plot(*q, "+", ms=7, mew=1.3, color="#c43b3b")
        ax.set_title(f"{r['layout']}\n{r['text']}", fontsize=9, loc="left")
        ax.set_xlim(EXTENT[0], EXTENT[1])
        ax.set_ylim(EXTENT[2], EXTENT[3])
        ax.set_aspect("equal")
        ax.tick_params(labelsize=7)
        ax.text(0.02, 0.02, f"<15 cm: {r['area15']} m²\n<30 cm: {r['area30']} m²", transform=ax.transAxes, fontsize=8,
                va="bottom", bbox=dict(fc="white", ec="none", alpha=0.8))
    fig.colorbar(im, ax=axs, shrink=0.6, label="median position error (cm); grey = no reliable fix")
    fig.suptitle(f"Position error by node layout (simulated, bearings ±{SIGMA}° noise, ±{BIAS}° bias). "
                 "Squares = nodes, red + = known test points, white line 15 cm, black line 30 cm", fontsize=10)
    fig.savefig(os.path.join(OUT, "layouts_map.png"), dpi=130, bbox_inches="tight")
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(7, 3.4))
    order = sorted(results, key=lambda r: -r["area30"])
    y = np.arange(len(order))[::-1]
    ax.barh(y, [r["area30"] for r in order], color="#a8b277", height=0.6, label="error < 30 cm", zorder=3)
    ax.barh(y, [r["area15"] for r in order], color="#5d6c2b", height=0.6, label="error < 15 cm", zorder=4)
    ax.set_yticks(y)
    ax.set_yticklabels([r["layout"] for r in order])
    ax.set_xlabel("usable area (m²) inside the 6 m × 6 m test area")
    ax.legend(frameon=False, loc="lower right")
    ax.grid(axis="x", color="#e6e5d8")
    ax.spines[["top", "right"]].set_visible(False)
    ax.set_title("Usable area per layout (simulated)", loc="left", weight="bold")
    fig.savefig(os.path.join(OUT, "layouts_area.png"), dpi=150, bbox_inches="tight")
    plt.close(fig)


def show(name):
    if name not in LAYOUTS:
        sys.exit(f"unknown layout {name!r}; choose from {', '.join(LAYOUTS)}")
    print(f"{name}: {LAYOUTS[name]['text']}\nPut each node's Mic1 HOLE on this tile corner, Mic1 -> Mic2 along +x:")
    for n, p in zip(NAMES, LAYOUTS[name]["nodes"]):
        print(f"  {n}: ({p[0]:+.2f}, {p[1]:+.2f}) m  = tile corner ({p[0] / TILE:+.0f}, {p[1] / TILE:+.0f})")
    print("\nconfig.py on the FUSE laptop, NODES (keep your measured mics lists):")
    for n, p in zip(NAMES, LAYOUTS[name]["nodes"]):
        print(f'    "{n}": dict(pos=({p[0]}, {p[1]}), heading_deg=0.0, mics=..., cal=[0.0, 0.0, 0.0]),')
    print("\nthen: uv run record_session.py --label " + name + " --plan layouts/plan_points.txt")


def compare(folders):
    import study
    rows = []
    for f in folders:
        s = study.Session(f)
        errs, nfix, nwin, per = [], 0, 0, {}
        for p in s.usable():
            segs = s.segments(p)
            E = {n: study.doa(s, n, segs[n]) for n in s.names}
            K = min(len(v) for v in E.values())
            pe = []
            for k in range(K):
                obs = [study.obs_of(s, n, s.world(n, E[n][k]["bearing"]), E[n][k]["sigma"], k) for n in s.names if E[n][k].get("valid")]
                fx = study.fix_from(obs, s.room)
                nwin += 1
                if fx is not None:
                    nfix += 1
                    pe.append(float(np.linalg.norm(fx - p["truth"])))
            errs += pe
            per[p["name"]] = round(100 * float(np.median(pe))) if pe else None
        e = np.array(errs)
        rows.append((s.label, len(per), round(100 * float(np.median(e))) if len(e) else None,
                     round(100 * float(np.percentile(e, 95))) if len(e) else None, round(100 * nfix / max(nwin, 1)), per))
    print("| Session (layout) | Points | Median error | 95 % within | Windows with a fix |\n|---|---|---|---|---|")
    for r in rows:
        print(f"| {r[0]} | {r[1]} | {r[2]} cm | {r[3]} cm | {r[4]} % |")
    print("\nPer point (median cm):")
    for r in rows:
        print(f"  {r[0]}: " + ", ".join(f"{k} {v}" for k, v in r[5].items()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("simulate")
    s.add_argument("--draws", type=int, default=30, help="random trials per map cell")
    s.add_argument("--audio-secs", type=float, default=2.0, help="seconds per point for the audio check (0 = skip)")
    w = sub.add_parser("show")
    w.add_argument("layout")
    c = sub.add_parser("compare")
    c.add_argument("sessions", nargs="+")
    a = ap.parse_args()
    if a.cmd == "simulate":
        res = simulate(a.draws, a.audio_secs)
        print("\n| Layout | Sides (m) | Area <15 cm | Area <30 cm | No-fix area | Inner 9 points median | Worst known point | Known points with a fix | Audio check |")
        print("|---|---|---|---|---|---|---|---|---|")
        for r in res:
            print(f"| {r['layout']} | {r['sides']} | {r['area15']} m² | {r['area30']} m² | {r['nofix']} m² | {r['inner_med_cm']} cm | "
                  f"{r['worst_known_cm']} cm | {r['fixed_known']}/{r['n_known']} | {r['audio_med_cm']} |")
        print(f"\nwritten: {OUT}/layouts_map.png, layouts_area.png, layouts.csv, layouts.json, plan_points.txt")
    elif a.cmd == "show":
        show(a.layout)
    else:
        compare(a.sessions)


if __name__ == "__main__":
    main()
