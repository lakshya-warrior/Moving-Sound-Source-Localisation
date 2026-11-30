#!/usr/bin/env python3
"""
Guided accuracy test + report (week 8).

Run it on any laptop while `locate.py fuse ... --web` is running.  It tells you where to put the
speaker (fixed points, then straight walks between two points), records what the tracker says
through the dashboard's /api/state, and writes a folder with a report:

  uv run accuracy.py                          # default plan made from the node positions
  uv run accuracy.py --show-plan              # only print the plan (to mark the floor), no test
  uv run accuracy.py --plan myplan.txt        # your own points / walks
  uv run accuracy.py --hands-free 8           # no keyboard: 8 s to move between steps (one person)
  uv run accuracy.py --host 192.168.1.20      # fuse laptop is another machine
  uv run accuracy.py --report accuracy_20261115_180000    # rebuild the report from a saved run
  uv run accuracy.py --redo accuracy_20261115_180000 --steps W1,W3   # record only these steps again

Plan file (one step per line, '#' comments).  Numbers are TILES (see --tile, default 0.30 m;
use --tile 1 to write metres).  The tile grid starts at the world origin (0, 0) of config.py:

  point centre 5 3
  point nearA  2 1
  walk  W1     2 2   8 2        # walk in a straight line from (2,2) to (8,2)

What is measured
  fixed point : error of the track (and of the raw snapshot fixes) from the true point:
                bias (mean position - truth), spread (jitter around the mean), RMSE, median, 95 %;
                per node: bearing error against the true bearing from that node's array centre.
  walk        : cross-track error (distance of the track from the taped line - needs no timing)
                and along-track lag, assuming a constant walking speed between the two key presses.
"""
import argparse
import base64
import csv
import io
import json
import math
import os
import sys
import threading
import time
import urllib.request

import numpy as np

NODE_COLORS = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#6250d6", "#e34948"]
EST, INK, INK2, INK3, GRID, SURFACE = "#6250d6", "#0b0b0b", "#52514e", "#85847e", "#ebe9e3", "#fcfcfb"
TRACKED = ("confirmed",)


def angdiff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def get_json(base, path, timeout=2.0):
    with urllib.request.urlopen(base + path, timeout=timeout) as r:
        return json.loads(r.read().decode())


# ------------------------------------------------------------------ plan
def default_plan(cfg, tile):
    names = cfg["names"]
    O = np.array([cfg["nodes"][n]["origin"] for n in names], float)
    if len(names) < 2:
        sys.exit("the default plan needs at least 2 nodes; write a plan file (--plan)")
    G = O.mean(axis=0)

    def snap(p):
        p = np.asarray(p, float)
        return tuple(np.round(p / tile) * tile) if tile > 0 else tuple(p)

    raw = [("centre", G)]
    raw += [(f"near{n}", G + 0.5 * (O[i] - G)) for i, n in enumerate(names)]
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            raw.append((f"side{names[i]}{names[j]}", G + 0.6 * (0.5 * (O[i] + O[j]) - G)))
    plan, seen = [], []
    for name, p in raw:
        q = snap(p)
        if any(math.dist(q, s) < 1e-6 for s in seen) or min(np.linalg.norm(O - q, axis=1)) < 0.35:
            continue
        seen.append(q)
        plan.append(dict(kind="point", name=name, xy=[float(q[0]), float(q[1])]))
    near = [s for s in plan if s["name"].startswith("near")]
    for k in range(len(near) if len(near) > 2 else len(near) - 1):
        a, b = near[k], near[(k + 1) % len(near)]
        plan.append(dict(kind="walk", name=f"W{k + 1}", a=a["xy"], b=b["xy"]))
    return plan


def parse_plan(text, tile, src="plan"):
    """Plan text -> list of steps.  Raises ValueError with the line number on a bad line."""
    plan = []
    for ln, line in enumerate(text.splitlines(), 1):
        t = line.split("#", 1)[0].replace("->", " ").replace(",", " ").split()
        if not t:
            continue
        try:
            v = [float(x) * tile for x in t[2:]]
            if t[0] == "point" and len(v) == 2:
                plan.append(dict(kind="point", name=t[1][:16], xy=v))
            elif t[0] == "walk" and len(v) == 4:
                plan.append(dict(kind="walk", name=t[1][:16], a=v[:2], b=v[2:]))
            else:
                raise ValueError
        except (ValueError, IndexError):
            raise ValueError(f"{src}:{ln}: expected 'point NAME x y' or 'walk NAME x0 y0 x1 y1'")
    if not plan:
        raise ValueError(f"{src}: no steps")
    if len(plan) > 100:
        raise ValueError(f"{src}: more than 100 steps")
    return plan


def read_plan(path, tile):
    try:
        with open(path) as f:
            return parse_plan(f.read(), tile, path)
    except (OSError, ValueError) as e:
        sys.exit(str(e))


def where(p, tile):
    s = f"({p[0]:+.2f}, {p[1]:+.2f}) m"
    if tile > 0 and tile != 1:
        s += f"  = tile corner ({p[0] / tile:+.4g}, {p[1] / tile:+.4g})"
    return s


def print_plan(plan, cfg, tile):
    print("\nnodes (array centre = the point bearings are measured from):")
    for n in cfg["names"]:
        c = cfg["nodes"][n]
        print(f"  {n}: Mic1 at ({c['pos'][0]:+.2f}, {c['pos'][1]:+.2f}) m, heading {c['heading']:.0f} deg, "
              f"centre ({c['origin'][0]:+.2f}, {c['origin'][1]:+.2f}) m")
    print("\ntest plan:")
    for i, s in enumerate(plan, 1):
        if s["kind"] == "point":
            print(f"  {i:2d}. point {s['name']:<8} {where(s['xy'], tile)}")
        else:
            print(f"  {i:2d}. walk  {s['name']:<8} {where(s['a'], tile)}  ->  {where(s['b'], tile)}"
                  f"   [{math.dist(s['a'], s['b']):.2f} m]")
    print()


# ------------------------------------------------------------------ recording
class Sampler:
    """Turns successive dashboard states (/api/state) into test samples.  Used by the terminal test
    (Poller) and by the web test page (web.TestRun)."""

    def __init__(self, names):
        self.names = names
        self.last_fix, self.last_valid = None, {}

    def sample(self, st, w):
        tr, fx = st.get("track"), st.get("fix")
        s = dict(w=round(w, 3), now=st.get("now"), state="none", x=None, y=None, std=None, fx=None, fy=None,
                 b={}, cnt={})
        if tr:
            s.update(state=tr["state"], x=tr["x"], y=tr["y"], std=tr["std"])
        if fx and fx.get("age") is not None and fx["age"] < 0.5 and (fx["x"], fx["y"]) != self.last_fix:
            self.last_fix = (fx["x"], fx["y"])
            s.update(fx=fx["x"], fy=fx["y"])
        for n in self.names:
            nd = (st.get("nodes") or {}).get(n)
            if not nd:
                continue
            s["cnt"][n] = [nd.get("n_msgs") or 0, nd.get("n_valid") or 0]
            if nd.get("n_valid") != self.last_valid.get(n) and nd.get("bearing") is not None and nd.get("fresh"):
                s["b"][n] = [nd["bearing"], nd.get("sigma")]
            self.last_valid[n] = nd.get("n_valid")
        return s


class Poller(threading.Thread):
    """Polls /api/state and keeps the samples of the step that is being recorded."""

    def __init__(self, base, names):
        super().__init__(daemon=True)
        self.base, self.names = base, names
        self.lock = threading.Lock()
        self.rec = None
        self.last_now, self.last_fix, self.last_valid = None, None, {}
        self.latest, self.fail = None, 0
        self.sampler = Sampler(names)
        self.stop = False

    def run(self):
        while not self.stop:
            t0 = time.time()
            try:
                st = get_json(self.base, "/api/state", 1.5)
                self.fail = 0
            except Exception:
                self.fail += 1
                time.sleep(0.3)
                continue
            if st.get("now") is not None and st.get("now") != self.last_now:
                self.last_now = st["now"]
                self._sample(st, t0)
            time.sleep(max(0.0, 0.08 - (time.time() - t0)))

    def _sample(self, st, w):
        smp = self.sampler.sample(st, w)
        with self.lock:
            self.latest = smp
            if self.rec is not None:
                self.rec.append(smp)

    def begin(self):
        with self.lock:
            self.rec = []

    def end(self):
        with self.lock:
            out, self.rec = self.rec or [], None
        return out


def countdown(secs, what):
    t_end = time.time() + secs
    while True:
        left = t_end - time.time()
        if left <= 0:
            break
        print(f"\r    {what}: {left:4.1f} s ", end="", flush=True)
        time.sleep(min(0.2, left))
    print(f"\r    {what}: done      ", flush=True)


def quick(step, samples):
    r = analyse_step(step, samples, {}, [])
    if step["kind"] == "point":
        if r["n"] == 0:
            return "NO confirmed track during this step (is the sound loud enough? are all nodes sending?)"
        return (f"tracked {r['tracked_pct']:.0f} %, mean ({r['mean'][0]:+.2f}, {r['mean'][1]:+.2f}) m, "
                f"bias {100 * r['bias']:.0f} cm, spread {100 * r['spread']:.0f} cm, RMSE {100 * r['rmse']:.0f} cm")
    if r["n"] == 0:
        return "NO confirmed track during this walk"
    return (f"tracked {r['tracked_pct']:.0f} %, {r['duration']:.1f} s at {r['speed']:.2f} m/s, "
            f"cross-track RMSE {100 * r['cross_rmse']:.0f} cm (max {100 * r['cross_max']:.0f} cm)")


def run_test(a, base, cfg, plan, steps):
    """Appends one record per finished step to `steps` (so an interrupted run keeps what it has)."""
    poll = Poller(base, cfg["names"])
    poll.start()
    t0 = time.time()
    while poll.latest is None and time.time() - t0 < 5:
        time.sleep(0.1)
    if poll.latest is None:
        sys.exit("the dashboard answers but publishes no state yet - is fuse running?")
    hf = a.hands_free
    print("Keep the white noise playing for the whole test, speaker at the height of the boards.")
    if hf:
        print(f"Hands-free: you get {hf:.0f} s to move before each step.  A bell rings at every cue.\n")
    else:
        print("When asked to press Enter you can also type:  r = redo the previous step,  q = stop and write the report.\n")
    i = 0
    while i < len(plan):
        s = plan[i]
        head = f"[{i + 1}/{len(plan)}] "
        if s["kind"] == "point":
            print(f"{head}POINT {s['name']}: put the speaker at {where(s['xy'], a.tile)}")
        else:
            L = math.dist(s["a"], s["b"])
            T = max(L / a.walk_speed, 1.0)
            print(f"{head}WALK {s['name']}: carry the playing speaker along a straight line, {L:.2f} m in about {T:.0f} s")
            print(f"    START: {where(s['a'], a.tile)}")
            print(f"    END  : {where(s['b'], a.tile)}")
            print("    1. Hold the speaker over the START point.")
            if not hf:
                print("    2. Press Enter and keep still until GO appears.")
                print(f"    3. On GO, move slowly and steadily to the END point (count to {T:.0f}).")
                print("    4. Press Enter the moment the speaker is over the END point.")
                print("       (went wrong? type r then Enter at step 4 and this walk is repeated)")
        if hf:
            countdown(hf, "move there")
        else:
            cmd = input("    Enter when the speaker is "
                        + ("there > " if s["kind"] == "point" else "over the START point > ")).strip().lower()
            if cmd == "q":
                break
            if cmd == "r" and steps:
                steps.pop()
                i -= 1
                continue
        countdown(a.settle, "hold still (settling)")
        rec = dict(step=s)
        if s["kind"] == "point":
            poll.begin()
            countdown(a.secs, "recording")
            rec["samples"] = poll.end()
        else:
            print("\a    >>> GO: move to the END point now, slow and steady <<<", flush=True)
            poll.begin()
            rec["t0"] = time.time()
            again = False
            if hf:
                countdown(math.dist(s["a"], s["b"]) / a.walk_speed, "walking (arrive when this hits 0)")
            else:
                again = input("    Enter when the speaker is over the END point (r = repeat this walk) > ").strip().lower() == "r"
            rec["t1"] = time.time()
            rec["samples"] = poll.end()
            if again:
                print("    discarded - this walk starts again\n")
                continue
        print("\a    " + quick(dict(s, t0=rec.get("t0"), t1=rec.get("t1")), rec["samples"]) + "\n", flush=True)
        if poll.fail > 10:
            print("    WARNING: the dashboard stopped answering", flush=True)
        steps.append(rec)
        i += 1
    poll.stop = True


# ------------------------------------------------------------------ analysis
def _stats(P, truth):
    """Error statistics of points P (n,2) against one true point."""
    P = np.asarray(P, float).reshape(-1, 2)
    if len(P) == 0:
        return dict(n=0)
    e = np.linalg.norm(P - truth, axis=1)
    m = P.mean(axis=0)
    return dict(n=int(len(P)), mean=[float(m[0]), float(m[1])], bias=float(np.linalg.norm(m - truth)),
                bias_xy=[float(m[0] - truth[0]), float(m[1] - truth[1])],
                spread=float(math.sqrt(np.mean(np.sum((P - m) ** 2, axis=1)))),
                rmse=float(math.sqrt(np.mean(e ** 2))), median=float(np.median(e)),
                p95=float(np.percentile(e, 95)), max=float(e.max()))


def analyse_step(step, samples, nodes, pool):
    """Returns the result dict of one step; appends per-sample errors to pool (for the overall CDF)."""
    trk = [s for s in samples if s["state"] in TRACKED and s["x"] is not None]
    out = dict(kind=step["kind"], name=step["name"], n_samples=len(samples),
               tracked_pct=100.0 * len(trk) / len(samples) if samples else 0.0)
    P = np.array([[s["x"], s["y"]] for s in trk], float).reshape(-1, 2)
    if step["kind"] == "point":
        q = np.array(step["xy"], float)
        out.update(truth=[float(q[0]), float(q[1])], **_stats(P, q))
        F = np.array([[s["fx"], s["fy"]] for s in samples if s["fx"] is not None], float).reshape(-1, 2)
        out["fix"] = _stats(F, q)
        out["pts"] = P.round(3).tolist()
        if len(P):
            pool.extend(np.linalg.norm(P - q, axis=1).tolist())
        out["bearing"] = {}
        for n, c in nodes.items():
            o = c["origin"]
            exp = math.degrees(math.atan2(q[1] - o[1], q[0] - o[0])) % 360.0
            errs = [angdiff(s["b"][n][0], exp) for s in samples if n in s["b"]]
            cnt = [s["cnt"][n] for s in samples if n in s["cnt"]]
            msgs = cnt[-1][0] - cnt[0][0] if len(cnt) > 1 else 0
            valid = cnt[-1][1] - cnt[0][1] if len(cnt) > 1 else 0
            out["bearing"][n] = dict(
                expected=exp, range=float(math.dist(q, o)), n=len(errs),
                mean=float(np.mean(errs)) if errs else None, std=float(np.std(errs)) if errs else None,
                valid_pct=100.0 * valid / msgs if msgs > 0 else None, errs=[round(e, 2) for e in errs])
        return out
    A, B = np.array(step["a"], float), np.array(step["b"], float)
    L = float(np.linalg.norm(B - A))
    u = (B - A) / max(L, 1e-9)
    t0, t1 = step.get("t0"), step.get("t1")
    dur = (t1 - t0) if (t0 is not None and t1 is not None) else 0.0
    out.update(a=A.tolist(), b=B.tolist(), length=L, duration=float(dur), speed=L / dur if dur > 0 else 0.0, n=int(len(P)))
    if len(P) == 0:
        return out
    d = P - A
    along = d @ u
    cross = d[:, 0] * u[1] - d[:, 1] * u[0]            # signed: + = right of the walking direction
    over = np.where(along < 0, -along, np.where(along > L, along - L, 0.0))
    dist = np.hypot(cross, over)                        # distance to the taped segment
    tw = np.array([s["w"] for s in trk])
    true_along = np.clip((tw - t0) / max(dur, 1e-9), 0.0, 1.0) * L
    lag = along - true_along                            # - = the track is behind the speaker
    out.update(cross_rmse=float(math.sqrt(np.mean(dist ** 2))), cross_mean=float(np.mean(cross)),
               cross_max=float(dist.max()), lag_mean=float(np.mean(lag)),
               total_rmse=float(math.sqrt(np.mean(cross ** 2 + lag ** 2))),
               pts=P.round(3).tolist(), t=(tw - t0).round(2).tolist(), dist=dist.round(3).tolist())
    return out


def analyse(session):
    nodes = session["config"]["nodes"]
    pool, res = [], []
    for rec in session["steps"]:
        st = dict(rec["step"], t0=rec.get("t0"), t1=rec.get("t1"))
        res.append(analyse_step(st, rec["samples"], nodes, pool))
    pts = [r for r in res if r["kind"] == "point"]
    walks = [r for r in res if r["kind"] == "walk"]
    ok = [r for r in pts if r["n"] > 0]
    wk = [r for r in walks if r["n"] > 0]
    e = np.array(pool, float)
    overall = dict(n_points=len(pts), n_points_tracked=len(ok), n_walks=len(walks), n_walks_tracked=len(wk))
    if len(e):
        overall.update(static_rmse=float(math.sqrt(np.mean(e ** 2))), static_median=float(np.median(e)),
                       static_p95=float(np.percentile(e, 95)),
                       mean_bias=float(np.mean([r["bias"] for r in ok])),
                       mean_spread=float(np.mean([r["spread"] for r in ok])),
                       tracked_pct=float(np.mean([r["tracked_pct"] for r in pts])))
    if wk:
        allc = np.concatenate([np.array(r["dist"]) for r in wk])
        overall.update(walk_cross_rmse=float(math.sqrt(np.mean(allc ** 2))), walk_cross_max=float(allc.max()),
                       walk_lag=float(np.mean([r["lag_mean"] for r in wk])),
                       walk_tracked_pct=float(np.mean([r["tracked_pct"] for r in walks])))
    bear = {}
    for n in nodes:
        errs = np.array([v for r in pts for v in r["bearing"][n]["errs"]], float)
        vp = [r["bearing"][n]["valid_pct"] for r in pts if r["bearing"][n]["valid_pct"] is not None]
        bear[n] = dict(n=int(len(errs)), mean=float(errs.mean()) if len(errs) else None,
                       std=float(errs.std()) if len(errs) else None,
                       rms=float(math.sqrt(np.mean(errs ** 2))) if len(errs) else None,
                       valid_pct=float(np.mean(vp)) if vp else None)
    return dict(steps=res, overall=overall, bearing=bear, errors=pool)


# ------------------------------------------------------------------ figures
def _mpl():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        "font.size": 10, "axes.edgecolor": GRID, "axes.labelcolor": INK2, "xtick.color": INK3, "ytick.color": INK3,
        "axes.titlesize": 11, "axes.titleweight": "bold", "axes.titlecolor": INK, "axes.titlelocation": "left",
        "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": GRID,
        "grid.linewidth": 0.8, "axes.axisbelow": True, "figure.facecolor": SURFACE, "axes.facecolor": SURFACE,
        "savefig.facecolor": SURFACE, "legend.frameon": False, "legend.fontsize": 9, "font.family": "sans-serif"})
    return plt


def _map_axes(plt, cfg, extra):
    names = cfg["names"]
    O = np.array([cfg["nodes"][n]["origin"] for n in names], float)
    pts = np.vstack([O] + [np.asarray(e, float).reshape(-1, 2) for e in extra if len(e)])
    lo, hi = pts.min(axis=0) - 0.4, pts.max(axis=0) + 0.4
    span = hi - lo
    fig, ax = plt.subplots(figsize=(7.0, max(3.5, min(8.0, 7.0 * span[1] / max(span[0], 1e-6)))))
    ax.set_aspect("equal")
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    for i, n in enumerate(names):
        col = NODE_COLORS[i % len(NODE_COLORS)]
        ax.plot(*O[i], "s", ms=9, color=col, mec=SURFACE, mew=1.5, zorder=5, label=f"node {n}")
        ax.annotate(n, O[i], xytext=(7, 7), textcoords="offset points", color=INK, fontweight="bold")
    return fig, ax


def fig_static(plt, cfg, pts):
    allp = [np.array(r["pts"]) for r in pts if r["n"]] + [np.array([r["truth"] for r in pts])]
    fig, ax = _map_axes(plt, cfg, allp)
    first = True
    for r in pts:
        q = r["truth"]
        if r["n"]:
            P = np.array(r["pts"])
            ax.plot(P[:, 0], P[:, 1], ".", ms=3, color=EST, alpha=0.25, zorder=2,
                    label="track samples" if first else None)
            ax.plot([q[0], r["mean"][0]], [q[1], r["mean"][1]], "-", lw=1.2, color=INK2, zorder=3)
            ax.plot(*r["mean"], "o", ms=7, color=EST, mec=SURFACE, mew=1.5, zorder=4,
                    label="mean estimate" if first else None)
            first = False
        ax.plot(*q, "+", ms=13, mew=2, color=INK, zorder=6, label="true position" if r is pts[0] else None)
        ax.annotate(r["name"], q, xytext=(8, -12), textcoords="offset points", color=INK2, fontsize=9)
    ax.set_title("Fixed points: where the speaker was and where the tracker put it")
    ax.legend(loc="center left", bbox_to_anchor=(1.01, 0.5))
    return fig


def fig_walks(plt, cfg, walks):
    allp = [np.array(r["pts"]) for r in walks if r["n"]] + [np.array([r["a"] for r in walks] + [r["b"] for r in walks])]
    fig, ax = _map_axes(plt, cfg, allp)
    for k, r in enumerate(walks):
        ax.plot([r["a"][0], r["b"][0]], [r["a"][1], r["b"][1]], "--", lw=1.5, color=INK2, zorder=3,
                label="taped path" if k == 0 else None)
        ax.annotate("", r["b"], r["a"], arrowprops=dict(arrowstyle="->", color=INK2, lw=0, mutation_scale=16), zorder=3)
        mid = np.array(r["a"]) + 0.3 * (np.array(r["b"]) - np.array(r["a"]))
        ax.annotate(r["name"], mid, xytext=(6, 8), textcoords="offset points", color=INK2, fontsize=9)
        ax.plot(*r["a"], "o", ms=5, color=INK2, zorder=4)
        if r["n"]:
            P = np.array(r["pts"])
            ax.plot(P[:, 0], P[:, 1], "-", lw=2, color=EST, zorder=4, label="track" if k == 0 else None)
    ax.set_title("Walks: taped straight path (dashed, dot = start) and the track")
    ax.legend(loc="center left", bbox_to_anchor=(1.01, 0.5))
    return fig


def fig_errors(plt, pts):
    ok = [r for r in pts if r["n"]]
    fig, ax = plt.subplots(figsize=(7.0, 0.42 * len(ok) + 1.3))
    y = np.arange(len(ok))[::-1]
    med = np.array([100 * r["median"] for r in ok])
    p95 = np.array([100 * r["p95"] for r in ok])
    ax.barh(y, med, height=0.5, color=EST, zorder=3)
    ax.plot(p95, y, "|", ms=14, mew=2, color=INK2, zorder=4, label="95 % of samples below")
    for yi, m, p in zip(y, med, p95):
        ax.text(max(m, p) + 0.02 * max(p95.max(), 1), yi, f"{m:.0f} cm", va="center", color=INK, fontsize=9)
    ax.set_yticks(y)
    ax.set_yticklabels([r["name"] for r in ok], color=INK)
    ax.set_xlim(0, max(p95.max(), 1) * 1.18)
    ax.set_ylim(-0.7, len(ok) - 0.3)
    ax.set_xlabel("position error (cm)")
    ax.grid(axis="y", visible=False)
    ax.set_title("Median position error per fixed point")
    ax.legend(loc="center left", bbox_to_anchor=(1.01, 0.5))
    return fig


def fig_bearings(plt, cfg, pts):
    names = cfg["names"]
    fig, ax = plt.subplots(figsize=(7.0, 3.4))
    x = np.arange(len(pts))
    w = 0.6 / max(len(names), 1)
    for i, n in enumerate(names):
        m = [r["bearing"][n]["mean"] for r in pts]
        s = [r["bearing"][n]["std"] for r in pts]
        xs = [x[k] + (i - (len(names) - 1) / 2) * w for k in range(len(pts)) if m[k] is not None]
        ax.errorbar(xs, [v for v in m if v is not None], yerr=[v for v, mm in zip(s, m) if mm is not None],
                    fmt="o", ms=6, color=NODE_COLORS[i % len(NODE_COLORS)], ecolor=NODE_COLORS[i % len(NODE_COLORS)],
                    elinewidth=1.5, capsize=0, mec=SURFACE, mew=1.2, label=f"node {n}", zorder=3)
    ax.axhline(0, color=INK3, lw=1)
    ax.set_xticks(x)
    ax.set_xticklabels([r["name"] for r in pts], color=INK, rotation=0 if len(pts) < 8 else 30)
    ax.set_ylabel("bearing error (deg)")
    ax.grid(axis="x", visible=False)
    ax.set_title("Bearing error per node at each fixed point (mean, bar = ±1 std)")
    ax.legend(loc="center left", bbox_to_anchor=(1.01, 0.5))
    return fig


def fig_cdf(plt, errors, ov):
    e = np.sort(np.array(errors)) * 100
    fig, ax = plt.subplots(figsize=(7.0, 3.2))
    ax.plot(e, np.arange(1, len(e) + 1) / len(e) * 100, "-", lw=2, color=EST)
    for v, lab in ((100 * ov["static_median"], "median"), (100 * ov["static_p95"], "95 %")):
        ax.axvline(v, color=INK3, lw=1, ls=":")
        ax.text(v, 4, f" {lab}: {v:.0f} cm", color=INK2, fontsize=9, va="bottom")
    ax.set_xlabel("position error (cm)")
    ax.set_ylabel("share of samples below (%)")
    ax.set_xlim(0, max(e[-1], 1) * 1.05)
    ax.set_ylim(0, 101)
    ax.set_title("All fixed points together: distribution of the position error")
    return fig


def fig_walk_time(plt, walks):
    ok = [r for r in walks if r["n"]]
    fig, ax = plt.subplots(figsize=(7.0, 3.2))
    for k, r in enumerate(ok):
        ax.plot(r["t"], 100 * np.array(r["dist"]), "-", lw=2, color=NODE_COLORS[(k + 6) % len(NODE_COLORS)], label=r["name"])
    ax.set_xlabel("time since the start of the walk (s)")
    ax.set_ylabel("distance from the taped path (cm)")
    ax.set_ylim(bottom=0)
    ax.set_title("Walks: cross-track error over time")
    if len(ok) > 1:
        ax.legend(loc="center left", bbox_to_anchor=(1.01, 0.5))
    return fig


# ------------------------------------------------------------------ report
CSS = """
body{font:15px/1.5 -apple-system,'Segoe UI',Helvetica,Arial,sans-serif;color:#0b0b0b;background:#f3f2ee;margin:0}
main{max-width:900px;margin:0 auto;padding:28px 16px 60px}
h1{font-size:26px;margin:0 0 4px} h2{font-size:18px;margin:34px 0 8px} p{margin:8px 0}
.sub{color:#52514e} .note{color:#52514e;font-size:13px}
.warn{background:#fff4d6;border:1px solid #fab219;border-radius:8px;padding:10px 14px;margin:14px 0;font-weight:600}
.tiles{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;margin:14px 0}
.tile{background:#fcfcfb;border:1px solid #e2e0d9;border-radius:10px;padding:12px 14px}
.tile b{display:block;font-size:26px;line-height:1.2} .tile span{color:#52514e;font-size:13px}
table{border-collapse:collapse;width:100%;background:#fcfcfb;border:1px solid #e2e0d9;border-radius:8px;font-size:14px}
th,td{padding:6px 10px;text-align:right;border-bottom:1px solid #ebe9e3;white-space:nowrap}
th{color:#52514e;font-weight:600} th:first-child,td:first-child{text-align:left}
.scroll{overflow-x:auto} img{max-width:100%;border:1px solid #e2e0d9;border-radius:10px;margin:8px 0;background:#fcfcfb}
@media print{body{background:#fff} h2{break-after:avoid} img,table{break-inside:avoid}}
"""


def cm(v, nd=0):
    return "–" if v is None else f"{100 * v:.{nd}f}"


def num(v, nd=1, plus=False):
    return "–" if v is None else (f"{v:+.{nd}f}" if plus else f"{v:.{nd}f}")


def table(head, rows):
    h = "".join(f"<th>{c}</th>" for c in head)
    b = "".join("<tr>" + "".join(f"<td>{c}</td>" for c in r) + "</tr>" for r in rows)
    return f'<div class="scroll"><table><tr>{h}</tr>{b}</table></div>'


def build_report(session, result, outdir):
    try:
        plt = _mpl()
    except ImportError:
        plt = None
        print("\nmatplotlib is not installed: the report is written WITHOUT figures.  Your data is saved; add them with\n"
              f"  uv run --with matplotlib accuracy.py --report {outdir}")
    cfg, ov = session["config"], result["overall"]
    pts = [r for r in result["steps"] if r["kind"] == "point"]
    walks = [r for r in result["steps"] if r["kind"] == "walk"]
    figs = []
    if plt is None:
        pts_f, walks_f = [], []
    else:
        pts_f, walks_f = pts, walks
    if pts_f:
        figs.append(("map_points", fig_static(plt, cfg, pts)))
    if any(r["n"] for r in pts_f):
        figs.append(("error_per_point", fig_errors(plt, pts)))
        figs.append(("error_distribution", fig_cdf(plt, result["errors"], ov)))
    if pts_f and any(v["n"] for r in pts_f for v in r["bearing"].values()):
        figs.append(("bearing_error", fig_bearings(plt, cfg, pts)))
    if walks_f:
        figs.append(("map_walks", fig_walks(plt, cfg, walks)))
    if any(r["n"] for r in walks_f):
        figs.append(("walk_cross_track", fig_walk_time(plt, walks)))
    img = {}
    for name, fig in figs:
        buf = io.BytesIO()
        fig.savefig(buf, format="png", dpi=160, bbox_inches="tight")
        plt.close(fig)
        with open(os.path.join(outdir, name + ".png"), "wb") as f:
            f.write(buf.getvalue())
        img[name] = f'<img alt="{name}" src="data:image/png;base64,{base64.b64encode(buf.getvalue()).decode()}">'

    live = cfg.get("mode") == "live"
    when = time.strftime("%d %b %Y, %H:%M", time.localtime(session["started"]))
    H = [f"<!doctype html><html lang='en'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,"
         f"initial-scale=1'><title>Accuracy report</title><style>{CSS}</style></head><body><main>",
         "<h1>Sound source localisation: accuracy report</h1>",
         f"<p class='sub'>Test run on {when} &middot; {len(cfg['names'])} nodes ({', '.join(cfg['names'])}) &middot; "
         f"{ov['n_points']} fixed points, {ov['n_walks']} walks</p>"]
    if not live:
        H.append(f"<div class='warn'>This run used mode &ldquo;{cfg.get('mode')}&rdquo;, not the live hardware. "
                 "These numbers are NOT hardware results.</div>")
    tiles = []
    if "static_median" in ov:
        tiles += [(f"{cm(ov['static_median'])} cm", "median position error, fixed points"),
                  (f"{cm(ov['static_p95'])} cm", "95 % of samples within"),
                  (f"{cm(ov['mean_bias'])} cm", "average bias per point"),
                  (f"{cm(ov['mean_spread'])} cm", "average jitter per point"),
                  (f"{ov['tracked_pct']:.0f} %", "of the time a confirmed track")]
    if "walk_cross_rmse" in ov:
        tiles += [(f"{cm(ov['walk_cross_rmse'])} cm", "RMS distance from the path, walks")]
    brms = [v["rms"] for v in result["bearing"].values() if v["rms"] is not None]
    if brms:
        tiles += [(f"{max(brms):.1f}°", "worst node, RMS bearing error")]
    if tiles:
        H.append("<div class='tiles'>" + "".join(f"<div class='tile'><b>{a}</b><span>{b}</span></div>" for a, b in tiles) + "</div>")
    else:
        H.append("<div class='warn'>No confirmed track was recorded in any step.</div>")

    H.append("<h2>The system</h2><p>Each node is an ESP32 with three INMP441 microphones sampled together at "
             "12 kHz. A laptop per node estimates the direction of the sound (GCC-PHAT / SRP-PHAT) and sends one "
             "bearing about six times per second to the fusion laptop. The fusion laptop intersects the bearings "
             "(triangulation) and smooths the result with a Kalman-filter tracker; the web dashboard shows it live.</p>")
    H.append("<h2>Test setup</h2>")
    H.append(table(["Node", "Mic1 position (m)", "Heading", "Array centre (m)", "Calibration (samples)"],
                   [[n, f"({c['pos'][0]:+.2f}, {c['pos'][1]:+.2f})", f"{c['heading']:.0f}°",
                     f"({c['origin'][0]:+.2f}, {c['origin'][1]:+.2f})",
                     ", ".join(num(v, 2, True) for v in c.get("cal") or [])] for n, c in cfg["nodes"].items()]))
    a = session["args"]
    H.append(f"<p class='note'>Source: continuous white noise from a speaker. Fixed points: {a['settle']:.0f} s to settle, "
             f"then {a['secs']:.0f} s recorded at about 10 samples per second. True positions come from the floor grid"
             + (f" ({100 * a['tile']:.0f} cm tiles)" if a["tile"] not in (0, 1) else "") +
             ", so they carry a placement error of about 1–2 cm.</p>")

    if session.get("skip"):
        H.append(f"<p class='note'>Left out of the results: {', '.join(session['skip'])} (recorded, but the point could "
                 "not be placed correctly).</p>")
    if pts:
        H.append("<h2>Fixed points</h2>" + img.get("map_points", ""))
        H.append(table(["Point", "True (m)", "Mean estimate (m)", "Bias (cm)", "Jitter (cm)", "RMSE (cm)", "Median (cm)",
                        "95 % (cm)", "Tracked", "Raw-fix RMSE (cm)"],
                       [[r["name"], f"({r['truth'][0]:+.2f}, {r['truth'][1]:+.2f})",
                         f"({r['mean'][0]:+.2f}, {r['mean'][1]:+.2f})" if r["n"] else "no track",
                         cm(r.get("bias")), cm(r.get("spread")), cm(r.get("rmse")), cm(r.get("median")), cm(r.get("p95")),
                         f"{r['tracked_pct']:.0f} %", cm(r["fix"].get("rmse"))] for r in pts]))
        H.append("<p class='note'>Bias = distance from the true point to the average estimate (a repeatable offset: "
                 "geometry, calibration, reflections). Jitter = scatter around that average (noise). "
                 "RMSE combines both. Raw fix = single-instant triangulation before the tracker.</p>")
        H.append(img.get("error_per_point", "") + img.get("error_distribution", ""))
        H.append("<h2>Bearing accuracy per node</h2>" + img.get("bearing_error", ""))
        H.append(table(["Node", "Bearings", "Mean error", "Std", "RMS error", "Valid frames"],
                       [[n, v["n"], num(v["mean"], 1, True) + "°" if v["mean"] is not None else "–",
                         num(v["std"]) + "°" if v["std"] is not None else "–",
                         num(v["rms"]) + "°" if v["rms"] is not None else "–",
                         f"{v['valid_pct']:.0f} %" if v["valid_pct"] is not None else "–"]
                        for n, v in result["bearing"].items()]))
        H.append("<p class='note'>Error = measured bearing minus the true bearing from the node's array centre to the "
                 "point. A mean far from zero at every point suggests a heading or calibration offset on that node; "
                 "a mean that changes sign between points suggests a position error. Valid frames = share of the "
                 "node's messages that carried a usable bearing.</p>")
        rows = []
        for r in pts:
            for n, v in r["bearing"].items():
                rows.append([r["name"], n, f"{v['range']:.2f}", f"{v['expected']:.1f}°",
                             num(v["mean"], 1, True) + "°" if v["mean"] is not None else "–",
                             num(v["std"]) + "°" if v["std"] is not None else "–", v["n"]])
        H.append("<details><summary>Bearing error at every point</summary>" +
                 table(["Point", "Node", "Range (m)", "True bearing", "Mean error", "Std", "Bearings"], rows) + "</details>")
    if walks:
        H.append("<h2>Walks</h2>" + img.get("map_walks", ""))
        H.append(table(["Walk", "Length (m)", "Time (s)", "Speed (m/s)", "Cross-track RMSE (cm)", "Max (cm)",
                        "Side offset (cm)", "Lag (cm)", "Tracked"],
                       [[r["name"], f"{r['length']:.2f}", f"{r['duration']:.1f}", f"{r['speed']:.2f}",
                         cm(r.get("cross_rmse")), cm(r.get("cross_max")),
                         "–" if r.get("cross_mean") is None else f"{100 * r['cross_mean']:+.0f}",
                         "–" if r.get("lag_mean") is None else f"{100 * r['lag_mean']:+.0f}",
                         f"{r['tracked_pct']:.0f} %"] for r in walks]))
        H.append("<p class='note'>Cross-track = distance of the track from the taped line; it needs no timing and is "
                 "the reliable number. Lag assumes a perfectly constant walking speed between the start and arrival "
                 "key presses (negative = the track is behind the speaker), so treat it as approximate.</p>")
        H.append(img.get("walk_cross_track", ""))
    H.append("<h2>Settings during the test</h2>" + table(["Setting", "Value"], cfg.get("settings") or []))
    H.append("<p class='note'>Generated by accuracy.py from the data in session.json (same folder).</p></main></body></html>")
    with open(os.path.join(outdir, "report.html"), "w", encoding="utf-8") as f:
        f.write("\n".join(H))


def cause_analysis(session, result=None):
    """Which hardware/setup error explains each node's bearing errors best?  Fits three models to
    the mean bearing error at every fixed point (see the README, "error causes"):
      rotation : the same error in every direction           -> heading_deg / board rotated
      position : error that grows when the source is close   -> node placed off its config pos
      calib    : error that changes sign with direction      -> mic delay (calibration) or mic spacing
    Returns {node: dict(n, rms, fits, verdict, points)}."""
    result = result or analyse(dict(session, steps=[r for r in session["steps"]
                                                    if r["step"]["name"] not in (session.get("skip") or [])]))
    nodes = session["config"]["nodes"]
    out = {}
    for n, c in nodes.items():
        rows = [(r["name"], r["bearing"][n]) for r in result["steps"] if r["kind"] == "point"
                and r["bearing"][n]["mean"] is not None]
        if len(rows) < 4:
            out[n] = dict(n=len(rows), verdict="not enough fixed points (need 4+)", fits={}, points=[])
            continue
        err = np.array([v["mean"] for _, v in rows])
        b = np.radians([v["expected"] for _, v in rows])
        rng = np.array([max(v["range"], 0.2) for _, v in rows])
        rms = lambda x: float(math.sqrt(np.mean(np.square(x))))
        h = float(err.mean())
        A = np.c_[np.ones(len(b)), np.degrees(np.sin(b) / rng), np.degrees(-np.cos(b) / rng)]
        p2 = np.linalg.lstsq(A, err, rcond=None)[0]
        B = np.c_[np.ones(len(b)), np.cos(b), np.sin(b)]
        p3 = np.linalg.lstsq(B, err, rcond=None)[0]
        fits = dict(raw=rms(err), rotation=dict(rms=rms(err - h), heading=h),
                    position=dict(rms=rms(err - A @ p2), heading=float(p2[0]), dx=float(p2[1]), dy=float(p2[2])),
                    calib=dict(rms=rms(err - B @ p3), offset=float(p3[0]), amp=float(math.hypot(p3[1], p3[2]))))
        noise = float(np.mean([v["std"] for _, v in rows]))
        gain = {k: fits["raw"] - fits[k]["rms"] for k in ("rotation", "position", "calib")}
        best = max(gain, key=gain.get)
        cal = c.get("cal") or [0, 0, 0]
        frac = max(abs(v - round(v)) for v in cal)
        if fits["raw"] <= 2.5:
            verdict = (f"good: {fits['raw']:.1f} deg RMS, at the noise floor (room echo + noise); nothing to fix")
        elif gain[best] < 0.25 * fits["raw"]:
            verdict = (f"{fits['raw']:.1f} deg RMS with no clear pattern: random error (reflections near the node, "
                       "speaker placement); not wiring")
        elif best == "rotation":
            verdict = f"board rotated by about {h:+.1f} deg: correct heading_deg in config.py or re-align the board"
        elif best == "position":
            verdict = (f"node about ({100 * p2[1]:+.0f}, {100 * p2[2]:+.0f}) cm from its config position: "
                       "re-measure where the Mic1 hole really is")
        else:
            verdict = (f"direction-dependent error of about ±{fits['calib']['amp']:.1f} deg: calibration (mic delays) "
                       + (f"- the stored calibration is {frac:.2f} sample off a whole number, recalibrate with --int-cal"
                          if frac > 0.1 else "or mic spacing in config.py - re-measure hole to hole"))
        out[n] = dict(n=len(rows), rms=fits["raw"], noise=noise, fits=fits, best=best, verdict=verdict,
                      cal=cal, cal_frac=frac,
                      points=[dict(name=nm, expected=v["expected"], err=v["mean"], std=v["std"], range=v["range"])
                              for nm, v in rows])
    return out


def write_outputs(session, outdir):
    os.makedirs(outdir, exist_ok=True)
    with open(os.path.join(outdir, "session.json"), "w") as f:
        json.dump(session, f)
    skip = session.get("skip") or []
    if skip:                                   # excluded steps stay in session.json, not in the results
        session = dict(session, steps=[r for r in session["steps"] if r["step"]["name"] not in skip])
        print(f"excluded from the results: {', '.join(skip)}")
    result = analyse(session)
    slim = json.loads(json.dumps(result))
    slim.pop("errors", None)
    for r in slim["steps"]:
        for k in ("pts", "t", "dist"):
            r.pop(k, None)
        for v in (r.get("bearing") or {}).values():
            v.pop("errs", None)
    with open(os.path.join(outdir, "summary.json"), "w") as f:
        json.dump(slim, f, indent=1)
    with open(os.path.join(outdir, "samples.csv"), "w", newline="") as f:
        w = csv.writer(f)
        names = session["config"]["names"]
        w.writerow(["step", "kind", "t", "state", "x", "y", "std", "fix_x", "fix_y"] + [f"bearing_{n}" for n in names])
        for rec in session["steps"]:
            t0 = rec["samples"][0]["w"] if rec["samples"] else 0.0
            for s in rec["samples"]:
                w.writerow([rec["step"]["name"], rec["step"]["kind"], round(s["w"] - t0, 2), s["state"], s["x"], s["y"],
                            s["std"], s["fx"], s["fy"]] + [s["b"].get(n, [""])[0] for n in names])
    build_report(session, result, outdir)
    for r in result["steps"]:
        if r["kind"] == "point":
            print(f"  {r['name']:<8} " + (f"median {100 * r['median']:4.0f} cm, bias {100 * r['bias']:4.0f} cm, jitter "
                  f"{100 * r['spread']:3.0f} cm, tracked {r['tracked_pct']:.0f} %" if r["n"] else "no track"))
    ov = result["overall"]
    print("\n================ RESULT ================")
    if "static_median" in ov:
        print(f"fixed points ({ov['n_points_tracked']}/{ov['n_points']} tracked): median error {100 * ov['static_median']:.0f} cm, "
              f"95 % within {100 * ov['static_p95']:.0f} cm, RMSE {100 * ov['static_rmse']:.0f} cm")
    if "walk_cross_rmse" in ov:
        print(f"walks ({ov['n_walks_tracked']}/{ov['n_walks']} tracked): cross-track RMSE {100 * ov['walk_cross_rmse']:.0f} cm, "
              f"max {100 * ov['walk_cross_max']:.0f} cm")
    for n, v in result["bearing"].items():
        if v["n"]:
            print(f"node {n}: bearing error mean {v['mean']:+.1f} deg, std {v['std']:.1f} deg  ({v['n']} bearings)")
    print(f"\nreport: {os.path.abspath(os.path.join(outdir, 'report.html'))}")
    return result


def main():
    ap = argparse.ArgumentParser(description="guided accuracy test + report (needs `locate.py fuse --web` running)")
    ap.add_argument("--host", default="localhost", help="machine running fuse --web (default localhost)")
    ap.add_argument("--web", type=int, default=8000, metavar="PORT", help="dashboard port (default 8000)")
    ap.add_argument("--plan", help="plan file (see the top of this script); default: made from the node positions")
    ap.add_argument("--tile", type=float, default=0.30, help="floor tile size in m; plan numbers are in tiles (1 = metres)")
    ap.add_argument("--secs", type=float, default=15.0, help="recording time at each fixed point (s)")
    ap.add_argument("--settle", type=float, default=3.0, help="wait before recording, for the track to settle (s)")
    ap.add_argument("--walk-speed", type=float, default=0.25, help="target walking speed (m/s)")
    ap.add_argument("--hands-free", type=float, default=0.0, metavar="SEC",
                    help="no key presses: SEC seconds to move before each step, walks are timed from --walk-speed")
    ap.add_argument("--show-plan", action="store_true", help="print the plan and exit")
    ap.add_argument("--out", help="output folder (default accuracy_<date>_<time>)")
    ap.add_argument("--report", metavar="DIR", help="rebuild the report of a saved run and exit")
    ap.add_argument("--skip", help="with --report: leave these steps out of the results, e.g. A3 ('' = none)")
    ap.add_argument("--redo", metavar="DIR", help="record some steps of a saved run again and rebuild its report")
    ap.add_argument("--steps", help="with --redo: step names, e.g. W1,W3 or nearA (default: all walks)")
    a = ap.parse_args()

    if a.report:
        with open(os.path.join(a.report, "session.json")) as f:
            session = json.load(f)
        if a.skip is not None:
            session["skip"] = [t.strip() for t in a.skip.split(",") if t.strip()]
        write_outputs(session, a.report)
        return
    base = f"http://{a.host}:{a.web}"
    try:
        cfg = get_json(base, "/api/config")
    except Exception as e:
        sys.exit(f"cannot reach the dashboard at {base} ({e}).\nStart it first:  uv run locate.py fuse --nodes A,B,C --web")
    if a.redo:
        with open(os.path.join(a.redo, "session.json")) as f:
            session = json.load(f)
        a.tile = session["args"]["tile"]
        want = [t.strip() for t in a.steps.split(",")] if a.steps else [s["name"] for s in session["plan"] if s["kind"] == "walk"]
        plan = [s for s in session["plan"] if s["name"] in want]
        missing = [w for w in want if w not in [s["name"] for s in plan]]
        if missing or not plan:
            sys.exit(f"--steps: not in that run: {', '.join(missing) or '(nothing to redo)'}; "
                     f"it has {', '.join(s['name'] for s in session['plan'])}")
        print_plan(plan, cfg, a.tile)
        new = []
        try:
            run_test(a, base, cfg, plan, new)
        except (KeyboardInterrupt, EOFError):
            print("\nstopped early - keeping the steps that finished")
        done = {r["step"]["name"]: r for r in new}
        old = [r["step"]["name"] for r in session["steps"]]
        session["steps"] = [done.pop(r["step"]["name"], r) for r in session["steps"]]
        session["steps"] += [r for r in new if r["step"]["name"] in done and r["step"]["name"] not in old]
        write_outputs(session, a.redo)
        return
    plan = read_plan(a.plan, a.tile) if a.plan else default_plan(cfg, a.tile)
    print_plan(plan, cfg, a.tile)
    if a.show_plan:
        return
    started = time.time()
    steps = []
    try:
        run_test(a, base, cfg, plan, steps)
    except (KeyboardInterrupt, EOFError):
        print("\nstopped early - writing the report for the steps that finished")
    if not steps:
        sys.exit("no step recorded - nothing written")
    session = dict(started=started, config=cfg, plan=plan, steps=steps,
                   args=dict(tile=a.tile, secs=a.secs, settle=a.settle, walk_speed=a.walk_speed, hands_free=a.hands_free))
    write_outputs(session, a.out or time.strftime("accuracy_%Y%m%d_%H%M%S", time.localtime(started)))


if __name__ == "__main__":
    main()
