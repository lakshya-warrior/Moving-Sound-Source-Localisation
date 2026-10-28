"""
Matplotlib views.  They only READ snapshots handed to them (plain data copied under a lock), so
drawing never blocks acquisition or networking; the caller runs them from the main thread at
PLOT_FPS.  Artists are created once and updated in place (no clf() per frame).
"""
import math

import numpy as np

import config
from dsp import PAIRS, unit
from fusion import mics_world, node_origin

plt = None


def init_plt():
    global plt
    import matplotlib.pyplot as _plt
    plt = _plt
    plt.ion()
    return plt


def window_open(fig):
    return plt.fignum_exists(fig.number)


def _title(fig, s):
    try:
        fig.canvas.manager.set_window_title(s)
    except Exception:
        pass


def _ellipse_pts(cov, k=2.0, n=48):
    ev, V = np.linalg.eigh(cov)
    ev = np.sqrt(np.maximum(ev, 0)) * k
    t = np.linspace(0, 2 * np.pi, n)
    return (V @ np.stack([ev[0] * np.cos(t), ev[1] * np.sin(t)])).T


class FuseView:
    """Room map: nodes and mic arrays, bearing rays with +-2 sigma wedges, snapshot fix, track
    (position, 2-sigma ellipse, velocity arrow, trail), node status panel."""

    def __init__(self, names, nodes=None, trail_s=config.TRAIL_S, title="Fusion"):
        from matplotlib.collections import LineCollection
        from matplotlib.patches import Polygon, Rectangle
        nodes = nodes or config.NODES
        self.names, self.nodes, self.trail_s = names, nodes, trail_s
        self.fig = plt.figure(figsize=(12.5, 7.8))
        _title(self.fig, title)
        gs = self.fig.add_gridspec(1, 2, width_ratios=[2.3, 1])
        ax = self.ax = self.fig.add_subplot(gs[0])
        self.axt = self.fig.add_subplot(gs[1])
        self.axt.axis("off")
        r = config.ROOM
        ax.add_patch(Rectangle((r["xmin"], r["ymin"]), r["xmax"] - r["xmin"], r["ymax"] - r["ymin"],
                               fill=False, ls="--", color="0.6", lw=1))
        pad = 0.4
        self.lim = (r["xmin"] - pad, r["xmax"] + pad, r["ymin"] - pad, r["ymax"] + pad)
        ax.set_xlim(self.lim[0], self.lim[1])
        ax.set_ylim(self.lim[2], self.lim[3])
        ax.set_aspect("equal")
        ax.grid(True, ls=":", alpha=0.6)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        L = 2 * math.hypot(self.lim[1] - self.lim[0], self.lim[3] - self.lim[2])
        self.L = L
        self.ray, self.wedge, self.lab = {}, {}, {}
        for i, n in enumerate(names):
            col = config.COLORS[i % len(config.COLORS)]
            cfg = nodes[n]
            o = node_origin(cfg)
            M = mics_world(cfg)
            ax.fill(M[:, 0], M[:, 1], color=col, alpha=0.5, zorder=5)
            ax.plot(M[:, 0], M[:, 1], ".", color="k", ms=3, zorder=6)
            ax.plot(*o, "s", ms=9, mfc="white", mec=col, mew=2, zorder=6)
            h = unit(cfg["heading_deg"]) * 0.3
            ax.annotate("", xy=o + h, xytext=o, arrowprops=dict(arrowstyle="->", color=col, lw=1.2), zorder=6)
            self.ray[n], = ax.plot([], [], "-", color=col, lw=1.6, alpha=0.9, zorder=3)
            self.wedge[n] = Polygon(np.zeros((3, 2)), closed=True, color=col, alpha=0.12, lw=0, zorder=2)
            ax.add_patch(self.wedge[n])
            self.lab[n] = ax.text(o[0], o[1] - 0.28, n, color=col, ha="center", va="top", fontweight="bold")
        self.trail = LineCollection([], lw=2.5, zorder=7)
        ax.add_collection(self.trail)
        self.truth_trail, = ax.plot([], [], "-", color="k", lw=1, alpha=0.35, zorder=6)
        self.truth, = ax.plot([], [], "+", color="k", ms=16, mew=2, zorder=11, label="true (sim)")
        self.fix, = ax.plot([], [], "x", color="tab:green", ms=11, mew=2.5, zorder=9, label="snapshot fix")
        self.ell, = ax.plot([], [], "-", color="tab:green", lw=1.5, zorder=8)
        self.pos, = ax.plot([], [], "o", ms=14, mfc="tab:green", mec="k", zorder=10, label="track")
        self.vel = ax.annotate("", xy=(0, 0), xytext=(0, 0), zorder=10,
                               arrowprops=dict(arrowstyle="-|>", color="k", lw=2))
        self.banner = ax.text(0.01, 0.99, "", transform=ax.transAxes, va="top", ha="left", fontsize=11,
                              fontweight="bold", bbox=dict(fc="white", ec="0.7", alpha=0.85))
        ax.legend(loc="lower right", fontsize=8)
        self.txt = self.axt.text(0, 1, "", va="top", ha="left", family="monospace", fontsize=8.5,
                                 transform=self.axt.transAxes)
        self.hist = []          # (t, x, y)
        self.thist = []
        self.fig.tight_layout()

    def update(self, s, truth=None):
        now = s["now"]
        lines = []
        for n in self.names:
            st = s["nodes"][n]
            o = node_origin(self.nodes[n])
            age = st["meas_age"]
            if st["bearing"] is not None and age is not None and age < config.STALE_S * 2:
                b, sg = st["bearing"], st["sigma"]
                a = max(0.15, 1.0 - age / (config.STALE_S * 2))
                self.ray[n].set_data([o[0], o[0] + self.L * math.cos(math.radians(b))],
                                     [o[1], o[1] + self.L * math.sin(math.radians(b))])
                self.ray[n].set_alpha(a)
                self.ray[n].set_linestyle("-" if age < config.STALE_S else ":")
                w = min(2 * sg, 45.0)
                self.wedge[n].set_xy(np.array([o, o + self.L * unit(b - w), o + self.L * unit(b + w)]))
                self.wedge[n].set_alpha(0.12 * a)
            else:
                self.ray[n].set_data([], [])
                self.wedge[n].set_xy(np.zeros((3, 2)))
            inf = st["info"] or {}
            if st["age"] is None:
                state = "NO DATA"
            elif st["age"] > 2.0:
                state = f"SILENT {st['age']:.0f}s"
            elif age is None or age > config.STALE_S:
                state = "no source" if inf.get("reason") in ("quiet", "no data") else (inf.get("reason") or "no bearing")
            else:
                state = "OK"
            self.lab[n].set_text(f"{n}  {state}" if state != "OK" else f"{n}  {st['bearing']:.0f}°±{st['sigma']:.0f}")
            se = inf.get("sync_err")
            lines.append(f"{n}: {state}")
            lines.append(f"   rate {st['rate']:4.1f}/s  meas age {'-' if age is None else f'{age*1000:4.0f}ms'}")
            lines.append(f"   valid {st['n_valid']:5d}/{st['n_msgs']:<5d} gated {st['n_gated']}")
            lines.append(f"   snr {inf.get('snr_db') or 0:4.0f} dB  lost {inf.get('lost') or 0}  "
                         f"sync {'-' if se is None else f'{se*1000:.0f}ms'}")
            if inf.get("clip"):
                lines.append(f"   ! clipping {100*inf['clip']:.1f}%")
            if st["warn"]:
                lines.append(f"   ! {st['warn']}")
        tr, fx = s["track"], s["fix"]
        if fx is not None and fx["age"] < 1.0:
            self.fix.set_data([fx["pos"][0]], [fx["pos"][1]])
            self.fix.set_color("tab:green" if fx["verified"] else "tab:olive")
        else:
            self.fix.set_data([], [])
        if tr is not None:
            p, c = tr["pos_now"], tr["cov_now"]
            self.hist.append((now, p[0], p[1], tr["state"]))
            e = _ellipse_pts(c) + p
            self.ell.set_data(e[:, 0], e[:, 1])
            conf = tr["state"] == "confirmed"
            self.pos.set_data([p[0]], [p[1]])
            self.pos.set_markerfacecolor("tab:green" if conf else ("gold" if tr["state"] == "coasting" else "0.75"))
            self.ell.set_linestyle("-" if conf else "--")
            v = tr["vel"]
            self.vel.xy = (p[0] + v[0], p[1] + v[1])          # arrow = 1 s of motion
            self.vel.set_position((p[0], p[1]))
            self.vel.set_visible(math.hypot(*v) > 0.05)
            sp = math.hypot(*v)
            std = math.sqrt(max(np.linalg.eigvalsh(c).max(), 0))
            self.banner.set_text(f"{tr['state'].upper()}{' (manoeuvre)' if tr['maneuver'] else ''}   "
                                 f"x={p[0]:+.2f}  y={p[1]:+.2f} m   ±{std:.2f} m   "
                                 f"v={sp:.2f} m/s  {math.degrees(math.atan2(v[1], v[0])):.0f}°")
            self.banner.set_color("darkgreen" if conf else "darkgoldenrod")
        else:
            self.pos.set_data([], [])
            self.ell.set_data([], [])
            self.vel.set_visible(False)
            self.banner.set_text(f"NO TRACK - {s['fix_reason']}")
            self.banner.set_color("firebrick")
        self.hist = [h for h in self.hist if h[0] > now - self.trail_s]
        if len(self.hist) > 1:
            P = np.array([(h[1], h[2]) for h in self.hist])
            seg = np.stack([P[:-1], P[1:]], axis=1)
            ages = np.array([now - h[0] for h in self.hist[1:]])
            a = np.clip(1 - ages / self.trail_s, 0.05, 1)
            col = np.zeros((len(seg), 4))
            col[:, 1] = 0.5
            col[:, 3] = a
            self.trail.set_segments(seg)
            self.trail.set_color(col)
        else:
            self.trail.set_segments([])
        if truth is not None:
            self.truth.set_data([truth[0]], [truth[1]])
            self.thist = [h for h in self.thist + [(now, truth[0], truth[1])] if h[0] > now - self.trail_s]
            self.truth_trail.set_data([h[1] for h in self.thist], [h[2] for h in self.thist])
        lines.append("")
        if tr is not None:
            lines.append(f"track: {tr['state']}, {tr['n']} updates, last {tr['quiet']*1000:.0f} ms ago")
        lines.append(f"fix: {s['fix_reason']}" + (f" ({'+'.join(fx['used'])}"
                     f"{', dropped ' + ','.join(fx['dropped']) if fx['dropped'] else ''})" if fx else ""))
        if s.get("late"):
            lines.append(f"late (dropped) bearings: {s['late']}")
        lines.append("")
        lines.append("events:")
        for t, ev in s["events"][-6:]:
            lines.append(f" {now - t:5.1f}s ago {ev[:34]}")
        self.txt.set_text("\n".join(lines))
        self.fig.canvas.draw_idle()


class NodeView:
    """Node diagnostics: geometry + bearings | SRP-PHAT polar | GCC-PHAT per pair | levels | history."""

    def __init__(self, name, cfg, model):
        self.name, self.cfg, self.m = name, cfg, model
        P = np.asarray(cfg["mics"], float)
        self.fig = plt.figure(figsize=(12, 9))
        _title(self.fig, f"Node {name}")
        gs = self.fig.add_gridspec(3, 2, height_ratios=[1.1, 1, 0.8])
        ax = self.axg = self.fig.add_subplot(gs[0, 0])
        ax.scatter(P[:, 0], P[:, 1], c="k", s=40, zorder=3)
        for k, (px, py) in enumerate(P):
            ax.annotate(f"M{k+1}", (px, py), xytext=(5, 5), textcoords="offset points")
        self.c = P.mean(axis=0)
        self.Lg = max(0.15, 2.5 * float(np.ptp(P, axis=0).max()))
        ax.set_xlim(self.c[0] - 1.25 * self.Lg, self.c[0] + 1.25 * self.Lg)
        ax.set_ylim(self.c[1] - 1.25 * self.Lg, self.c[1] + 1.25 * self.Lg)
        ax.set_aspect("equal")
        ax.grid(True, ls=":", alpha=0.6)
        ax.set_title("node frame: blue=output  green=SRP  orange=GCC  black--=known", fontsize=9)
        self.arr = {}
        for k, col, ls in (("out", "tab:blue", "-"), ("srp", "tab:green", "-"), ("gcc", "tab:orange", "-"),
                           ("known", "k", "--")):
            self.arr[k], = ax.plot([], [], ls, color=col, lw=2.5 if k == "out" else 1.5)
        self.axp = self.fig.add_subplot(gs[0, 1], projection="polar")
        self.srp_line, = self.axp.plot([], [], color="tab:green")
        self.srp_dir, = self.axp.plot([], [], color="tab:blue", lw=2)
        self.axp.set_ylim(-0.2, 1.0)
        self.axp.set_title("SRP-PHAT (1 = fully coherent)", fontsize=9)
        self.axc = self.fig.add_subplot(gs[1, 0])
        self.gcc_lines, self.gcc_pred = [], []
        for p, (i, j) in enumerate(PAIRS):
            off = p * 1.3
            mx = model.maxlag[p] * model.fs
            self.axc.fill_betweenx([off - 0.15, off + 1.0], -mx, mx, color="0.88")
            ln, = self.axc.plot([], [], color=config.COLORS[p], label=f"M{i+1}-M{j+1}")
            pr, = self.axc.plot([], [], "k--", lw=1)
            self.gcc_lines.append(ln)
            self.gcc_pred.append(pr)
        lim = max(model.lags[p][-1] for p in range(3)) * model.fs
        self.axc.set_xlim(-lim, lim)
        self.axc.set_ylim(-0.5, 3.8)
        self.axc.set_yticks([])
        self.axc.legend(fontsize=7, loc="upper right")
        self.axc.set_xlabel("lag (samples)  grey = physical range, -- = output bearing", fontsize=8)
        self.axc.set_title("GCC-PHAT per pair (peak should sit on --)", fontsize=9)
        self.axl = self.fig.add_subplot(gs[1, 1])
        self.lv = [self.axl.plot([], [], label=f"Mic{k+1}")[0] for k in range(3)]
        self.axl.axhline(config.MIN_RMS, color="k", ls=":", lw=1)
        self.axl.set_yscale("log")
        self.axl.set_ylim(3, 40000)
        self.axl.legend(fontsize=7, loc="upper left")
        self.axl.set_title("levels, last 6 s (all 3 should rise together; dotted = MIN_RMS)", fontsize=9)
        self.axh = self.fig.add_subplot(gs[2, :])
        self.hb, = self.axh.plot([], [], ".", color="tab:blue", ms=4, label="output")
        self.hs, = self.axh.plot([], [], ".", color="tab:green", ms=2, alpha=0.5, label="SRP")
        self.hg, = self.axh.plot([], [], ".", color="tab:orange", ms=2, alpha=0.5, label="GCC")
        self.axh.set_ylim(0, 360)
        self.axh.set_yticks(range(0, 361, 90))
        self.axh.set_ylabel("local bearing (deg)")
        self.axh.legend(fontsize=7, loc="upper left", ncol=3)
        self.txt = self.fig.text(0.01, 0.005, "", family="monospace", fontsize=8)
        self.fig.tight_layout(rect=(0, 0.03, 1, 1))

    def _arrow(self, key, b):
        if b is None:
            self.arr[key].set_data([], [])
        else:
            e = self.c + self.Lg * unit(b)
            self.arr[key].set_data([self.c[0], e[0]], [self.c[1], e[1]])

    def update(self, snap, known=None):
        e = snap["est"]
        now = snap["now"]
        if e is not None:
            self._arrow("out", e.get("bearing") if e.get("valid") else None)
            self._arrow("srp", e["srp"]["b"] if e.get("srp") else None)
            self._arrow("gcc", e["gcc"]["b"] if e.get("gcc") else None)
            cur = e.get("srp_curve")
            if cur is not None:
                th = np.radians(np.append(self.m.grid, 360.0))
                self.srp_line.set_data(th, np.append(cur, cur[0]))
                if e.get("valid"):
                    self.srp_dir.set_data([math.radians(e["bearing"])] * 2, [-0.2, 1.0])
            curves = e.get("gcc_curves")
            if curves is not None:
                for p in range(3):
                    cc = curves[p] / (np.abs(curves[p]).max() + 1e-12)
                    self.gcc_lines[p].set_data(self.m.lags[p] * self.m.fs, cc + 1.3 * p)
                    if e.get("valid"):
                        t = self.m.tau_of(e["bearing"])[p] * self.m.fs
                        self.gcc_pred[p].set_data([t, t], [1.3 * p - 0.3, 1.3 * p + 1.0])
        self._arrow("known", known)
        lv = snap["levels"]
        if lv:
            t = np.array([a for a, _ in lv]) - now
            L = np.array([b for _, b in lv])
            for k in range(3):
                self.lv[k].set_data(t, np.maximum(L[:, k], 1))
            self.axl.set_xlim(-6, 0)
        hb = [h for h in snap["bearings"] if h[0] is not None and h[0] > now - 20]
        if hb:
            t = np.array([h[0] - now for h in hb])
            vb = [(ti, h[1]) for ti, h in zip(t, hb) if h[3]]
            self.hb.set_data([a for a, _ in vb], [b for _, b in vb])
            self.hs.set_data([ti for ti, h in zip(t, hb) if h[4] is not None], [h[4] for h in hb if h[4] is not None])
            self.hg.set_data([ti for ti, h in zip(t, hb) if h[5] is not None], [h[5] for h in hb if h[5] is not None])
            self.axh.set_xlim(-20, 0)
        self.txt.set_text(snap["text"])
        self.fig.canvas.draw_idle()
