"""
Centralised fusion: time-stamped node bearings -> robust snapshot fixes + a moving-source track.

TIME: every measurement carries t = capture time of the middle of its audio window in the FUSION
host's clock (nodes convert with ClockSync; see protocol.py).  Measurements are applied in time
order.  One that arrives after newer ones were already applied (different node latencies, Wi-Fi
jitter) is handled exactly: the tracker is rolled back to its saved state just before that time
and the last OOSM_S of measurements are re-applied in the right order.  They are fed to:

  1. Snapshot triangulation (diagnostic "measured position", track initialisation and recovery):
     the newest valid bearing of every node, only if all are within SYNC_TOL_S of each other.
     Robust weighted least squares on perpendicular ray distances, weights 1/(sigma * range)^2,
     outlier node rejection (>= 3 nodes), crossing-angle / behind-the-node / covariance checks.

  2. Tracking: constant-velocity EKF updated with ONE BEARING AT A TIME at its own timestamp.
     This is the natural way to fuse asynchronous sensors: a bearing taken 60 ms after another
     is applied after a 60 ms prediction, so bearings of different moments are never mixed,
     and a single node still corrects the component perpendicular to its ray when the others
     are missing.  Chi-square gating rejects outliers; an innovation-driven manoeuvre detector
     raises the process noise during sudden turns; tracks coast, then expire, when the source
     stops, and are deleted when their covariance shows the position is no longer supported.
"""
import heapq
import math
from collections import deque

import numpy as np

import config
from dsp import angdiff, unit


def node_origin(cfg):
    """World position of the node's array centre: the point bearings are measured from."""
    th = math.radians(cfg["heading_deg"])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return np.asarray(cfg["pos"], float) + R @ np.asarray(cfg["mics"], float).mean(axis=0)


def mics_world(cfg):
    th = math.radians(cfg["heading_deg"])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return np.asarray(cfg["pos"], float) + np.asarray(cfg["mics"], float) @ R.T


def world_bearing(cfg, local_deg):
    return (local_deg + cfg["heading_deg"]) % 360.0


def in_room(p, margin=config.ROOM_MARGIN, room=None):
    r = room or config.ROOM
    return (r["xmin"] - margin <= p[0] <= r["xmax"] + margin and
            r["ymin"] - margin <= p[1] <= r["ymax"] + margin)


# ------------------------------------------------------------------ triangulation
def _solve(obs, iters=3):
    """Weighted LS point minimising sum w_i * (perp distance to ray i)^2.  obs: list of dicts with
    origin (2,), bearing (deg), sigma (deg).  Returns (pos, cov) or (None, None)."""
    x = None
    for it in range(iters):
        A = np.zeros((2, 2))
        b = np.zeros(2)
        for o in obs:
            d = unit(o["bearing"])
            M = np.eye(2) - np.outer(d, d)
            s = math.radians(o["sigma"])
            r = 1.0 if x is None else max(np.linalg.norm(x - o["origin"]), config.MIN_RANGE)
            w = 1.0 / (s * r) ** 2
            A += w * M
            b += w * (M @ o["origin"])
        if np.linalg.cond(A) > 1e8:
            return None, None
        x = np.linalg.solve(A, b)
    return x, np.linalg.inv(A)


def _pick_outlier(obs, prior):
    """Index of the bearing to drop when the set is inconsistent, or None if it cannot be decided.

    With 3 nodes there is exactly ONE redundant measurement: an inconsistency can be detected but
    not attributed (all studentised deleted residuals are equal), so a prior is required - the
    tracker's predicted position: drop the node whose removal gives the fix most compatible with
    it.  With >= 4 nodes the studentised deleted residuals identify the outlier."""
    if len(obs) == 3:
        subs = [(i, triangulate(obs[:i] + obs[i + 1:])[0]) for i in range(3)]
        subs = [(i, f) for i, f in subs if f is not None]  # must themselves be valid 2-ray fixes
        if prior is None:
            # no prior: decidable only if exactly one 2-node subset gives a valid fix
            return subs[0][0] if len(subs) == 1 else None
        best, best_d = None, None
        for i, f in subs:
            d = f["pos"] - prior[0]
            m = float(d @ np.linalg.solve(f["cov"] + prior[1] + np.eye(2) * 1e-4, d))
            if best_d is None or m < best_d:
                best, best_d = i, m
        return best if best_d is not None and best_d < 9.0 else None
    dres = []
    for i, o in enumerate(obs):
        xi, ci = _solve(obs[:i] + obs[i + 1:])
        if xi is None:
            dres.append(0.0)
            continue
        v = xi - o["origin"]
        r2 = max(float(v @ v), config.MIN_RANGE ** 2)
        J = np.array([-v[1], v[0]]) / r2
        var = math.radians(o["sigma"]) ** 2 + float(J @ ci @ J)
        e = math.radians(abs(angdiff(math.degrees(math.atan2(v[1], v[0])), o["bearing"])))
        dres.append(e / math.sqrt(var))
    return int(np.argmax(dres))


def triangulate(obs, room=None, prior=None):
    """Robust fix from >= 2 bearings of different nodes.  prior = (pos, cov) of the track, used
    to resolve which node is wrong when 3 bearings disagree.  Returns (fix dict or None, reason)."""
    obs = list(obs)
    dropped = []
    while True:
        if len(obs) < 2:
            return None, "fewer than 2 usable bearings" + (f" (dropped {dropped})" if dropped else "")
        # crossing-angle check: at least one pair must cross well
        best = max(abs(math.sin(math.radians(a["bearing"] - b["bearing"])))
                   for i, a in enumerate(obs) for b in obs[i + 1:])
        if best < math.sin(math.radians(config.MIN_CROSS_DEG)):
            return None, "rays nearly parallel"
        x, cov = _solve(obs)
        if x is None:
            return None, "ill-conditioned"
        # behind / too-close test and normalised angular residuals
        res, behind = [], []
        for o in obs:
            v = x - o["origin"]
            along = float(unit(o["bearing"]) @ v)
            if along < config.MIN_RANGE:
                behind.append(o["node"])
            res.append(angdiff(math.degrees(math.atan2(v[1], v[0])), o["bearing"]) / o["sigma"])
        res = np.array(res)
        chi2 = float(np.sum(res ** 2))
        if behind:
            if len(obs) == 2:
                return None, f"rays diverge (source behind / too close to {behind})"
            if len(obs) == 3:                             # ambiguous: the bad ray may be another one
                worst = _pick_outlier(obs, prior)
                if worst is None:
                    return None, f"inconsistent bearings (fit lies behind {behind})"
            else:
                worst = next(i for i, o in enumerate(obs) if o["node"] in behind)
        elif len(obs) >= 3 and chi2 > config.FIX_CHI2 * (len(obs) - 2):
            worst = _pick_outlier(obs, prior)
            if worst is None:
                return None, "inconsistent bearings (cannot tell which node is wrong)"
        else:
            break
        dropped.append(obs[worst]["node"])
        obs = obs[:worst] + obs[worst + 1:]
    ev = np.linalg.eigvalsh(cov)
    std = math.sqrt(max(ev.max(), 0))
    if std > config.MAX_FIX_STD:
        return None, f"poor geometry (1-sigma {std:.2f} m)"
    if not in_room(x, room=room):
        return None, f"outside room ({x[0]:.1f}, {x[1]:.1f})"
    return dict(pos=x, cov=cov, std=std, used=[o["node"] for o in obs], dropped=dropped, chi2=chi2,
                verified=len(obs) >= 3, t=float(np.mean([o["t"] for o in obs])),
                tspan=float(max(o["t"] for o in obs) - min(o["t"] for o in obs))), "ok"


# ------------------------------------------------------------------ tracker
class Tracker:
    """Constant-velocity EKF on bearings.  state x = [px, py, vx, vy] (world m, m/s)."""
    NONE, TENTATIVE, CONFIRMED, COASTING = "none", "tentative", "confirmed", "coasting"

    def __init__(self, accel_std=config.ACCEL_STD):
        self.q0 = accel_std ** 2
        self.clear()

    def clear(self):
        self.x = None
        self.P = None
        self.t = None
        self.state = self.NONE
        self.n_upd = 0
        self.t_upd = None
        self.misses = 0
        self.nis = 1.0
        self.maneuver = False

    @property
    def active(self):
        return self.x is not None

    _FIELDS = ("x", "P", "t", "state", "n_upd", "t_upd", "misses", "nis", "maneuver")

    def save(self):
        return tuple(getattr(self, k).copy() if isinstance(getattr(self, k), np.ndarray) else getattr(self, k)
                     for k in self._FIELDS)

    def restore(self, saved):
        for k, v in zip(self._FIELDS, saved):
            setattr(self, k, v.copy() if isinstance(v, np.ndarray) else v)

    def init(self, pos, cov, t):
        self.x = np.array([pos[0], pos[1], 0.0, 0.0])
        self.P = np.zeros((4, 4))
        self.P[:2, :2] = cov + np.eye(2) * 0.02 ** 2
        self.P[2:, 2:] = np.eye(2) * config.INIT_VEL_STD ** 2
        self.t = self.t_upd = t
        self.state = self.TENTATIVE
        self.n_upd = 0
        self.misses = 0
        self.nis = 1.0
        self.maneuver = False

    def _FQ(self, dt):
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = self.q0 * (config.MANEUVER_GAIN if self.maneuver else 1.0)
        Q1 = q * np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]])
        Q = np.zeros((4, 4))
        Q[np.ix_([0, 2], [0, 2])] = Q1
        Q[np.ix_([1, 3], [1, 3])] = Q1
        return F, Q

    def predict(self, t):
        if self.x is None or t <= self.t:
            return
        F, Q = self._FQ(t - self.t)
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self.t = t
        sp = math.hypot(self.x[2], self.x[3])
        if sp > config.MAX_SPEED:
            self.x[2:] *= config.MAX_SPEED / sp

    def predicted(self, t):
        """(pos, cov) extrapolated to t without changing the filter."""
        if self.x is None:
            return None, None
        dt = max(0.0, t - self.t)
        F, Q = self._FQ(dt)
        return (F @ self.x)[:2], (F @ self.P @ F.T + Q)[:2, :2]

    def update_bearing(self, origin, bearing_deg, sigma_deg):
        """Returns (accepted, nis)."""
        v = self.x[:2] - origin
        r2 = float(v @ v)
        if r2 < config.MIN_RANGE ** 2:
            return False, 0.0
        h = math.degrees(math.atan2(v[1], v[0]))
        nu = math.radians(angdiff(bearing_deg, h))
        H = np.array([-v[1] / r2, v[0] / r2, 0.0, 0.0])
        R = math.radians(sigma_deg) ** 2
        S = float(H @ self.P @ H) + R
        nis = nu * nu / S
        self.nis = (1 - config.NIS_ALPHA) * self.nis + config.NIS_ALPHA * min(nis, 30.0)
        if self.nis > 4.0:
            self.maneuver = True
        elif self.nis < 1.5:
            self.maneuver = False
        if nis > config.CHI2_GATE:
            self.misses += 1
            return False, nis
        K = self.P @ H / S
        self.x = self.x + K * nu
        I_KH = np.eye(4) - np.outer(K, H)
        self.P = I_KH @ self.P @ I_KH.T + np.outer(K, K) * R
        self.misses = 0
        self.n_upd += 1
        self.t_upd = self.t
        if self.state in (self.TENTATIVE,) and self.n_upd >= config.CONFIRM_UPDATES:
            self.state = self.CONFIRMED
        elif self.state == self.COASTING:
            self.state = self.CONFIRMED
        return True, nis

    def housekeeping(self, t):
        """Coasting / expiry / unsupported-covariance checks. Returns reason string if deleted."""
        if self.x is None:
            return None
        pos, cov = self.predicted(t)
        quiet = t - self.t_upd
        std = math.sqrt(max(np.linalg.eigvalsh(cov).max(), 0))
        if quiet > config.EXPIRE_S:
            self.clear()
            return "expired (no accepted bearings)"
        if std > config.MAX_POS_STD:
            self.clear()
            return f"unsupported (1-sigma {std:.2f} m)"
        if not in_room(pos):
            self.clear()
            return f"left the room ({pos[0]:.1f}, {pos[1]:.1f})"
        if self.state == self.TENTATIVE and quiet > config.COAST_S:
            self.clear()
            return "tentative track not confirmed"
        if quiet > config.COAST_S and self.state == self.CONFIRMED:
            self.state = self.COASTING
        return None


# ------------------------------------------------------------------ fusion engine
class NodeStatus:
    def __init__(self, name):
        self.name = name
        self.last_recv = None
        self.last_t = None
        self.last_valid = None        # last valid measurement dict
        self.n_msgs = 0
        self.n_valid = 0
        self.n_stale = 0
        self.n_gated = 0
        self.n_used = 0
        self.rate = 0.0
        self.info = {}
        self.recent = deque(maxlen=50)   # (recv, valid)
        self.warn = ""


class FusionEngine:
    """Feed parsed node messages with add(msg, recv_time); call step(now) regularly.
    Pure computation - no sockets, no clocks - so the simulator and tests drive it in virtual time."""

    def __init__(self, names, nodes=None, accel_std=config.ACCEL_STD, log=None):
        nodes = nodes or config.NODES
        self.cfg = {n: nodes[n] for n in names}
        self.origin = {n: node_origin(nodes[n]) for n in names}
        self.status = {n: NodeStatus(n) for n in names}
        self.heap = []
        self.cnt = 0
        self.trk = Tracker(accel_std)
        self.latest = {}               # node -> latest valid processed measurement
        self.fix = None
        self.fix_reason = "no data"
        self.t_proc = None             # time of the newest processed measurement
        self.events = deque(maxlen=30)
        self.history = deque(maxlen=4000)   # (t, pos, vel, state)
        self.fixes = deque(maxlen=2000)
        self.n_late = 0
        self.n_oosm = 0
        self.done = deque()            # (t, cnt, meas, tracker state before it) for OOSM replay
        self.log = log

    def _event(self, now, s):
        self.events.append((now, s))
        if self.log:
            self.log(s)

    # --------------------------------------------------------------- input
    def add(self, m, recv):
        if m.get("type", "meas") != "meas":           # week 9: "diag" messages are for the dashboard only
            return
        st = self.status.get(m["node"])
        if st is None:
            return
        st.n_msgs += 1
        st.last_recv = recv
        st.recent.append((recv, m["valid"]))
        st.info = {k: m.get(k) for k in ("snr_db", "rms", "lost", "sync_err", "synced", "fps", "used",
                                         "reason", "clip", "method", "crc_err")}
        # time base: synced nodes send fusion-clock times; otherwise reconstruct from the age field
        t = m["t"]
        age = m.get("age")
        late = False
        if not m.get("synced") or not isinstance(age, (int, float)):
            t = recv - (age if isinstance(age, (int, float)) and 0 <= age < 5 else 0.3)
            st.warn = "clock not synced (using arrival time)"
        elif t > recv - age + 0.5:
            t = recv - age                                # time stamp in the future: clock wrong
            st.warn = "clock sync inconsistent - check the network"
        elif t < recv - age - 0.5:
            late = True                                   # delivered long after it was sent
            st.warn = "measurements arrive late (network buffering?)"
        else:
            st.warn = ""
        st.last_t = t
        if not m["valid"]:
            return
        st.n_valid += 1
        if late or (self.t_proc is not None and t < self.t_proc - config.STALE_S) or t < recv - config.STALE_S - 0.5:
            st.n_stale += 1
            return
        cfg = self.cfg[m["node"]]
        local = m.get("local")
        bearing = world_bearing(cfg, local) if isinstance(local, (int, float)) else m["bearing"]
        meas = dict(node=m["node"], t=t, bearing=bearing, sigma=max(float(m["sigma"]), 0.5),
                    origin=self.origin[m["node"]], recv=recv, seq=m["seq"])
        self.cnt += 1
        heapq.heappush(self.heap, (t, self.cnt, meas))

    # --------------------------------------------------------------- processing
    def step(self, now):
        """Process every buffered measurement older than now - REORDER_S."""
        while self.heap and self.heap[0][0] <= now - config.REORDER_S:
            _, _, m = heapq.heappop(self.heap)
            self._process(m, now)
        for st in self.status.values():
            r = [v for (tr, v) in st.recent if tr > now - 2.0]
            st.rate = len(r) / 2.0
        if self.trk.active:
            why = self.trk.housekeeping(now - config.REORDER_S)
            if why:
                self._event(now, f"track deleted: {why}")

    def _process(self, m, now):
        if self.t_proc is not None and m["t"] < self.t_proc:
            if m["t"] < self.t_proc - config.OOSM_S or not self.done or m["t"] < self.done[0][0]:
                self.n_late += 1                  # too old to re-process: drop
                return
            # out-of-sequence: roll the tracker back and re-apply in time order
            self.n_oosm += 1
            redo = [d for d in self.done if d[0] > m["t"]]
            keep = [d for d in self.done if d[0] <= m["t"]]
            self.trk.restore(redo[0][3])
            self.done = deque(keep)
            seq = sorted([(m["t"], -1, m)] + [(d[0], d[1], d[2]) for d in redo], key=lambda r: (r[0], r[1]))
            for t, c, mm in seq:
                self._apply(mm, now, replay=True)
            self.t_proc = max(self.t_proc, m["t"])
            return
        self.t_proc = m["t"]
        self._apply(m, now)

    def _apply(self, m, now, replay=False):
        self.cnt += 1
        self.done.append((m["t"], self.cnt, m, self.trk.save()))
        while self.done and self.done[0][0] < m["t"] - config.OOSM_S:
            self.done.popleft()
        if self.latest.get(m["node"]) is None or self.latest[m["node"]]["t"] <= m["t"]:
            self.latest[m["node"]] = m
            self.status[m["node"]].last_valid = m
        st = self.status[m["node"]]

        # snapshot fix from the newest bearing of every node close enough in time
        obs = [o for o in self.latest.values() if abs(o["t"] - m["t"]) <= config.SYNC_TOL_S]
        prior = self.trk.predicted(m["t"]) if self.trk.active else None
        fix, why = triangulate(obs, prior=prior) if len({o["node"] for o in obs}) >= 2 else (None, "single node")
        if not replay:
            self.fix_reason = why
            if fix is not None:
                self.fix = fix
                self.fixes.append((fix["t"], fix["pos"].copy(), fix["std"], tuple(fix["used"])))

        trk = self.trk
        if trk.active:
            trk.predict(m["t"])
            ok, nis = trk.update_bearing(m["origin"], m["bearing"], m["sigma"])
            if not replay:
                if ok:
                    st.n_used += 1
                else:
                    st.n_gated += 1
            # recovery: the track keeps rejecting bearings but fresh data agree on another place
            if trk.misses >= config.REINIT_MISSES and fix is not None and abs(fix["t"] - m["t"]) < 0.3:
                pos, cov = trk.predicted(fix["t"])
                d = fix["pos"] - pos
                if float(d @ np.linalg.solve(cov + fix["cov"], d)) > 9.0:
                    if not replay:
                        self._event(now, "track re-initialised from fresh fix (old track inconsistent)")
                    trk.init(fix["pos"], fix["cov"], m["t"])
        elif fix is not None and fix["tspan"] <= config.SYNC_TOL_S:
            trk.init(fix["pos"], fix["cov"], m["t"])
            if not replay:
                self._event(now, f"track started at ({fix['pos'][0]:.2f}, {fix['pos'][1]:.2f}) from {fix['used']}")
        if trk.active and not replay:
            self.history.append((trk.t, trk.x[:2].copy(), trk.x[2:].copy(), trk.state))

    # --------------------------------------------------------------- output
    def snapshot(self, now):
        """Everything the display needs, as plain data (safe to hand to another thread)."""
        trk = self.trk
        out = dict(now=now, track=None, fix=None, fix_reason=self.fix_reason, nodes={},
                   events=list(self.events), late=self.n_late)
        t_disp = now - config.REORDER_S
        if trk.active:
            pos, cov = trk.predicted(now)
            out["track"] = dict(state=trk.state, pos=trk.x[:2].copy(), vel=trk.x[2:].copy(),
                                cov=trk.P[:2, :2].copy(), pos_now=pos, cov_now=cov, t=trk.t,
                                quiet=t_disp - trk.t_upd, maneuver=trk.maneuver, n=trk.n_upd)
        if self.fix is not None:
            out["fix"] = dict(self.fix, age=t_disp - self.fix["t"])
        for n, st in self.status.items():
            lv = st.last_valid
            out["nodes"][n] = dict(
                age=None if st.last_recv is None else now - st.last_recv,
                meas_age=None if lv is None else t_disp - lv["t"],
                bearing=None if lv is None else lv["bearing"], sigma=None if lv is None else lv["sigma"],
                rate=st.rate, n_msgs=st.n_msgs, n_valid=st.n_valid, n_used=st.n_used, n_gated=st.n_gated,
                n_stale=st.n_stale, info=dict(st.info), warn=st.warn)
        return out
