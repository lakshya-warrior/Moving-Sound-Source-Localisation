import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config  # noqa: E402
import fusion  # noqa: E402

NODES = {
    "A": dict(pos=(0.0, 0.0), heading_deg=0.0, mics=[(0, 0), (0.14, 0), (0.14, -0.054)], cal=[0, 0, 0]),
    "B": dict(pos=(-1.8, 3.0), heading_deg=0.0, mics=[(0, 0), (0.1545, 0), (0.1545, -0.063)], cal=[0, 0, 0]),
    "C": dict(pos=(1.2, 3.0), heading_deg=0.0, mics=[(0, 0), (0.1545, 0), (0.1545, -0.063)], cal=[0, 0, 0]),
}
ORIG = {n: fusion.node_origin(c) for n, c in NODES.items()}


def brg(n, p):
    d = np.asarray(p) - ORIG[n]
    return math.degrees(math.atan2(d[1], d[0])) % 360


def obs(n, p, sigma=2.0, t=0.0, err=0.0):
    return dict(node=n, origin=ORIG[n], bearing=(brg(n, p) + err) % 360, sigma=sigma, t=t)


def test_node_origin_is_array_centre():
    o = fusion.node_origin(dict(pos=(1, 1), heading_deg=90, mics=[(0, 0), (0.2, 0), (0.2, -0.1)]))
    assert o == pytest.approx([1 + 0.1 / 3, 1 + 0.4 / 3], abs=1e-9)    # centroid (0.133,-0.033) rotated 90
    assert fusion.world_bearing(dict(heading_deg=90), 350) == pytest.approx(80)


def test_two_ray_exact_intersection():
    p = (0.4, 1.7)
    fix, why = fusion.triangulate([obs("A", p), obs("B", p)])
    assert why == "ok" and fix["pos"] == pytest.approx(p, abs=1e-6)
    assert not fix["verified"]


def test_three_rays_outlier_needs_prior():
    p = (0.4, 1.7)
    o = [obs("A", p), obs("B", p), obs("C", p, err=25.0)]
    fix, why = fusion.triangulate(o)
    assert fix is None and "inconsistent" in why            # 1 redundant bearing: detect, not identify
    fix, _ = fusion.triangulate(o, prior=(np.array([0.45, 1.65]), np.eye(2) * 0.1 ** 2))
    assert fix is not None and fix["dropped"] == ["C"]
    assert fix["pos"] == pytest.approx(p, abs=1e-6)


def test_four_rays_outlier_identified():
    nodes = dict(NODES, D=dict(pos=(-2.5, 0.8), heading_deg=0.0, mics=NODES["A"]["mics"], cal=[0, 0, 0]))
    ORIG["D"] = fusion.node_origin(nodes["D"])
    p = (0.4, 1.7)
    rng = np.random.default_rng(0)
    for bad in "ABCD":
        o = [obs(n, p, err=25.0 if n == bad else rng.normal(0, 0.5)) for n in "ABCD"]
        fix, _ = fusion.triangulate(o)
        assert fix is not None and fix["dropped"] == [bad], bad
        assert np.linalg.norm(fix["pos"] - np.array(p)) < 0.05
    del ORIG["D"]


def test_weighting_prefers_precise_node():
    p = (0.4, 1.7)
    fix, _ = fusion.triangulate([obs("A", p, sigma=1.0, err=1.0), obs("B", p, sigma=1.0),
                                 obs("C", p, sigma=10.0, err=8.0)])
    assert np.linalg.norm(fix["pos"] - np.array(p)) < 0.08


def test_parallel_and_behind_rejected():
    # source on the A-B line extended: rays (nearly) parallel
    p = ORIG["A"] + 0.6 * (ORIG["A"] - ORIG["B"])
    q = ORIG["A"] + 0.5 * (ORIG["B"] - ORIG["A"])
    fix, why = fusion.triangulate([obs("A", q), obs("B", q)])
    assert fix is None and "parallel" in why
    # diverging rays: B looks away from where A's ray goes
    fix, why = fusion.triangulate([obs("A", (1.0, 1.0)), dict(obs("B", (1.0, 1.0)), bearing=(brg("B", (1, 1)) + 180) % 360)])
    assert fix is None
    del p


def test_poor_geometry_and_outside_room():
    fix, why = fusion.triangulate([obs("A", (0.0, 1.5), sigma=12), obs("B", (0.0, 1.5), sigma=12)])
    # 12 deg sigma at ~2 m ranges -> loose fix, must be rejected rather than displayed
    assert fix is None and "geometry" in why
    far = (15.0, 1.0)
    fix, why = fusion.triangulate([obs("A", far), obs("C", far)])
    assert fix is None


def feed(eng, n_steps, traj, dt=0.03, names="ABC", sigma=1.5, rng=None, skip=lambda n, t: False, t0=0.0,
         lat=0.05):
    """Bearings from each node in turn (asynchronous), delivered with latency."""
    rng = rng or np.random.default_rng(0)
    seq = 0
    pend = []
    errs = []
    for k in range(n_steps):
        t = t0 + k * dt
        n = names[k % len(names)]
        p = traj(t)
        seq += 1
        if not skip(n, t):
            b = (brg(n, p) + rng.normal(0, sigma)) % 360
            pend.append((t + lat, dict(v=2, type="meas", node=n, seq=seq, t=t, age=lat, synced=True, valid=True,
                                       bearing=b, sigma=sigma)))
        now = t
        for r, m in [x for x in pend if x[0] <= now]:
            eng.add(m, r)
        pend = [x for x in pend if x[0] > now]
        eng.step(now)
        tr = eng.trk
        if tr.active and tr.state != tr.TENTATIVE:
            errs.append(np.linalg.norm(tr.predicted(now)[0] - traj(now)))
    return np.array(errs)


def test_tracker_follows_constant_velocity():
    eng = fusion.FusionEngine(list("ABC"), nodes=NODES)
    traj = lambda t: np.array([-1.0 + 0.5 * t, 1.5])          # noqa: E731
    vel = []
    orig = eng.trk.update_bearing

    def spy(*a, **k):
        r = orig(*a, **k)
        vel.append(eng.trk.x[2:].copy())
        return r
    eng.trk.update_bearing = spy
    errs = feed(eng, 200, traj)
    assert eng.trk.state == "confirmed"
    assert np.median(errs[-50:]) < 0.08
    assert np.mean(vel[-60:], axis=0) == pytest.approx([0.5, 0.0], abs=0.1)   # 2 s average


def test_direction_change_recovers():
    eng = fusion.FusionEngine(list("ABC"), nodes=NODES)

    def traj(t):                                              # 180-degree turn at t = 3 s
        return np.array([-1.0 + 0.6 * t, 1.5]) if t < 3 else np.array([0.8 - 0.6 * (t - 3), 1.5])
    errs = feed(eng, 300, traj)
    turn = int(3 / 0.03)
    assert np.median(errs[-60:]) < 0.1                       # settles again after the turn
    assert errs[turn - 10:turn + 60].max() < 0.5             # bounded lag during the turn


def test_missing_measurements_coast_and_recover():
    eng = fusion.FusionEngine(list("ABC"), nodes=NODES)
    traj = lambda t: np.array([0.3, 1.2 + 0.2 * t])           # noqa: E731
    seen = []

    def skip(n, t):
        return 3.0 < t < 4.0                                  # every node silent for 1 s
    rng = np.random.default_rng(1)
    for k in range(250):
        t = k * 0.03
        seq_errs = feed.__wrapped__ if hasattr(feed, "__wrapped__") else None
        del seq_errs
        n = "ABC"[k % 3]
        if not skip(n, t):
            m = dict(v=2, type="meas", node=n, seq=k, t=t, age=0.05, synced=True, valid=True,
                     bearing=(brg(n, traj(t)) + rng.normal(0, 1.5)) % 360, sigma=1.5)
            eng.add(m, t + 0.05)
        eng.step(t + 0.05)
        if eng.trk.active:
            seen.append((t, eng.trk.state))
    states = dict(seen)
    assert any(s == "coasting" for t, s in seen if 3.0 < t < 4.0)
    assert states[max(states)] == "confirmed"
    assert np.linalg.norm(eng.trk.x[:2] - traj(7.4)) < 0.15


def test_track_expires_without_data():
    eng = fusion.FusionEngine(list("ABC"), nodes=NODES)
    feed(eng, 60, lambda t: np.array([0.0, 1.5]))
    assert eng.trk.active
    eng.step(60 * 0.03 + config.EXPIRE_S + 1.0)
    assert not eng.trk.active
    assert any("deleted" in e for _, e in eng.events)


def test_single_node_never_starts_a_track():
    eng = fusion.FusionEngine(list("ABC"), nodes=NODES)
    feed(eng, 100, lambda t: np.array([0.0, 1.5]), names="A")
    assert not eng.trk.active


def test_out_of_order_equals_in_order():
    traj = lambda t: np.array([-0.5 + 0.4 * t, 1.0 + 0.1 * t])  # noqa: E731
    rng = np.random.default_rng(5)
    msgs = []
    for k in range(150):
        t = k * 0.03
        n = "ABC"[k % 3]
        msgs.append(dict(v=2, type="meas", node=n, seq=k, t=t, age=0.1, synced=True, valid=True,
                         bearing=(brg(n, traj(t)) + rng.normal(0, 1.0)) % 360, sigma=1.5))
    e1 = fusion.FusionEngine(list("ABC"), nodes=NODES)
    for m in msgs:
        e1.add(m, m["t"] + 0.1)
        e1.step(m["t"] + 0.1)
    e2 = fusion.FusionEngine(list("ABC"), nodes=NODES)
    order = np.argsort([m["t"] + 0.1 + (0.25 if m["node"] == "B" else 0.0) for m in msgs], kind="stable")
    for i in order:                                           # node B arrives 250 ms late
        m = msgs[i]
        r = m["t"] + 0.1 + (0.25 if m["node"] == "B" else 0.0)
        e2.add(m, r)
        e2.step(r)
    e2.step(10.0 - config.EXPIRE_S + 1)
    e1.step(10.0 - config.EXPIRE_S + 1)
    assert e2.n_late == 0 and e2.n_oosm > 0
    assert e2.trk.x == pytest.approx(e1.trk.x, abs=1e-6)


def test_unsynced_node_uses_arrival_time_and_stale_dropped():
    eng = fusion.FusionEngine(list("ABC"), nodes=NODES)
    m = dict(v=2, type="meas", node="A", seq=1, t=12345.0, age=0.2, synced=False, valid=True, bearing=30.0, sigma=2.0)
    eng.add(m, 100.0)
    assert eng.heap[0][0] == pytest.approx(99.8)              # arrival - age, not the bogus clock
    assert "not synced" in eng.status["A"].warn
    m2 = dict(m, synced=True, t=50.0, age=0.2)                # synced but 50 s old
    eng.add(m2, 100.0)
    assert eng.status["A"].n_stale >= 1 and "late" in eng.status["A"].warn
