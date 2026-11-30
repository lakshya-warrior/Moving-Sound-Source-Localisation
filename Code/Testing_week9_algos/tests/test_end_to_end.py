"""Whole pipeline in virtual time: simulated audio -> streaming DOA -> messages -> fusion -> track."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import bench  # noqa: E402
import sim  # noqa: E402


@pytest.mark.parametrize("method", ["gcc", "srp", "combined"])
def test_moving_source_tracked(method):
    r = bench.scenario("t", ["A", "B", "C"], sim.trajectory("circle", 0.5, center=(0.0, 1.6), size=0.8),
                       secs=6.0, methods=(method,), seed=3, quiet=True)[method]
    assert r["coverage"] > 0.9
    assert r["trk_med"] < 0.12 and r["ang_med"] < 1.5


def test_deterministic_with_seed():
    kw = dict(names=["A", "B", "C"], traj=sim.trajectory("line", 0.5, p0=(-1, 1.2), p1=(1, 1.8)), secs=4.0,
              methods=("combined",), seed=9, quiet=True)
    a = bench.scenario("d", **kw)["combined"]
    b = bench.scenario("d", **kw)["combined"]
    for k in ("ang_med", "fix_med", "trk_med", "valid"):
        assert a[k] == b[k]


def test_outage_and_loss_recovers():
    r = bench.scenario("o", ["A", "B", "C"], sim.trajectory("circle", 0.5, center=(0.0, 1.6), size=0.8),
                       secs=10.0, methods=("combined",), drop=0.3, outages={"B": [(3.0, 6.0)]}, seed=4,
                       quiet=True)["combined"]
    assert r["coverage"] > 0.85 and r["trk_med"] < 0.15


def test_too_quiet_shows_no_track():
    r = bench.scenario("q", ["A", "B", "C"], sim.trajectory("static", point=(0.3, 1.5)), secs=4.0,
                       snr_db=-20.0, methods=("combined",), seed=2, quiet=True)["combined"]
    assert r["coverage"] < 0.05


def test_trajectories_are_continuous():
    for kind in ("line", "circle", "ellipse", "zigzag", "tour"):
        f = sim.trajectory(kind, 0.7)
        t = np.linspace(0, 20, 4001)
        p = f(t)
        step = np.linalg.norm(np.diff(p, axis=0), axis=1)
        assert step.max() <= 0.7 * (t[1] - t[0]) * 1.01 + 1e-9 or (kind == "ellipse" and
                                                                  step.mean() <= 0.7 * (t[1] - t[0]) * 1.01), kind
