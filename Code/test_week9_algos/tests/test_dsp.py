import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config  # noqa: E402
import dsp  # noqa: E402
import fusion  # noqa: E402
import sim  # noqa: E402

MICS = config.NODES["A"]["mics"]
FS = config.FS


def plane_wave(bearing_deg, secs=2.0, delays=(0, 0, 0), snr_db=30, seed=0, mics=MICS):
    """Far-field white noise from bearing (node frame) with exact fractional delays."""
    rng = np.random.default_rng(seed)
    n = int(secs * FS)
    s = rng.standard_normal(n)
    u = dsp.unit(bearing_deg)
    P = np.asarray(mics)
    t = -(P @ u) / config.C * FS + np.asarray(delays, float)   # arrival (samples), t_k = -u.p_k/c
    S, f = np.fft.rfft(s), np.fft.rfftfreq(n)
    x = np.stack([np.fft.irfft(S * np.exp(-2j * np.pi * f * d), n) for d in t], axis=1)
    x *= 2000 / x.std()
    return x + rng.standard_normal(x.shape) * 2000 / 10 ** (snr_db / 20)


def test_delay_sign_convention():
    """Source on +x: Mic2 (x=0.14) hears it first, so tau_12 = t1 - t2 > 0 and the GCC peak is there."""
    m = dsp.ArrayModel(MICS)
    tau = m.tau_of(0.0)
    assert tau[0] == pytest.approx(0.14 / config.C, rel=1e-9)
    x = plane_wave(0.0)
    S, _ = dsp.welch_cross(x, m)
    G, _ = m.phat(S)
    lags = m.gcc_lags(G)
    assert lags[0] == pytest.approx(tau[0], abs=0.1 / FS)
    assert lags[0] > 0


@pytest.mark.parametrize("method", ["gcc", "srp", "music", "combined"])
@pytest.mark.parametrize("bearing", [0, 30, 75, 90, 135, 180, 200, 270, 315, 350])
def test_far_field_all_directions(method, bearing):
    es = [e for e in dsp.analyse_block(plane_wave(bearing, seed=bearing), MICS, method=method) if e.valid]
    assert len(es) > 10
    err = np.array([abs(dsp.angdiff(e.bearing, bearing)) for e in es])
    assert np.median(err) < 1.0, (method, bearing, np.median(err))


def test_streaming_equals_block():
    x = plane_wave(60.0)
    a = dsp.analyse_block(x, MICS)
    d = dsp.StreamingDOA(MICS)
    out = []
    for s in range(0, len(x), 256):
        d.push(x[s:s + 256], s)
        out += d.poll()
    assert len(out) == len(a)
    for e1, e2 in zip(a, out):
        assert e1.valid == e2.valid
        if e1.valid:
            assert e1.bearing == pytest.approx(e2.bearing, abs=1e-6)
            assert e1["t_idx"] == pytest.approx(e2["t_idx"])


def test_gap_handling_keeps_timeline():
    x = plane_wave(120.0, secs=3.0)
    d = dsp.StreamingDOA(MICS)
    out = []
    for s in range(0, len(x), 256):
        if 12000 <= s < 12000 + 256 * 3:                    # three chunks lost
            continue
        d.push(x[s:s + 256], s)
        out += d.poll()
    assert d.stats["gap_frames"] > 0
    v = [e for e in out if e.valid]
    assert all(abs(dsp.angdiff(e.bearing, 120.0)) < 2 for e in v)
    t = [e["t_idx"] for e in out]
    assert all(b > a for a, b in zip(t, t[1:]))             # timestamps strictly increase


def test_quiet_input_is_rejected():
    x = np.random.default_rng(0).standard_normal((FS * 2, 3)) * 3
    es = dsp.analyse_block(x, MICS)
    assert es and not any(e.valid for e in es)
    assert es[-1]["reason"] == "quiet"


def test_diffuse_noise_is_rejected():
    """Loud but incoherent noise (independent per mic) must not produce a confident bearing."""
    x = np.random.default_rng(1).standard_normal((FS * 3, 3)) * 500
    es = dsp.analyse_block(x, MICS, method="combined")
    assert np.mean([e.valid for e in es]) < 0.1


def test_calibration_recovers_offsets():
    x = plane_wave(90.0, delays=(0, 0.0, 2.0), secs=3.0)
    cal, txt, _ = dsp.calibrate(x, MICS, 90.0)
    assert cal[1] == pytest.approx(0.0, abs=0.1) and cal[2] == pytest.approx(2.0, abs=0.1)
    x = plane_wave(30.0, delays=(0, 0.5, -1.25), secs=3.0, seed=5)
    cal, _, _ = dsp.calibrate(x, MICS, 30.0)
    assert cal[1] == pytest.approx(0.5, abs=0.1) and cal[2] == pytest.approx(-1.25, abs=0.1)
    # applying the calibration removes the bias
    x = plane_wave(200.0, delays=(0, 0.5, -1.25), seed=6)
    es = [e for e in dsp.analyse_block(x, MICS, cal=cal) if e.valid]
    assert np.median([abs(dsp.angdiff(e.bearing, 200.0)) for e in es]) < 1.0


def test_multi_angle_calibration():
    res = []
    for ang in (0, 90, 180, 270):
        _, _, r = dsp.calibrate(plane_wave(ang, delays=(0, 0, 1.0), seed=ang), MICS, ang)
        res.append(r)
    cal, spread, info = dsp.combine_calibrations(res)
    assert cal[2] == pytest.approx(1.0, abs=0.08) and spread.max() < 0.1 and not info["dropped"]
    # one angle measured badly (wrong peak): it is detected and left out
    bad = dict(res[1], d=[0.0, res[1]["d"][1] + 2.5, res[1]["d"][2]])
    cal, spread, info = dsp.combine_calibrations([res[0], bad, res[2], res[3]])
    assert info["dropped"] == [90] and cal[2] == pytest.approx(1.0, abs=0.08)


def test_port_offset_scan_finds_shift():
    m = dsp.ArrayModel(MICS)
    x = plane_wave(140.0, delays=(0, 0, 2.0))
    S, _ = dsp.welch_cross(x, m)
    best = max(dsp.port_offset_scan(S, m), key=lambda r: r[1])
    assert best[0] == 2


def test_rotated_node_world_bearing():
    """Spherical simulation of a node with heading 90 deg: local + heading = true world bearing."""
    cfg = dict(pos=(0.5, -0.5), heading_deg=90.0, mics=MICS)
    src = (-1.5, 1.5)
    rng = np.random.default_rng(2)
    sig = sim.emission_signal("noise", 2.0, rng=rng)
    x = sim.render_node(cfg, sim.trajectory("static", point=src), 2.0, sig, snr_db=30, reverb_order=0, rng=rng)
    es = [e for e in dsp.analyse_block(x, MICS) if e.valid]
    wb = [fusion.world_bearing(cfg, e.bearing) for e in es]
    tb = float(sim.true_bearing(cfg, src))
    assert np.median([abs(dsp.angdiff(b, tb)) for b in wb]) < 1.5


def test_bad_inputs():
    with pytest.raises(ValueError):
        dsp.ArrayModel([(0, 0), (0.1, 0), (0.2, 0)])           # collinear
    with pytest.raises(ValueError):
        dsp.ArrayModel(MICS, cal=(0, float("nan"), 0))
    with pytest.raises(ValueError):
        dsp.StreamingDOA(MICS, method="bogus")


def test_circular_stats():
    m, s = dsp.circ_mean_std([359, 1, 0, 2, 358])
    assert abs(dsp.angdiff(m, 0)) < 1e-6 and s < 2
    assert dsp.angdiff(10, 350) == pytest.approx(20) and dsp.angdiff(350, 10) == pytest.approx(-20)
    assert math.isfinite(dsp.circ_mean_std([0, 180])[1])


@pytest.mark.parametrize("method", ["gcc", "srp", "music", "combined"])
def test_source_above_mic_plane(method):
    """Speaker 0.8 m higher than the mics, 1.3 m away (about 32 deg elevation): the in-plane bearing
    must still be right.  Flat-only SRP was off by about 8 deg here."""
    cfg = dict(pos=(0.0, 0.0), heading_deg=0.0, mics=MICS)
    rng = np.random.default_rng(4)
    errs = []
    for ang in (20, 110, 200, 290):
        src = sim.array_center(cfg) + 1.3 * dsp.unit(ang)
        x = sim.render_node(cfg, sim.trajectory("static", point=tuple(src)), 2.0, sim.emission_signal("noise", 2.0, rng=rng),
                            snr_db=25, reverb_order=0, rng=rng, height=0.8)
        tb = float(sim.true_bearing(cfg, src))
        errs += [abs(dsp.angdiff(e.bearing, tb)) for e in dsp.analyse_block(x, MICS, method=method) if e.valid]
    assert len(errs) > 20 and np.median(errs) < 2.0, np.median(errs)
