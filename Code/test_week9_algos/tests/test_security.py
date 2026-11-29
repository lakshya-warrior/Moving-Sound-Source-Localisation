"""Week 9: message signing, replay protection, rate limiting and the new message fields."""
import json
import time

import numpy as np
import pytest

import config
import dsp
import protocol
import security

K1, K2 = b"k" * 32, b"j" * 32


def body(**kw):
    m = dict(v=config.MSG_VERSION, type="meas", node="A", seq=1, t=1.0, valid=True, bearing=10.0, sigma=3.0)
    m.update(kw)
    return protocol.encode(m)


def test_sign_roundtrip():
    raw = security.sign(K1, body())
    b, signed = security.unwrap(K1, raw)
    assert signed and json.loads(b)["node"] == "A"


def test_tampered_or_wrong_key_rejected():
    raw = security.sign(K1, body())
    bad = raw.replace(b'"bearing":10.0', b'"bearing":99.0')
    with pytest.raises(ValueError, match="signature"):
        security.unwrap(K1, bad)
    with pytest.raises(ValueError, match="signature"):
        security.unwrap(K2, raw)


def test_unsigned_rejected_when_key_set_and_accepted_without():
    with pytest.raises(ValueError, match="unsigned"):
        security.unwrap(K1, body())
    assert security.unwrap(None, body()) == (body(), False)
    with pytest.raises(ValueError, match="no secret.key"):
        security.unwrap(None, security.sign(K1, body()))


def test_replay_and_stale_rejected():
    g = security.ReplayGuard()
    n = security.Nonces()
    a, b = n.next(), n.next()
    assert b > a
    g.check("A", a)
    g.check("A", b)
    with pytest.raises(ValueError, match="replayed"):
        g.check("A", a)                                   # same message again
    with pytest.raises(ValueError, match="off this laptop"):
        g.check("A", int((time.time() - 3600) * 1e6))     # an hour old
    g.check("B", a)                                       # other sender: independent


def test_rate_limiter():
    r = security.RateLimiter(rate=5)
    ok = sum(r.allow("1.2.3.4") for _ in range(20))
    assert 4 <= ok <= 6
    assert r.allow("5.6.7.8")


def test_dashboard_token_stable_with_key():
    assert security.dashboard_token(K1) == security.dashboard_token(K1) != security.dashboard_token(K2)
    assert security.is_local("127.0.0.1") and security.is_local("::1") and not security.is_local("192.168.1.5")


def test_alg_and_diag_fields_validate():
    mics = config.NODES["B"]["mics"]
    d = dsp.StreamingDOA(mics, keep_curves=True)
    rng = np.random.default_rng(0)
    s = rng.normal(0, 3000, 12000 * 2 + 4000)
    m = d.m
    tau = -(np.asarray(mics, float) @ dsp.unit(60.0)) / m.c * m.fs      # per-mic arrival delay (samples)
    x = np.stack([np.interp(np.arange(24000) - t, np.arange(len(s)), s) for t in tau], axis=1)
    d.push(x, 0)
    e = [e for e in d.poll() if e.get("valid")][-1]
    alg = protocol.alg_fields(e)
    assert set(alg) == {"gcc", "srp", "music"} and abs(dsp.angdiff(alg["srp"][0], 60.0)) < 3
    msg = dict(v=config.MSG_VERSION, type="meas", node="B", seq=3, t=1.0, valid=True, bearing=60.0, sigma=3.0, alg=alg)
    assert protocol.parse_msg(protocol.encode(msg))["alg"]["gcc"][2] in (True, False)
    dg = dict(v=config.MSG_VERSION, type="diag", node="B", seq=3, t=1.0, valid=True, **protocol.diag_fields(e, m))
    raw = protocol.encode(dg)
    assert len(raw) < config.MAX_DATAGRAM
    assert protocol.parse_msg(raw)["srp"]["step"] > 0
    dg["gcc"] = [{"y": ["x"], "lag0": 0, "dlag": 1}]
    with pytest.raises(ValueError):
        protocol.parse_msg(protocol.encode(dg))
