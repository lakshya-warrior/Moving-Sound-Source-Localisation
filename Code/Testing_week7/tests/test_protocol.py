import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config  # noqa: E402
import protocol  # noqa: E402


def frames(n, seed=0, start=0):
    rng = np.random.default_rng(seed)
    out = []
    for k in range(n):
        x = rng.integers(-3000, 3000, size=(config.CHUNK, 3)).astype(np.int16)
        out.append((start + k, x, protocol.encode_frame(start + k, x)))
    return out


def test_crc_is_xmodem():
    assert protocol.crc16(b"123456789") == 0x31C3          # CRC-16/XMODEM check value


def test_frame_layout_matches_firmware():
    x = np.zeros((256, 3), np.int16)
    b = protocol.encode_frame(7, x, fs=12000, flags=4, dropped=3, t_us=99)
    assert len(b) == protocol.frame_len(256) == 1562
    assert b[:4] == b"\xDE\xAD\xBE\xEF"
    assert b[4] == 2 and b[5] == 3
    assert int.from_bytes(b[6:8], "little") == 256
    assert int.from_bytes(b[8:10], "little") == 12000
    assert int.from_bytes(b[10:12], "little") == 4
    assert int.from_bytes(b[12:16], "little") == 7
    assert int.from_bytes(b[16:20], "little") == 3
    assert int.from_bytes(b[20:24], "little") == 99


def test_roundtrip_and_byte_by_byte():
    fr = frames(5)
    p = protocol.FrameParser()
    got = []
    blob = b"".join(f[2] for f in fr)
    for i in range(len(blob)):                               # worst case: one byte per read
        got += p.feed(blob[i:i + 1])
    assert [g.seq for g in got] == [0, 1, 2, 3, 4]
    for g, (_, x, _) in zip(got, fr):
        assert np.array_equal(g.x, x.astype(np.float32))


def test_corruption_resync_and_text():
    fr = frames(4)
    bad = bytearray(fr[1][2])
    bad[500] ^= 0x55                                         # flip bits in the payload
    blob = b"#LEVELS rms: Mic1=1\n" + fr[0][2] + b"\x00\xff junk" + bytes(bad) + fr[2][2] + b"#INFO fs=12000\n" + fr[3][2]
    p = protocol.FrameParser()
    got = p.feed(blob)
    assert [g.seq for g in got] == [0, 2, 3]
    assert p.stats["crc_err"] >= 1
    assert "#LEVELS rms: Mic1=1" in p.lines and "#INFO fs=12000" in p.lines


def test_false_magic_and_bad_header():
    x = np.zeros((256, 3), np.int16)
    good = protocol.encode_frame(1, x)
    fake = b"\xDE\xAD\xBE\xEF" + bytes([9, 3]) + b"\x00" * 30       # wrong version
    p = protocol.FrameParser()
    got = p.feed(fake + good)
    assert [g.seq for g in got] == [1]
    assert p.stats["bad_hdr"] >= 1


def test_truncated_frame_waits():
    x = np.zeros((256, 3), np.int16)
    good = protocol.encode_frame(1, x)
    p = protocol.FrameParser()
    assert p.feed(good[:700]) == []
    assert [g.seq for g in p.feed(good[700:])] == [1]


def test_seq_tracker():
    s = protocol.SeqTracker()
    assert s.check(10) == 0
    assert s.check(11) == 0
    assert s.check(14) == 2 and s.lost_chunks == 2
    assert s.check(13) == -1                                # old / out of order
    s2 = protocol.SeqTracker()
    s2.check(0xFFFFFFFF)
    assert s2.check(0) == 0                                 # wrap-around is contiguous


def test_sample_clock_lower_envelope():
    rng = np.random.default_rng(3)
    fs, true_off = 12000.0, 123.456
    c = protocol.SampleClock(fs)
    for k in range(400):
        last = (k + 1) * 256 - 1
        t_cap = true_off + (last + 1) / fs
        c.observe(last, t_cap + abs(rng.exponential(0.006)) + 0.001)   # USB/queueing jitter
    assert abs(c.to_host(0) - true_off) < 0.003


def test_clock_sync_min_rtt():
    rng = np.random.default_rng(4)
    cs = protocol.ClockSync()
    true = 5.25                                              # fuse = local + 5.25
    for k in range(20):
        t0 = k * 1.0
        up, down = 0.002 + rng.exponential(0.02), 0.002 + rng.exponential(0.02)
        t1 = t0 + up + true
        t2 = t1 + 0.0001
        t3 = t2 - true + down
        cs.add(t0, t1, t2, t3)
    off, err = cs.get()
    assert abs(off - true) <= err + 1e-9 and err < 0.01
    cs.add(100, 100 + true + 1.0, 100 + true + 1.0, 101.5)  # rtt 1.5 s: ignored
    assert cs.get()[0] == off


def _msg(**kw):
    m = dict(v=config.MSG_VERSION, type="meas", node="A", seq=1, t=10.0, valid=True, bearing=45.0, sigma=3.0)
    m.update(kw)
    return json.dumps(m).encode()


def test_parse_msg_validation():
    assert protocol.parse_msg(_msg(bearing=400.0))["bearing"] == pytest.approx(40.0)
    for bad in (_msg(v=1), _msg(type="x"), _msg(sigma=0.0), _msg(bearing=None),
                b"\xff\xfe", b"[1,2]", _msg(node=5), b"x" * 5000):
        with pytest.raises(ValueError):
            protocol.parse_msg(bad)
    with pytest.raises(ValueError):
        protocol.parse_msg(_msg().replace(b"45.0", b"NaN"))
    with pytest.raises(ValueError):
        protocol.parse_msg(_msg(), known_nodes={"B"})
    m = protocol.parse_msg(_msg(valid=False, bearing=None, sigma=None))
    assert m["valid"] is False
