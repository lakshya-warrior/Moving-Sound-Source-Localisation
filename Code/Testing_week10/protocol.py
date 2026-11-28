"""
Wire formats and time keeping.

SERIAL FRAME (ESP32 -> host), little endian, one per CHUNK samples (must match mic_node.ino):
   off size
    0   4   magic  DE AD BE EF
    4   1   version (=2)
    5   1   channels (=3)
    6   2   n  samples per channel
    8   2   sample rate (Hz)
   10   2   flags  bit0 I2S read error before this chunk, bit1 chunk(s) dropped before this one
                   bit2 clipping inside this chunk, bit3 test pattern
   12   4   seq    chunk counter (counts every chunk read from the mics, sent or not)
   16   4   dropped_total  chunks the board dropped because the link was too slow
   20   4   t_us   esp_timer microseconds (low 32 bits) when the chunk finished
   24  2nc  samples, interleaved Mic1, Mic2, Mic3 (int16)
  ...   2   CRC-16/XMODEM (poly 0x1021, init 0) over bytes [4, 24 + 2nc)
Text the board prints (replies to 'L', 'I', boot banner) starts with '#' and ends with '\n'; it is
only written between frames, so the parser passes it through as text lines.

NETWORK (node -> fuse), UDP JSON, see encode_meas / parse_msg.
"""
import binascii
import json
import math
import struct
import threading
import time
from collections import deque

import numpy as np

import config

MAGIC = b"\xDE\xAD\xBE\xEF"
VERSION = 2               # 16-bit samples (USB firmware)
VERSION_MULAW = 3         # week 10 Wi-Fi v2: 8-bit G.711 mu-law samples, same header
HDR = struct.Struct("<BBHHHIII")          # version .. t_us (20 bytes after the magic)
HDR_LEN = 4 + HDR.size                    # 24
F_I2S_ERR, F_DROPPED, F_CLIP, F_PATTERN = 1, 2, 4, 8
MAX_N = 2048


def crc16(data):
    return binascii.crc_hqx(data, 0)       # CRC-16/XMODEM, same as the firmware


def frame_len(n, ch=3, ver=VERSION):
    return HDR_LEN + n * ch * (1 if ver == VERSION_MULAW else 2) + 2


# ---- G.711 mu-law (week 10): 8 bits per sample, same bearing accuracy as 16-bit in our tests ----
_MU_BIAS, _MU_CLIP = 0x84, 32635


def mulaw_encode(x):
    x = np.clip(np.asarray(x, np.int32), -32768, 32767)
    sign = (x < 0).astype(np.int32)
    m = np.minimum(np.abs(x), _MU_CLIP) + _MU_BIAS
    exp = np.clip(np.floor(np.log2(m)).astype(np.int32) - 7, 0, 7)
    mant = (m >> (exp + 3)) & 0x0F
    return ((~((sign << 7) | (exp << 4) | mant)) & 0xFF).astype(np.uint8)


def _mulaw_table():
    u = (~np.arange(256, dtype=np.int32)) & 0xFF
    sign, exp, mant = u & 0x80, (u >> 4) & 7, u & 0x0F
    m = (((mant << 3) + _MU_BIAS) << exp) - _MU_BIAS
    return np.where(sign, -m, m).astype(np.float32)


MULAW_DECODE = _mulaw_table()


def encode_frame(seq, samples, fs=config.FS, flags=0, dropped=0, t_us=0, mulaw=False):
    """samples (n, ch) int16 -> bytes. Used by tests and the simulator."""
    samples = np.asarray(samples, dtype="<i2")
    n, ch = samples.shape
    payload = mulaw_encode(samples).tobytes() if mulaw else samples.tobytes()
    body = HDR.pack(VERSION_MULAW if mulaw else VERSION, ch, n, fs, flags, seq & 0xFFFFFFFF, dropped,
                    t_us & 0xFFFFFFFF) + payload
    return MAGIC + body + struct.pack("<H", crc16(body))


class Frame:
    __slots__ = ("seq", "fs", "flags", "dropped", "t_us", "x", "t_host")

    def __init__(self, seq, fs, flags, dropped, t_us, x, t_host):
        self.seq, self.fs, self.flags, self.dropped, self.t_us, self.x, self.t_host = \
            seq, fs, flags, dropped, t_us, x, t_host


class FrameParser:
    """Incremental, resynchronising parser. feed(bytes, t) -> list of Frame; text lines go to .lines.
    Every frame is checked for version, channel count, length, sample rate and CRC; anything that
    fails is skipped by searching for the next magic, so corruption costs at most one chunk."""

    def __init__(self, channels=3, fs_expected=None):
        self.buf = bytearray()
        self.channels = channels
        self.fs_expected = fs_expected
        self.lines = deque(maxlen=200)
        self._text = bytearray()
        self.stats = dict(frames=0, crc_err=0, bad_hdr=0, junk_bytes=0, fs_mismatch=0)

    def _junk(self, b):
        # Bytes outside frames: board text lines start with '#' and end with '\n'; anything else
        # (e.g. the remains of a corrupted frame) is counted as junk and never printed.
        for c in b:
            if c == 35:                                    # '#': a text line starts here
                self._text = bytearray(b"#")
            elif not self._text:
                self.stats["junk_bytes"] += 1
            elif c == 10:
                self.lines.append(self._text.decode("ascii", "replace").strip())
                self._text = bytearray()
            elif 32 <= c < 127 or c == 9:
                if len(self._text) < 400:
                    self._text.append(c)
            elif c != 13:
                self.stats["junk_bytes"] += 1              # binary inside a "line": not text
                self._text = bytearray()

    def feed(self, data, t_host=None):
        if t_host is None:
            t_host = time.monotonic()
        self.buf += data
        out = []
        buf = self.buf
        while True:
            i = buf.find(MAGIC)
            if i < 0:
                keep = 3                                   # a magic may be split across reads
                if len(buf) > keep:
                    self._junk(bytes(buf[:-keep]))
                    del buf[:-keep]
                break
            if i > 0:
                self._junk(bytes(buf[:i]))
                del buf[:i]
            if len(buf) < HDR_LEN:
                break
            ver, ch, n, fs, flags, seq, dropped, t_us = HDR.unpack_from(buf, 4)
            if ver not in (VERSION, VERSION_MULAW) or ch != self.channels or not (1 <= n <= MAX_N) or not (4000 <= fs <= 96000):
                self.stats["bad_hdr"] += 1
                del buf[:1]                                # false magic: resync one byte later
                continue
            L = frame_len(n, ch, ver)
            if len(buf) < L:
                break
            body = bytes(buf[4:L - 2])
            (crc,) = struct.unpack_from("<H", buf, L - 2)
            if crc16(body) != crc:
                self.stats["crc_err"] += 1
                del buf[:1]
                continue
            if self.fs_expected and fs != self.fs_expected:
                self.stats["fs_mismatch"] += 1
            if ver == VERSION_MULAW:
                x = MULAW_DECODE[np.frombuffer(body, dtype=np.uint8, offset=HDR.size, count=n * ch)].reshape(n, ch)
            else:
                x = np.frombuffer(body, dtype="<i2", offset=HDR.size, count=n * ch).reshape(n, ch).astype(np.float32)
            out.append(Frame(seq, fs, flags, dropped, t_us, x, t_host))
            self.stats["frames"] += 1
            del buf[:L]
        return out


class SeqTracker:
    """Turns chunk sequence numbers into a gap-aware sample timeline."""

    def __init__(self):
        self.next = None
        self.gaps = 0
        self.lost_chunks = 0
        self.dup_or_old = 0

    def check(self, seq):
        """-> number of missing chunks before this one (0 = contiguous), or -1 = drop (old/duplicate)."""
        if self.next is None:
            self.next = (seq + 1) & 0xFFFFFFFF
            return 0
        d = (seq - self.next) & 0xFFFFFFFF
        if d >= 0x80000000:                                # behind: duplicate / out of order
            self.dup_or_old += 1
            return -1
        self.next = (seq + 1) & 0xFFFFFFFF
        if d:
            self.gaps += 1
            self.lost_chunks += d
        return d


class SampleClock:
    """Maps a sample index of one board to the host's monotonic clock.

    A frame whose last sample has index k arrives at t_arr >= t_capture(k) + transmission time.
    The minimum of (t_arr - k/fs) over a sliding window is therefore the best estimate of the
    capture-time offset (queueing and USB latency only ever add delay).  The window is short
    enough (20 s) that the board's crystal drift (< 50 ppm -> < 1 ms) does not matter."""

    def __init__(self, fs, frame_tx_s=0.0, window_s=20.0):
        self.fs = float(fs)
        self.tx = frame_tx_s
        self.window = window_s
        self.hist = deque()           # (t_arr, offset)
        self.offset = None

    def observe(self, last_sample_idx, t_arr):
        off = t_arr - self.tx - (last_sample_idx + 1) / self.fs
        h = self.hist
        while h and h[-1][1] >= off:                       # monotone deque -> O(1) sliding min
            h.pop()
        h.append((t_arr, off))
        while h[0][0] < t_arr - self.window:
            h.popleft()
        self.offset = h[0][1]

    def to_host(self, sample_idx):
        return None if self.offset is None else self.offset + sample_idx / self.fs


class ClockSync:
    """NTP-style offset between this machine and the fusion host (no NTP daemon needed).
    fuse_time = local_monotonic + offset.  The sample with the smallest round trip in the last
    `keep` pings wins; its error is bounded by rtt/2."""

    def __init__(self, keep=16):
        self.samples = deque(maxlen=keep)
        self.lock = threading.Lock()
        self.offset = None
        self.err = None
        self.last_ok = None

    def add(self, t0, t1, t2, t3):
        rtt = (t3 - t0) - (t2 - t1)
        if rtt < 0 or rtt > config.SYNC_MAX_RTT_S:
            return
        off = ((t1 - t0) + (t2 - t3)) / 2.0
        with self.lock:
            self.samples.append((rtt, off))
            rtt_b, off_b = min(self.samples)
            self.offset, self.err, self.last_ok = off_b, rtt_b / 2.0, t3

    def get(self):
        with self.lock:
            return self.offset, self.err


# ------------------------------- network messages --------------------------------
def encode(d):
    return json.dumps(d, separators=(",", ":")).encode()


def _finite(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


MEAS_FIELDS = dict(node=str, seq=int, t=float, valid=bool)


def parse_msg(raw, known_nodes=None):
    """Validate one UDP datagram. Returns a dict or raises ValueError with the reason."""
    if len(raw) > config.MAX_DATAGRAM:
        raise ValueError("datagram too large")
    try:
        m = json.loads(raw.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        raise ValueError(f"not JSON: {e}")
    if not isinstance(m, dict):
        raise ValueError("not an object")
    if m.get("v") != config.MSG_VERSION:
        raise ValueError(f"protocol version {m.get('v')} != {config.MSG_VERSION} (update the node)")
    typ = m.get("type")
    if typ == "sync_req":
        if not _finite(m.get("t0")):
            raise ValueError("sync_req without t0")
        return m
    if typ not in ("meas", "diag"):
        raise ValueError(f"unknown type {typ!r}")
    node = m.get("node")
    if not isinstance(node, str) or len(node) > 16 or (known_nodes is not None and node not in known_nodes):
        raise ValueError(f"unknown node {node!r}")
    if typ == "diag":
        return _check_diag(m)
    alg = m.get("alg")
    if alg is not None:
        if not isinstance(alg, dict):
            raise ValueError("bad alg field")
        for k, v in list(alg.items()):
            if k not in ("gcc", "srp") or not isinstance(v, list) or len(v) < 3 or \
                    not all(_finite(x) for x in v[:2]) or not isinstance(v[2], bool):
                raise ValueError("bad alg field")
    if not isinstance(m.get("seq"), int) or not _finite(m.get("t")) or not isinstance(m.get("valid"), bool):
        raise ValueError("missing seq/t/valid")
    if m["valid"]:
        for k in ("bearing", "sigma"):
            if not _finite(m.get(k)):
                raise ValueError(f"valid measurement without finite {k}")
        if not (0.0 < m["sigma"] <= 180.0):
            raise ValueError("sigma out of range")
        m["bearing"] = float(m["bearing"]) % 360.0
    if not m.get("synced", False):
        m["synced"] = False
    return m


def _num_list(v, n_max):
    return isinstance(v, list) and len(v) <= n_max and all(_finite(x) for x in v)


def _check_diag(m):
    """GCC/SRP curves of one node (week 9).  Only shape and finiteness are checked: the values are
    displayed, never used for positioning."""
    srp = m.get("srp")
    if srp is not None and not (isinstance(srp, dict) and _num_list(srp.get("y"), 720) and _finite(srp.get("step"))):
        raise ValueError("bad diag.srp")
    gcc = m.get("gcc")
    if gcc is not None:
        if not isinstance(gcc, list) or len(gcc) > 3:
            raise ValueError("bad diag.gcc")
        for g in gcc:
            if not (isinstance(g, dict) and _num_list(g.get("y"), 600) and _finite(g.get("lag0")) and _finite(g.get("dlag"))):
                raise ValueError("bad diag.gcc")
    for k in ("rms_ch", "taus", "taus_expect", "cal"):
        if m.get(k) is not None and not _num_list(m[k], 3):
            raise ValueError(f"bad diag.{k}")
    return m


# ------------------------------- week 9: algorithm results and curves --------------------------
def alg_fields(e):
    """Per-algorithm results of one estimate (node-local bearings): {"gcc": [b, sigma, ok, resid],
    "srp": [b, sigma, ok, coherence]}, or None when the estimator ran neither."""
    out = {}
    g, s = e.get("gcc"), e.get("srp")
    if g:
        out["gcc"] = [round(float(g["b"]), 2), round(float(g["sigma"]), 2), bool(g["ok"]), round(float(g.get("resid", 0.0)), 3)]
    if s:
        out["srp"] = [round(float(s["b"]), 2), round(float(s["sigma"]), 2), bool(s["ok"]), round(float(s.get("coh", 0.0)), 3)]
    return out or None


def diag_fields(e, model):
    """Compact GCC-PHAT / SRP-PHAT curves of one estimate for the dashboard (needs keep_curves)."""
    d = {}
    fs = model.fs
    c = e.get("srp_curve")
    if c is not None:
        c = np.asarray(c, float)
        step = float(model.grid_deg)
        if len(c) > 360:                                     # keep the datagram small
            k = int(math.ceil(len(c) / 360))
            c = c[:len(c) // k * k].reshape(-1, k).max(axis=1)
            step *= k
        d["srp"] = dict(y=[round(float(v), 3) for v in c], step=step)
    gc = e.get("gcc_curves")
    if gc is not None and e.get("norm"):
        pn = float(e["norm"]) / 3.0                          # per-pair normaliser: 1 = fully coherent
        d["gcc"] = []
        for p, y in enumerate(gc):
            lags = model.lags[p] * fs
            k = max(1, int(math.ceil(len(y) / 200)))
            d["gcc"].append(dict(y=[round(float(v) / pn, 3) for v in np.asarray(y)[::k]],
                                 lag0=round(float(lags[0]), 4), dlag=round(float(lags[1] - lags[0]) * k, 5),
                                 max=round(float(model.maxlag[p] * fs), 3)))
    g = e.get("gcc")
    if g is not None and g.get("taus") is not None:
        d["taus"] = [round(float(t) * fs, 3) for t in g["taus"]]
    if e.get("valid") and e.get("bearing") is not None:
        d["taus_expect"] = [round(float(t) * fs, 3) for t in model.tau_of(e["bearing"])]
    rc = e.get("rms_ch")
    if rc is not None:
        d["rms_ch"] = [round(float(v), 1) for v in rc]
    return d
