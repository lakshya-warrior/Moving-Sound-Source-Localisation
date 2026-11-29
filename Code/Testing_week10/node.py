"""
Node runtime (one per laptop/ESP32): serial acquisition thread -> processing thread -> UDP.

  SerialSource   reads the port, parses/validates frames, reconnects, sends commands
  ReplaySource   plays a WAV recorded with --save through the same path (real time or fast)
  NetClient      UDP to the fuse host + clock synchronisation (ping/pong, see protocol.ClockSync)
  Recorder       continuous 3-channel WAV + JSON sidecar (gap-filled, time-stamped)
  NodeProcessor  sequence/gap tracking, sample-index -> host-time mapping, StreamingDOA, messages
"""
import json
import os
import queue
import socket
import threading
import time
import wave
from collections import deque

import numpy as np

import config
import dsp
import protocol
import security
from fusion import world_bearing


def log(name, msg):
    print(f"[{name} {time.strftime('%H:%M:%S')}] {msg}", flush=True)


# ------------------------------------------------------------------ acquisition
def open_serial(port, baud, timeout=0.05):
    """pyserial open.  Pseudo-terminals (tools/fake_board.py) reject non-standard baud rates on
    macOS (ENOTTY from IOSSIOSPEED); they ignore the rate anyway, so retry at 115200.

    DTR/RTS are held de-asserted so that opening the port does NOT reset the ESP32.  The I2S0/I2S1
    sample alignment is fixed at boot and can differ by one sample from one boot to the next
    (calib.json history: Mic3 offset flips between 0 and -1), so a reset between `--calib` and a
    normal run silently invalidates the calibration.  Without the reset the calibration stays
    valid for as long as the board keeps its power."""
    import serial

    def _open(b):
        ser = serial.Serial()
        ser.port, ser.baudrate, ser.timeout, ser.write_timeout = port, b, timeout, 0.5
        # The ESP32 auto-reset circuit pulls EN low only while RTS is asserted and DTR is not.
        # The OS asserts both on open; pyserial then applies DTR first and RTS second, so asking
        # for both low passes through exactly that state and resets the board (seen on the lab's
        # adapters).  Drop RTS first, then DTR: (1,1) -> (1,0) -> (0,0) never touches it.
        ser.dtr = True
        ser.rts = False
        ser.open()
        try:
            ser.dtr = False
        except (OSError, serial.SerialException):   # pseudo-terminals have no modem lines
            pass
        return ser

    try:
        return _open(baud)
    except (OSError, serial.SerialException) as e:
        if ("/dev/ttys" in port or "/dev/pts/" in port) and ("25" in str(e) or "ioctl" in str(e)):
            return _open(115200)
        raise


class SerialSource(threading.Thread):
    """Owns the serial port. Frames go to out_q; board text lines are printed.  Survives unplugging,
    board resets and garbage on the line (reopens the port, re-sends 'S')."""

    def __init__(self, name, port, baud, out_q, stop, verbose_text=True):
        super().__init__(daemon=True, name=f"serial-{name}")
        self.name_, self.port, self.baud, self.q, self.stop = name, port, baud, out_q, stop
        self.parser = protocol.FrameParser(fs_expected=config.FS)
        self.cmds = queue.Queue()
        self.host_drops = 0
        self.reopens = 0
        self.connected = False
        self.board_info = {}
        self.verbose_text = verbose_text
        self.last_frame = None
        self.booted = False

    def command(self, c):
        self.cmds.put(c.encode() if isinstance(c, str) else c)

    def _open(self):
        ser = open_serial(self.port, self.baud)
        # The port is opened without a reset, but some USB-UART adapters reset the board anyway:
        # wait for the boot banner if anything arrives, move on quickly if the line stays silent.
        self.booted = False
        t0 = time.monotonic()
        got = False
        while time.monotonic() < t0 + 2.5 and not self.stop.is_set():
            data = ser.read(4096)
            if data:
                got = True
                self.parser.feed(data)
                self._lines()
                if self.booted:
                    break
            elif not got and time.monotonic() > t0 + 0.6:
                break
        ser.reset_input_buffer()
        self.parser.buf.clear()
        ser.write(b"I")
        ser.write(b"S")
        return ser

    def _lines(self):
        while self.parser.lines:
            l = self.parser.lines.popleft()
            if l.startswith("#READY"):
                self.booted = True
            if l.startswith("#INFO"):
                kv = dict(p.split("=", 1) for p in l.split()[1:] if "=" in p)
                self.board_info = kv
                if self.booted and kv.get("i2s_sync") != "1":
                    self.booted = False
                    log(self.name_, "WARNING: the board has just REBOOTED. This firmware fixes the Mic3 (I2S1) "
                                    "alignment at boot and it can change by 1 sample between boots, which shifts "
                                    "bearings by 10-25 deg. Check a source at a known angle, or re-run "
                                    "--calib, before trusting this run.")
                bad = []
                if kv.get("fs") and int(kv["fs"]) != config.FS:
                    bad.append(f"board fs={kv['fs']} but config.FS={config.FS}")
                if kv.get("proto") and int(kv["proto"]) not in (protocol.VERSION, protocol.VERSION_MULAW):
                    bad.append(f"board protocol {kv['proto']} is not {protocol.VERSION} (USB) or "
                               f"{protocol.VERSION_MULAW} (Wi-Fi v2): re-flash the board")
                if kv.get("chunk") and int(kv["chunk"]) != config.CHUNK:
                    bad.append(f"board chunk={kv['chunk']} but config.CHUNK={config.CHUNK}")
                if bad:
                    log(self.name_, "CONFIG MISMATCH: " + "; ".join(bad))
            if self.verbose_text and l.startswith("#"):
                log(self.name_, f"board: {l[1:]}")
            elif self.verbose_text and not l.startswith("#") and len(l) > 3:
                log(self.name_, f"board text: {l[:80]}")

    def run(self):
        ser = None
        while not self.stop.is_set():
            try:
                if ser is None:
                    ser = self._open()
                    self.connected = True
                    self.last_frame = time.monotonic()
                    log(self.name_, f"serial {self.port} @ {self.baud} open, streaming requested")
                while not self.cmds.empty():
                    ser.write(self.cmds.get_nowait())
                data = ser.read(max(1, min(ser.in_waiting, 65536)))
                now = time.monotonic()
                if data:
                    for f in self.parser.feed(data, now):
                        self.last_frame = now
                        try:
                            self.q.put_nowait(f)
                        except queue.Full:
                            self.host_drops += 1        # processing too slow: becomes a seq gap
                    if self.parser.lines:
                        self._lines()
                quiet = now - self.last_frame
                if quiet > 6.0:
                    raise IOError("no valid frames for 6 s")
                if quiet > 2.0 and int(quiet * 10) % 10 == 0:
                    ser.write(b"S")                     # board may have rebooted without us noticing
            except Exception as e:                      # serial.SerialException, OSError, IOError
                self.connected = False
                if ser is not None:
                    try:
                        ser.close()
                    except Exception:
                        pass
                    ser = None
                if self.stop.is_set():
                    break
                self.reopens += 1
                log(self.name_, f"serial problem: {e}; reopening in 1 s")
                self.stop.wait(1.0)
        if ser is not None:
            try:
                ser.write(b"X")
                ser.flush()
                ser.close()
            except Exception:
                pass


class ReplaySource(threading.Thread):
    """Feeds a recorded 3-channel WAV as if it came from the board."""

    def __init__(self, path, out_q, stop, realtime=True):
        super().__init__(daemon=True, name="replay")
        self.x, self.fs, self.meta = load_wav(path)
        self.q, self.stop, self.realtime = out_q, stop, realtime
        self.done = threading.Event()
        self.parser = protocol.FrameParser()
        self.host_drops = 0
        self.reopens = 0
        self.connected = True
        self.board_info = {"fs": str(self.fs), "replay": path}
        if self.fs != config.FS:
            raise SystemExit(f"{path}: recorded at {self.fs} Hz but config.FS = {config.FS}")

    def command(self, c):
        pass

    def run(self):
        t0 = time.monotonic()
        n = len(self.x) // config.CHUNK
        for k in range(n):
            if self.stop.is_set():
                break
            t_due = t0 + (k + 1) * config.CHUNK / self.fs
            if self.realtime:
                dt = t_due - time.monotonic()
                if dt > 0:
                    time.sleep(dt)
            blk = self.x[k * config.CHUNK:(k + 1) * config.CHUNK]
            f = protocol.Frame(k, self.fs, 0, 0, 0, blk.astype(np.float32),
                               t_due if not self.realtime else time.monotonic())
            while not self.stop.is_set():
                try:
                    self.q.put(f, timeout=0.2)
                    break
                except queue.Full:
                    continue
        self.done.set()


# ------------------------------------------------------------------ recording
def load_wav(path):
    with wave.open(path, "rb") as w:
        ch, sw, fs, n = w.getnchannels(), w.getsampwidth(), w.getframerate(), w.getnframes()
        raw = w.readframes(n)
    if sw != 2:
        raise SystemExit(f"{path}: need 16-bit PCM")
    if ch != 3:
        raise SystemExit(f"{path}: has {ch} channel(s); need the 3-channel *_all.wav")
    meta = {}
    side = os.path.splitext(path)[0] + ".json"
    if os.path.exists(side):
        with open(side) as f:
            meta = json.load(f)
    return np.frombuffer(raw, dtype="<i2").reshape(-1, ch).astype(np.float64), fs, meta


def write_wav(path, data, fs):
    data = np.clip(np.rint(data), -32768, 32767).astype("<i2")
    if data.ndim == 1:
        data = data[:, None]
    with wave.open(path, "wb") as w:
        w.setnchannels(data.shape[1])
        w.setsampwidth(2)
        w.setframerate(int(fs))
        w.writeframes(data.tobytes())


class Recorder:
    """Continuous WAV; missing chunks are written as zeros so sample n is always at time
    t_first + n/fs.  The JSON sidecar stores that time (fusion clock if synced) and the gaps."""

    def __init__(self, prefix, name, fs):
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.base = f"{prefix}_{name}_{stamp}"
        self.path = self.base + "_all.wav"
        self.w = wave.open(self.path, "wb")
        self.w.setnchannels(3)
        self.w.setsampwidth(2)
        self.w.setframerate(int(fs))
        self.fs, self.name = fs, name
        self.first_idx = None
        self.next_idx = None
        self.gaps = []
        self.meta = dict(node=name, fs=fs)

    def write(self, idx, x):
        if self.first_idx is None:
            self.first_idx = self.next_idx = idx
        if idx > self.next_idx:
            n = idx - self.next_idx
            self.gaps.append([self.next_idx - self.first_idx, n])
            self.w.writeframes(np.zeros((n, 3), "<i2").tobytes())
            self.next_idx = idx
        if idx < self.next_idx:
            return
        self.w.writeframes(np.clip(np.rint(x), -32768, 32767).astype("<i2").tobytes())
        self.next_idx += len(x)

    def set_time(self, t_first_local, offset):
        self.meta.update(t_first_local=t_first_local, fuse_offset=offset,
                         t_first_fuse=None if offset is None else t_first_local + offset)

    def close(self):
        try:
            self.w.close()
        except Exception:
            pass
        self.meta.update(gaps=self.gaps, samples=(self.next_idx or 0) - (self.first_idx or 0))
        with open(self.base + "_all.json", "w") as f:
            json.dump(self.meta, f, indent=1)
        files = [self.path]
        try:                                              # mono copies, as in week 5
            x, fs, _ = load_wav(self.path)
            for k in range(3):
                p = f"{self.base}_mic{k + 1}.wav"
                write_wav(p, x[:, k], fs)
                files.append(p)
        except SystemExit:
            pass
        return files


# ------------------------------------------------------------------ network
class NetClient(threading.Thread):
    """UDP measurements to the fuse host + periodic clock-sync pings (answers handled here)."""

    def __init__(self, name, dest, stop):
        super().__init__(daemon=True, name=f"net-{name}")
        host, port = dest.rsplit(":", 1)
        port = int(port)
        if not (0 < port < 65536):
            raise SystemExit(f"bad port in --send {dest}")
        try:
            self.dest = (socket.gethostbyname(host), port)
        except socket.gaierror as e:
            raise SystemExit(f"cannot resolve {host}: {e}")
        self.name_, self.stop = name, stop
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.2)
        self.sync = protocol.ClockSync()
        self.sent = 0
        self.send_err = 0
        self.key = security.load_key()
        self.nonces = security.Nonces()
        self.rejected = 0
        log(name, f"network: {security.describe(self.key)}")

    def send(self, d):
        if self.key is not None:
            d = dict(d, n=self.nonces.next())
        try:
            self.sock.sendto(security.sign(self.key, protocol.encode(d)), self.dest)
            self.sent += 1
        except OSError as e:
            self.send_err += 1
            if self.send_err in (1, 10, 100) or self.send_err % 1000 == 0:
                log(self.name_, f"UDP send failed ({e}) x{self.send_err}")

    def run(self):
        next_ping = -float("inf")
        while not self.stop.is_set():
            now = time.monotonic()
            if now >= next_ping:
                self.send(dict(v=config.MSG_VERSION, type="sync_req", node=self.name_, t0=now))
                n = len(self.sync.samples)
                next_ping = now + (0.2 if n < 5 else config.SYNC_PERIOD_S)
            try:
                raw, _ = self.sock.recvfrom(config.MAX_DATAGRAM)
            except socket.timeout:
                continue
            except OSError:
                self.stop.wait(0.2)
                continue
            t3 = time.monotonic()
            try:
                body, _ = security.unwrap(self.key, raw)
            except ValueError as e:
                self.rejected += 1
                if self.rejected in (1, 100):
                    log(self.name_, f"ignored a reply from the fuse host: {e}")
                continue
            try:
                m = json.loads(body)
                if m.get("type") == "sync_resp" and all(isinstance(m.get(k), (int, float)) for k in ("t0", "t1", "t2")):
                    self.sync.add(m["t0"], m["t1"], m["t2"], t3)
            except (ValueError, TypeError):
                pass

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass


# ------------------------------------------------------------------ processing
class NodeProcessor:
    """Consumes frames, produces bearing estimates and messages.  Runs in its own thread;
    publishes a snapshot (under self.lock) for the diagnostic view."""

    def __init__(self, name, cfg, method=config.METHOD, net=None, recorder=None, keep_curves=False,
                 sink=None):
        self.name, self.cfg, self.net, self.rec, self.sink = name, cfg, net, recorder, sink
        # week 9: curves are always kept, the dashboard shows them (diag messages)
        self.doa = dsp.StreamingDOA(cfg["mics"], cal=cfg["cal"], method=method, keep_curves=True)
        self._next_diag = 0.0
        self.seqs = protocol.SeqTracker()
        self.clock = protocol.SampleClock(config.FS, protocol.frame_len(config.CHUNK) * 10.0 / config.BAUD)
        self.lock = threading.Lock()
        self.levels = deque(maxlen=int(6 * config.FS / config.CHUNK))      # (t, rms x3)
        self.bearings = deque(maxlen=400)                                    # (t, local, sigma, valid)
        self.est = None
        self.n_frames = 0
        self.n_clip = 0
        self.flags_seen = 0
        self.board_dropped = 0
        self.msg_seq = 0
        self.fps = 0.0
        self._fps_t = time.monotonic()
        self._fps_n = 0
        self.t_rec_set = False
        self._gap_log = -float("inf")
        self._gap_acc = [0, 0]

    def handle(self, f):
        d = self.seqs.check(f.seq)
        if d < 0:
            if self.seqs.next is not None and ((self.seqs.next - f.seq) & 0xFFFFFFFF) > 1000:
                log(self.name, "board restarted (sequence went back) - resetting the stream state")
                self.seqs = protocol.SeqTracker()
                self.seqs.check(f.seq)
                self.doa.reset()
                self.clock = protocol.SampleClock(config.FS, self.clock.tx)
            else:
                return
        elif d > 0:
            self._gap_acc[0] += 1
            self._gap_acc[1] += d
            if f.t_host - self._gap_log >= 2.0:        # rate-limited summary, not one line per gap
                g, c = self._gap_acc
                log(self.name, f"stream gaps: {g} in the last {f.t_host - self._gap_log:.0f} s ({c} chunk(s) = "
                               f"{c * config.CHUNK / config.FS * 1000:.0f} ms of audio missing, filled as invalid)")
                self._gap_log, self._gap_acc = f.t_host, [0, 0]
        self.n_frames += 1
        self.flags_seen |= f.flags
        self.board_dropped = f.dropped
        if f.flags & protocol.F_CLIP:
            self.n_clip += 1
        idx = f.seq * config.CHUNK
        self.clock.observe(idx + len(f.x) - 1, f.t_host)
        if self.rec is not None:
            self.rec.write(idx, f.x)
            if not self.t_rec_set and self.rec.first_idx is not None:
                off = self.net.sync.get()[0] if self.net else None
                self.rec.set_time(self.clock.to_host(self.rec.first_idx), off)
                self.t_rec_set = off is not None or self.net is None
        x = f.x
        xc = x - x.mean(axis=0)
        with self.lock:
            self.levels.append((f.t_host, np.sqrt(np.mean(xc * xc, axis=0))))
        self._fps_n += 1
        if f.t_host - self._fps_t >= 2.0:
            self.fps = self._fps_n / (f.t_host - self._fps_t)
            self._fps_t, self._fps_n = f.t_host, 0
        self.doa.push(x, idx)
        for e in self.doa.poll():
            self._emit(e)

    def _emit(self, e):
        if e["t_idx"] is None:
            return
        t_local = self.clock.to_host(e["t_idx"])
        now = time.monotonic()
        with self.lock:
            self.est = e
            self.bearings.append((t_local, e.get("bearing"), e.get("sigma"), bool(e.get("valid")),
                                  e.get("srp") and e["srp"]["b"], e.get("gcc") and e["gcc"]["b"]))
        self.msg_seq += 1
        off, err = self.net.sync.get() if self.net else (None, None)
        m = dict(v=config.MSG_VERSION, type="meas", node=self.name, seq=self.msg_seq,
                 t=t_local + (off or 0.0), age=now - t_local, synced=off is not None,
                 sync_err=err, valid=bool(e.get("valid")), reason=e.get("reason", ""),
                 snr_db=round(float(e.get("snr_db", 0.0)), 1), rms=round(float(e.get("rms", 0.0)), 1),
                 clip=round(float(e.get("clip", 0.0)), 4), fps=round(self.fps, 1),
                 lost=self.seqs.lost_chunks, dropped=self.board_dropped, method=self.doa.method)
        if e.get("valid"):
            m.update(local=round(float(e["bearing"]), 3),
                     bearing=round(world_bearing(self.cfg, e["bearing"]), 3),
                     sigma=round(float(e["sigma"]), 3), used=e.get("used"))
        alg = protocol.alg_fields(e)
        if alg:
            m["alg"] = alg
        if self.net:
            self.net.send(m)
            if now >= self._next_diag:
                self._next_diag = now + config.DIAG_PERIOD_S
                d = dict(v=config.MSG_VERSION, type="diag", node=self.name, seq=self.msg_seq, t=m["t"],
                         valid=m["valid"], local=m.get("local"), snr_db=m["snr_db"], used=m.get("used"))
                d.update(protocol.diag_fields(e, self.doa.m))
                d["cal"] = [round(float(v), 3) for v in self.doa.m.cal]
                self.net.send(d)
        if self.sink:
            self.sink(m, e)
