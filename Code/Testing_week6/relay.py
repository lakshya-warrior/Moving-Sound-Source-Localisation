#!/usr/bin/env python3
"""
relay.py - run on EACH node laptop.   ESP32 --USB--> this relay --TCP--> track.py on the host

  python relay.py --name A --host 192.168.1.20          # host = the machine running track.py
  python relay.py --name B --host auto                  # find the host from its UDP "TRACK" broadcast
  python relay.py --name C --host 192.168.1.20 --save wav_C   # also keep a local gap-free WAV

What it guarantees (all automatic, no EN button, no restarts):
  * USB unplugged / re-plugged / port renamed      -> port is found again and reopened
  * ESP32 rebooted or silent for 6 s               -> hard-reset through RTS, then reopen
  * garbage or corrupted bytes on the serial line  -> CRC check + resync, one chunk lost at most
  * host restarted, Wi-Fi drop, cable pulled       -> reconnect with back-off, keep-alive detects dead links
  * network slower than the audio                  -> old chunks are dropped (never queued), so the three
                                                      nodes stay time-aligned; the host sees a gap and fills it
The host side is your unchanged track.py (it already accepts these packets on TCP 5006).

Packet sent to the host (what track.py expects):  DE AD BE EF | node id (A=1,B=2,C=3) | u32 seq | 256x3 int16
Needs: pip install pyserial
"""
import argparse, binascii, collections, os, socket, struct, sys, threading, time, wave

import serial
import serial.tools.list_ports

MAGIC = b"\xDE\xAD\xBE\xEF"
CHUNK = 256
PAYLOAD = CHUNK * 3 * 2
FRAME = 4 + 2 + 4 + PAYLOAD + 2                      # magic | fs u16 | seq u32 | samples | crc u16
NAME2ID = {"A": 1, "B": 2, "C": 3}
UDP_PORT = 4210
MAX_BACKLOG = 12                                     # chunks held while the network is slow (~0.25 s)
STALL_S = 6.0                                        # no valid frame this long -> recover
T0 = time.time()


def log(msg):
    print(f"{time.time() - T0:8.1f}s  {msg}", flush=True)


# ----------------------------------- serial side ----------------------------------------
def open_serial(port, baud):
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = port, baud, 0.2
    ser.dtr = False                                  # do not pull IO0 low
    ser.rts = False                                  # do not hold EN low
    ser.open()
    return ser


def find_port(spec):
    if spec != "auto":
        return spec
    for p in serial.tools.list_ports.comports():
        d = (p.description or "").lower()
        if (p.vid in (0x10C4, 0x1A86, 0x0403, 0x303A) or any(k in d for k in ("cp210", "ch340", "ch341", "ftdi"))
                or any(k in p.device for k in ("ttyUSB", "ttyACM", "usbserial", "usbmodem"))):
            return p.device
    return None


def hard_reset(ser):
    """Same EN pulse esptool uses: board reboots into the streaming sketch."""
    ser.dtr = False
    ser.rts = True
    time.sleep(0.1)
    ser.rts = False
    time.sleep(0.1)


class Wav:
    """Local gap-free recording (gaps are written as silence so timing is preserved)."""
    def __init__(self, folder, name):
        os.makedirs(folder, exist_ok=True)
        self.path = os.path.join(folder, f"node_{name}_{time.strftime('%Y%m%d_%H%M%S')}.wav")
        self.w = wave.open(self.path, "wb")
        self.fs = None
        self.last = None

    def write(self, fs, seq, payload):
        if self.fs is None:
            self.fs = fs
            self.w.setnchannels(3)
            self.w.setsampwidth(2)
            self.w.setframerate(fs)
            log(f"saving local WAV -> {self.path}")
        if self.last is not None:
            gap = (seq - self.last - 1) & 0xFFFFFFFF
            if 0 < gap <= 250:
                self.w.writeframes(bytes(PAYLOAD) * gap)
        self.last = seq
        self.w.writeframes(payload)


class Stats:
    frames = bad_crc = garbage = bad_fs = sent = dropped = reconnects = resets = reopens = 0
    last_frame = 0.0
    tcp = "down"
    host = "-"
    serial_state = "starting"


class Source(threading.Thread):
    def __init__(self, a, q, ev, st, opener=open_serial):
        super().__init__(daemon=True)
        self.a, self.q, self.ev, self.st, self.opener = a, q, ev, st, opener
        self.wav = Wav(a.save, a.name) if a.save else None
        self.fs_warned = False

    def run(self):
        while True:
            try:
                self.session()
            except Exception as e:                   # never let this thread die
                log(f"serial: {type(e).__name__}: {e}")
                self.st.serial_state = "error, retrying"
            time.sleep(1.0)

    def session(self):
        a, st = self.a, self.st
        port = find_port(a.port)
        if port is None:
            st.serial_state = "no USB serial port found"
            return
        try:
            ser = self.opener(port, a.baud)
        except PermissionError:
            log(f"serial: permission denied on {port}. Linux: sudo usermod -aG dialout $USER  (then log out/in)")
            st.serial_state = "permission denied"
            time.sleep(3)
            return
        st.reopens += 1
        st.serial_state = "open"
        log(f"serial: opened {port} @ {a.baud}")
        try:
            time.sleep(0.3)
            ser.reset_input_buffer()
            buf, t_ok, resets, bytes_since = bytearray(), time.time(), 0, 0
            while True:
                data = ser.read(max(1, ser.in_waiting))
                if data:
                    buf += data
                    bytes_since += len(data)
                if self.parse(buf):
                    t_ok, resets, bytes_since = time.time(), 0, 0
                    st.serial_state = "streaming"
                elif time.time() - t_ok > STALL_S:
                    if bytes_since > 1000:
                        log(f"serial: {bytes_since} bytes arrived but none form a valid frame -> wrong --baud "
                            f"(must equal BAUD in the sketch) or an old sketch is flashed")
                    else:
                        log("serial: no data from the ESP32 -> resetting it through RTS")
                    st.serial_state = "stalled, recovering"
                    if resets < 2:
                        hard_reset(ser)
                        st.resets += 1
                        resets += 1
                        t_ok, bytes_since = time.time(), 0
                        buf.clear()
                    else:
                        raise RuntimeError("still no valid frames after 2 resets; reopening the port")
        finally:
            try:
                ser.close()
            except Exception:
                pass

    def parse(self, buf):
        """Consume every complete valid frame in buf. Returns True if at least one was found."""
        st, got = self.st, False
        while True:
            i = buf.find(MAGIC)
            if i < 0:
                if len(buf) > 3:
                    st.garbage += len(buf) - 3
                    del buf[:-3]
                return got
            if i > 0:
                st.garbage += i
                del buf[:i]
            if len(buf) < FRAME:
                return got
            frame = bytes(buf[:FRAME])
            if binascii.crc_hqx(frame[4:FRAME - 2], 0) == struct.unpack_from("<H", frame, FRAME - 2)[0]:
                fs, seq = struct.unpack_from("<HI", frame, 4)
                self.emit(fs, seq, frame[10:10 + PAYLOAD])
                del buf[:FRAME]
                got = True
            else:
                st.bad_crc += 1
                del buf[:1]                          # false magic or corruption: resync

    def emit(self, fs, seq, payload):
        st = self.st
        st.last_frame = time.time()
        if fs != self.a.fs:
            st.bad_fs += 1
            if not self.fs_warned:
                self.fs_warned = True
                log(f"FIRMWARE sample rate is {fs} Hz but --fs is {self.a.fs}: NOT forwarding. Use the same "
                    f"rate in the sketch, --fs here and FS in track.py.")
            return
        st.frames += 1
        if self.wav:
            self.wav.write(fs, seq, payload)
        if len(self.q) == self.q.maxlen:
            st.dropped += 1                          # deque drops the oldest by itself
        self.q.append((seq, payload))
        self.ev.set()


# ----------------------------------- network side ---------------------------------------
def tcp_connect(host, port):
    s = socket.create_connection((host, port), timeout=3)
    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
    if sys.platform.startswith("win"):
        s.ioctl(socket.SIO_KEEPALIVE_VALS, (1, 5000, 2000))
    else:
        idle = getattr(socket, "TCP_KEEPIDLE", getattr(socket, "TCP_KEEPALIVE", None))
        if idle is not None:
            s.setsockopt(socket.IPPROTO_TCP, idle, 5)
        for opt, val in (("TCP_KEEPINTVL", 2), ("TCP_KEEPCNT", 3)):
            if hasattr(socket, opt):
                s.setsockopt(socket.IPPROTO_TCP, getattr(socket, opt), val)
    s.settimeout(3)                                  # a send stuck for 3 s means the link is dead
    return s


class Sender(threading.Thread):
    def __init__(self, a, q, ev, st):
        super().__init__(daemon=True)
        self.a, self.q, self.ev, self.st = a, q, ev, st
        self.node_id = NAME2ID[a.name]
        self.known = None if a.host == "auto" else a.host

    def discover(self):
        """Listen for the host's UDP 'TRACK' broadcast (only used with --host auto)."""
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind(("", UDP_PORT))
            s.settimeout(3)
            data, addr = s.recvfrom(64)
            if data.startswith(b"TRACK"):
                return addr[0]
        except (OSError, socket.timeout):
            pass
        finally:
            s.close()
        return None

    def run(self):
        backoff, first = 0.5, True
        while True:
            host = self.known or self.discover()
            if host is None:
                self.st.tcp = "waiting for host broadcast"
                time.sleep(1.0)
                continue
            self.known = host if self.a.host == "auto" else self.known
            self.st.host = host
            try:
                s = tcp_connect(host, self.a.tcp_port)
            except OSError as e:
                self.st.tcp = f"down ({e.__class__.__name__})"
                time.sleep(backoff)
                backoff = min(backoff * 2, 3.0)
                continue
            if not first:
                self.st.reconnects += 1
            first = False
            backoff = 0.5
            self.st.tcp = "UP"
            log(f"network: connected to {host}:{self.a.tcp_port}")
            try:
                self.pump(s)
            except OSError as e:
                log(f"network: link lost ({e.__class__.__name__}: {e}); reconnecting")
            finally:
                self.st.tcp = "down"
                try:
                    s.close()
                except OSError:
                    pass

    def pump(self, s):
        while len(self.q) > 3:                       # data gathered while down is stale: keep only the newest
            self.q.popleft()
        head = MAGIC + bytes([self.node_id])
        while True:
            try:
                seq, payload = self.q.popleft()
            except IndexError:
                self.ev.wait(0.1)
                self.ev.clear()
                continue
            s.sendall(head + struct.pack("<I", seq) + payload)
            self.st.sent += 1


# ----------------------------------- main -----------------------------------------------
class Relay:
    def __init__(self, a, opener=open_serial):
        self.a, self.st = a, Stats()
        self.q = collections.deque(maxlen=MAX_BACKLOG)
        self.ev = threading.Event()
        self.src = Source(a, self.q, self.ev, self.st, opener)
        self.snd = Sender(a, self.q, self.ev, self.st)

    def start(self):
        self.src.start()
        self.snd.start()

    def status_line(self, dt, prev):
        st = self.st
        fps = (st.frames - prev) / dt
        age = time.time() - st.last_frame if st.last_frame else float("inf")
        return (f"[{self.a.name}] serial {st.serial_state}: {fps:5.1f} fr/s (crc err {st.bad_crc}, junk bytes {st.garbage}, "
                f"resets {st.resets}, reopens {st.reopens}) | tcp {st.tcp} -> {st.host} "
                f"(reconnects {st.reconnects}, dropped {st.dropped}) | last frame {age:.1f}s ago")


def main():
    ap = argparse.ArgumentParser(description="USB -> TCP relay for one node")
    ap.add_argument("--name", required=True, choices=sorted(NAME2ID), help="node name, must match NODES in track.py")
    ap.add_argument("--host", default="auto", help="IP of the machine running track.py, or 'auto'")
    ap.add_argument("--port", default="auto", help="serial port, e.g. /dev/ttyUSB0 or COM5 (default: auto-detect)")
    ap.add_argument("--baud", type=int, default=921600, help="must equal BAUD in the sketch")
    ap.add_argument("--fs", type=int, default=12000, help="must equal SAMPLE_RATE in the sketch and FS in track.py")
    ap.add_argument("--tcp-port", type=int, default=5006)
    ap.add_argument("--save", metavar="DIR", help="also write a local gap-free WAV of this node")
    ap.add_argument("--status", type=float, default=5.0, help="seconds between status lines")
    a = ap.parse_args()
    log(f"node {a.name}: USB {a.port} @ {a.baud} baud, {a.fs} Hz  ->  host {a.host}:{a.tcp_port}")
    log(f"reminder: track.py on the host must have FS, CHUNK = {a.fs}, 256")
    r = Relay(a)
    r.start()
    prev, t = 0, time.time()
    try:
        while True:
            time.sleep(a.status)
            now = time.time()
            print(r.status_line(now - t, prev), flush=True)
            prev, t = r.st.frames, now
    except KeyboardInterrupt:
        log("stopped")


if __name__ == "__main__":
    main()
