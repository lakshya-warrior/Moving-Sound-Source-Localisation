#!/usr/bin/env python3
"""
Week 10: does the Wi-Fi link work?  Run this FIRST, on the one laptop, with the boards powered
(power bank or USB) and flashed with mic_node_wifi.ino.  No DSP, no fusion: only the link.

  uv run wifi_check.py --nodes A,B,C                 # 30 s link test
  uv run wifi_check.py --nodes A,B,C --clap          # + time-sync test: clap near the nodes

It reports per board:
  packets/s     should be 12000/384 = 31.25 (v2: mu-law, 384 samples per packet)
  loss          chunks missing (seq gaps): want < 1 %
  delay jitter  how much later than the fastest packet a packet arrives (ms): p95 want < 50 ms
                (the DSP does not care; only the clock estimate and real-time latency do)
  clock         the board's sample clock mapped onto this laptop's clock: offset spread over
                the run (want < 5 ms) and drift (crystal, ppm)

--clap: every loud clap is found in each board's audio and converted to LAPTOP time with that
board's clock estimate.  The arrival-time differences between boards must equal the sound's
travel-time differences (a few ms for boards 1-3 m apart).  If the time sync were off you would
see tens of ms or jumps between claps.
"""
import argparse
import math
import os
import queue
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import config  # noqa: E402
import protocol  # noqa: E402
import wifi_source  # noqa: E402


class Board:
    def __init__(self, name, stop, ip=None, port=None):
        self.name = name
        self.q = queue.Queue(maxsize=5000)
        self.src = wifi_source.WifiSource(name, self.q, stop, board_ip=ip, board_port=port)
        self.clock = protocol.SampleClock(config.FS)
        self.seqs = protocol.SeqTracker()
        self.n, self.first_seq, self.last_seq = 0, None, None
        self.lat = []                     # arrival - (first-seen offset) per frame, s
        self.offs = []                    # (t_arrival, SampleClock offset)
        self.t0 = None
        self.audio = []                   # (first sample index, x)
        self.rms = np.zeros(3)

    def drain(self, keep_audio):
        while True:
            try:
                f = self.q.get_nowait()
            except queue.Empty:
                return
            self.seqs.check(f.seq)
            self.n += 1
            if self.first_seq is None:
                self.first_seq, self.t0 = f.seq, f.t_host
            self.last_seq = f.seq
            idx = f.seq * config.CHUNK
            self.clock.observe(idx + len(f.x) - 1, f.t_host)
            self.offs.append((f.t_host, self.clock.offset))
            self.lat.append(f.t_host - (idx + len(f.x)) / config.FS)
            xc = f.x - f.x.mean(axis=0)
            self.rms = 0.9 * self.rms + 0.1 * np.sqrt(np.mean(xc * xc, axis=0))
            if keep_audio:
                self.audio.append((idx, f.x[:, 0].copy()))

    def report(self):
        if self.n < 10:
            return f"  {self.name}: NO DATA ({self.n} frames). Board on? Same Wi-Fi? NODE_NAME \"{self.name}\" in wifi_config.h?"
        span = self.last_seq - self.first_seq + 1
        loss = 100.0 * (1 - self.n / span) if span > 0 else 0.0
        lat = np.array(self.lat)
        lat = (lat - lat.min()) * 1000
        dur = (span * config.CHUNK) / config.FS
        t = np.array([o[0] for o in self.offs])
        off = np.array([o[1] for o in self.offs])
        late = off[t > t[0] + 5] if np.any(t > t[0] + 5) else off
        # crystal drift: slope of the FASTEST packets (lower envelope, 2 s bins), not of the jitter
        tt = t - t[0]
        bins = [(tt[(tt >= s) & (tt < s + 2)], lat[(tt >= s) & (tt < s + 2)]) for s in np.arange(0, tt.max(), 2.0)]
        env = [(bt[np.argmin(bl)], bl.min()) for bt, bl in bins if len(bl) > 20]
        drift = np.polyfit([e[0] for e in env], [e[1] / 1000 for e in env], 1)[0] * 1e6 if len(env) > 4 else float("nan")
        return (f"  {self.name}: {self.n / dur:5.1f} packets/s  loss {loss:4.1f} %  delay jitter median {np.median(lat):4.0f} ms "
                f"p95 {np.percentile(lat, 95):4.0f} ms max {lat.max():5.0f} ms  clock offset spread "
                f"{(late.max() - late.min()) * 1000:4.1f} ms  drift {drift:+5.0f} ppm  levels {self.rms.round(0).tolist()}"
                f"  info: rssi {self.src.board_info.get('rssi', '?')} dBm")


def claps(b, thr_ratio=8.0, min_gap_s=0.8):
    """Sample indexes of sharp onsets (claps) in Mic1 of one board."""
    if not b.audio:
        return []
    i0 = b.audio[0][0]
    n = b.audio[-1][0] + len(b.audio[-1][1]) - i0
    x = np.zeros(n, np.float32)
    for idx, a in b.audio:
        x[idx - i0: idx - i0 + len(a)] = a
    x = np.abs(x - np.median(x))
    w = int(0.002 * config.FS)
    env = np.convolve(x, np.ones(w) / w, mode="same")
    floor = np.convolve(env, np.ones(int(0.3 * config.FS)) / int(0.3 * config.FS), mode="same") + 1.0
    out, last = [], -1e9
    for k in np.nonzero(env > thr_ratio * floor)[0]:
        if k - last > min_gap_s * config.FS:
            out.append(i0 + int(k))
            last = k
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--nodes", default="A,B,C")
    ap.add_argument("--secs", type=float, default=30.0)
    ap.add_argument("--clap", action="store_true", help="time-sync test: clap a few times, 2 s apart")
    ap.add_argument("--board-ip", help="comma list of board IPs in --nodes order, if broadcast does not work")
    ap.add_argument("--board-port", help="comma list of ports (tests with fake boards)")
    a = ap.parse_args()
    names = [n.strip() for n in a.nodes.split(",") if n.strip()]
    ips = (a.board_ip or "").split(",") if a.board_ip else [None] * len(names)
    ports = [int(p) for p in a.board_port.split(",")] if a.board_port else [None] * len(names)
    stop = threading.Event()
    boards = [Board(n, stop, ip or None, p) for n, ip, p in zip(names, ips, ports)]
    for b in boards:
        b.src.start()
    print(f"listening for {', '.join(names)} for {a.secs:.0f} s" + (" - clap now and then, 2 s apart" if a.clap else ""))
    t_end = time.monotonic() + a.secs
    next_line = time.monotonic() + 5
    try:
        while time.monotonic() < t_end:
            for b in boards:
                b.drain(a.clap)
            if time.monotonic() >= next_line:
                next_line += 5
                print("  " + "  ".join(f"{b.name}: {b.n} frames{'' if b.src.connected else ' (waiting)'}" for b in boards), flush=True)
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    stop.set()
    for b in boards:
        b.drain(a.clap)
    print("\nLINK")
    for b in boards:
        print(b.report())
    ok = [b for b in boards if b.n >= 10]
    if a.clap and len(ok) >= 2:
        print("\nTIME SYNC (clap arrival on the laptop clock, relative to the first board)")
        ev = {b.name: [b.clock.to_host(k) for k in claps(b)] for b in ok}
        ref = ok[0].name
        rows = 0
        for t in ev[ref]:
            line = [f"  clap at {t - ok[0].t0:6.2f} s:"]
            for b in ok[1:]:
                near = [u for u in ev[b.name] if abs(u - t) < 0.3]
                line.append(f"{b.name} {1000 * (near[0] - t):+6.1f} ms" if near else f"{b.name}    (missed)")
            print("  ".join(line))
            rows += 1
        if not rows:
            print("  no claps found in the first board's audio (louder / closer, or lower the threshold in claps())")
        print("  Expected: |difference| <= (distance between the boards' sound paths) / 343 m/s, i.e. a few ms,\n"
              "  and the SAME value every time you clap from the same spot.  Jumps of 10+ ms = sync problem.")
    print("\nVerdict: " + ("link OK for all boards" if len(ok) == len(boards) and all(
        (1 - b.n / max(1, b.last_seq - b.first_seq + 1)) < 0.02 for b in ok) else "check the boards marked above"))


if __name__ == "__main__":
    main()
