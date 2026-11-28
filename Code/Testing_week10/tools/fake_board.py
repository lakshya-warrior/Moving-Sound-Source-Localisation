#!/usr/bin/env python3
"""
Software stand-in for an ESP32 node (macOS / Linux): creates a pseudo-terminal that speaks the
exact mic_node.ino protocol (#READY/#INFO banner, 'S' 'X' 'L' 'I' 'P' commands, CRC-framed
chunks at real-time rate) carrying SIMULATED audio of a shared scene.  Lets you run the real
`locate.py node` / `locate.py fuse` processes end to end without hardware.

  python tools/fake_board.py --name A --origin 1730000000 --traj circle
  -> prints "PORT /dev/ttys012"; then:  python locate.py node --name A --port /dev/ttys012 --send ...

All fake boards given the same --origin (a Unix time) and --seed simulate the same moving source.
Scene time = time.time() - origin, so boards started at different moments still agree.
"""
import argparse
import os
import select
import sys
import time
import tty

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np  # noqa: E402

import config  # noqa: E402
import protocol  # noqa: E402
import sim  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True, choices=list(config.NODES))
    ap.add_argument("--origin", type=float, required=True, help="scene time origin (Unix seconds)")
    ap.add_argument("--traj", default="circle")
    ap.add_argument("--speed", type=float, default=0.5)
    ap.add_argument("--src", default="0.3,1.5")
    ap.add_argument("--secs", type=float, default=40.0)
    ap.add_argument("--snr", type=float, default=20.0)
    ap.add_argument("--signal", default="noise")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--offset", default="0,0,0", help="hardware channel delays (samples)")
    ap.add_argument("--drop-every", type=int, default=0, help="drop every Nth chunk (link fault test)")
    ap.add_argument("--corrupt-every", type=int, default=0, help="flip a byte in every Nth frame")
    a = ap.parse_args()

    cfg = config.NODES[a.name]
    if a.traj == "static":
        traj = sim.trajectory("static", point=tuple(float(v) for v in a.src.split(",")))
    else:
        traj = sim.trajectory(a.traj, a.speed, center=(0.0, 1.6), size=0.9)
    start = time.time() - a.origin + 0.5
    rng = np.random.default_rng(a.seed)
    sig = sim.emission_signal(a.signal, a.secs, rng=rng, t_start=start)
    x = sim.render_node(cfg, traj, a.secs, sig, snr_db=a.snr, t0=start,
                        offsets=[float(v) for v in a.offset.split(",")],
                        rng=np.random.default_rng(a.seed + ord(a.name)))
    x = x.astype(np.int16)

    master, slave = os.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    print(f"PORT {os.ttyname(slave)}", flush=True)
    wall0 = a.origin + start                      # wall time of sample 0
    streaming, pattern = False, False
    banner = f"#READY\n#INFO proto=2 fs={config.FS} baud={config.BAUD} chunk={config.CHUNK} ch=3 jumper=1 fake=1\n"
    out = bytearray(banner.encode())
    n_chunks = len(x) // config.CHUNK
    k = 0
    dropped = 0
    while k < n_chunks:
        due = wall0 + (k + 1) * config.CHUNK / config.FS
        now = time.time()
        if now >= due:
            blk = x[k * config.CHUNK:(k + 1) * config.CHUNK]
            if pattern:
                idx = k * config.CHUNK + np.arange(config.CHUNK, dtype=np.int64)
                blk = np.stack([idx & 0x7FFF, (idx * 3) & 0x7FFF, -(idx & 0x3FFF)], axis=1).astype(np.int16)
            if streaming:
                if a.drop_every and k % a.drop_every == a.drop_every - 1:
                    dropped += 1
                else:
                    fr = bytearray(protocol.encode_frame(k, blk, dropped=dropped,
                                                         flags=protocol.F_PATTERN if pattern else 0))
                    if a.corrupt_every and k % a.corrupt_every == a.corrupt_every - 1:
                        fr[200] ^= 0xFF
                    if len(out) < 40000:          # like the board's queue: drop when the host stalls
                        out += fr
                    else:
                        dropped += 1
            k += 1
            continue
        r, _, _ = select.select([master], [], [], max(0.0, min(due - now, 0.005)))
        if r:
            try:
                cmd = os.read(master, 64)
            except OSError:
                cmd = b""
            for c in cmd:
                c = chr(c)
                if c == "S":
                    streaming = True
                elif c == "X":
                    streaming = False
                    out += b"#STOPPED\n"
                elif c == "I":
                    out += banner.split("\n")[1].encode() + b"\n"
                elif c == "L":
                    lv = x[max(0, (k - 1) * config.CHUNK):k * config.CHUNK].astype(float).std(axis=0) if k else [0, 0, 0]
                    out += f"#LEVELS rms: Mic1={lv[0]:.0f} Mic2={lv[1]:.0f} Mic3={lv[2]:.0f}\n".encode()
                elif c == "P":
                    pattern = not pattern
                    out += f"#PATTERN {int(pattern)}\n".encode()
        if out:
            try:
                n = os.write(master, bytes(out))
                del out[:n]
            except (BlockingIOError, OSError):
                pass
    print("fake board: scene finished", flush=True)
    time.sleep(1.0)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
