#!/usr/bin/env python3
"""
Software stand-in for an ESP32 running mic_node_wifi.ino: answers "HELLO <name>" on a UDP port
and streams CRC-framed chunks of SIMULATED audio back, with Wi-Fi-like random delay and loss.
For testing wifi_source.py / wifi_check.py / `locate.py node --wifi` without hardware.

  python tools/fake_wifi_board.py --name A --port 6201 --origin 1730000000 --traj static --src 1.2,0.9
  python locate.py node --name A --wifi --board-ip 127.0.0.1 --board-port 6201 --send 127.0.0.1:5005

--clap-every S adds a loud click every S seconds (same scene instant for every fake board, so
wifi_check.py --clap can measure the sync).
"""
import argparse
import heapq
import os
import socket
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np  # noqa: E402

import config  # noqa: E402
import protocol  # noqa: E402
import sim  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True, choices=list(config.NODES))
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--origin", type=float, required=True)
    ap.add_argument("--traj", default="static")
    ap.add_argument("--src", default="1.2,0.9")
    ap.add_argument("--secs", type=float, default=40.0)
    ap.add_argument("--snr", type=float, default=20.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--offset", default="0,0,0")
    ap.add_argument("--loss", type=float, default=0.005, help="packet loss probability")
    ap.add_argument("--jitter-ms", type=float, default=6.0, help="mean extra Wi-Fi delay (exponential)")
    ap.add_argument("--clap-every", type=float, default=0.0)
    a = ap.parse_args()

    cfg = config.NODES[a.name]
    traj = sim.trajectory("static", point=tuple(float(v) for v in a.src.split(","))) if a.traj == "static" \
        else sim.trajectory(a.traj, 0.5, center=(1.2, 0.9), size=0.5)
    start = time.time() - a.origin + 0.5
    rng = np.random.default_rng(a.seed)
    sig = sim.emission_signal("noise", a.secs, rng=rng, t_start=start)
    if a.clap_every:
        t = -0.1 + np.arange(len(sig)) / config.FS          # sim.emission_signal: index 0 = scene time -0.1 s
        ph = np.mod(t, a.clap_every)
        sig = sig + np.where(ph < 0.004, 200.0 * np.sin(2 * np.pi * 1500 * ph) * np.exp(-ph / 0.001), 0.0)
    x = sim.render_node(cfg, traj, a.secs, sig, snr_db=a.snr, t0=start,
                        offsets=[float(v) for v in a.offset.split(",")],
                        rng=np.random.default_rng(a.seed + ord(a.name))).astype(np.int16)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", a.port))
    s.setblocking(False)
    print(f"fake Wi-Fi board {a.name} on UDP {a.port}", flush=True)
    wall0 = a.origin + start
    host, last_hello, streaming, announced = None, 0.0, False, False
    pend = []                                    # (send time, n, bytes)
    last_send = 0.0
    lrng = np.random.default_rng(a.seed * 7 + ord(a.name))
    n_chunks, k, cnt = len(x) // config.CHUNK, 0, 0
    while k < n_chunks:
        now = time.time()
        try:
            while True:
                d, addr = s.recvfrom(256)
                if d == f"HELLO {a.name}".encode():
                    host, last_hello = addr, now
                    if not announced:
                        announced = True
                        info = f"#READY\n#INFO proto=2 fs={config.FS} chunk={config.CHUNK} ch=3 i2s_sync=1 link=wifi rssi=-55 fake=1\n"
                        for line in info.splitlines():
                            s.sendto((line + "\n").encode(), host)
                    streaming = True
                elif d == b"X":
                    streaming = False
        except BlockingIOError:
            pass
        if streaming and now - last_hello > 5:
            streaming = False
        due = wall0 + (k + 1) * config.CHUNK / config.FS
        if now >= due:
            if streaming and host and lrng.random() >= a.loss:
                fr = protocol.encode_frame(k, x[k * config.CHUNK:(k + 1) * config.CHUNK], mulaw=True)
                cnt += 1
                # Wi-Fi delivers one station's packets in order: jitter delays, never reorders
                t_send = max(due + 0.002 + lrng.exponential(a.jitter_ms / 1000), last_send)
                last_send = t_send
                heapq.heappush(pend, (t_send, cnt, fr))
            k += 1
            continue
        while pend and pend[0][0] <= now:
            _, _, fr = heapq.heappop(pend)
            s.sendto(fr, host)
        time.sleep(0.0005)
    print("fake Wi-Fi board: scene finished", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
