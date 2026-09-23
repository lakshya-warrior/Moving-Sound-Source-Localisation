"""
computer_A_server_3mic.py
Run this on Computer A in the 3-COMPUTER setup. Computer A:
  - accepts connections from Computer B and Computer C
  - syncs clocks with each independently (Cristian's algorithm)
  - triggers a simultaneous recording on all 3 machines
  - records its own mic
  - receives B's and C's recordings
  - computes TDOA(A,B) and TDOA(A,C) via GCC-PHAT
  - solves for the (x, y) position of the sound source via multilateration

You MUST measure and provide the physical (x, y) position of each computer's
microphone, in meters, in a shared coordinate system. Easiest setup: put the
three computers in an L-shape or a wide triangle (NOT roughly in a straight
line -- that makes the position unsolvable/unstable) and measure with a tape
measure. Example, A at the corner:
    A = (0, 0)
    B = (2.0, 0)      # 2m to the right of A
    C = (0, 1.5)      # 1.5m in front of A

Run with uv:
    uv run computer_A_server_3mic.py \\
        --pos-a 0,0 --pos-b 2.0,0 --pos-c 0,1.5 --duration 4

Requires netcommon.py and tdoa.py in the same folder.

If your estimated positions look consistently wrong/stuck (e.g. always near
one mic no matter where the phone actually is), see --calibrate below --
that's almost always a fixed audio-device latency mismatch between machines,
not a real acoustic reading. Calibrate once per pair (A-B, A-C) by placing
the phone equidistant from that pair and running with --calibrate.
"""
# /// script
# requires-python = ">=3.10"
# dependencies = [
#     "sounddevice",
#     "numpy",
#     "scipy",
# ]
# ///
import argparse
import socket
import threading
import time

import numpy as np
import sounddevice as sd

from test0.netcommon import send_json, recv_json, recv_bytes
from test0.tdoa import gcc_phat, locate_source_2d


def parse_pos(s: str):
    x, y = s.split(",")
    return (float(x), float(y))


def sync_responder(conn: socket.socket, result_holder: dict, key: str):
    """Runs in a thread per client: answers sync_request pings until sync_done."""
    while True:
        msg = recv_json(conn)
        if msg is None:
            raise ConnectionError(f"Lost connection to {key} during sync")
        if msg["type"] == "sync_request":
            send_json(conn, {"type": "sync_reply", "server_time": time.time()})
        elif msg["type"] == "sync_done":
            result_holder[key] = {"offset": msg["offset"], "rtt": msg["rtt"]}
            return


def recv_client_audio(conn: socket.socket, out: dict, key: str, samplerate: int):
    b = recv_bytes(conn)
    out[key] = np.frombuffer(b, dtype=np.float32)
    print(f"[A] Received {len(out[key])} samples from {key} "
          f"({len(out[key])/samplerate:.2f}s)")


def run_server(host, port, pos_a, pos_b, pos_c, duration, samplerate,
               start_delay, calibrate, calib_ab_ms, calib_ac_ms):
    # Sanity-check geometry: warn if points are nearly collinear (unsolvable)
    area2 = abs((pos_b[0]-pos_a[0])*(pos_c[1]-pos_a[1]) -
                (pos_c[0]-pos_a[0])*(pos_b[1]-pos_a[1]))
    if area2 < 1e-3:
        print("[A] WARNING: your three positions are nearly collinear. "
              "The position solve will be unstable. Spread the computers "
              "into an L-shape or triangle instead.")

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(2)
    print(f"[A] Listening on {host}:{port} ... waiting for B and C to connect")

    conns = {}
    while len(conns) < 2:
        conn, addr = srv.accept()
        hello = recv_json(conn)
        assert hello["type"] == "hello"
        cid = hello["id"]
        if cid not in ("B", "C"):
            raise ValueError(f"Unexpected client id: {cid}")
        conns[cid] = conn
        print(f"[A] {cid} connected from {addr}")

    # --- Clock sync with both clients concurrently ---
    print("[A] Running clock sync with B and C...")
    sync_results = {}
    threads = [
        threading.Thread(target=sync_responder, args=(conns["B"], sync_results, "B")),
        threading.Thread(target=sync_responder, args=(conns["C"], sync_results, "C")),
    ]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    for cid in ("B", "C"):
        r = sync_results[cid]
        print(f"[A] Sync with {cid}: offset={r['offset']*1000:.3f} ms, "
              f"rtt={r['rtt']*1000:.3f} ms")

    # --- Agree on a common start time for all three machines ---
    start_time = time.time() + start_delay
    start_msg = {"type": "start", "start_time": start_time,
                 "duration": duration, "samplerate": samplerate}
    send_json(conns["B"], start_msg)
    send_json(conns["C"], start_msg)
    print(f"[A] Recording starts in {start_delay:.1f}s. Make the sound then "
          f"and hold it/repeat during the recording window.")

    sleep_for = start_time - time.time()
    if sleep_for > 0:
        time.sleep(sleep_for)

    print("[A] Recording NOW...")
    my_audio = sd.rec(int(duration * samplerate), samplerate=samplerate,
                       channels=1, dtype="float32")
    sd.wait()
    my_audio = my_audio[:, 0]
    print("[A] Done recording. Waiting for B and C audio...")

    # --- Receive both remote recordings in parallel ---
    audio = {}
    threads = [
        threading.Thread(target=recv_client_audio, args=(conns["B"], audio, "B", samplerate)),
        threading.Thread(target=recv_client_audio, args=(conns["C"], audio, "C", samplerate)),
    ]
    for t in threads:
        t.start()
    for t in threads:
        t.join()

    n = min(len(my_audio), len(audio["B"]), len(audio["C"]))
    a_audio = my_audio[:n]
    b_audio = audio["B"][:n]
    c_audio = audio["C"][:n]

    amp_a = np.max(np.abs(a_audio))
    amp_b = np.max(np.abs(b_audio))
    amp_c = np.max(np.abs(c_audio))
    
    print("\n=== AMPLITUDE CHECK ===")
    print(f"Peak Amplitude A: {amp_a:.4f}")
    print(f"Peak Amplitude B: {amp_b:.4f}")
    print(f"Peak Amplitude C: {amp_c:.4f}")
    print("Ideal: All three values should be roughly similar if the sound is equidistant.")

    def dist(p, q):
        return ((p[0]-q[0])**2 + (p[1]-q[1])**2) ** 0.5

    speed = 343.0
    max_tau_ab = dist(pos_a, pos_b) / speed
    max_tau_ac = dist(pos_a, pos_c) / speed

    raw_tau_ab, _ = gcc_phat(b_audio, a_audio, samplerate, max_tau=None)
    raw_tau_ac, _ = gcc_phat(c_audio, a_audio, samplerate, max_tau=None)
    print(f"[A] Raw unclamped delay A-B: {raw_tau_ab*1000:.3f} ms "
          f"(physical max +-{max_tau_ab*1000:.3f} ms)")
    print(f"[A] Raw unclamped delay A-C: {raw_tau_ac*1000:.3f} ms "
          f"(physical max +-{max_tau_ac*1000:.3f} ms)")

    if calibrate:
        print("\n=== CALIBRATION ===")
        print("If the phone was equidistant from A and B, use:")
        print(f"    --calib-ab-ms {raw_tau_ab*1000:.3f}")
        print("If the phone was equidistant from A and C, use:")
        print(f"    --calib-ac-ms {raw_tau_ac*1000:.3f}")
        print("(Calibrate one pair at a time -- move the phone to be equidistant")
        print(" from that specific pair, ignore the other pair's number.)")
        for c in conns.values():
            send_json(c, {"type": "result", "position": None})
            c.close()
        srv.close()
        return

    for flag, val, limit, name in [
        (abs(raw_tau_ab*1000) > max_tau_ab*1000*1.5, calib_ab_ms, max_tau_ab, "A-B"),
        (abs(raw_tau_ac*1000) > max_tau_ac*1000*1.5, calib_ac_ms, max_tau_ac, "A-C"),
    ]:
        if flag and val == 0.0:
            print(f"[A] WARNING: {name} raw delay far exceeds physical possibility. "
                  f"Run --calibrate for this pair before trusting the result.")

    tau_ab = raw_tau_ab - calib_ab_ms / 1000.0
    tau_ac = raw_tau_ac - calib_ac_ms / 1000.0
    tau_ab = max(-max_tau_ab, min(max_tau_ab, tau_ab))
    tau_ac = max(-max_tau_ac, min(max_tau_ac, tau_ac))

    mic_positions = [pos_a, pos_b, pos_c]
    tdoas = [0.0, tau_ab, tau_ac]  # relative to A (index 0)
    (x, y), result = locate_source_2d(mic_positions, tdoas, ref_index=0,
                                       speed_of_sound=speed)

    print("\n=== RESULT ===")
    print(f"Calibrated TDOA A-B: {tau_ab*1000:.3f} ms, A-C: {tau_ac*1000:.3f} ms")
    print(f"Estimated source position: x={x:.2f} m, y={y:.2f} m "
          f"(same coordinate frame as --pos-a/b/c)")
    print(f"Solver residual cost: {result.cost:.6g} (near 0 = internally consistent; "
          f"large = the two TDOA readings disagreed, treat result with caution)")

    for c in conns.values():
        send_json(c, {"type": "result", "position": [x, y]})
        c.close()
    srv.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=50007)
    p.add_argument("--pos-a", type=parse_pos, required=True, help="e.g. 0,0")
    p.add_argument("--pos-b", type=parse_pos, required=True, help="e.g. 2.0,0")
    p.add_argument("--pos-c", type=parse_pos, required=True, help="e.g. 0,1.5")
    p.add_argument("--duration", type=float, default=4.0)
    p.add_argument("--samplerate", type=int, default=44100)
    p.add_argument("--start-delay", type=float, default=3.0)
    p.add_argument("--calibrate", action="store_true",
                    help="Calibration run: reports raw offsets for both pairs, "
                         "skips position solving.")
    p.add_argument("--calib-ab-ms", type=float, default=0.0,
                    help="Fixed offset (ms) to subtract from the A-B delay.")
    p.add_argument("--calib-ac-ms", type=float, default=0.0,
                    help="Fixed offset (ms) to subtract from the A-C delay.")
    args = p.parse_args()
    run_server(args.host, args.port, args.pos_a, args.pos_b, args.pos_c,
               args.duration, args.samplerate, args.start_delay,
               args.calibrate, args.calib_ab_ms, args.calib_ac_ms)
