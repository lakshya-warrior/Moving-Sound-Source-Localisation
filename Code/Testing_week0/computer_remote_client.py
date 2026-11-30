"""
computer_remote_client.py
Run this on EACH remote computer (B and C) in the 3-computer setup.
Same script, different --id each time.

Run with uv:
    # On Computer B:
    uv run computer_remote_client.py --host <Computer_A_IP> --id B
    # On Computer C:
    uv run computer_remote_client.py --host <Computer_A_IP> --id C

Requires netcommon.py in the same folder.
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
import time

import sounddevice as sd

from test0.netcommon import send_json, recv_json, send_bytes


def sync_clock(sock: socket.socket, rounds: int = 8):
    """Cristian's algorithm: offset = server_clock - client_clock."""
    samples = []
    for _ in range(rounds):
        t0 = time.time()
        send_json(sock, {"type": "sync_request"})
        reply = recv_json(sock)
        t3 = time.time()
        t1 = reply["server_time"]
        rtt = t3 - t0
        offset = t1 - (t0 + rtt / 2.0)
        samples.append((offset, rtt))

    samples.sort(key=lambda s: s[1])
    best = samples[: max(1, len(samples) // 2)]
    avg_offset = sum(o for o, _ in best) / len(best)
    avg_rtt = sum(r for _, r in best) / len(best)
    return avg_offset, avg_rtt


def run_client(host: str, port: int, client_id: str):
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.connect((host, port))
    print(f"[{client_id}] Connected to A at {host}:{port}")

    send_json(sock, {"type": "hello", "id": client_id})

    print(f"[{client_id}] Running clock sync...")
    offset, rtt = sync_clock(sock)
    print(f"[{client_id}] offset={offset*1000:.3f} ms, rtt={rtt*1000:.3f} ms")
    send_json(sock, {"type": "sync_done", "offset": offset, "rtt": rtt})

    msg = recv_json(sock)
    assert msg["type"] == "start"
    server_start_time = msg["start_time"]
    duration = msg["duration"]
    samplerate = msg["samplerate"]

    local_start_time = server_start_time - offset
    sleep_for = local_start_time - time.time()
    print(f"[{client_id}] Will start recording in {sleep_for:.2f}s (local clock)")
    if sleep_for > 0:
        time.sleep(sleep_for)

    print(f"[{client_id}] Recording NOW...")
    audio = sd.rec(int(duration * samplerate), samplerate=samplerate,
                    channels=1, dtype="float32")
    sd.wait()
    audio = audio[:, 0]
    print(f"[{client_id}] Done recording. Sending to A...")

    send_bytes(sock, audio.tobytes())

    result = recv_json(sock)
    if result and result.get("type") == "result":
        print(f"[{client_id}] A computed source position: {result.get('position')}")

    sock.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--host", required=True, help="Computer A's IP address")
    p.add_argument("--port", type=int, default=50007)
    p.add_argument("--id", required=True, choices=["B", "C"],
                    help="Which remote mic this computer is (must match the "
                         "--pos-b / --pos-c positions given on Computer A)")
    args = p.parse_args()
    run_client(args.host, args.port, args.id)
