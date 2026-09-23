"""
netcommon.py
Shared TCP helpers: length-prefixed JSON messages and raw byte blobs.
Put this file next to both server.py and client.py on each machine.
"""
import json
import struct
import socket


def recvall(sock: socket.socket, n: int) -> bytes | None:
    data = b""
    while len(data) < n:
        packet = sock.recv(n - len(data))
        if not packet:
            return None
        data += packet
    return data


def send_json(sock: socket.socket, obj: dict) -> None:
    payload = json.dumps(obj).encode("utf-8")
    sock.sendall(struct.pack(">I", len(payload)) + payload)


def recv_json(sock: socket.socket) -> dict | None:
    raw_len = recvall(sock, 4)
    if raw_len is None:
        return None
    length = struct.unpack(">I", raw_len)[0]
    data = recvall(sock, length)
    if data is None:
        return None
    return json.loads(data.decode("utf-8"))


def send_bytes(sock: socket.socket, blob: bytes) -> None:
    sock.sendall(struct.pack(">I", len(blob)) + blob)


def recv_bytes(sock: socket.socket) -> bytes | None:
    raw_len = recvall(sock, 4)
    if raw_len is None:
        return None
    length = struct.unpack(">I", raw_len)[0]
    return recvall(sock, length)
