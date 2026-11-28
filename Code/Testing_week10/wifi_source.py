"""
Week 10: receive a board's frames over Wi-Fi (UDP) instead of USB serial.

Drop-in replacement for node.SerialSource (same .parser, .command(), .connected, ... and the same
Frame objects on the queue), so the whole DSP / calibration / fusion pipeline is unchanged.

Discovery: every second this sends "HELLO <name>" to UDP port config.WIFI_PORT, as a broadcast
(or straight to --board-ip).  The board with that NODE_NAME streams frames back to us.  Frame
arrival times on THIS laptop feed protocol.SampleClock, which maps the board's sample counter to
this laptop's clock - so all boards share one time base when they are received on one laptop.
"""
import queue
import socket
import time

import config
from node import SerialSource, log


class WifiSource(SerialSource):
    def __init__(self, name, out_q, stop, board_ip=None, board_port=None, verbose_text=True):
        super().__init__(name, f"wifi:{board_ip or 'broadcast'}", 0, out_q, stop, verbose_text)
        self.name = f"wifi-{name}"
        self.target = (board_ip or "255.255.255.255", board_port or config.WIFI_PORT)
        self.board = None                 # (ip, port) of the board once it answers
        self.n_pkts = 0
        self.n_bytes = 0

    def command(self, c):
        self.cmds.put(c.encode() if isinstance(c, str) else c)

    def run(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)   # ~1 MB: rides out processing stalls
        s.bind(("0.0.0.0", 0))
        s.settimeout(0.05)
        hello = f"HELLO {self.name_}".encode()
        next_hello = 0.0
        self.last_frame = time.monotonic()
        log(self.name_, f"Wi-Fi: looking for board {self.name_} (HELLO to {self.target[0]}:{self.target[1]}, "
                        f"listening on UDP {s.getsockname()[1]})")
        warned = False
        while not self.stop.is_set():
            now = time.monotonic()
            if now >= next_hello:
                # broadcast until the board answers, then talk to it directly (more reliable on Wi-Fi)
                dest = self.board or self.target
                try:
                    s.sendto(hello, dest)
                except OSError as e:
                    if not warned:
                        log(self.name_, f"Wi-Fi: cannot send HELLO ({e}); is this laptop on the network?")
                        warned = True
                next_hello = now + (1.0 if self.connected else 0.5)
            while self.board is not None and not self.cmds.empty():
                try:
                    s.sendto(self.cmds.get_nowait(), self.board)
                except OSError:
                    pass
            try:
                data, addr = s.recvfrom(4096)
            except socket.timeout:
                data = None
            except OSError:
                self.stop.wait(0.2)
                continue
            now = time.monotonic()
            if data:
                if self.board is None:
                    self.board = addr
                    log(self.name_, f"Wi-Fi: board {self.name_} found at {addr[0]}")
                elif addr != self.board:
                    if addr[0] != self.board[0]:
                        continue                          # someone else; ignore
                    self.board = addr
                self.n_pkts += 1
                self.n_bytes += len(data)
                for f in self.parser.feed(data, now):
                    self.last_frame = now
                    if not self.connected:
                        self.connected = True
                        log(self.name_, "Wi-Fi: streaming")
                    try:
                        self.q.put_nowait(f)
                    except queue.Full:
                        self.host_drops += 1
                if self.parser.lines:
                    self._lines()
            if self.connected and now - self.last_frame > 3.0:
                self.connected = False
                self.reopens += 1
                log(self.name_, "Wi-Fi: no frames for 3 s (board off, out of range, or rebooted); still saying HELLO")
                if self.target[0] == "255.255.255.255":
                    self.board = None                     # it may come back with a new address
        if self.board is not None:
            try:
                s.sendto(b"X", self.board)
            except OSError:
                pass
        s.close()
