"""
Basic IoT security for the node -> fuse network and the web dashboard (week 9).  See SECURITY.md.

  * Message signing  : every UDP datagram carries an HMAC-SHA256 tag made with a shared secret key
                       (secret.key, the same file on every laptop).  Forged or modified messages
                       are rejected.  Without a key file the system runs unsigned, as in week 8,
                       and says so loudly.
  * Replay protection: every signed message carries a nonce = microseconds of wall-clock time
                       (strictly increasing per sender).  Old, repeated or far-future nonces are
                       rejected, so a recorded message cannot be played back later.
  * Flood protection : at most config.RATE_LIMIT_PER_S datagrams per second from one IP address.
  * Dashboard access : other machines need a token in the link (printed by `fuse --web`); the
                       laptop running fuse itself does not.  Responses carry browser security
                       headers, file access is limited to a whitelist.

Not provided (on purpose, to keep it simple): encryption.  Bearings are not secret; integrity and
authenticity are what matter here.  Anyone who can read the key file can impersonate a node.
"""
import hashlib
import hmac
import ipaddress
import math
import os
import secrets
import threading
import time
from collections import deque

import config

HERE = os.path.dirname(os.path.abspath(__file__))
PREFIX = b"S1."          # signed datagram: b"S1." + 32 hex chars of tag + b"." + JSON body
TAG_HEX = 32             # 128-bit tag


def key_path():
    return os.path.join(HERE, config.KEY_FILE)


def load_key():
    """The shared key (bytes) from $ESW_KEY or secret.key, or None (unsigned mode)."""
    txt = os.environ.get("ESW_KEY")
    src = "ESW_KEY"
    if not txt:
        try:
            with open(key_path()) as f:
                txt = f.read()
            src = config.KEY_FILE
        except FileNotFoundError:
            return None
    txt = txt.strip()
    try:
        key = bytes.fromhex(txt)
    except ValueError:
        raise SystemExit(f"{src}: the key must be hex (create one with `uv run locate.py keygen`)")
    if len(key) < 16:
        raise SystemExit(f"{src}: key too short (need at least 32 hex characters)")
    return key


def make_key(force=False):
    p = key_path()
    if os.path.exists(p) and not force:
        raise SystemExit(f"{p} already exists (use --force to replace it; every laptop then needs the new file)")
    fd = os.open(p, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
        f.write(secrets.token_hex(32) + "\n")
    return p


def fingerprint(key):
    """Short, safe-to-show id of a key, so two laptops can check they have the same file."""
    return "none" if key is None else hashlib.sha256(b"esw-fp" + key).hexdigest()[:8]


def describe(key):
    if key is None:
        return "UNSIGNED (no secret.key) - anyone on the network can send fake bearings"
    return f"signed with HMAC-SHA256, key id {fingerprint(key)}"


def sign(key, body):
    if key is None:
        return body
    tag = hmac.new(key, body, hashlib.sha256).hexdigest()[:TAG_HEX]
    return PREFIX + tag.encode() + b"." + body


def unwrap(key, raw):
    """Returns (body, signed).  Raises ValueError for anything this machine must not accept."""
    if raw.startswith(PREFIX):
        if key is None:
            raise ValueError("signed message, but this machine has no secret.key")
        tag, body = raw[len(PREFIX):len(PREFIX) + TAG_HEX], raw[len(PREFIX) + TAG_HEX + 1:]
        want = hmac.new(key, body, hashlib.sha256).hexdigest()[:TAG_HEX].encode()
        if raw[len(PREFIX) + TAG_HEX:len(PREFIX) + TAG_HEX + 1] != b"." or not hmac.compare_digest(tag, want):
            raise ValueError("bad signature (wrong secret.key on the node, or a forged message)")
        return body, True
    if key is not None:
        raise ValueError("unsigned message rejected (this machine has a secret.key)")
    return raw, False


class Nonces:
    """Sender side: strictly increasing nonces, based on wall-clock microseconds."""

    def __init__(self):
        self.last = 0
        self.lock = threading.Lock()

    def next(self):
        with self.lock:
            self.last = max(self.last + 1, int(time.time() * 1e6))
            return self.last


class ReplayGuard:
    """Receiver side: accept each (sender, nonce) once, only if it is recent."""

    def __init__(self, skew_s=config.MAX_CLOCK_SKEW_S, window_s=2.0):
        self.skew, self.window = skew_s, window_s
        self.seen = {}          # sender -> (deque, set, max nonce)

    def check(self, sender, nonce):
        if not isinstance(nonce, int) or isinstance(nonce, bool):
            raise ValueError("signed message without a nonce")
        t = nonce / 1e6
        now = time.time()
        if not math.isfinite(t) or abs(t - now) > self.skew:
            raise ValueError(f"message time is {t - now:+.0f} s off this laptop's clock "
                             "(replayed message, or set both laptops' clocks automatically)")
        q, s, mx = self.seen.get(sender, (deque(), set(), 0))
        if nonce in s or nonce < mx - int(self.window * 1e6):
            raise ValueError("replayed or very late message")
        q.append(nonce)
        s.add(nonce)
        while len(q) > 512:
            s.discard(q.popleft())
        self.seen[sender] = (q, s, max(mx, nonce))


class RateLimiter:
    """Token bucket per IP address."""

    def __init__(self, rate=config.RATE_LIMIT_PER_S):
        self.rate = float(rate)
        self.b = {}

    def allow(self, ip):
        now = time.monotonic()
        tok, t = self.b.get(ip, (self.rate, now))
        tok = min(self.rate, tok + (now - t) * self.rate)
        if tok < 1.0:
            self.b[ip] = (tok, now)
            return False
        self.b[ip] = (tok - 1.0, now)
        return True


def dashboard_token(key):
    """Stable token derived from the key (so a bookmarked link keeps working), random without one."""
    if key is None:
        return secrets.token_urlsafe(9)
    return hmac.new(key, b"esw-dashboard", hashlib.sha256).hexdigest()[:16]


def is_local(addr):
    try:
        return ipaddress.ip_address(addr.split("%")[0]).is_loopback
    except ValueError:
        return False


SECURITY_HEADERS = (
    ("X-Content-Type-Options", "nosniff"),
    ("X-Frame-Options", "DENY"),
    ("Referrer-Policy", "no-referrer"),
    ("Content-Security-Policy", "default-src 'self'; script-src 'self' 'unsafe-inline'; "
                                "style-src 'self' 'unsafe-inline'; img-src 'self' data:; "
                                "connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'"),
    ("Cross-Origin-Opener-Policy", "same-origin"),
    ("Cross-Origin-Resource-Policy", "same-origin"),
)
