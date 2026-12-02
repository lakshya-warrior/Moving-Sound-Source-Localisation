# Security

Basic IoT security for the node → fuse network and the web dashboard. The code is in
`security.py`; settings are at the end of `config.py`.

## Set up (once)

On one laptop, in `Testing_week_final`:

```bash
uv run locate.py keygen
```

This writes `secret.key` (a random 256-bit key). Copy that file into `Testing_week_final` on every
laptop: USB stick or AirDrop, not chat or git (`.gitignore` already excludes it). When `node`
and `fuse` start they print the same `key id` if the copies match.

Without `secret.key` everything still works, unsigned, as in week 8. The dashboard shows
`unsigned` in the header so it is obvious.

## What is protected

| Threat | Protection | Where |
|---|---|---|
| Someone on the Wi-Fi sends fake bearings (moves the "sound" anywhere) | Every UDP datagram carries an HMAC-SHA256 tag (128 bits) made with the shared key; the fuse laptop drops anything with a wrong or missing tag | `security.sign` / `unwrap`, `node.NetClient.send`, `locate.run_fuse` |
| Someone records real messages and plays them back later | Each signed message carries a nonce (wall-clock microseconds, strictly increasing per node). The fuse laptop accepts each nonce once, only if it is within ±30 s of its own clock and not older than the 2 s reorder window | `security.ReplayGuard` |
| Fake clock-sync replies to a node | Replies from the fuse laptop are signed too; nodes ignore unsigned or wrongly signed replies | `node.NetClient.run` |
| Flooding the fuse laptop with packets | At most 200 datagrams per second per IP address are processed (token bucket), the rest are dropped | `security.RateLimiter` |
| Malformed or oversized packets | Datagrams over 8 KB are dropped; every field is type- and range-checked before use; unknown message types and node names are rejected | `protocol.parse_msg` |
| Other people on the Wi-Fi opening the dashboard | Requests from other machines need the access token in the link printed by `fuse --web`; the laptop running fuse is allowed without it | `web.Dashboard`, `security.dashboard_token` |
| A web page elsewhere triggering test actions in your browser (CSRF) | POST requests must be JSON and same-origin | `web.Dashboard.start` (`do_POST`) |
| Script injection, framing, data leaking through links | `Content-Security-Policy` (scripts only from the dashboard itself), `X-Frame-Options: DENY`, `X-Content-Type-Options: nosniff`, `Referrer-Policy: no-referrer`; all text from messages is HTML-escaped in the page | `security.SECURITY_HEADERS`, `dashboard/app.js` (`esc`) |
| Reading arbitrary files through the web server | Only four page files and the `runs/<id>/*.png|html` files are served; names are checked against strict patterns | `web.STATIC`, `RUN_ID`, `RUN_FILE` |

## What is not protected (limits)

- **No encryption.** Bearings are not secret; integrity and authenticity are what matter here.
  Anyone on the network can still read the messages.
- **One shared key.** Anyone with `secret.key` can pretend to be any node. Per-node keys would fix
  that, at the cost of more setup.
- **Laptop clocks must be within 30 s.** Leave "Set time automatically" on (macOS/Windows default).
- **The ESP32 ↔ laptop USB link is not protected**; it is a physical cable.
- **Plain HTTP for the dashboard.** The token travels in clear text on the local Wi-Fi.

## Check it yourself

```bash
uv run --with pytest python -m pytest tests/test_security.py -v
```

These tests check that tampered, wrongly signed, unsigned, replayed and hour-old messages are
rejected and that the rate limiter works. Start a node without the key (or with a different one)
against a fuse laptop that has it, and the fuse console prints
`rejected datagram ... unsigned message rejected` or `bad signature`.
