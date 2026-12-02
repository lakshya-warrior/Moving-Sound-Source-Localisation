# Resources and References

All references used in the project (papers, datasheets, standards and libraries), with how each was
used, are listed in [references.txt](references.txt). Main sources:

- **Direction of arrival:** Knapp & Carter (GCC-PHAT), DiBiase (SRP-PHAT), Brandstein & Ward,
  Benesty, Van Trees (MUSIC)
- **Tracking:** Kalman, Bar-Shalom
- **Room simulation:** Allen & Berkley (image method), Laakso (fractional delay)
- **Networking and security:** Mills (NTP-style time sync), CRC-16, HMAC (RFC 2104), SHA-256 (FIPS 180-4), OWASP
- **Hardware:** INMP441 datasheet, ESP32 Technical Reference Manual, ESP-IDF I2S docs
- **Software:** NumPy, Matplotlib, pySerial, Python `http.server`

Further reading used for the final presentation:
- https://arxiv.org/html/2510.02556v1#S6
- https://ieeexplore.ieee.org/stamp/stamp.jsp?arnumber=11009148

## AI usage

| Tool | Where it was used |
|---|---|
| Claude (Anthropic), via Claude Code, weeks 7–10 | Reviewing the week 7 code and finding the per-boot I2S channel offset; writing the week 8/9 dashboard, the accuracy test (`accuracy.py`), the security module and their tests; analysing test results; drafting documentation, the reference list and presentation figures/slides; organising the repository |
| Gemini (Google) | Research and discussion (links below) |

Chat links:
- https://claude.ai/share/800ca462-8830-4b20-8bff-56af0ee1b67a
- https://share.gemini.google/kQNOIGlhvbzv
- https://share.gemini.google/ZgI6LQ5QAnFC

All AI output was checked by running the tests, the simulator and the hardware experiments. All
hardware work, physical measurements and design decisions were done by the team.
