# Week 7 notes: what we built and how to explain it

Read this once fully, then use section 13 (likely questions) to practise.

---

## 0. The whole thing in four sentences

At mid-eval our system could find the direction of a sound that **stays still**, and only **once every 8 seconds**.
The project asks us to track a **moving** sound, so we rebuilt the pipeline: the ESP32 now **streams audio non-stop**, each laptop computes a direction about **12 times per second**, all three laptops share **one clock**, and a **Kalman filter** turns the directions into a smooth moving position.
We added **SRP-PHAT** next to GCC-PHAT, compared the three modes (GCC only, SRP only, combined), and the combined mode is our default.
Everything was tested in simulation, with 72 automated tests, and with "software ESP32s". On real hardware we have **flashed and calibrated the nodes**, but we have **not yet run all three nodes together**.

---

## 1. The setup (unchanged hardware)

- 3 nodes. Each node = 1 ESP32 + 3 INMP441 MEMS microphones in a small triangle (about 14–15 cm by 5–6 cm).
- Mic1 and Mic2 are on the ESP32's first I2S port. Mic3 is on the second I2S port. Both ports use the same clock, so all 3 mics are sampled at the same instants.
- Each ESP32 is plugged into a laptop by USB.
- One laptop is also the **fusion laptop**: it collects all the directions and computes the position.

**Data path now:**
`mics → ESP32 → USB serial → laptop (finds direction) → Wi-Fi (UDP message) → fusion laptop (position + tracking + live map)`

Important design choice: we **do not send raw audio over Wi-Fi**. Each laptop computes the direction itself and sends a tiny message (direction, time, confidence). That is much lighter and more reliable.

---

## 2. Upgrade 1: continuous streaming firmware (`mic_node.ino`)

### Old way (week 5)
Laptop sends `R` → ESP32 records 5 s → sends it → laptop waits for the next 8 s time slot. Useless for a moving source.

### New way
The ESP32 streams audio **forever**, cut into small **packets** of 256 samples per mic (21 ms of sound each), about **47 packets per second**.

### What is inside one packet (1562 bytes)
| Part | Why it is there |
|---|---|
| Start marker `DE AD BE EF` | So the laptop can find where a packet begins |
| Version, channels, sample count, sample rate | Laptop checks these match what it expects |
| Flags | e.g. "mic clipped", "a packet was dropped before this one" |
| **Sequence number** | Counts every packet. If the laptop sees 101 then 103, it knows 102 is missing |
| Dropped count | How many packets the ESP32 had to throw away |
| Timestamp | ESP32's own time (for debugging) |
| Audio: 256 samples × 3 mics | The actual sound |
| **CRC-16** | A checksum. If any byte got corrupted, the CRC won't match and the packet is rejected |

### How the firmware is organised
- **Reading task** (runs on CPU core 0): reads both I2S ports together, **forever**. It never waits for USB.
- **Queue** (0.5 s): finished packets wait here. If USB is slow and the queue fills, the packet is **dropped and counted**. Recording never stops.
- **loop()** (core 1): the only code that writes to USB. It sends packets and answers commands. Because only one place writes, text messages can never get mixed into the middle of an audio packet.
- **Self-recovery:** if the mics stop sending for 3 s, the ESP32 restarts itself.
- **Commands from the laptop:**
  - `S` = start streaming
  - `X` = stop
  - `L` = print mic levels (kept from week 5)
  - `I` = print settings
  - `P` = test pattern (sends known numbers instead of audio, to test the cable/link)
- **Pins and the `NODE_HAS_JUMPER` setting are unchanged** from week 5.

### Why 12 kHz instead of 16 kHz (the "link budget")
- Raw audio at 16 kHz: 3 mics × 16 bits × 16 000 = **768 kbit/s**.
- A serial link sends 10 bits per byte (start bit + 8 data bits + stop bit). So 1 Mbaud carries only **100 kB/s** = 800 kbit/s.
- With packet overhead, 16 kHz needs **98 %** of the link. Any tiny delay means lost data.
- At **12 kHz**, the load is **73 % at 1 Mbaud** (what we use) or 79 % at 921600 baud. That is safe.
- **No accuracy is lost.** Our algorithms only use sound between **300 and 4000 Hz**. By the **Nyquist** rule, sampling at 12 kHz captures everything up to 6 kHz.
- The firmware **refuses to compile** any setting above 85 % link load.
- ⚠️ We set the ESP32 to **1 000 000 baud**. The laptop must use the same number: set `BAUD = 1000000` in `config.py` (or add `--baud 1000000` to every command).

---

## 3. Upgrade 2: sliding-window processing (each laptop)

- The laptop keeps a **rolling buffer** of the newest audio.
- It cuts the audio into **sub-frames** of 1024 samples (85 ms), which **half overlap**.
- Each sub-frame goes through an **FFT** (Fourier transform: turns sound into frequencies) **only once**, and the result is remembered.
- Every **85 ms** it looks at the latest **0.3 s** (about 7 sub-frames) and computes one direction.
- Result: about **12 directions per second per node**, using about **0.3 ms of CPU** per update.
- **Trade-off:** a longer window is steadier but lags behind a moving source; 0.3 s was best in our tests.
- **Missing packets:** the timeline stays correct (missing samples are marked), and sub-frames with missing data are simply skipped. They are never analysed as fake zeros.
- **Timestamp:** each packet's sequence number tells us exactly which samples it holds. We convert that to the laptop's clock, so we know when the sound was *heard*, not just when the packet *arrived*.

---

## 4. The algorithms

### 4.1 The basic idea: TDOA (Time Difference Of Arrival)
Sound reaches the three mics at slightly different times. The mic closer to the source hears it first. From these tiny delays (fractions of a millisecond) we can work out the direction.
Our mics are only ~15 cm apart, so the largest possible delay is ~0.44 ms (about 5 samples at 12 kHz). We need **sub-sample** precision.

### 4.2 GCC-PHAT (what we had at mid-eval, still kept)
- For each **pair** of mics (3 pairs), compare the two recordings and find the delay where they match best.
- **PHAT** (Phase Transform) = throw away loudness, keep only the timing (phase) information. This makes the peak sharp and reduces the effect of echoes.
- Then use **least squares** to find the one direction that best explains all three delays.
- **Weakness:** each pair picks its peak **separately**. If one pair picks a wrong peak (noise or echo), the final direction is wrong.

### 4.3 SRP-PHAT (new)
**Steered Response Power with Phase Transform.**
1. **Scan:** pretend the sound comes from 0°, then 1°, 2° … 359°.
2. **Score:** for each angle, calculate what the delay *should* be for every mic pair, and read how well the PHAT-whitened signals match at those delays.
3. **Pick:** add up the scores of all three pairs. The angle with the **highest total** wins. A small curve fit gives accuracy below 1°.

**Why it's better:** it uses **all pairs together**, so one bad pair can't drag the answer away.

**Score meaning:** 1 = all pairs match perfectly at that angle. Around 0.4 or below = unclear (noise, echoes, tone, or bad calibration).

### 4.4 Two extra things we added
- **Coherence weighting:** some frequencies contain the real sound; others only contain noise. We measure how much the mics *agree* at each frequency and give agreeing frequencies more weight. (This is like the "maximum likelihood" weighting from textbooks.)
- **Confidence (± degrees, called σ "sigma"):** inside each 0.3 s window, we also compute a direction from every single sub-frame. If they all agree, σ is small. If they jump around, σ is big and the direction is trusted less (or not sent at all).

### 4.5 The combined estimator (our default)
We compare three modes: `--method gcc`, `--method srp`, `--method combined`.
Combined rules:
1. **Both agree:** use SRP's answer.
2. **They disagree:** use SRP only if its peak is clearly strong, and make σ bigger. Otherwise send "no direction".
3. **Only one is valid:** use it (GCC only if SRP still points roughly the same way).
4. **Neither is valid:** send "no direction" + the reason (quiet, unclear, …).

**The lesson (good to tell the prof):** our first version just **averaged** GCC and SRP, and tests showed it was **worse** in noisy conditions. Both methods use the **same audio**, so they make the **same mistakes**; averaging doesn't cancel errors, it only adds GCC's extra noise. So GCC became a **cross-check**.

**Why some arrows disagreed on our real Node C screenshot:** the SRP score was weak (~0.4), so the system wasn't sure. Typical causes:
- not calibrated yet
- the source higher or lower than the mics
- a tone or fan noise instead of broadband sound
- echoes from nearby walls

---

## 5. Upgrade 3: keeping three laptops on one clock

**Why:** if node A's direction is from time 10.00 s and node B's is from 10.30 s, the source has moved (at 1 m/s, 30 cm). We must know exactly *when* each direction was measured.

**Clock sync (like NTP, but built into our program):**
1. Node sends a "ping" with its own time **t0**.
2. Fusion laptop notes when it received it (**t1**) and when it replied (**t2**).
3. Node notes when the reply came back (**t3**).
4. Offset = ((t1 − t0) + (t2 − t3)) / 2. Round trip = (t3 − t0) − (t2 − t1).
5. Repeat every second; keep the result with the **shortest round trip** (most accurate). Error ≤ half the round trip, usually **1–10 ms** on Wi-Fi.

**Then:**
- Every direction message carries the **capture time** converted to the fusion laptop's clock.
- **Late messages** (Wi-Fi delay): the fusion laptop **rewinds** the tracker to just before that time and re-applies everything in the correct order. Nothing is thrown away.
- Messages **older than 1 s** are rejected as stale.
- If a node isn't synced yet, fusion uses "arrival time − age" and shows a warning.

---

## 6. From directions to a position (triangulation)

- Each node gives a **ray**: a line starting at the **centre of its mic triangle**, pointing in the measured direction. (Week 5 wrongly started rays at Mic1; that alone could cause ~4° error.)
- The **position** is the point closest to all the rays: **weighted least squares**.
- **Weights:** a 1° error at 4 m moves the ray 7 cm, but at 1 m only 1.7 cm, so far nodes and unsure nodes get **less weight** (weight = 1/(σ × distance)²).
- **Safety checks:** we refuse to give a position if:
  - the rays are nearly **parallel** (cross at less than 12°)
  - the point would be **behind** a node
  - the uncertainty is bigger than **0.5 m**
  - the point is **outside the room**
- **Key insight about one bad node:** with **3 nodes** there is only **one spare measurement**. That is enough to **detect** that something is wrong, but **not to tell which node** is wrong (mathematically, all three look equally guilty). So we use the tracker's prediction to decide which node disagrees, or we refuse. With 4 or more nodes it can be identified directly.

---

## 7. Upgrade 4: the Kalman filter tracker

**What it stores:** position (x, y) and velocity (vx, vy), plus how unsure it is about them (the "covariance", drawn as an ellipse).

**Model:** "constant velocity": the source keeps moving roughly the same way, with some random acceleration allowed.

**How it works:**
- **Predict:** between measurements, move the estimate forward using the velocity.
- **Correct:** each new direction (from any node, at its own time) pulls the estimate towards that ray. Even **one node alone** can correct the position sideways to its ray.
- **Gating:** if a direction is way too far from the prediction (more than ~3σ), it's treated as an **echo/outlier** and ignored.
- **Sharp turns:** if the errors keep growing, it assumes the source turned and adapts faster ("manoeuvre detection").
- **Shows "now":** measurements are ~0.2 s old by the time they arrive, so the map shows the prediction for the current moment.

**Track states (shown in the map):**
| State | Meaning |
|---|---|
| Tentative (grey) | Just started from a triangulated point |
| Confirmed (green) | At least 4 directions agreed |
| Coasting (yellow) | No good direction for 0.6 s; still predicting |
| Deleted | Silent for 3 s, too unsure (> 1.2 m), or left the room |

We would rather show **nothing** than a convincing but wrong position.

---

## 8. Calibration (we have done this on the hardware)

**The problem:** the two I2S ports can start a few samples apart, and tiny wiring/timing differences exist. Our triangle's short side is only 5.4–6.3 cm, so even **0.4 of a sample** of error made GCC about **12° wrong** in tests.

**What we did:**
1. Marked the **centre of the mic triangle** and drew lines at 0°, 90°, 180°, 270°. (0° = direction from Mic1 to Mic2; 90° = the side away from Mic3.)
2. Played **white noise** 1–1.5 m away, at mic height, on each line.
3. The program measured the delay of each mic pair and compared it with the delay the geometry predicts.
4. The difference is the channel's timing offset, in **fractions of a sample**. It is saved in `calib.json` and removed automatically from then on.
5. It also checks:
   - the **wiring test**: tries all channel orders and mirroring to catch swapped mics
   - the **spread** across the 4 angles: if it's big, the mic positions we typed in are wrong, not the timing

**What's better than week 5:**
- Week 5 used whole samples and one angle. Its `np.roll` shift wrapped the end of the recording around to the start.
- Now: fractions of a sample, 4 angles, a geometry check, and the correction is applied as a phase shift in the frequency domain (no wrap-around).

**Redo calibration after re-flashing or power-cycling a board.** The I2S ports' alignment can change on boot. The `--diag` output warns if Mic3 looks shifted.

---

## 9. The live dashboard

**Fusion window (`fuse --plot`):**
- squares = nodes, with their mic triangles
- coloured lines = each node's direction, with a shaded ± wedge
- green dot + ellipse = tracked position and its uncertainty
- black arrow = velocity (where it will be in 1 s)
- trail = the last 8 s of the path
- × = the raw triangulated point
- status panel: per node, updates/s, data age, lost packets, sync error and warnings

**Node window (`node --plot`):**
- arrows from GCC (orange), SRP (green) and the final output (blue)
- the SRP polar curve
- GCC curves per mic pair
- mic levels
- 20 s of direction history

Plotting runs separately from audio processing, so the window never freezes the data collection.

---

## 10. Testing and results

**Tests we ran (all pass):**
- **72 automated tests:** sign of the delays, packet parsing and corruption recovery, triangulation, clock sync, tracker following, turning, recovering after gaps, deleting a lost track, late packets.
- **Software ESP32s:** fake boards on virtual serial ports, so the **real** node and fusion programs ran together on one laptop, over real UDP with clock sync. 46.9 packets/s per node, 0 errors, **3.5 cm median** live tracking error.
- **Fault injection:** about 10 % of packets dropped or corrupted; everything was detected and it still tracked (5 cm median).
- **Firmware check:** the firmware's packet code, compiled on a laptop, gives **byte-identical** packets to what the Python program expects.
- **Benchmark:** 20 scenarios × 3 methods. Scenarios:
  - still source, straight line, circle, zig-zag turns, a tour of the room
  - low noise levels, speech, voice-like sound, strong echoes
  - calibration errors, packet loss, clock errors
  - only 2 nodes, and bad geometry

**Key benchmark results (simulation, tracking error RMSE):**
| Situation | GCC | SRP | Combined |
|---|---|---|---|
| Clean moving source | 0.05 m | 0.05 m | 0.05 m |
| Low SNR (+3 dB) | 0.33 m | 0.20 m | 0.20 m |
| Strong echoes | 0.10 m | 0.07 m | 0.07 m |
| Voice-like sound | 0.12 m | 0.09 m | 0.09 m |
| Small calibration error | 0.96 m | 0.69 m | 0.58 m |

**How to say it honestly:**
- On clean sound all three are equally good. SRP helps in **hard** conditions (noise, echoes, speech, calibration errors), and combined is as good as SRP or better.
- These are **simulation** numbers. Real hardware will be somewhat worse, mainly because of errors in measuring node positions/angles. Measuring the real error is our next step.

**Terms:**
- **RMSE** (root mean square error): the typical size of the error, where big mistakes count extra.
- **Median:** the middle value.
- **SNR** (signal-to-noise ratio): how loud the sound is compared with background noise; +3 dB = only a bit louder than the noise.

---

## 11. Bugs we found in our week-5 code (and fixed)

| Week-5 problem | Effect | Fix |
|---|---|---|
| 16 kHz at 1 Mbaud | Link 98 % full, so data is lost | 12 kHz + compile-time check |
| No checksum; lost chunks replaced with zeros | Corrupted audio analysed silently | CRC + sequence numbers, gaps skipped |
| Rays started at Mic1 | Up to ~4° error at 1.5 m | Rays start at the triangle's centre |
| Calibration with `np.roll`, whole samples | Wrap-around, up to 0.5 sample error | Fractional phase correction |
| Every node weighted equally | Far nodes over-trusted | Weight by distance and confidence |
| Fusion waited up to 3 s per slot | High delay, mixes different moments | Time-stamped, time-ordered fusion |
| Quiet frames dropped if below half the loudest | Lost useful data from a moving source | Fixed loudness threshold + confidence checks |

---

## 12. Honest status (say this clearly)

**Done:**
- New firmware flashed and streaming: single node shows 46.9 packets/s, 0 lost, 0 CRC errors
- Calibration done on the nodes
- SRP-PHAT, combined estimator, clock sync, fusion and Kalman tracker all implemented
- Whole system verified in simulation and with software boards; 72 tests pass

**Not done yet:**
- Running **all three nodes together** on real hardware over Wi-Fi
- Measuring each node's exact position and heading in the room
- Walking test paths (line, circle) and measuring the **real** error
- Comparing GCC/SRP/combined on recorded real audio
- Later: PCB, more data collection, report

Suggested sentence: *"We have calibrated the nodes and verified the complete system in simulation using the same code that runs on the laptops. The next step is the full three-node hardware test, which we expect to do right after this review."*

---

## 13. Likely questions from the prof (with simple answers)

**Q: Why SRP-PHAT and not just GCC-PHAT?**
GCC finds each mic pair's delay separately, so one bad pair spoils the answer. SRP checks every direction using all pairs together. In our tests it was clearly better in noise, echoes and speech, and equal on clean sound.

**Q: Did SRP always improve accuracy?**
No. On clean broadband sound all methods were the same (~0.5° error). SRP helped in difficult conditions. We measured this rather than assuming it.

**Q: Why not just average GCC and SRP?**
We tried; it was worse. Both come from the same audio, so their errors are the same, and averaging adds GCC's noise. GCC is now a cross-check.

**Q: Why 12 kHz? Isn't higher better?**
16 kHz doesn't fit through the serial link continuously (98 % full). We only use 300–4000 Hz, and 12 kHz captures up to 6 kHz (Nyquist), so nothing is lost.

**Q: How do you sync the three laptops?**
Each node pings the fusion laptop every second and computes the clock offset from four timestamps (like NTP). We keep the fastest ping. The error is a few milliseconds.

**Q: What happens if a packet is lost?**
The sequence number shows the gap. The timeline stays correct, the affected audio is skipped, and the tracker keeps predicting.

**Q: What if a whole node stops?**
The track continues with the other two nodes. If only one node is left, the track coasts and eventually expires instead of showing a wrong position.

**Q: What is a Kalman filter, simply?**
It keeps a best guess of position and velocity plus how unsure it is. It predicts forward in time, then corrects using each new measurement, trusting the measurement more when it is precise.

**Q: Why can't you tell which node is wrong with 3 nodes?**
Two rays always cross somewhere, so the third is the only check. It shows the three disagree, but any one of them could be the odd one out. We use the track's prediction to decide, or refuse.

**Q: How accurate is it on real hardware?**
Not measured yet with all three nodes. In simulation the tracking error is about 5 cm on clean sound and 0.2 m in very noisy sound. We expect real errors to be larger because of position and heading measurement errors.

**Q: Why is there a delay of ~0.2 s?**
Each direction uses a 0.3 s window, so its "time" is the middle of it, plus network time. The map compensates by showing the Kalman prediction for "now".

**Q: Why does a pure tone not work?**
With mics ~15 cm apart, a single tone repeats every few centimetres, so many directions look equally good. The system detects this (low confidence) and refuses instead of guessing.

**Q: What is PHAT?**
"Phase transform": keep only the timing (phase) of each frequency and ignore loudness. It sharpens the match and reduces echo effects.

**Q: What is a CRC?**
A short checksum calculated from the packet's bytes. If any byte changes on the way, the checksum won't match, so we know the packet is corrupted.

---

## 14. Glossary

| Term | Simple meaning |
|---|---|
| MEMS microphone | Tiny chip microphone (INMP441) |
| I2S | The digital wire protocol the mics use to send audio to the ESP32 |
| Baud | Bits per second on the serial (USB) link |
| Nyquist | To capture a frequency you must sample at least twice as fast |
| FFT | Fast Fourier Transform: splits sound into frequencies |
| TDOA | Time Difference Of Arrival between mics |
| GCC-PHAT | Finds the delay for each mic pair using phase only |
| SRP-PHAT | Scans all directions, scoring all mic pairs together |
| Bearing | Direction of the sound from a node, in degrees |
| Far-field | Source far enough that the sound wave is almost flat at the mics |
| Triangulation | Finding a point from where direction rays cross |
| Weighted least squares | "Best fit" point, trusting precise rays more |
| Kalman filter | Predict-then-correct tracker for position + velocity |
| σ (sigma) | Uncertainty, the "± degrees" |
| Coherence | How much the mics agree at a frequency (0–1) |
| UDP | Simple, fast network message (no connection setup) |
| CRC | Checksum to detect corrupted data |
| RMSE | Typical error size; big errors count extra |
| SNR | Signal-to-noise ratio |

---

## 15. Commands cheat-sheet (run inside `Code/Testing_week7`)

```bash
uv run locate.py ports                                        # list serial ports
uv run locate.py link-test --port /dev/cu.usbserial-110       # check the USB link
uv run locate.py node --name A --port /dev/cu.usbserial-110 --plot --diag      # one node view
uv run locate.py node --name A --port /dev/cu.usbserial-110 --calib 0,90,180,270 --diag   # calibrate
uv run locate.py fuse --nodes A,B,C --plot                    # on the fusion laptop
uv run locate.py node --name B --port <port> --send <fusion-laptop-IP>:5005   # on the other laptops
uv run locate.py sim --traj zigzag --plot                     # simulation demo (no hardware)
uv run locate.py bench                                        # full benchmark
```
Add `--baud 1000000` to node, link-test and calib commands unless `config.py` says `BAUD = 1000000`.

**Demo without hardware (good backup for the review):** `uv run locate.py sim --traj zigzag --plot` shows the live map following a simulated zig-zag path.
