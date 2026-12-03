# End Evaluation: 10-minute script (ESW_end_ppt.pptx)

Team 37, Raspberry pie: Distributed Acoustic Source Localization

**Time limit:** 10 minutes, including setup and the demo. Buzzers ring at 5:00 and 10:00. Stop at the second buzzer.

**Speakers:** follow slide order. Swap names in as you like.

| Speaker   | Slides        | Part                                                     | Time        |
| --------- | ------------- | -------------------------------------------------------- | ----------- |
| Speaker 1 | 1–3          | Problem, motivation, IoT framework                       | 0:00–2:00  |
| Speaker 2 | 4–7          | Methodology, calibration, data, algorithm choice         | 2:00–5:00  |
| Speaker 3 | 8–12         | Error analysis and case studies                          | 5:00–7:05  |
| Speaker 4 | 13–16 + demo | Moving source, deployment, **live demo**, outcomes | 7:05–10:00 |

**Before the timer starts (setup counts as presentation time):**

- Place the three nodes at A (0, 0), B (0.9, 2.1) and C (2.1, 0.9) m, and plug in USB.
- Start the fuse laptop: `uv run locate.py fuse --nodes A,B,C --web`.
- Calibrate each node (speaker at 90°): `node ... --calib 90 --int-cal --secs 5 --run --send <fuse-IP>:5005`.
- Open the dashboard Live page in a browser tab next to the slides.
- Have the phone ready with white noise and the volume set.
- Open the Drive demo video in another tab as a backup.

---

## Speaker 1

### Slide 1: Title, opening story (0:00–0:30)

*(Pause before you start. Say the story slowly.)*

> Picture a building after an earthquake. It's night, the power is out and the air is full of dust.
> A rescuer stops, because somewhere under the rubble someone is tapping on a pipe. Cameras can't
> see through concrete. The rescuer can hear the person, but can't tell where they are. Every
> minute spent searching in the wrong place matters.
>
> So we asked: what if a few cheap sensors could listen and tell you where a sound is coming from,
> and keep following it as it moves?
>
> Good morning. We are Team 37, Raspberry pie: Lakshya, Jeswin, Naman and Ashwin. Our project is
> distributed acoustic source localization: tracking a moving sound source with three ESP32
> microphone nodes.

### Slide 2: Problem Statement & Motivation (0:30–1:05)

> Our goal is to find the X, Y position of a moving sound source in a room, using only three small
> nodes with three microphones each. That is nine microphones in total.
>
> Like in that story, this matters where cameras can't help: dark or hidden areas, search and
> rescue, and indoor object tracking.
>
> A single microphone array only gives a direction, not a position. Systems that give a position
> are usually expensive multi-channel acoustic cameras. We wanted low-cost, distributed nodes that
> give a live position.
>
> At mid-eval we could find a **still** source, once every 8 seconds, with GCC-PHAT only. Since
> then we built the full system: a **moving** source, tracked live, a new position estimate about
> six times a second.

### Slide 3: IoT Framework, hardware and interface (1:05–2:00)

> This is the full pipeline.
>
> **Each node:**
>
> - three INMP441 MEMS microphones in a 13.7 by 8.1 cm triangle, on an ESP32
> - we use both of the ESP32's I2S ports, so all three mics are sampled at 12 kHz on the same clock
>   (sample-locked)
> - since mid-eval, the breadboards became soldered PCBs in a 3D-printed enclosure with a
>   honeycomb lid so sound reaches the mics
>
> **Each node laptop:**
>
> - the ESP32 streams audio over USB at 1 Mbaud
> - the laptop computes a bearing every 0.17 s
>
> **The fuse laptop:**
>
> - receives the bearings over UDP, each message signed with HMAC so it can't be faked
> - triangulates, runs a Kalman tracker and shows the live map in the web UI
>
> On compute mapping: the ESP32 only captures and frames the audio. All the signal processing runs
> on the laptop CPU, with no NPU. That is why compute cost mattered when we chose the algorithms.

---

## Speaker 2

### Slide 4: Methodology, from delays to a moving track (2:00–3:15)

> The method has five steps.
>
> 1. **TDOA:** sound reaches each mic at a slightly different time, and that delay gives the
>    direction.
> 2. **GCC-PHAT**, which we showed at mid-eval: it finds the delay between each pair of mics.
> 3. **New since mid-eval, SRP-PHAT and MUSIC:**
>    - SRP-PHAT scans all 360 degrees using every mic pair together.
>    - MUSIC uses the eigenvectors of the mic signals.
> 4. **Combining the algorithms.** Our first idea was to average GCC and SRP, but in noise that was
>    *worse*. Both use the same audio, so they make the same mistakes. So SRP gives the bearing, and
>    GCC and MUSIC act as voters that reject bad bearings.
> 5. **Triangulate and Kalman filter.** Bearings from the three nodes cross at the source. The
>    Kalman filter smooths the track and handles moments when a node drops out. We also sync time
>    between the laptops.

### Slide 5: Calibration (3:15–4:00)

> Our biggest challenge after mid-eval: results were sometimes good and sometimes bad.
>
> **Cause:** on every ESP32 boot, the Mic2 and Mic3 channels can shift by one whole sample. One
> sample is a 10 to 25 degree bearing error.
>
> **Fix:** we calibrate at every start-up.
>
> 1. Play white noise for 5 s at a known 90°.
> 2. Measure each pair's delay with GCC-PHAT.
> 3. Compare it with the expected delay.
> 4. Store a per-mic offset that is applied to every later bearing.
>
> After this, all three nodes read 89 to 90 degrees.

### Slide 6: Data Collection (4:00–4:30)

> **Dataset:** we did not use an online dataset; all the data is self-collected.
>
> - Indoor room, nodes in a triangle, white noise from a phone at board height.
> - Session 1: points inside the triangle.
> - Session 2: points well outside it, to find the range.
>
> Each point is recorded for 15 seconds and compared against tape marks on the floor. We also
> built a simulator with room echoes to test designs before building them.

### Slide 7: Algorithm Comparison (4:30–5:00)

> Here are the three algorithms side by side.
>
> - All three are accurate on a clean signal.
> - GCC-PHAT is the cheapest but weakest in noise and echoes.
> - MUSIC is the most robust but the most expensive.
> - SRP-PHAT is robust at a moderate cost, so it is our primary bearing.
>
> GCC and MUSIC are cross-checks, and MUSIC is optional because of its compute cost.

*(First buzzer about here.)*

---

## Speaker 3

### Slide 8: Error Analysis (5:00–5:40)

> These are results on real hardware.
>
> **Inside the triangle:**
>
> - median error 10 cm, 95% of fixes within 17 cm
> - the source was tracked 100% of the time
>
> **Wider area (left, error per point):**
>
> - error stays under 30 cm out to about 3.3 m from the centre
> - behind a node, error grows to around 70 cm, because the bearing lines cross at shallow angles
> - the CDF on the right shows this: 12 cm median overall
>
> Our accuracy tool also fits the error per node. Nodes A and C were at the noise floor, about
> 2 degrees RMS. Node B had a direction-dependent error, traced to its mic spacing.

### Slide 9: Case studies (5:40–5:50)

> We then ran four case studies: node placement, source height, multiple sources and a moving
> source.

### Slide 10: Design Choices, node placement (5:50–6:25)

> We simulated seven node layouts in a 6 by 6 m area with realistic bearing noise. Three lessons:
>
> 1. **Spread the nodes out.** The area with error under 15 cm grows from 6 to 19 to 25 square
>    metres.
> 2. **Size matters more than shape.** Even a straight line or an L shape gives 20 to 22 square
>    metres.
> 3. **Our choice is a triangle of about 2 m.** It fits the room and gives 33 square metres with
>    error under 30 cm.

### Slide 11: Z-axis variation (6:25–6:45)

> We localise in 2D. Up to 1 m of height difference, accuracy holds. At 1.5 to 2 m, errors and
> no-fix zones rise sharply. So keep the source within about 1 m of node height.

### Slide 12: Multiple sound sources (6:45–7:05)

> With a second, equally loud source, the accurate area drops from about 28 to 18 square metres.
> Once the second source is 10 dB quieter, there is no effect. The target should be 6 to 10 dB
> louder than competing noise.

---

## Speaker 4

### Slide 13: Moving Sound Source (7:05–7:30)

> Then the moving source, which is the real goal. We walked taped paths: a triangle, squares, a
> circle, lines and random walks. The track stays within about 5 to 10 cm of the path, live.

### Slides 14–15: Deployment, issues and future plans (7:30–8:00)

> **Today:** the nodes use USB for a low-latency audio stream.
>
> **Wi-Fi:** we tried it on a phone hotspot and lost too many packets, even after compressing the
> audio 3 times. The next step is a dedicated router.
>
> **Limits:**
>
> - node headings must be exact, because a 1 degree error shifts the position by several cm at 3 m
> - after a power loss the nodes must be recalibrated
> - the accurate range is about 4 to 5 m
>
> **Future:** better mics, more nodes, a database for history, and better placement tools.

### LIVE DEMO (8:00–9:40), switch to the dashboard tab

> Now the live system: three nodes on the table, fuse laptop, live map.

- **(8:00)** Point out the three nodes on the map and their bearing lines.
- **(8:10)** A teammate holds the phone with white noise at the centre.

  > All three bearings cross here; the dot is the Kalman estimate.
  >
- **(8:30)** Walk slowly along a square or triangle.

  > The track follows in real time, about 6 updates a second.
  >
- **(9:00)** Stop the sound.

  > The tracker holds, then drops.
  >

  Restart the sound somewhere else.

  > It picks the source up again within a second.
  >
- **(9:20)** Optional: open the Nodes page.

  > This is node A's live SRP power over 360 degrees; the peak is the bearing.
  >
- **If anything fails:** play the Drive demo video. Do not debug live.

### Slide 16: Outcomes, Next Steps & Q&A (9:40–10:00)

> To sum up:
>
> - we track a moving source with three low-cost nodes
> - 10 cm median error inside the triangle, tracked 100% of the time
> - soldered PCBs, an enclosure, signed messages, a live dashboard
> - 82 automated tests
>
> Code, demo videos and full results are in our GitHub repo. Thank you, we are happy to take
> questions.

---

## Q&A cheat sheet (appendix slides 18–22)

| Likely question              | Short answer                                                                                                                                  | Slide  |
| ---------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------- | ------ |
| Why not average GCC and SRP? | They use the same audio and make the same mistakes. Averaging was worse in noise, so GCC and MUSIC vote instead.                              | 7      |
| Why calibrate every boot?    | The I2S channels shift 0 or −1 sample per boot, which is a 10–25° error.                                                                   | 5      |
| What runs where?             | ESP32 captures and frames audio (CRC-16). Laptop CPU does FFT, SRP, GCC and MUSIC (numpy). Fuse laptop does triangulation and Kalman. No NPU. | 3      |
| Per-point accuracy?          | Centre 4 cm; 3.6 m out along B–C 9 cm; behind A 74 cm.                                                                                       | Appx A |
| Why not Wi-Fi?               | Phone hotspot lost 8–96%. Even 36 kB/s from one board collapsed. Needs a dedicated router.                                                   | Appx B |
| Security?                    | HMAC-SHA256 on every UDP message, replay nonce, rate limit, dashboard token. Integrity only, no encryption.                                   | Appx D |
| What was tested?             | 82 unit tests, multi-process integration, forged messages rejected, firmware frames match the parser.                                         | Appx D |
| AI usage?                    | Claude via Claude Code for code review, tests, docs and organisation. Gemini links on the slide. All hardware and measurements by the team.   | Appx E |
| Why is node B worse?         | Its error depends on direction, which points to the mic spacing in config. It needs re-measuring hole to hole.                                | 8      |
