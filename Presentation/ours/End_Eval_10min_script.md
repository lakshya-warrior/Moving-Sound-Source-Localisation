# End Eval: 10-minute script

About 1366 words, about 10 min 25 s at a normal pace (about 140 words a minute). The same text is in each slide's speaker notes.

## 1. Title  (0:00, about 20 s)

Hello, we are Team 37, Raspberry Pie. Our project is distributed acoustic source localization: three low-cost ESP32 nodes, each with three MEMS microphones, that find where a sound is coming from and follow it as it moves.

## 2. Problem Statement & Motivation  (0:20, about 35 s)

The problem: find a sound source and track it, using cheap hardware instead of large cabled microphone arrays. Classic methods like GCC-PHAT or SRP-PHAT work on a single array, and a single array only gives a direction, not a position. So our goals were a few degrees of bearing accuracy per node, about ten centimetres of position error inside the node triangle, and continuous tracking of a moving source.

## 3. System Architecture & Methodology  (0:55, about 40 s)

Here is the pipeline. Each ESP32 samples three INMP441 microphones at 12 kilohertz and streams them over USB to a laptop. That laptop computes a bearing about six times per second and sends only a small signed message to the fusion laptop, which triangulates, runs a Kalman tracker, and serves the live web dashboard. Since mid-evals we moved from a static source, one fix every eight seconds, to a continuously tracked moving source. We also soldered the nodes and put each one in a 3D-printed box.

## 4. Methodology: From Delays to a Moving Track  (1:35, about 45 s)

The core is time difference of arrival. The delay between two mics is at most 0.44 milliseconds, about five samples, so we need sub-sample accuracy. GCC-PHAT finds the delay per mic pair. SRP-PHAT scans all directions using all pairs together and is more robust in a room. MUSIC adds a subspace estimate. One lesson: averaging GCC and SRP made things worse, because both see the same audio and make the same mistakes. So SRP is primary, and GCC and MUSIC act as cross-checks.

## 5. How Three Bearings Give One Position  (2:20, about 35 s)

This diagram shows how a position comes out. Each node reports only an angle, drawn here as a ray from its array centre, using the real geometry of our first-of-December test. The source lies on all three rays, so we take the point closest to all of them, weighting each ray by how confident that node is. Two rays are enough for a point; the third lets us detect and drop a bad bearing. When the rays cross at a shallow angle, the error grows, and that sets our range limit.

## 6. Calibration: Every Start-up, 5 Seconds  (2:55, about 35 s)

Calibration turned out to be essential. Mic three is read on a second I2S port, and the alignment between the ports shifts by one sample from one boot to the next. One sample means ten to twenty-five degrees of bearing error. So at every start-up we play white noise from a known direction for five seconds, measure each pair's delay, compare it with the geometry, and store a per-mic offset. We also open the serial port without resetting the ESP32, so the calibration stays valid.

## 7. IoT Framework: Sensing & Communication  (3:30, about 30 s)

On the IoT side: nine microphones in total at 12 kilohertz, which covers our 300 to 4000 hertz band and uses 73 percent of the USB link. The ESP32 only acquires; the laptop does the signal processing in about one millisecond per bearing. Messages carry a timestamp and an HMAC signature against forgery and replay, clocks are synchronised NTP-style, and every run is saved and shown on the dashboard.

## 8. IoT Framework: Hardware  (4:00, about 30 s)

This is our actual node. At mid-evals everything was on a breadboard; now each ESP32 and its three microphones are soldered on perfboard, with the same wiring on all three nodes, verified with a solder test program. Each node sits in a 3D-printed box with a honeycomb lid so sound reaches the microphones.

## 9. Deployment & Test Campaign  (4:30, about 35 s)

We tested in an indoor room, using the 30-centimetre floor tiles as ground truth. In total we ran five hardware tests: on the fifteenth of November, points inside the triangle with three slow walks, and fifteen points out to 3.6 metres; on the first of December, a triangle test at the centre and the edge midpoints, repeated with noise and with a human voice. We also ran simulated studies with the same DSP code to answer the what-if questions you will see next.

## 10. Results: Accuracy Inside the Node Triangle  (5:05, about 35 s)

Inside the triangle the median error is 10 centimetres, 95 percent of samples are within 17 centimetres, and the source was tracked 100 percent of the time. Bearing error per node is two to three degrees. During the slow walks the track stayed within 9 centimetres RMS of the taped path. Node B shows a direction-dependent error of about five degrees, which we traced to mic spacing and calibration.

## 11. Results: Triangle Test, White Noise vs Human Voice  (5:40, about 40 s)

On the first of December we compared white noise with a human voice at the same four points. Voice works: the median error is 12 centimetres versus 9 to 11 for noise. But voice has pauses and less high-frequency energy, so fewer bearings are valid and the 95th percentile grows to 40 centimetres. Edge AB is 15 to 18 centimetres off in all three runs, so that is geometry or placement, not the sound. At edge CA, node A read about ten degrees off in the later two runs but not the first, which points to a setup change between runs.

## 12. Results: Range Limit and Algorithm Comparison  (6:20, about 30 s)

Outside the triangle the error grows, but the source is still tracked 100 percent of the time: the limit is the crossing angle of the rays, not loudness. We stay under 30 centimetres out to about 3.3 metres on two sides, and the B-C side is still 9 centimetres at 3.6 metres. In simulation, SRP has the smaller worst case at low signal, while GCC is five times cheaper.

## 13. How High Can the Source Be? (max z)  (6:50, about 40 s)

How high can the source be? Our arrays are flat, so a node only measures the horizontal direction, and height shrinks every delay. Our SRP search allows up to 50 degrees of elevation. In simulation the bearing error stays below one degree up to 50 degrees and then rises quickly. So the rule is: the height difference must be less than about 1.2 times the horizontal distance to each node. For our two-metre triangle, up to one metre above or below costs nothing, and at two metres only 7 of 11 test points get a fix. Height itself cannot be measured with flat arrays.

## 14. What If Two People Speak at the Same Time?  (7:30, about 40 s)

What if two people speak at once? Our system assumes one source: each node sends its strongest direction. With two equally loud speakers, the nodes lock onto different people, the rays disagree, and the fix is usually rejected, or sometimes lands where nobody stands. If the second speaker is 6 to 10 decibels quieter, about half as loud, the system simply follows the louder person. Tracking several speakers needs several peaks per node and a matching step in fusion, which is our next step.

## 15. Walls, Echoes and Directional Sound  (8:10, about 40 s)

Near walls, a wall acts like a mirror-image second source. We simulated a node at different distances from a wall: in the open the median bearing error is half a degree; with a hard wall ten centimetres away it rises to three and a half degrees, but bearings never drop out. Our INMP441 microphones are omnidirectional, which we need for full 360-degree bearings; a directional mic would cut echoes but leave blind spots. The source is directional, though: a node behind a talker hears mostly echo, and that shows in our voice run as fewer valid bearings.

## 16. Design Choices & Challenges  (8:50, about 30 s)

The main engineering challenges: the per-boot channel offset, solved by calibrating at every start-up; rays starting from Mic1 instead of the array centre; averaging two algorithms; and Wi-Fi, where a phone hotspot lost up to 96 percent of packets, so the evaluated system uses USB. We also found a loose microphone on board A, which led to our solder test procedure.

## 17. Live Demo  (9:20, about 40 s)

Now the demo. We start the fusion laptop and dashboard, start the three nodes with their five-second calibration, then play sound at a fixed point and watch the position settle. Then we walk the speaker, and the live track follows it on the map, with each node's bearing shown. All our test runs and the what-if studies are on the dashboard's Results, Height, Speakers and Layouts pages.

## 18. Outcomes, Next Steps & Q&A  (10:00, about 25 s)

To sum up: moving-source tracking with three low-cost nodes, about ten centimetres median error inside the triangle, soldered nodes in 3D-printed boxes, and a set of hardware and simulated tests that map the system's limits. Next we want Wi-Fi nodes with a dedicated router, a fourth node, and multi-speaker tracking. Thank you; we are happy to take questions.
