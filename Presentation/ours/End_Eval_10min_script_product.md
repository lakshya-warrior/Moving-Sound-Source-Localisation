# End Eval: 10-minute script (product version)

About 1370 words, about 10 min at a normal pace (about 140 words a minute). The same text is in each slide's speaker notes. The appendix slide "Live Demo Pages (localhost)" has the dashboard links.

## 1. Title  (0:00, about 20 s)

Hello, we are Team 37, Raspberry Pie. We built a low-cost acoustic positioning system: three small ESP32 nodes, each with three MEMS microphones, that find where a sound is coming from and follow it live on a web dashboard.

## 2. The Need & Our Product  (0:20, about 35 s)

The need: knowing where a sound is, and following it, today means large cabled microphone arrays. Classic methods like GCC-PHAT or SRP-PHAT work on a single array, and a single array only gives a direction, not a position. Our product targets are a few degrees of bearing accuracy per node, about ten centimetres of position error inside the node triangle, and continuous tracking of a moving source, all on cheap hardware.

## 3. Product Architecture  (0:55, about 40 s)

Here is the product. Each node samples three INMP441 microphones at 12 kilohertz and streams them over USB to a laptop. That laptop computes a bearing about six times per second and sends only a small signed message to the fusion laptop, which triangulates, runs a Kalman tracker, and serves the live web dashboard. Compared with our first prototype, which gave one fix every eight seconds for a static source, the product tracks a moving source continuously, with soldered nodes in 3D-printed boxes.

## 4. How It Works: From Delays to a Live Track  (1:35, about 45 s)

The core is time difference of arrival. The delay between two mics is at most 0.44 milliseconds, about five samples, so we need sub-sample accuracy. GCC-PHAT finds the delay per mic pair. SRP-PHAT scans all directions using all pairs together and is more robust in a room. MUSIC adds a subspace estimate. A design decision we made from testing: averaging GCC and SRP made things worse, because both see the same audio and make the same mistakes. So SRP is primary, and GCC and MUSIC act as cross-checks.

## 5. How Three Bearings Give One Position  (2:20, about 35 s)

This diagram shows how a position comes out. Each node reports only an angle, drawn here as a ray from its array centre, using the real geometry of our first-of-December test. The source lies on all three rays, so we take the point closest to all of them, weighting each ray by how confident that node is. Two rays are enough for a point; the third lets the product detect and drop a bad bearing. When the rays cross at a shallow angle, the error grows, and that sets the operating range.

## 6. Self-Calibration: 5 Seconds at Every Start-up  (2:55, about 35 s)

Calibration is built into the product, so users never tune anything by hand. Mic three is read on a second I2S port, and the alignment between the ports shifts by one sample from one boot to the next. One sample means ten to twenty-five degrees of bearing error. So at every start-up we play white noise from a known direction for five seconds, measure each pair's delay, compare it with the geometry, and store a per-mic offset. The serial port is opened without resetting the ESP32, so the calibration stays valid.

## 7. Product Specs: Sensing & Communication  (3:30, about 30 s)

The specifications: nine microphones in total at 12 kilohertz, which covers our 300 to 4000 hertz band and uses 73 percent of the USB link. The ESP32 only acquires; the laptop does the signal processing in about one millisecond per bearing. Messages carry a timestamp and an HMAC signature against forgery and replay, clocks are synchronised NTP-style, and every run is saved and shown on the dashboard.

## 8. Hardware: The Node  (4:00, about 30 s)

This is the node. Each ESP32 and its three microphones are soldered on perfboard, with the same wiring on all three nodes, verified with a solder test program. Each node sits in a 3D-printed box with a honeycomb lid so sound reaches the microphones.

## 9. Validation: Field Tests & Simulation  (4:30, about 35 s)

We validated the product in an indoor room, using the 30-centimetre floor tiles as ground truth. In total we ran five hardware tests: on the fifteenth of November, points inside the triangle with three slow walks, and fifteen points out to 3.6 metres; on the first of December, a triangle test at the centre and the edge midpoints, repeated with noise and with a human voice. We also ran what-if studies in simulation with the same DSP code to map the operating envelope.

## 10. Performance: Accuracy Inside the Node Triangle  (5:05, about 35 s)

Inside the triangle the median error is 10 centimetres, 95 percent of samples are within 17 centimetres, and the source was tracked 100 percent of the time. Bearing error per node is two to three degrees. During the slow walks the track stayed within 9 centimetres RMS of the taped path. One known limit: node B shows a direction-dependent error of about five degrees, which we traced to mic spacing and calibration.

## 11. Performance: White Noise vs Human Voice  (5:40, about 40 s)

On the first of December we compared white noise with a human voice at the same four points. Voice works: the median error is 12 centimetres versus 9 to 11 for noise. But voice has pauses and less high-frequency energy, so fewer bearings are valid and the 95th percentile grows to 40 centimetres. Edge AB is 15 to 18 centimetres off in all three runs, so that is geometry or placement, not the sound. At edge CA, node A read about ten degrees off in the later two runs but not the first, which points to a setup change between runs.

## 12. Operating Range and Algorithm Choice  (6:20, about 30 s)

Outside the triangle the error grows, but the source is still tracked 100 percent of the time: the limit is the crossing angle of the rays, not loudness. The product stays under 30 centimetres out to about 3.3 metres on two sides, and the B-C side is still 9 centimetres at 3.6 metres. In simulation, SRP has the smaller worst case at low signal, while GCC is five times cheaper, which is why SRP is primary.

## 13. Operating Envelope: Source Height  (6:50, about 40 s)

How high can the source be? Our arrays are flat, so a node only measures the horizontal direction, and height shrinks every delay. Our SRP search allows up to 50 degrees of elevation. In simulation the bearing error stays below one degree up to 50 degrees and then rises quickly. So the rule is: the height difference must be less than about 1.2 times the horizontal distance to each node. For our two-metre triangle, up to one metre above or below costs nothing, and at two metres only 7 of 11 test points get a fix. Height itself cannot be measured with flat arrays.

## 14. Current Limit: Several Speakers at Once  (7:30, about 40 s)

The product follows one source at a time. With two equally loud speakers, the nodes lock onto different people, the rays disagree, and the fix is usually rejected, or sometimes lands where nobody stands. If the second speaker is 6 to 10 decibels quieter, about half as loud, the system simply follows the louder person. Tracking several speakers needs several peaks per node and a matching step in fusion, which is on our roadmap.

## 15. Operating Environment: Walls, Echoes, Directional Sound  (8:10, about 40 s)

Near walls, a wall acts like a mirror-image second source. We simulated a node at different distances from a wall: in the open the median bearing error is half a degree; with a hard wall ten centimetres away it rises to three and a half degrees, but bearings never drop out. Our INMP441 microphones are omnidirectional, which we need for full 360-degree bearings; a directional mic would cut echoes but leave blind spots. The source is directional, though: a node behind a talker hears mostly echo, and that shows in our voice run as fewer valid bearings.

## 16. Engineering Decisions  (8:50, about 30 s)

The main engineering decisions: the per-boot channel offset is solved by calibrating at every start-up; rays start from the array centre instead of Mic1; GCC and SRP are not averaged; and the evaluated system uses USB, because a phone hotspot lost up to 96 percent of Wi-Fi packets. A loose microphone on board A led to our solder test procedure.

## 17. Live Demo  (9:20, about 40 s)

Now the demo. We start the fusion laptop and dashboard, start the three nodes with their five-second calibration, then play sound at a fixed point and watch the position settle. Then we walk the speaker, and the live track follows it on the map, with each node's bearing shown. All our test runs and the what-if studies are on the dashboard pages; the links are in the appendix.

## 18. Summary, Roadmap & Q&A  (10:00, about 25 s)

To sum up: a low-cost system that tracks a moving source with three nodes, about ten centimetres median error inside the triangle, soldered nodes in 3D-printed boxes, validated by hardware and simulated tests that map its limits. On the roadmap: Wi-Fi nodes with a dedicated router, a fourth node, and multi-speaker tracking. Thank you; we are happy to take questions.

## Appendix: Live Demo Pages (localhost)  (backup, not presented)

These are the pages of the demo dashboard, served on the fusion laptop at localhost port 8000: Live, Nodes, Algorithms, Test, Report and System for the running system, and Results, Layouts, Height, Speakers and Levels for the saved tests and studies. The links only open on the laptop running fuse with the web option; other devices use the token link it prints.
