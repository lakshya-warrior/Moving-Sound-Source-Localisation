# PCB solder test

One sketch, `solder_test/solder_test.ino`. Flash it on the ESP32 that sits on the PCB, open the
Serial Monitor, and it tells you which mics work and which joints are bad. Nothing to configure and
no Python needed. It works with one mic soldered, and again later with two or three.

Pins are the same as every earlier week:

| Mic  | SCK | WS | SD | Slot  |
|------|-----|----|----|-------|
| Mic1 | 14  | 25 | 32 | right |
| Mic2 | 14  | 25 | 32 | left  |
| Mic3 | 26  | 27 | 33 | right |

## Step 0: before you plug in USB (multimeter, 1 minute)

1. Continuity mode, board unpowered. Probe **3V3 to GND**. It must NOT beep. If it beeps there is
   a short on the power rails: do not plug it in, find the bridge first.
2. Probe mic **VDD pad to ESP32 3V3 pin** and mic **GND pad to ESP32 GND pin**. Both must beep.

The sketch cannot check power for you, so do not skip this.

## Step 1: flash

1. Open `Testing_week_final/solder_test/solder_test.ino` in the Arduino IDE.
2. Tools > Board: the same ESP32 board you use for `mic_node.ino` (ESP32 core 2.0.x).
3. Tools > Port: the board's port. Click Upload.

## Step 2: read the report

1. Open Tools > Serial Monitor and set the baud rate to **115200**.
2. Keep the room quiet for 3 seconds. If nothing appears, press the **EN** button on the ESP32.

You get three blocks:

```
---- 1. PIN TEST (no clocks running) ----
  ok     clock link 14->26 and 25->27 is present.
         -> in mic_node.ino use  #define NODE_HAS_JUMPER 1
  ok     no shorts to GND/3V3 and no bridges between the 6 signal pins.

---- 2. MIC TEST (clocks running, keep the room quiet for 3 s) ----
  empty  Mic1  (SD=32, right slot)  no mic is driving this slot
  LIVE   Mic2  (SD=32, left slot)  working mic, quiet level 888
  empty  Mic3  (SD=33, right slot)  no mic is driving this slot

---- RESULT ----
  Working mics found: Mic2
  No faults found. If the list above is exactly the mics you have soldered: PASS.
```

**Pass** means: no line starts with `FAIL`, and "Working mics found" lists exactly the mics you
have soldered so far. With one mic soldered you expect one `LIVE` and two `empty`.

## Step 3: tap test

After the report the monitor keeps printing a level bar per mic, four times a second:

```
Mic1 empty        | Mic2 [###.............]     965 tap me  | Mic3 empty
Mic1 empty        | Mic2 [###########.....]   64652 heard   | Mic3 empty
>>> TAP TEST PASSED: every working mic has picked up sound. <<<
```

Tap the mic lightly or clap next to it. The bar must jump and `tap me` must change to `heard`.
This proves the mic is really picking up sound, not just sending noise. With more than one mic,
tap each one and check that the right name reacts the most; that tells you they are not swapped.

Send `r` in the Serial Monitor (or press EN) to run everything again after you fix a joint.

## What the messages mean

| You see | What to do |
|---|---|
| Nothing at all in the monitor | Baud not 115200, wrong port, or the ESP32 is not powered / not seated. |
| Your soldered mic shows `empty` | The mic is not driving the line. Reflow its 6 joints: VDD, GND, SCK, WS, SD, L/R. Most often VDD, GND or SD. |
| Mic shows up under the **other** name on the same SD line (Mic1 instead of Mic2) | L/R pin is tied to the wrong level. |
| `FAIL a mic on SD=33 answers in the LEFT slot` | Same thing for Mic3: its L/R pin is at the wrong level. |
| `FAIL ... data line stuck at 0` | SD shorted to GND or bridged to the pad next to it. |
| `FAIL ... data line stuck at 1` | SD shorted to 3V3 / VDD. |
| `FAIL ... the line reads a constant value` | No mic on that SD line is sending audio and the line is not floating cleanly either. Reflow SD first, then VDD and GND. |
| `FAIL ... full-scale garbage` | SD bridged to SCK or WS, or two mics on one SD line with the same L/R level. |
| `FAIL X is shorted to GND / 3V3` | That clock pin has a solder bridge to a power pad. |
| `FAIL X and Y are connected together` | Solder bridge between those two signal pins. |
| `FAIL only one clock link is connected` | One of the 14->26 / 25->27 links is open. Resolder it. |
| `FAIL I2S1 gets no clock` | Pins 26/27 are not getting the clock, so Mic3 cannot work. Check those two pins. |
| `note no link 14->26 / 25->27` | Not a fault unless your PCB is meant to have those links. Use `NODE_HAS_JUMPER 0` in `mic_node.ino`. |
| `note SD ... reads as tied to ...` | Only a hint. Trust the MIC TEST lines below it. |
| `LIVE` but never `heard` | Mic is alive electrically but deaf: sound hole blocked by flux/solder, or mic mounted upside down. |

## Step 4: when it passes

1. Note the `NODE_HAS_JUMPER` value the report printed.
2. Flash `Testing_week_final/mic_node/mic_node.ino` with that value.
3. Check the fast link from `Testing_week_final`:
   ```bash
   uv run locate.py link-test --port /dev/cu.usbserial-XXXX
   ```
4. Repeat steps 1 to 3 of this page each time you solder another mic.

## Limits

- It tests the six signal pins and the mics, not the power rails (Step 0 does that).
- It was checked on the laptop against a simulated board with ten fault cases, not yet on the
  real PCB. If a result looks wrong on real hardware, copy the full Serial Monitor text.
