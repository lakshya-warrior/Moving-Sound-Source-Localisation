/*
 * WEEK 9 - PCB SOLDER TEST for one node (ESP32 + up to 3x INMP441).
 *
 * Flash this, open the Serial Monitor at 115200 baud, read the report.  Nothing to configure:
 * the sketch finds out by itself which mics are soldered and whether the clock link is there.
 * Same pins as mic_node.ino (weeks 5-8):
 *
 *   Mic1 + Mic2 : I2S0 (master), SCK=14  WS=25  SD=32   (Mic1 = right slot, Mic2 = left slot)
 *   Mic3        : I2S1 (slave),  SCK=26  WS=27  SD=33   (right slot)
 *
 * WHAT IT CHECKS
 *   1. Pin test (no clocks running): is any of the 6 pins shorted to GND or 3V3, are two pins
 *      bridged together, and are the clock links 14->26 and 25->27 present on the board.
 *   2. Mic test (clocks running): for each of the 4 possible mic slots, is a mic really driving
 *      the data line?  An INMP441 only drives SD during its own slot and lets go of the line the
 *      rest of the time, so the data pin is read once with a pull-DOWN and once with a pull-UP:
 *        reads 0 then -1     -> nothing is driving the line in that slot  (EMPTY)
 *        same constant twice -> line is stuck                             (short)
 *        noisy data          -> a working mic                             (LIVE)
 *   3. Live meter + tap test: one line every 1/4 s with a level bar per mic.  Tap or clap at a
 *      mic and its line must jump; the sketch prints "heard" once it has seen that.
 *
 * Send 'r' in the Serial Monitor (or press the EN button) to run the whole report again.
 *
 * Board package: ESP32 Arduino core 2.0.x (legacy driver/i2s.h), same as mic_node.ino.
 */
#include <Arduino.h>
#include <driver/i2s.h>
#include <driver/gpio.h>
#include <soc/gpio_sig_map.h>
#include <esp_rom_gpio.h>
#include <math.h>
#include <string.h>
#include "solder_types.h"   // NSLOT, State, Stats (must be in a header, see that file)

#define SAMPLE_RATE 12000
#define BAUD        115200
#define CHUNK       256

#define MA_SCK 14
#define MA_WS  25
#define MA_SD  32
#define SL_SCK 26
#define SL_WS  27
#define SL_SD  33

// ---- thresholds (24-bit sample units: full scale = 8388607) ----
#define RMS_TOO_QUIET   20.0      // a real INMP441 has a noise floor of a few hundred
#define RMS_TOO_LOUD    3000000.0 // near full scale all the time = garbage, not sound
#define TAP_RATIO       6.0       // tap must be this many times louder than the quiet level
#define PRINT_EVERY     12        // chunks per meter line (12 x 21.3 ms = 0.26 s)

// ---------------------------------------------------------------- pins
static const int   PINS[6]  = {MA_SCK, MA_WS, MA_SD, SL_SCK, SL_WS, SL_SD};
static const char *PNAME[6] = {"SCK (GPIO14)", "WS (GPIO25)", "SD mic1/2 (GPIO32)",
                               "SCK2 (GPIO26)", "WS2 (GPIO27)", "SD mic3 (GPIO33)"};
static inline bool is_sd(int i) { return i == 2 || i == 5; }

// ---------------------------------------------------------------- slots
// slot 0 = Mic1, 1 = Mic2, 2 = Mic3, 3 = the second slot of I2S1, which no mic should use.
static const char *SNAME[NSLOT] = {"Mic1", "Mic2", "Mic3", "I2S1 spare slot"};
static const char *SWHERE[NSLOT] = {"SD=32, right slot", "SD=32, left slot",
                                    "SD=33, right slot", "SD=33, left slot"};

static int32_t raw0[CHUNK * 2];
static int32_t raw1[CHUNK * 2];

static int  problems = 0;
static bool slave_ok = true;       // false once I2S1 has stopped delivering (no clock on 26/27)
static bool master_ok = true;
static int  slave_fail = 0, master_fail = 0;
static State state[NSLOT];

// live meter / tap test
static double   floor_rms[NSLOT];
static int      live_intervals[NSLOT];
static bool     heard[NSLOT];
static bool     floor_known[NSLOT];        // quiet level already measured by the mic test
static bool     all_heard_printed = false;
static int      lines_printed = 0;
static double   acc_rms[NSLOT], max_rms[NSLOT];
static uint32_t acc_zero[NSLOT], acc_ones[NSLOT], acc_n[NSLOT];
static int      acc_chunks = 0;

static inline int32_t slot_word(int slot, int i) {
  switch (slot) {
    case 0:  return raw0[2 * i + 1];
    case 1:  return raw0[2 * i];
    case 2:  return raw1[2 * i + 1];
    default: return raw1[2 * i];
  }
}

static double rms_of(const Stats &s) {
  return s.chunks ? s.rms_sum / s.chunks : 0;
}

static void fail(const char *msg) { problems++; Serial.printf("  FAIL   %s\n", msg); }

// ================================================================ 1. PIN TEST
// Runs before I2S is started, so nothing is toggling and the pins can be probed one by one.
static bool link_sck = false, link_ws = false;

static void pin_test() {
  Serial.println();
  Serial.println("---- 1. PIN TEST (no clocks running) ----");
  int held[6];                                   // 0 = free, 1 = held low, 2 = held high
  char buf[160];

  int notes = 0;
  // One pin at a time gets a pull; the others have none, so a linked pin cannot fight it.
  for (int i = 0; i < 6; i++) pinMode(PINS[i], INPUT);
  for (int i = 0; i < 6; i++) {
    pinMode(PINS[i], INPUT_PULLUP);
    delay(3);
    int up = digitalRead(PINS[i]);
    pinMode(PINS[i], INPUT_PULLDOWN);
    delay(3);
    int down = digitalRead(PINS[i]);
    pinMode(PINS[i], INPUT);
    held[i] = (up == 0) ? 1 : (down == 1) ? 2 : 0;
    if (held[i]) {
      const char *to = held[i] == 1 ? "GND" : "3V3";
      if (is_sd(i)) {
        notes++;
        // A mic can hold its data pin while the clock is stopped, so this alone is not a fault.
        Serial.printf("  note   %s reads as tied to %s with the clock stopped. Could be the mic "
                      "itself; the mic test below decides.\n", PNAME[i], to);
      } else {
        snprintf(buf, sizeof(buf), "%s is shorted to %s.", PNAME[i], to);
        fail(buf);
      }
    }
  }

  // Drive each free pin high in turn and see which other pins follow.
  bool conn[6][6];
  memset(conn, 0, sizeof(conn));
  for (int i = 0; i < 6; i++) pinMode(PINS[i], INPUT_PULLDOWN);
  for (int x = 0; x < 6; x++) {
    if (held[x]) continue;
    pinMode(PINS[x], OUTPUT);
    digitalWrite(PINS[x], HIGH);
    delay(3);
    for (int y = 0; y < 6; y++)
      if (y != x && !held[y] && digitalRead(PINS[y])) conn[x][y] = true;
    pinMode(PINS[x], INPUT_PULLDOWN);
    delay(1);
  }
  for (int i = 0; i < 6; i++) pinMode(PINS[i], INPUT);

  for (int x = 0; x < 6; x++) {
    for (int y = x + 1; y < 6; y++) {
      if (!(conn[x][y] || conn[y][x])) continue;
      if (x == 0 && y == 3) { link_sck = true; continue; }     // 14 <-> 26, wanted
      if (x == 1 && y == 4) { link_ws = true;  continue; }     // 25 <-> 27, wanted
      if (is_sd(x) || is_sd(y)) {
        notes++;
        Serial.printf("  note   %s follows %s with the clock stopped. Possible solder bridge; "
                      "the mic test below decides.\n", PNAME[y], PNAME[x]);
      } else {
        snprintf(buf, sizeof(buf), "%s and %s are connected together (solder bridge?).",
                 PNAME[x], PNAME[y]);
        fail(buf);
      }
    }
  }

  if (held[0] || held[1] || held[3] || held[4]) {
    Serial.println("  note   clock link 14->26 / 25->27 could not be checked because of the short above.");
  } else if (link_sck && link_ws) {
    Serial.println("  ok     clock link 14->26 and 25->27 is present.");
    Serial.println("         -> in mic_node.ino use  #define NODE_HAS_JUMPER 1");
  } else if (!link_sck && !link_ws) {
    Serial.println("  note   no link 14->26 / 25->27 on this board. The clock is routed inside the");
    Serial.println("         ESP32 instead, so Mic3 still works.");
    Serial.println("         -> in mic_node.ino use  #define NODE_HAS_JUMPER 0");
    Serial.println("         (If your PCB is supposed to have these two links, both are open.)");
  } else {
    snprintf(buf, sizeof(buf), "only one clock link is connected: 14->26 is %s, 25->27 is %s. "
             "Resolder the open one.", link_sck ? "OK" : "OPEN", link_ws ? "OK" : "OPEN");
    fail(buf);
  }
  if (problems == 0 && notes == 0) Serial.println("  ok     no shorts to GND/3V3 and no bridges between the 6 signal pins.");
}

// ================================================================ I2S
static i2s_config_t make_cfg(bool master) {
  i2s_config_t c = {};
  c.mode = (i2s_mode_t)((master ? I2S_MODE_MASTER : I2S_MODE_SLAVE) | I2S_MODE_RX);
  c.sample_rate = SAMPLE_RATE;
  c.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  c.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  c.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  c.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  c.dma_buf_count = 16;
  c.dma_buf_len = CHUNK;
  return c;
}

static void i2s_begin() {                        // same order as week 8 mic_node.ino
  i2s_config_t sc = make_cfg(false);
  i2s_config_t mc = make_cfg(true);

  i2s_pin_config_t sp = {};
  sp.mck_io_num = I2S_PIN_NO_CHANGE; sp.bck_io_num = SL_SCK; sp.ws_io_num = SL_WS;
  sp.data_out_num = I2S_PIN_NO_CHANGE; sp.data_in_num = SL_SD;

  i2s_pin_config_t mp = {};
  mp.mck_io_num = I2S_PIN_NO_CHANGE; mp.bck_io_num = MA_SCK; mp.ws_io_num = MA_WS;
  mp.data_out_num = I2S_PIN_NO_CHANGE; mp.data_in_num = MA_SD;

  i2s_driver_install(I2S_NUM_1, &sc, 0, NULL);
  i2s_set_pin(I2S_NUM_1, &sp);

  if (!(link_sck && link_ws)) {
    // No (complete) link on the board: send the I2S0 clock to pins 26/27 inside the chip.
    esp_rom_gpio_pad_select_gpio(SL_SCK);
    esp_rom_gpio_pad_select_gpio(SL_WS);
    gpio_set_direction((gpio_num_t)SL_SCK, GPIO_MODE_INPUT_OUTPUT);
    gpio_set_direction((gpio_num_t)SL_WS,  GPIO_MODE_INPUT_OUTPUT);
    esp_rom_gpio_connect_out_signal(SL_SCK, I2S0I_BCK_OUT_IDX, false, false);
    esp_rom_gpio_connect_out_signal(SL_WS,  I2S0I_WS_OUT_IDX,  false, false);
    esp_rom_gpio_connect_in_signal(SL_SCK, I2S1I_BCK_IN_IDX, false);
    esp_rom_gpio_connect_in_signal(SL_WS,  I2S1I_WS_IN_IDX,  false);
  }

  i2s_driver_install(I2S_NUM_0, &mc, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &mp);

  i2s_stop(I2S_NUM_0);
  i2s_stop(I2S_NUM_1);
  delay(5);
  i2s_start(I2S_NUM_1);
  i2s_start(I2S_NUM_0);
}

static void set_sd_pull(bool up) {
  gpio_pull_mode_t m = up ? GPIO_PULLUP_ONLY : GPIO_PULLDOWN_ONLY;
  gpio_set_pull_mode((gpio_num_t)MA_SD, m);
  gpio_set_pull_mode((gpio_num_t)SL_SD, m);
}

// Reads one chunk from both ports.  Returns true when raw0 (and raw1, if the slave is alive)
// hold a full chunk.  A port that fails 3 times in a row is given up on, so a board with no
// slave clock does not make every read wait for its timeout.
static bool read_chunk() {
  size_t b0 = 0, b1 = 0;
  bool ok = true;
  if (master_ok) {
    i2s_read(I2S_NUM_0, raw0, sizeof(raw0), &b0, pdMS_TO_TICKS(500));
    if (b0 != sizeof(raw0)) { ok = false; if (++master_fail >= 3) master_ok = false; }
    else master_fail = 0;
  } else {
    delay(20);
    ok = false;
  }
  if (slave_ok) {
    i2s_read(I2S_NUM_1, raw1, sizeof(raw1), &b1, pdMS_TO_TICKS(500));
    if (b1 != sizeof(raw1)) { ok = false; if (++slave_fail >= 3) slave_ok = false; }
    else slave_fail = 0;
  }
  return ok;
}

static void skip_chunks(int n) {
  for (int k = 0; k < n && master_ok; k++) read_chunk();
}

static void measure(Stats st[NSLOT], int chunks) {
  memset(st, 0, sizeof(Stats) * NSLOT);
  int got = 0;
  for (int tries = 0; got < chunks && tries < chunks * 3 && master_ok; tries++) {
    if (!read_chunk()) continue;
    got++;
    for (int s = 0; s < NSLOT; s++) {
      if (s >= 2 && !slave_ok) continue;
      int64_t sum = 0, sumsq = 0;
      if (st[s].n == 0) st[s].first = slot_word(s, 0);
      for (int i = 0; i < CHUNK; i++) {
        int32_t w = slot_word(s, i);
        if (w == 0) st[s].zeros++;
        if (w == -1) st[s].ones++;
        int32_t v = w >> 8;
        sum += v;
        sumsq += (int64_t)v * v;
      }
      double m = (double)sum / CHUNK, var = (double)sumsq / CHUNK - m * m;
      st[s].rms_sum += var > 0 ? sqrt(var) : 0;
      st[s].chunks++;
      st[s].n += CHUNK;
    }
  }
}

static State classify(const Stats &down, const Stats &up, bool port_ok) {
  if (!port_ok) return S_NOCLOCK;
  if (down.n == 0 || up.n == 0) return S_NODATA;
  bool dz = down.zeros > down.n * 0.9, do_ = down.ones > down.n * 0.9;
  bool uz = up.zeros > up.n * 0.9,     uo = up.ones > up.n * 0.9;
  if (dz && uo) return S_EMPTY;            // follows the pull: nothing drives the line
  if (dz && uz) return S_STUCK_LOW;
  if (do_ && uo) return S_STUCK_HIGH;
  double r = fmax(rms_of(down), rms_of(up));
  if (r < RMS_TOO_QUIET) return S_QUIET;   // some other constant; mic_test() looks at the neighbour
  if (r > RMS_TOO_LOUD)  return S_GARBAGE;
  return S_LIVE;
}

// ================================================================ 2. MIC TEST
static void mic_test() {
  static Stats down[NSLOT], up[NSLOT];
  char buf[200];
  Serial.println();
  Serial.println("---- 2. MIC TEST (clocks running, keep the room quiet for 4 s) ----");

  skip_chunks(70);                         // 1.5 s: INMP441 start-up and DC settling
  set_sd_pull(false); skip_chunks(6); measure(down, 24);
  set_sd_pull(true);  skip_chunks(6); measure(up, 24);
  set_sd_pull(false); skip_chunks(6);      // the live meter runs with the pull-down

  if (!master_ok) {
    fail("I2S0 delivers no data at all. This is the ESP32 itself, not the mics: wrong board "
         "package (needs ESP32 core 2.0.x) or a damaged module.");
    for (int s = 0; s < NSLOT; s++) state[s] = S_NODATA;
    return;
  }
  if (!slave_ok) {
    fail("I2S1 gets no clock on GPIO26/GPIO27, so Mic3 cannot be read. Check the 14->26 and "
         "25->27 links and that nothing holds those two pins.");
  }

  for (int s = 0; s < NSLOT; s++) state[s] = classify(down[s], up[s], s < 2 ? true : slave_ok);
  // Two slots share one SD line (0+1 on GPIO32, 2+3 on GPIO33).  If one of them carries real
  // audio the line is clearly not shorted, so a constant value in the other slot only means
  // that no mic is using it, whatever the constant is (boards with a pull resistor on SD, or a
  // line that keeps the last bit of the neighbouring mic, do not read a clean 0 / -1).
  for (int s = 0; s < NSLOT; s++) {
    bool constant = state[s] == S_QUIET || state[s] == S_STUCK_LOW || state[s] == S_STUCK_HIGH;
    if (constant && state[s ^ 1] == S_LIVE) state[s] = S_EMPTY;
  }

  for (int s = 0; s < NSLOT; s++) {
    double r = rms_of(down[s]);
    switch (state[s]) {
      case S_LIVE:
        if (s == 3) {
          snprintf(buf, sizeof(buf), "a mic on SD=33 answers in the LEFT slot (level %.0f). Mic3 "
                   "must be in the right slot: its L/R pin is tied to the wrong level.", r);
          fail(buf);
        } else {
          Serial.printf("  LIVE   %-5s (%s)  working mic, quiet level %.0f\n", SNAME[s], SWHERE[s], r);
          floor_rms[s] = r;                // the tap test compares against this
          floor_known[s] = true;
        }
        break;
      case S_EMPTY:
        if (s < 3) Serial.printf("  empty  %-5s (%s)  no mic is driving this slot\n", SNAME[s], SWHERE[s]);
        break;
      case S_STUCK_LOW:
        snprintf(buf, sizeof(buf), "%s (%s): data line stuck at 0. SD shorted to GND, or bridged "
                 "to a neighbouring pin.", SNAME[s], SWHERE[s]);
        fail(buf);
        break;
      case S_STUCK_HIGH:
        snprintf(buf, sizeof(buf), "%s (%s): data line stuck at 1. SD shorted to 3V3/VDD.",
                 SNAME[s], SWHERE[s]);
        fail(buf);
        break;
      case S_QUIET:
        snprintf(buf, sizeof(buf), "%s (%s): the line reads a constant value (0x%08X with "
                 "pull-down, 0x%08X with pull-up) and no mic on it works. Check the SD joint.",
                 SNAME[s], SWHERE[s], (unsigned)down[s].first, (unsigned)up[s].first);
        fail(buf);
        break;
      case S_GARBAGE:
        snprintf(buf, sizeof(buf), "%s (%s): data is full-scale garbage (level %.0f). SD bridged "
                 "to a clock pin, or two mics set to the same slot.", SNAME[s], SWHERE[s], r);
        fail(buf);
        break;
      case S_NOCLOCK:
        if (s == 2) Serial.printf("  ----   %-5s (%s)  not tested, no clock (see FAIL above)\n", SNAME[s], SWHERE[s]);
        break;
      default:
        snprintf(buf, sizeof(buf), "%s (%s): no data read.", SNAME[s], SWHERE[s]);
        fail(buf);
        break;
    }
  }
}

// ================================================================ summary
static void summary() {
  Serial.println();
  Serial.println("---- RESULT ----");
  Serial.print("  Working mics found: ");
  int found = 0;
  for (int s = 0; s < 3; s++)
    if (state[s] == S_LIVE) { Serial.printf("%s%s", found ? ", " : "", SNAME[s]); found++; }
  if (!found) Serial.print("none");
  Serial.println();
  if (problems) {
    Serial.printf("  %d FAIL line(s) above -> fix those joints, then send 'r' to test again.\n", problems);
  } else if (!found) {
    Serial.println("  No faults on the ESP32 side, but NO mic answers.");
    Serial.println("  For the mic you soldered check all 6 joints: VDD (3V3), GND, SCK, WS, SD, L/R.");
  } else {
    Serial.println("  No faults found. If the list above is exactly the mics you have soldered: PASS.");
    Serial.println("  A soldered mic that is NOT in the list has a bad joint (VDD, GND, SCK, WS, SD or L/R).");
  }
  Serial.println();
  Serial.println("---- 3. LIVE METER: tap or clap at each mic, its bar must jump ----");
}

// ================================================================ 3. LIVE METER
static void bar(char *out, double r) {           // 16 chars, 5 dB per char, starts at rms 100
  int n = 0;
  if (r > 100.0) n = (int)((20.0 * log10(r) - 40.0) / 5.0);
  if (n > 16) n = 16;
  for (int i = 0; i < 16; i++) out[i] = i < n ? '#' : '.';
  out[16] = 0;
}

static void meter_chunk() {
  if (!read_chunk()) {
    if (!master_ok) { Serial.println("I2S0 stopped delivering data. Send 'r' to restart."); delay(1000); }
    return;
  }
  for (int s = 0; s < 3; s++) {
    if (s == 2 && !slave_ok) continue;
    int64_t sum = 0, sumsq = 0;
    for (int i = 0; i < CHUNK; i++) {
      int32_t w = slot_word(s, i);
      if (w == 0) acc_zero[s]++;
      if (w == -1) acc_ones[s]++;
      int32_t v = w >> 8;
      sum += v; sumsq += (int64_t)v * v;
    }
    acc_n[s] += CHUNK;
    double m = (double)sum / CHUNK, var = (double)sumsq / CHUNK - m * m;
    double r = var > 0 ? sqrt(var) : 0;
    acc_rms[s] += r;
    if (r > max_rms[s]) max_rms[s] = r;
  }
  if (++acc_chunks < PRINT_EVERY) return;

  if (lines_printed % 40 == 0)
    Serial.println("        (level = loudest moment in the last 1/4 s;  send 'r' to re-run the report)");
  lines_printed++;

  char line[240], b[17];
  int p = 0;
  bool any_live = false, all = true;
  for (int s = 0; s < 3; s++) {
    double mean = acc_rms[s] / acc_chunks;
    const char *what = NULL;
    if (s == 2 && !slave_ok)                       what = "no clock";
    else if (mean < RMS_TOO_QUIET)                 what = "empty";
    if (what) {
      p += snprintf(line + p, sizeof(line) - p, "%s %-34s", SNAME[s], what);
    } else {
      any_live = true;
      live_intervals[s]++;
      if (mean < floor_rms[s]) floor_rms[s] = mean;
      double fl = floor_rms[s] < 1.0 ? 1.0 : floor_rms[s];
      if ((floor_known[s] || live_intervals[s] >= 8) && max_rms[s] > TAP_RATIO * fl) heard[s] = true;
      if (!heard[s]) all = false;
      bar(b, max_rms[s]);
      p += snprintf(line + p, sizeof(line) - p, "%s [%s] %7.0f %-7s", SNAME[s], b, max_rms[s],
                    heard[s] ? "heard" : "tap me");
    }
    if (s < 2) p += snprintf(line + p, sizeof(line) - p, " | ");
  }
  Serial.println(line);
  if (any_live && all && !all_heard_printed) {
    all_heard_printed = true;
    Serial.println(">>> TAP TEST PASSED: every working mic has picked up sound. <<<");
  }
  for (int s = 0; s < NSLOT; s++) { acc_rms[s] = max_rms[s] = 0; acc_zero[s] = acc_ones[s] = acc_n[s] = 0; }
  acc_chunks = 0;
}

// ================================================================ Arduino
void setup() {
  Serial.begin(BAUD);
  delay(300);
  Serial.println();
  Serial.println("==================== WEEK 9 PCB SOLDER TEST ====================");
  Serial.println("If you can read this, the ESP32 has power, boots and its USB link works.");
  for (int s = 0; s < NSLOT; s++) { floor_rms[s] = 1e12; state[s] = S_NODATA; }

  pin_test();
  i2s_begin();
  mic_test();
  summary();
}

void loop() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'r' || c == 'R') { Serial.println("restarting..."); Serial.flush(); esp_restart(); }
  }
  meter_chunk();
}
