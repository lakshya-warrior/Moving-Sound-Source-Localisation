/*
 * 3-mic node over Wi-Fi (week 10 TEST VERSION).  Same mics, pins, I2S setup and frame format as
 * week 8/9 mic_node.ino; only the transport changes: frames go over UDP instead of USB serial, so
 * the board can run from a power bank and all processing happens on ONE laptop.
 *
 *   Mic1 + Mic2 : I2S0 (master), SCK=14  WS=25  SD=32   (Mic1 = right slot, Mic2 = left slot)
 *   Mic3        : I2S1 (slave),  SCK=26  WS=27  SD=33   (right slot)
 *
 * SET UP: edit wifi_config.h (Wi-Fi name, password, and NODE_NAME "A" / "B" / "C" per board).
 *
 * HOW THE LAPTOP FINDS THE BOARD (no IP addresses to type):
 *   the laptop sends "HELLO A" to UDP port 6100 (broadcast, once a second).  Board A answers by
 *   streaming frames back to the address the HELLO came from.  The laptop keeps saying HELLO;
 *   if it stops for 5 s the board stops streaming.  Single-byte commands ('L' 'I' 'P' 'X' 'S')
 *   can be sent to the same port.
 *
 * TIME: each frame carries its chunk number (seq).  The laptop knows the sample rate, so the
 *   capture time of every sample = laptop arrival time - (smallest network delay seen), which is
 *   estimated continuously (protocol.SampleClock).  All three boards are mapped onto the SAME
 *   laptop clock, so no clock sync between laptops is needed any more.
 *
 * Wi-Fi budget (v2): samples go out as 8-bit G.711 mu-law (same bearing accuracy as 16-bit in our
 *   simulator check), 384 samples per frame = 1178 bytes = ONE packet, 31 packets/s per board,
 *   36 kB/s.  v1 (16-bit, 128 samples, 94 packets/s) overloaded a phone hotspot with 3 boards:
 *   on Wi-Fi the cost is mostly per PACKET, so v2 sends 3x fewer packets and half the bytes.
 *
 * Board package: ESP32 Arduino core 2.0.x (legacy driver/i2s.h), as in earlier weeks.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_wifi.h>
#include <driver/i2s.h>
#include <driver/gpio.h>
#include <soc/gpio_sig_map.h>
#include <esp_rom_gpio.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <math.h>
#include <string.h>
#include "wifi_config.h"

// ======================= PER-NODE SETTING =======================
#define NODE_HAS_JUMPER 1     // 1 = node with jumpers 14->26, 25->27; 0 = node without
// ================================================================

#define SAMPLE_RATE 12000
#define GAIN_SHIFT  14
#define CHUNK       384       // must equal CHUNK in config.py (one frame = one Wi-Fi packet)
#define QUEUE_CHUNKS 24       // 24 x 32 ms = 0.77 s of slack for Wi-Fi hiccups (28 KB: chunks are
                              // stored already mu-law encoded, 1 byte per sample)
#define DMA_BUF_LEN  128      // I2S DMA buffers stay small and independent of CHUNK: 12 x 128 frames
#define DMA_BUF_COUNT 12      // = 12 KB per port.  (v2 first used 16 x 384 = 48 KB per port, which
                              // with Wi-Fi running left no DMA memory: "Error malloc dma buffer")
#define STALL_RESTART 6
#define LISTEN_PORT 6100      // config.WIFI_PORT
#define HELLO_TIMEOUT_MS 5000

#define MA_SCK 14
#define MA_WS  25
#define MA_SD  32
#define SL_SCK 26
#define SL_WS  27
#define SL_SD  33

#define CH          3
#define PAYLOAD     (CHUNK * CH)          // 1 byte per sample (mu-law)
#define HDR_BYTES   24
#define FRAME_BYTES (HDR_BYTES + PAYLOAD + 2)
#define PROTO_VER   3                     // 3 = mu-law payload (protocol.VERSION_MULAW)

#define F_I2S_ERR 1
#define F_DROPPED 2
#define F_CLIP    4
#define F_PATTERN 8

struct Chunk {
  uint32_t seq;
  uint32_t t_us;
  uint16_t flags;
  uint8_t  d[CHUNK * CH];              // mu-law
};

static int32_t raw0[CHUNK * 2];
static int32_t raw1[CHUNK * 2];
static Chunk   rchunk;
static Chunk   tchunk;
static uint8_t frame[FRAME_BYTES];
static uint16_t crc_tab[256];

static QueueHandle_t q;
static volatile bool     streaming = false;
static volatile bool     pattern   = false;
static volatile uint32_t dropped   = 0;
static volatile uint32_t i2s_errs  = 0;
static volatile float    lvl[3]    = {0, 0, 0};
static volatile float    peak[3]   = {0, 0, 0};

static WiFiUDP udp;
static IPAddress host;
static uint16_t hostPort = 0;
static uint32_t lastHello = 0;
static uint32_t sendFails = 0;
static bool announced = false;          // "#READY" goes out once per boot, on the first HELLO
static uint32_t lastWifiTry = 0;

// G.711 mu-law: 16-bit sample -> 8 bits (protocol.mulaw_encode does the same in Python)
static inline uint8_t mulaw(int16_t s) {
  int32_t x = s;
  uint8_t sign = 0;
  if (x < 0) { x = -x; sign = 0x80; }
  if (x > 32635) x = 32635;
  x += 0x84;
  int exp = 7;
  for (int32_t mask = 0x4000; (x & mask) == 0 && exp > 0; mask >>= 1) exp--;
  uint8_t mant = (uint8_t)((x >> (exp + 3)) & 0x0F);
  return (uint8_t)~(sign | (exp << 4) | mant);
}

// stop with a clear message instead of a reboot loop
static void halt(const char *msg) {
  for (;;) { Serial.println(msg); delay(2000); }
}

static inline int16_t cvt(int32_t v, bool *clip) {
  int32_t s = v >> GAIN_SHIFT;
  if (s > 32767)  { s = 32767;  *clip = true; }
  if (s < -32768) { s = -32768; *clip = true; }
  return (int16_t)s;
}

static void crc_init() {
  for (int i = 0; i < 256; i++) {
    uint16_t c = (uint16_t)(i << 8);
    for (int b = 0; b < 8; b++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
    crc_tab[i] = c;
  }
}

static uint16_t crc16(const uint8_t *p, size_t n) {
  uint16_t c = 0;
  while (n--) c = (uint16_t)((c << 8) ^ crc_tab[((c >> 8) ^ *p++) & 0xFF]);
  return c;
}

// text to the laptop (one datagram per line) and to the USB serial monitor for debugging
static void say(const char *line) {
  Serial.println(line);
  if (hostPort) {
    udp.beginPacket(host, hostPort);
    udp.write((const uint8_t *)line, strlen(line));
    udp.write((const uint8_t *)"\n", 1);
    udp.endPacket();
  }
}

static void reader_task(void *) {
  uint32_t seq = 0;
  int fails = 0;
  bool err_pending = false, drop_pending = false;
  size_t b0, b1;
  for (;;) {
    b0 = b1 = 0;
    i2s_read(I2S_NUM_0, raw0, sizeof(raw0), &b0, pdMS_TO_TICKS(500));
    i2s_read(I2S_NUM_1, raw1, sizeof(raw1), &b1, pdMS_TO_TICKS(500));
    if (b0 != sizeof(raw0) || b1 != sizeof(raw1)) {
      i2s_errs++;
      err_pending = true;
      seq++;
      if (++fails >= STALL_RESTART) esp_restart();
      continue;
    }
    fails = 0;
    bool clip = false;
    float s[3] = {0, 0, 0}, sq[3] = {0, 0, 0}, pk[3] = {0, 0, 0};
    for (int i = 0; i < CHUNK; i++) {
      int16_t a, b, c;
      if (pattern) {
        uint32_t k = seq * CHUNK + i;
        a = (int16_t)(k & 0x7FFF); b = (int16_t)((k * 3) & 0x7FFF); c = (int16_t)(-(int32_t)(k & 0x3FFF));
      } else {
        a = cvt(raw0[2 * i + 1], &clip);   // Mic1
        b = cvt(raw0[2 * i],     &clip);   // Mic2
        c = cvt(raw1[2 * i + 1], &clip);   // Mic3
      }
      rchunk.d[3 * i] = mulaw(a); rchunk.d[3 * i + 1] = mulaw(b); rchunk.d[3 * i + 2] = mulaw(c);
      s[0] += a; sq[0] += (float)a * a; pk[0] = fmaxf(pk[0], fabsf((float)a));
      s[1] += b; sq[1] += (float)b * b; pk[1] = fmaxf(pk[1], fabsf((float)b));
      s[2] += c; sq[2] += (float)c * c; pk[2] = fmaxf(pk[2], fabsf((float)c));
    }
    for (int k = 0; k < 3; k++) {
      float m = s[k] / CHUNK, v = sq[k] / CHUNK - m * m;
      lvl[k] = v > 0 ? sqrtf(v) : 0;
      peak[k] = pk[k];
    }
    if (streaming) {
      rchunk.seq = seq;
      rchunk.t_us = (uint32_t)esp_timer_get_time();
      rchunk.flags = (clip ? F_CLIP : 0) | (pattern ? F_PATTERN : 0) |
                     (err_pending ? F_I2S_ERR : 0) | (drop_pending ? F_DROPPED : 0);
      if (xQueueSend(q, &rchunk, 0) == pdTRUE) {
        err_pending = drop_pending = false;
      } else {
        dropped++;
        drop_pending = true;
      }
    }
    seq++;
  }
}

static i2s_config_t make_cfg(bool master) {
  i2s_config_t c = {};
  c.mode = (i2s_mode_t)((master ? I2S_MODE_MASTER : I2S_MODE_SLAVE) | I2S_MODE_RX);
  c.sample_rate = SAMPLE_RATE;
  c.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  c.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  c.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  c.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  c.dma_buf_count = DMA_BUF_COUNT;
  c.dma_buf_len = DMA_BUF_LEN;
  return c;
}

static void print_info() {
  char b[220];
  snprintf(b, sizeof(b), "#INFO proto=%d fs=%d chunk=%d ch=%d jumper=%d gain_shift=%d frame=%d i2s_sync=1 "
           "link=wifi node=%s rssi=%d streaming=%d dropped=%u i2s_err=%u send_fail=%u",
           PROTO_VER, SAMPLE_RATE, CHUNK, CH, NODE_HAS_JUMPER, GAIN_SHIFT, FRAME_BYTES, NODE_NAME,
           (int)WiFi.RSSI(), streaming ? 1 : 0, (unsigned)dropped, (unsigned)i2s_errs, (unsigned)sendFails);
  say(b);
}

static void wifi_connect() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                       // power save adds 100+ ms latency and packet loss
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("node %s: connecting to Wi-Fi \"%s\"", NODE_NAME, WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) { delay(250); Serial.print("."); }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    esp_wifi_set_ps(WIFI_PS_NONE);
    Serial.printf("connected, IP %s, signal %d dBm\n", WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
  } else {
    Serial.println("Wi-Fi NOT connected yet (wrong name/password, or too far); retrying in the background");
  }
  lastWifiTry = millis();
}

void setup() {
  Serial.begin(115200);
  crc_init();
  q = xQueueCreate(QUEUE_CHUNKS, sizeof(Chunk));
  if (q == NULL) halt("#ERROR not enough memory for the chunk queue (lower QUEUE_CHUNKS)");

  i2s_config_t sc = make_cfg(false);
  i2s_config_t mc = make_cfg(true);
  i2s_pin_config_t sp = {};
  sp.mck_io_num = I2S_PIN_NO_CHANGE; sp.bck_io_num = SL_SCK; sp.ws_io_num = SL_WS;
  sp.data_out_num = I2S_PIN_NO_CHANGE; sp.data_in_num = SL_SD;
  i2s_pin_config_t mp = {};
  mp.mck_io_num = I2S_PIN_NO_CHANGE; mp.bck_io_num = MA_SCK; mp.ws_io_num = MA_WS;
  mp.data_out_num = I2S_PIN_NO_CHANGE; mp.data_in_num = MA_SD;

  // I2S first, Wi-Fi after: the DMA buffers need internal DMA-capable RAM, which Wi-Fi also uses
  if (i2s_driver_install(I2S_NUM_1, &sc, 0, NULL) != ESP_OK) halt("#ERROR I2S1 (Mic3) driver install failed: out of DMA memory");
  i2s_set_pin(I2S_NUM_1, &sp);
#if !NODE_HAS_JUMPER
  esp_rom_gpio_pad_select_gpio(SL_SCK);
  esp_rom_gpio_pad_select_gpio(SL_WS);
  gpio_set_direction((gpio_num_t)SL_SCK, GPIO_MODE_INPUT_OUTPUT);
  gpio_set_direction((gpio_num_t)SL_WS,  GPIO_MODE_INPUT_OUTPUT);
  esp_rom_gpio_connect_out_signal(SL_SCK, I2S0I_BCK_OUT_IDX, false, false);
  esp_rom_gpio_connect_out_signal(SL_WS,  I2S0I_WS_OUT_IDX,  false, false);
  esp_rom_gpio_connect_in_signal(SL_SCK, I2S1I_BCK_IN_IDX, false);
  esp_rom_gpio_connect_in_signal(SL_WS,  I2S1I_WS_IN_IDX,  false);
#endif
  if (i2s_driver_install(I2S_NUM_0, &mc, 0, NULL) != ESP_OK) halt("#ERROR I2S0 (Mic1/Mic2) driver install failed: out of DMA memory");
  i2s_set_pin(I2S_NUM_0, &mp);
  // same-frame start (week 8): slave armed with no clock running, master started last
  i2s_stop(I2S_NUM_0);
  i2s_stop(I2S_NUM_1);
  delay(5);
  i2s_start(I2S_NUM_1);
  i2s_start(I2S_NUM_0);

  // core 1: the Wi-Fi stack lives on core 0; the reader blocks in i2s_read most of the time, so
  // loop() (also core 1, lower priority) still gets to send
  xTaskCreatePinnedToCore(reader_task, "i2s_rd", 4096, NULL, 10, NULL, 1);
  wifi_connect();
  udp.begin(LISTEN_PORT);
  Serial.printf("free heap after start-up: %u bytes\n", (unsigned)ESP.getFreeHeap());
  Serial.println("#READY (waiting for HELLO from the laptop)");
}

static void send_chunk(const Chunk &c) {
  uint8_t *p = frame;
  p[0] = 0xDE; p[1] = 0xAD; p[2] = 0xBE; p[3] = 0xEF;
  p[4] = PROTO_VER;
  p[5] = CH;
  uint16_t n = CHUNK, fs = SAMPLE_RATE, fl = c.flags;
  uint32_t drop = dropped;
  memcpy(p + 6, &n, 2);
  memcpy(p + 8, &fs, 2);
  memcpy(p + 10, &fl, 2);
  memcpy(p + 12, &c.seq, 4);
  memcpy(p + 16, &drop, 4);
  memcpy(p + 20, &c.t_us, 4);
  memcpy(p + HDR_BYTES, c.d, PAYLOAD);
  uint16_t crc = crc16(p + 4, HDR_BYTES - 4 + PAYLOAD);
  memcpy(p + HDR_BYTES + PAYLOAD, &crc, 2);
  udp.beginPacket(host, hostPort);
  udp.write(frame, FRAME_BYTES);
  if (!udp.endPacket()) sendFails++;          // Wi-Fi buffers full: the laptop sees a seq gap
}

static void handle_cmd(int cmd) {
  switch (cmd) {
    case 'S': xQueueReset(q); streaming = true; break;
    case 'X': streaming = false; xQueueReset(q); say("#STOPPED"); break;
    case 'L': {
      char b[120];
      snprintf(b, sizeof(b), "#LEVELS rms: Mic1=%.0f Mic2=%.0f Mic3=%.0f peak: %.0f %.0f %.0f",
               (float)lvl[0], (float)lvl[1], (float)lvl[2], (float)peak[0], (float)peak[1], (float)peak[2]);
      say(b);
      break;
    }
    case 'I': print_info(); break;
    case 'P': pattern = !pattern; say(pattern ? "#PATTERN 1" : "#PATTERN 0"); break;
    default: break;
  }
}

static void poll_udp() {
  static char buf[64];
  int n;
  while ((n = udp.parsePacket()) > 0) {
    int len = udp.read((uint8_t *)buf, sizeof(buf) - 1);
    if (len <= 0) continue;
    buf[len] = 0;
    if (len >= 6 && strncmp(buf, "HELLO ", 6) == 0) {
      if (strcmp(buf + 6, NODE_NAME) != 0) continue;           // HELLO for another node
      host = udp.remoteIP();
      hostPort = udp.remotePort();
      lastHello = millis();
      if (!announced) { announced = true; say("#READY"); print_info(); }
      if (!streaming) { xQueueReset(q); streaming = true; }
    } else if (hostPort && udp.remoteIP() == host) {
      for (int i = 0; i < len; i++) handle_cmd(buf[i]);
    }
  }
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    streaming = false;
    if (millis() - lastWifiTry > 5000) { lastWifiTry = millis(); WiFi.reconnect(); Serial.println("Wi-Fi lost, reconnecting"); }
    delay(20);
    return;
  }
  poll_udp();
  if (streaming && millis() - lastHello > HELLO_TIMEOUT_MS) {   // laptop gone: stop sending
    streaming = false;
    Serial.println("no HELLO for 5 s: streaming stopped");
  }
  if (streaming) {
    for (int k = 0; k < 6; k++) {
      if (xQueueReceive(q, &tchunk, k == 0 ? pdMS_TO_TICKS(5) : 0) != pdTRUE) break;
      send_chunk(tchunk);
    }
  } else {
    delay(5);
  }
}
