/*
 * 3-mic node (ESP32 + 3x INMP441), CONTINUOUS STREAMING version (protocol v2).
 * SAME sketch on every node; only NODE_HAS_JUMPER differs.  Pins unchanged from week 5:
 *
 *   Mic1 + Mic2 : I2S0 (master), SCK=14  WS=25  SD=32   (Mic1 = right slot, Mic2 = left slot)
 *   Mic3        : I2S1 (slave),  SCK=26  WS=27  SD=33   (right slot)
 *
 * Both I2S ports run from ONE clock, so Mic3 is sample-locked to Mic1/Mic2.
 *
 * WEEK 8 CHANGE - same-frame start (see setup(), step 3).  i2s_driver_install() starts a port
 * immediately, so in week 7 the master was already capturing while its clock pins were still being
 * routed to the slave; the slave began 0 or 1 frame later depending on timing, and the Mic3 delay
 * changed from boot to boot (calib.json: 0 on one boot, -1 on the next).  Now both ports are
 * stopped after the pins are set, the slave is armed first with no clock running, and the master
 * is started last, so both capture from the same first frame on every boot.  #INFO reports
 * i2s_sync=1 so the host knows.  RE-CALIBRATE ONCE after flashing this version.
 *   NODE_HAS_JUMPER 1 : node with wires 14->26 and 25->27
 *   NODE_HAS_JUMPER 0 : node without them; the I2S0 clock is routed to pins 26/27 internally.
 *
 * ARCHITECTURE
 *   reader_task (core 0, high priority) reads both I2S ports in lock-step FOREVER, converts to
 *   int16, and pushes each 256-sample chunk into a FreeRTOS queue (~0.5 s deep).  It never waits
 *   for the serial link: if the queue is full the chunk is DROPPED and counted, and its sequence
 *   number is still consumed, so the host sees exactly which samples are missing.
 *   loop() (core 1) is the ONLY code that writes to Serial: it frames queued chunks and handles
 *   commands, so text replies can never land inside a binary frame.
 *
 * HOST -> NODE commands (single bytes):
 *   'S' start streaming     'X' stop streaming     'L' print mic levels     'I' print config
 *   'P' toggle test-pattern mode (known ramp instead of audio, to verify the link end to end)
 *
 * NODE -> HOST frame, little endian (must match protocol.py):
 *   DE AD BE EF | u8 ver=2 | u8 ch=3 | u16 n=256 | u16 fs | u16 flags | u32 seq | u32 dropped_total
 *   | u32 t_us | n*3 int16 (Mic1,Mic2,Mic3 interleaved) | u16 CRC-16/XMODEM over ver..samples
 *   flags: 1 = I2S read error before this chunk, 2 = chunk(s) dropped before this one,
 *          4 = clipping in this chunk, 8 = test pattern
 *   Text lines start with '#'.
 *
 * LINK BUDGET (frame = 24 + 1536 + 2 = 1562 bytes, 10 bits per byte on the UART):
 *   12 kHz @ 1000000 baud : 46.9 frames/s = 73.2 kB/s = 73 % of 100 kB/s    <- default
 *   12 kHz @  921600 baud : 46.9 frames/s = 73.2 kB/s = 79 % of 92.2 kB/s   (any USB-UART)
 *   16 kHz @ 2000000 baud : 62.5 frames/s = 97.6 kB/s = 49 % of 200 kB/s    (CH340 / CP2102N only)
 *   16 kHz @ 1000000 baud : 98 % -> NOT usable for continuous streaming (compile error below)
 *   If you change SAMPLE_RATE or BAUD, change FS / BAUD in config.py to the same values.
 *
 * Board package: ESP32 Arduino core 2.0.x (legacy driver/i2s.h, as in week 5).
 */
#include <Arduino.h>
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

// ======================= PER-NODE SETTING =======================
#define NODE_HAS_JUMPER 1     // 1 = node with jumpers 14->26, 25->27; 0 = node without
// ================================================================

#define SAMPLE_RATE 12000
#define BAUD        1000000   // must equal BAUD in config.py (the boards in the lab run 1000000)
#define GAIN_SHIFT  14        // 16 = plain top-16-bits; 14 = +12 dB (saturating)
#define QUEUE_CHUNKS 24       // 24 x 21.3 ms = 0.5 s of slack for USB hiccups
#define STALL_RESTART 6       // consecutive failed I2S reads (500 ms each) before esp_restart()

// Pins (unchanged)
#define MA_SCK 14
#define MA_WS  25
#define MA_SD  32
#define SL_SCK 26
#define SL_WS  27
#define SL_SD  33

#define CHUNK       256
#define CH          3
#define PAYLOAD     (CHUNK * CH * 2)
#define HDR_BYTES   24
#define FRAME_BYTES (HDR_BYTES + PAYLOAD + 2)
#define PROTO_VER   2

#define F_I2S_ERR 1
#define F_DROPPED 2
#define F_CLIP    4
#define F_PATTERN 8

// Refuse configurations that cannot stream continuously (>= 85 % of the UART capacity).
#if ((SAMPLE_RATE / CHUNK + 1) * FRAME_BYTES * 10) > (BAUD / 100 * 85)
#error "SAMPLE_RATE too high for BAUD: lower SAMPLE_RATE or raise BAUD (see LINK BUDGET)"
#endif

struct Chunk {
  uint32_t seq;
  uint32_t t_us;
  uint16_t flags;
  int16_t  d[CHUNK * CH];
};

static int32_t raw0[CHUNK * 2];
static int32_t raw1[CHUNK * 2];
static Chunk   rchunk;                 // reader-side scratch
static Chunk   tchunk;                 // sender-side scratch
static uint8_t frame[FRAME_BYTES];
static uint16_t crc_tab[256];

static QueueHandle_t q;
static volatile bool     streaming = false;
static volatile bool     pattern   = false;
static volatile uint32_t dropped   = 0;   // chunks lost because the queue was full
static volatile uint32_t i2s_errs  = 0;
static volatile float    lvl[3]    = {0, 0, 0};
static volatile float    peak[3]   = {0, 0, 0};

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

static uint16_t crc16(const uint8_t *p, size_t n) {      // CRC-16/XMODEM, init 0
  uint16_t c = 0;
  while (n--) c = (uint16_t)((c << 8) ^ crc_tab[((c >> 8) ^ *p++) & 0xFF]);
  return c;
}

// Reads both ports in lock-step, forever. Never idle, so the two DMA queues can never drift
// apart by a whole buffer, whatever the serial link does.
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
      // Partial read: the sample timeline is broken. Count it, skip one sequence number so the
      // host treats it as a gap, and restart the board if the mics have stalled for good.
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
      if (pattern) {                       // known ramp, lets the host verify every byte
        uint32_t k = seq * CHUNK + i;
        a = (int16_t)(k & 0x7FFF); b = (int16_t)((k * 3) & 0x7FFF); c = (int16_t)(-(int32_t)(k & 0x3FFF));
      } else {
        a = cvt(raw0[2 * i + 1], &clip);   // Mic1
        b = cvt(raw0[2 * i],     &clip);   // Mic2
        c = cvt(raw1[2 * i + 1], &clip);   // Mic3
      }
      rchunk.d[3 * i] = a; rchunk.d[3 * i + 1] = b; rchunk.d[3 * i + 2] = c;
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
        dropped++;                         // host/link too slow: chunk lost (all 3 mics together)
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
  c.dma_buf_count = 16;
  c.dma_buf_len = CHUNK;
  return c;
}

static void print_info() {
  Serial.printf("#INFO proto=%d fs=%d baud=%d chunk=%d ch=%d jumper=%d gain_shift=%d frame=%d "
                "i2s_sync=1 streaming=%d dropped=%u i2s_err=%u\n",
                PROTO_VER, SAMPLE_RATE, BAUD, CHUNK, CH, NODE_HAS_JUMPER, GAIN_SHIFT, FRAME_BYTES,
                streaming ? 1 : 0, (unsigned)dropped, (unsigned)i2s_errs);
}

void setup() {
  Serial.setRxBufferSize(256);
  Serial.begin(BAUD);
  crc_init();
  q = xQueueCreate(QUEUE_CHUNKS, sizeof(Chunk));

  i2s_config_t sc = make_cfg(false);
  i2s_config_t mc = make_cfg(true);

  i2s_pin_config_t sp = {};
  sp.mck_io_num = I2S_PIN_NO_CHANGE; sp.bck_io_num = SL_SCK; sp.ws_io_num = SL_WS;
  sp.data_out_num = I2S_PIN_NO_CHANGE; sp.data_in_num = SL_SD;

  i2s_pin_config_t mp = {};
  mp.mck_io_num = I2S_PIN_NO_CHANGE; mp.bck_io_num = MA_SCK; mp.ws_io_num = MA_WS;
  mp.data_out_num = I2S_PIN_NO_CHANGE; mp.data_in_num = MA_SD;

  // 1) slave first, so it is waiting when the master starts clocking
  i2s_driver_install(I2S_NUM_1, &sc, 0, NULL);
  i2s_set_pin(I2S_NUM_1, &sp);

#if !NODE_HAS_JUMPER
  // No jumper: export the I2S0 master clock on the slave pins (26/27) internally.
  // Pins stay input too, so the slave reads the same clock back.
  esp_rom_gpio_pad_select_gpio(SL_SCK);
  esp_rom_gpio_pad_select_gpio(SL_WS);
  gpio_set_direction((gpio_num_t)SL_SCK, GPIO_MODE_INPUT_OUTPUT);
  gpio_set_direction((gpio_num_t)SL_WS,  GPIO_MODE_INPUT_OUTPUT);
  esp_rom_gpio_connect_out_signal(SL_SCK, I2S0I_BCK_OUT_IDX, false, false);
  esp_rom_gpio_connect_out_signal(SL_WS,  I2S0I_WS_OUT_IDX,  false, false);
  esp_rom_gpio_connect_in_signal(SL_SCK, I2S1I_BCK_IN_IDX, false);
  esp_rom_gpio_connect_in_signal(SL_WS,  I2S1I_WS_IN_IDX,  false);
#endif

  // 2) master second
  i2s_driver_install(I2S_NUM_0, &mc, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &mp);

  // 3) same-frame start.  Stopping the master stops BCK/WS; the slave is then armed while no
  //    clock is running and the master is started last, so the clock that starts the master's
  //    capture is the same clock edge that starts the slave's.  i2s_start() also resets the RX
  //    FIFO and the DMA chain of each port, so nothing captured before this point is kept.
  i2s_stop(I2S_NUM_0);
  i2s_stop(I2S_NUM_1);
  delay(5);
  i2s_start(I2S_NUM_1);
  i2s_start(I2S_NUM_0);

  xTaskCreatePinnedToCore(reader_task, "i2s_rd", 4096, NULL, 10, NULL, 0);
  Serial.println("#READY");
  print_info();
}

static void send_chunk(const Chunk &c) {
  uint8_t *p = frame;
  p[0] = 0xDE; p[1] = 0xAD; p[2] = 0xBE; p[3] = 0xEF;
  p[4] = PROTO_VER;
  p[5] = CH;
  uint16_t n = CHUNK, fs = SAMPLE_RATE, fl = c.flags;
  uint32_t drop = dropped;
  memcpy(p + 6, &n, 2);                    // ESP32 is little endian, as the protocol
  memcpy(p + 8, &fs, 2);
  memcpy(p + 10, &fl, 2);
  memcpy(p + 12, &c.seq, 4);
  memcpy(p + 16, &drop, 4);
  memcpy(p + 20, &c.t_us, 4);
  memcpy(p + HDR_BYTES, c.d, PAYLOAD);
  uint16_t crc = crc16(p + 4, HDR_BYTES - 4 + PAYLOAD);
  memcpy(p + HDR_BYTES + PAYLOAD, &crc, 2);
  Serial.write(frame, FRAME_BYTES);        // blocks only this loop, never the I2S reader
}

static void handle_cmd(int cmd) {
  switch (cmd) {
    case 'S':
      xQueueReset(q);
      streaming = true;
      break;
    case 'X':
      streaming = false;
      xQueueReset(q);
      Serial.println("#STOPPED");
      break;
    case 'L': {
      float a = lvl[0], b = lvl[1], c = lvl[2];
      Serial.printf("#LEVELS rms: Mic1=%.0f Mic2=%.0f Mic3=%.0f peak: %.0f %.0f %.0f\n",
                    a, b, c, (float)peak[0], (float)peak[1], (float)peak[2]);
      break;
    }
    case 'I':
      print_info();
      break;
    case 'P':
      pattern = !pattern;
      Serial.printf("#PATTERN %d\n", pattern ? 1 : 0);
      break;
    case 'R':
      Serial.println("#ERR 'R' (one-shot recording) is the week-5 protocol; use 'S' (stream)");
      break;
    default:
      break;                               // ignore noise / line endings
  }
}

void loop() {
  while (Serial.available()) handle_cmd(Serial.read());
  if (streaming) {
    // Drain several chunks per pass so command handling never limits throughput.
    for (int k = 0; k < 4; k++) {
      if (xQueueReceive(q, &tchunk, k == 0 ? pdMS_TO_TICKS(20) : 0) != pdTRUE) break;
      send_chunk(tchunk);
    }
  } else {
    delay(5);
  }
}
