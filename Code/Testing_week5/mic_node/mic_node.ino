/*
 * 3-mic TDOA node (ESP32, INMP441 x3). SAME sketch for both nodes, pins unchanged.
 *
 *   Mic1 + Mic2 : I2S0 (master), SCK=14  WS=25  SD=32
 *   Mic3        : I2S1 (slave),  SCK=26  WS=27  SD=33
 *
 * Both I2S ports run from ONE clock, so Mic3 is sample-locked to Mic1/Mic2.
 *   NODE_HAS_JUMPER 1 : node with wires 14->26 and 25->27 (first node)
 *   NODE_HAS_JUMPER 0 : node without those wires (second node). The ESP32 routes the
 *                       I2S0 clock internally and also drives pins 26/27, so
 *                       Mic3's clock lines get the same clock. No rewiring.
 *
 * Serial protocol (host -> node):  'R' = record RECORD_SECONDS and stream
 *                                  'L' = print current mic levels (debug)
 * Stream (node -> host), little endian:
 *   DE AD BE EF | u32 num_samples | u16 sample_rate | u8 channels(=3)
 *   num_samples * 3 * int16   (interleaved Mic1,Mic2,Mic3)
 *   CA FE BA BE | u32 lost_chunks  (0 = perfect)
 */
#include <driver/i2s.h>
#include <driver/gpio.h>
#include <soc/gpio_sig_map.h>
#include <esp_rom_gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/message_buffer.h>
#include <math.h>
#include <string.h>

// ======================= PER-NODE SETTING =======================
#define NODE_HAS_JUMPER 1     // 1 = first node (jumpers present), 0 = second node
// ================================================================

#define BAUD           1000000 // needs a USB-UART that supports it; else 921600 + SAMPLE_RATE 12000
#define SAMPLE_RATE    16000
#define RECORD_SECONDS 5
#define GAIN_SHIFT     14      // 16 = plain top-16-bits; 14 = +12 dB (saturating)

// Pins (unchanged)
#define MA_SCK 14
#define MA_WS  25
#define MA_SD  32
#define SL_SCK 26
#define SL_WS  27
#define SL_SD  33

#define CHUNK          256
#define RECORD_CHUNKS  ((SAMPLE_RATE * RECORD_SECONDS) / CHUNK)
#define RECORD_SAMPLES (RECORD_CHUNKS * CHUNK)
#define CHUNK_BYTES    (CHUNK * 3 * 2)

static int32_t raw0[CHUNK * 2];
static int32_t raw1[CHUNK * 2];
static int16_t rd_buf[CHUNK * 3];
static int16_t tx_buf[CHUNK * 3];

static MessageBufferHandle_t mbuf;
static volatile bool     recording = false;
static volatile uint32_t produced  = 0;
static volatile uint32_t dropped   = 0;
static volatile float    lvl[3]    = {0, 0, 0};

static inline int16_t cvt(int32_t v) {
  int32_t s = v >> GAIN_SHIFT;
  if (s > 32767)  s = 32767;
  if (s < -32768) s = -32768;
  return (int16_t)s;
}

// Reads both ports in lock-step, forever. Never idle, so the two DMA queues
// can never drift apart by a whole buffer.
static void reader_task(void *) {
  size_t b0, b1;
  for (;;) {
    b0 = b1 = 0;
    i2s_read(I2S_NUM_0, raw0, sizeof(raw0), &b0, pdMS_TO_TICKS(500));
    i2s_read(I2S_NUM_1, raw1, sizeof(raw1), &b1, pdMS_TO_TICKS(500));
    if (b0 != sizeof(raw0) || b1 != sizeof(raw1)) continue;

    float s[3] = {0, 0, 0}, q[3] = {0, 0, 0};
    for (int i = 0; i < CHUNK; i++) {
      int16_t a = cvt(raw0[2 * i + 1]);   // Mic1
      int16_t b = cvt(raw0[2 * i]);       // Mic2
      int16_t c = cvt(raw1[2 * i + 1]);   // Mic3
      rd_buf[3 * i] = a; rd_buf[3 * i + 1] = b; rd_buf[3 * i + 2] = c;
      s[0] += a; q[0] += (float)a * a;
      s[1] += b; q[1] += (float)b * b;
      s[2] += c; q[2] += (float)c * c;
    }
    for (int k = 0; k < 3; k++) {
      float m = s[k] / CHUNK, v = q[k] / CHUNK - m * m;
      lvl[k] = v > 0 ? sqrtf(v) : 0;
    }

    if (recording && produced < RECORD_CHUNKS) {
      if (xMessageBufferSend(mbuf, rd_buf, CHUNK_BYTES, 0) == CHUNK_BYTES) produced++;
      else dropped++;                     // host too slow: chunk lost (all 3 mics together)
    }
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

void setup() {
  Serial.begin(BAUD);
  mbuf = xMessageBufferCreate(30000);     // ~19 chunks of slack (~300 ms at 16 kHz)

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

  xTaskCreatePinnedToCore(reader_task, "i2s_rd", 4096, NULL, 5, NULL, 0);
  Serial.println("READY");
}

static void record_and_send() {
  recording = false;
  delay(20);
  xMessageBufferReset(mbuf);
  produced = 0;
  dropped = 0;

  const uint8_t magic[] = {0xDE, 0xAD, 0xBE, 0xEF};
  uint32_t num_samples = RECORD_SAMPLES;
  uint16_t sr = SAMPLE_RATE;
  uint8_t  ch = 3;
  recording = true;
  Serial.write(magic, 4);
  Serial.write((uint8_t *)&num_samples, 4);
  Serial.write((uint8_t *)&sr, 2);
  Serial.write(&ch, 1);

  uint32_t lost = 0;
  for (int c = 0; c < RECORD_CHUNKS; c++) {
    size_t n = xMessageBufferReceive(mbuf, tx_buf, CHUNK_BYTES, pdMS_TO_TICKS(1000));
    if (n != CHUNK_BYTES) { memset(tx_buf, 0, CHUNK_BYTES); lost++; }
    Serial.write((uint8_t *)tx_buf, CHUNK_BYTES);
  }
  recording = false;

  const uint8_t endm[] = {0xCA, 0xFE, 0xBA, 0xBE};
  uint32_t total_lost = lost + dropped;
  Serial.write(endm, 4);
  Serial.write((uint8_t *)&total_lost, 4);
  Serial.flush();
}

void loop() {
  if (!Serial.available()) { delay(1); return; }
  char cmd = Serial.read();
  if (cmd == 'R') {
    record_and_send();
  } else if (cmd == 'L') {
    float a = lvl[0], b = lvl[1], c = lvl[2];
    Serial.printf("LEVELS rms: Mic1=%.0f Mic2=%.0f Mic3=%.0f\n", a, b, c);
  }
}
