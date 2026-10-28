/*
 * USB-streaming node (ESP32 + 3x INMP441). NO Wi-Fi. The SAME sketch goes on every board.
 * Wiring is the one from node.cpp (jumpers 14->26 and 25->27 on every node):
 *   Mic1 + Mic2 : I2S0 master  SCK=14 WS=25 SD=32   (Mic1 L/R=GND -> right, Mic2 L/R=3V3 -> left)
 *   Mic3        : I2S1 slave   SCK=26 WS=27 SD=33   (L/R=GND -> right)
 *
 * The board streams audio continuously from power-up. No 'R' command, no host handshake, so a host
 * that restarts, a cable that is re-plugged or a relay that reconnects never needs the EN button.
 *
 * Frame (board -> laptop), little endian, one per 256-sample chunk:
 *   DE AD BE EF | u16 sample_rate | u32 seq | 256*3 int16 (Mic1, Mic2, Mic3) | u16 crc
 *   crc = CRC-16/XMODEM (poly 0x1021, init 0) over sample_rate + seq + samples
 * seq counts every chunk read from the mics, so a dropped chunk shows up as a gap.
 *
 * LINK BUDGET (frame = 1548 bytes):
 *   12 kHz : 46.9 frames/s = 72.6 kB/s  -> 79 % of 921600 baud   <- default, works on every USB-UART
 *   16 kHz : 62.5 frames/s = 96.8 kB/s  -> 48 % of 2000000 baud  (needs CP2102N or CH340; 97 % of 1 Mbaud is too tight)
 * To switch: change SAMPLE_RATE and BAUD below, then use the same numbers in relay.py (--fs / --baud)
 * and in track.py (FS).
 *
 * Self-recovery: if the I2S mics stop delivering audio for ~3 s the board restarts itself.
 * Board package: ESP32 Arduino core 2.0.x (legacy driver/i2s.h).
 */
#include <driver/i2s.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/message_buffer.h>
#include <string.h>

// ============================== SETTINGS ===================================
#define SAMPLE_RATE 12000
#define BAUD        921600
#define GAIN_SHIFT  14          // 16 = plain top bits; 14 = +12 dB (saturating), better for speech
// ===========================================================================

#define MA_SCK 14
#define MA_WS  25
#define MA_SD  32
#define SL_SCK 26
#define SL_WS  27
#define SL_SD  33

#define CHUNK       256
#define CHUNK_BYTES (CHUNK * 3 * 2)
#define FRAME_BYTES (4 + 2 + 4 + CHUNK_BYTES + 2)

struct Msg { uint32_t seq; int16_t d[CHUNK * 3]; };

static int32_t raw0[CHUNK * 2];
static int32_t raw1[CHUNK * 2];
static Msg     rmsg;
static uint8_t frame[FRAME_BYTES];
static MessageBufferHandle_t mbuf;

static inline int16_t cvt(int32_t v) {
  int32_t s = v >> GAIN_SHIFT;
  if (s > 32767)  s = 32767;
  if (s < -32768) s = -32768;
  return (int16_t)s;
}

static uint16_t crc16(const uint8_t *p, size_t n) {      // CRC-16/XMODEM
  uint16_t crc = 0;
  while (n--) {
    crc ^= (uint16_t)(*p++) << 8;
    for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

// Reads both I2S ports in lock-step forever, independent of how fast the USB link drains.
static void reader_task(void *) {
  uint32_t seq = 0;
  int fails = 0;
  size_t b0, b1;
  for (;;) {
    b0 = b1 = 0;
    i2s_read(I2S_NUM_0, raw0, sizeof(raw0), &b0, pdMS_TO_TICKS(500));
    i2s_read(I2S_NUM_1, raw1, sizeof(raw1), &b1, pdMS_TO_TICKS(500));
    if (b0 != sizeof(raw0) || b1 != sizeof(raw1)) {
      if (++fails > 6) ESP.restart();                    // mics silent for ~3 s -> reboot, no EN button
      continue;
    }
    fails = 0;
    for (int i = 0; i < CHUNK; i++) {
      rmsg.d[3 * i]     = cvt(raw0[2 * i + 1]);          // Mic1
      rmsg.d[3 * i + 1] = cvt(raw0[2 * i]);              // Mic2
      rmsg.d[3 * i + 2] = cvt(raw1[2 * i + 1]);          // Mic3
    }
    rmsg.seq = seq++;
    xMessageBufferSend(mbuf, &rmsg, sizeof(rmsg), 0);    // buffer full -> chunk dropped, seq gap shows it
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

static void start_i2s() {
  i2s_config_t sc = make_cfg(false), mc = make_cfg(true);
  i2s_pin_config_t sp = {}, mp = {};
  sp.mck_io_num = I2S_PIN_NO_CHANGE; sp.bck_io_num = SL_SCK; sp.ws_io_num = SL_WS;
  sp.data_out_num = I2S_PIN_NO_CHANGE; sp.data_in_num = SL_SD;
  mp.mck_io_num = I2S_PIN_NO_CHANGE; mp.bck_io_num = MA_SCK; mp.ws_io_num = MA_WS;
  mp.data_out_num = I2S_PIN_NO_CHANGE; mp.data_in_num = MA_SD;
  i2s_driver_install(I2S_NUM_1, &sc, 0, NULL);           // slave first
  i2s_set_pin(I2S_NUM_1, &sp);
  i2s_driver_install(I2S_NUM_0, &mc, 0, NULL);           // master second
  i2s_set_pin(I2S_NUM_0, &mp);
}

void setup() {
  Serial.begin(BAUD);
  mbuf = xMessageBufferCreate(60000);                    // ~38 chunks of slack (0.8 s at 12 kHz)
  start_i2s();
  xTaskCreatePinnedToCore(reader_task, "i2s_rd", 4096, NULL, 5, NULL, 0);
}

void loop() {
  static int idle = 0;
  Msg m;
  size_t n = xMessageBufferReceive(mbuf, &m, sizeof(m), pdMS_TO_TICKS(500));
  if (n != sizeof(m)) {
    if (++idle > 6) ESP.restart();                       // reader task died -> reboot
    return;
  }
  idle = 0;

  static const uint8_t magic[4] = {0xDE, 0xAD, 0xBE, 0xEF};
  memcpy(frame, magic, 4);
  frame[4] = (uint8_t)(SAMPLE_RATE & 0xFF);
  frame[5] = (uint8_t)(SAMPLE_RATE >> 8);
  memcpy(frame + 6, &m.seq, 4);
  memcpy(frame + 10, m.d, CHUNK_BYTES);
  uint16_t crc = crc16(frame + 4, 2 + 4 + CHUNK_BYTES);
  frame[10 + CHUNK_BYTES] = (uint8_t)(crc & 0xFF);
  frame[11 + CHUNK_BYTES] = (uint8_t)(crc >> 8);
  Serial.write(frame, FRAME_BYTES);                      // blocks while the link drains; reader keeps running
}
