/*
 * Continuous-streaming node (ESP32 + 3x INMP441) for moving-source tracking.
 * Same sketch on every node: change NODE_ID only. Wiring unchanged (jumpers 14->26, 25->27).
 *
 * Host broadcasts UDP "TRACK" once a second. A node that is not connected takes the host IP from
 * that packet, opens TCP to host:TCP_PORT and then streams forever (until the link drops).
 *
 * Packet (node -> host), little endian, one per 256-sample chunk (16 ms):
 *   DE AD BE EF | u8 node_id | u32 seq | 256*3 int16 (Mic1, Mic2, Mic3 interleaved)
 * seq counts every chunk read from the mics, so the host can see (and zero-fill) dropped chunks.
 *
 * Board package: ESP32 Arduino core 2.0.x (legacy driver/i2s.h).
 */
#include <WiFi.h>
#include <WiFiUdp.h>
#include <driver/i2s.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/message_buffer.h>
#include <string.h>
#include <atomic>

// ======================= EDIT PER NODE / PER NETWORK =======================
#define NODE_ID 1                       // 1 = A, 2 = B, 3 = C
const char *WIFI_SSID = "YOUR_SSID";    // 2.4 GHz network
const char *WIFI_PASS = "YOUR_PASSWORD";
// ===========================================================================

#define UDP_PORT 4210
#define TCP_PORT 5006
#define SAMPLE_RATE 16000
#define GAIN_SHIFT  14                  // 16 = plain top bits; 14 = +12 dB (saturating), better for voice

#define MA_SCK 14
#define MA_WS  25
#define MA_SD  32
#define SL_SCK 26
#define SL_WS  27
#define SL_SD  33

#define CHUNK       256
#define CHUNK_BYTES (CHUNK * 3 * 2)
#define PKT_BYTES   (4 + 1 + 4 + CHUNK_BYTES)

struct Msg { uint32_t seq; int16_t d[CHUNK * 3]; };

static int32_t raw0[CHUNK * 2];
static int32_t raw1[CHUNK * 2];
static Msg     rmsg;

static MessageBufferHandle_t mbuf;
static std::atomic<bool> streaming(false);  // written on core 0, read on core 1 — must be atomic
WiFiUDP udp;

static inline int16_t cvt(int32_t v) {
  int32_t s = v >> GAIN_SHIFT;
  if (s > 32767)  s = 32767;
  if (s < -32768) s = -32768;
  return (int16_t)s;
}

// Reads both I2S ports in lock-step forever (core 1), independent of Wi-Fi stalls (core 0).
static void reader_task(void *) {
  uint32_t seq = 0;
  size_t b0, b1;
  for (;;) {
    b0 = b1 = 0;
    i2s_read(I2S_NUM_0, raw0, sizeof(raw0), &b0, pdMS_TO_TICKS(500));
    i2s_read(I2S_NUM_1, raw1, sizeof(raw1), &b1, pdMS_TO_TICKS(500));
    if (b0 != sizeof(raw0) || b1 != sizeof(raw1)) continue;

    for (int i = 0; i < CHUNK; i++) {
      rmsg.d[3 * i]     = cvt(raw0[2 * i + 1]);   // Mic1
      rmsg.d[3 * i + 1] = cvt(raw0[2 * i]);       // Mic2
      rmsg.d[3 * i + 2] = cvt(raw1[2 * i + 1]);   // Mic3
    }
    rmsg.seq = seq++;
    if (streaming) xMessageBufferSend(mbuf, &rmsg, sizeof(rmsg), 0);  // full buffer -> chunk dropped, seq gap tells host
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
  i2s_driver_install(I2S_NUM_1, &sc, 0, NULL);     // slave first
  i2s_set_pin(I2S_NUM_1, &sp);
  i2s_driver_install(I2S_NUM_0, &mc, 0, NULL);     // master second
  i2s_set_pin(I2S_NUM_0, &mp);
}

static void connect_wifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Connecting to %s", WIFI_SSID);
  while (WiFi.status() != WL_CONNECTED) { delay(300); Serial.print("."); }
  Serial.printf("\nConnected. Node %d, IP %s\n", NODE_ID, WiFi.localIP().toString().c_str());
}

void setup() {
  Serial.begin(115200);
  mbuf = xMessageBufferCreate(60000);              // ~38 chunks (~0.6 s) of slack
  start_i2s();
  xTaskCreatePinnedToCore(reader_task, "i2s_rd", 4096, NULL, 5, NULL, 1);
  connect_wifi();
  udp.begin(UDP_PORT);
  Serial.println("READY: waiting for host 'TRACK' broadcast");
}

static void stream_to(IPAddress host) {
  WiFiClient c;
  c.setNoDelay(true);
  if (!c.connect(host, TCP_PORT, 3000)) {
    Serial.printf("TCP connect to %s:%d failed\n", host.toString().c_str(), TCP_PORT);
    return;
  }
  Serial.printf("Streaming to %s\n", host.toString().c_str());

  static uint8_t pkt[PKT_BYTES];
  static const uint8_t magic[4] = {0xDE, 0xAD, 0xBE, 0xEF};
  memcpy(pkt, magic, 4);
  pkt[4] = NODE_ID;

  xMessageBufferReset(mbuf);
  streaming = true;
  Msg m;
  while (c.connected()) {
    size_t n = xMessageBufferReceive(mbuf, &m, sizeof(m), pdMS_TO_TICKS(200));
    if (n != sizeof(m)) continue;
    memcpy(pkt + 5, &m.seq, 4);
    memcpy(pkt + 9, m.d, CHUNK_BYTES);
    if (c.write(pkt, PKT_BYTES) != PKT_BYTES) break;
  }
  streaming = false;
  c.stop();
  Serial.println("Stream ended; waiting for host again");
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) { WiFi.reconnect(); delay(1000); return; }
  if (udp.parsePacket() > 0) {
    char buf[16] = {0};
    udp.read(buf, sizeof(buf) - 1);
    if (strncmp(buf, "TRACK", 5) == 0) stream_to(udp.remoteIP());
    while (udp.parsePacket()) udp.flush();         // drop stale broadcasts queued meanwhile
  }
  delay(5);
}
