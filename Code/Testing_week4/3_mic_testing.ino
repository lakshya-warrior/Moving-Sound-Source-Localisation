#include <driver/i2s.h>

// Mic 1 & Mic 2 on I2S0
#define I2S0_SCK 14
#define I2S0_WS  25
#define I2S0_SD  32

// Mic 3 on I2S1
#define I2S1_SCK 26
#define I2S1_WS  27
#define I2S1_SD  33

#define SAMPLE_RATE 16000
#define CHUNK_SIZE  256

// Record for 5 seconds: 312 chunks * 256 = 79872 samples (~4.992s)
#define RECORD_SECONDS 5
#define RECORD_CHUNKS  ((SAMPLE_RATE * RECORD_SECONDS) / CHUNK_SIZE)
#define RECORD_SAMPLES (RECORD_CHUNKS * CHUNK_SIZE)

int32_t i2s0_raw[CHUNK_SIZE * 2];
int32_t i2s1_raw[CHUNK_SIZE * 2];
int16_t chunk_buf[CHUNK_SIZE * 3]; // 1536 bytes chunk buffer

void setup() {
  Serial.begin(921600);
  delay(1000);
  Serial.println("--- 3-Mic Array Online ---");

  // I2S0 Config (Mic 1 & 2)
  i2s_config_t i2s0_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 16,
    .dma_buf_len = CHUNK_SIZE
  };
  i2s_pin_config_t i2s0_pins = {
    .mck_io_num = I2S_PIN_NO_CHANGE,   // Avoid conflict on GPIO 0
    .bck_io_num = I2S0_SCK,
    .ws_io_num = I2S0_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = I2S0_SD
  };

  // I2S1 Config (Mic 3)
  i2s_config_t i2s1_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 16,
    .dma_buf_len = CHUNK_SIZE
  };
  i2s_pin_config_t i2s1_pins = {
    .mck_io_num = I2S_PIN_NO_CHANGE,   // Avoid conflict on GPIO 0
    .bck_io_num = I2S1_SCK,
    .ws_io_num = I2S1_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = I2S1_SD
  };

  i2s_driver_install(I2S_NUM_0, &i2s0_config, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &i2s0_pins);

  i2s_driver_install(I2S_NUM_1, &i2s1_config, 0, NULL);
  i2s_set_pin(I2S_NUM_1, &i2s1_pins);

  Serial.println("Commands: 'R' = record 5s & send audio data");
}

void record_and_send() {
  // Flush any stale DMA data first
  size_t br;
  for (int f = 0; f < 4; f++) {
    i2s_read(I2S_NUM_0, (char*)i2s0_raw, sizeof(i2s0_raw), &br, portMAX_DELAY);
    i2s_read(I2S_NUM_1, (char*)i2s1_raw, sizeof(i2s1_raw), &br, portMAX_DELAY);
  }

  // Send binary header: magic + num_samples + sample_rate + num_channels
  const uint8_t magic[] = {0xDE, 0xAD, 0xBE, 0xEF};
  Serial.write(magic, 4);

  uint32_t num_samples = RECORD_SAMPLES;
  Serial.write((uint8_t*)&num_samples, 4);

  uint16_t sample_rate = SAMPLE_RATE;
  Serial.write((uint8_t*)&sample_rate, 2);

  uint8_t num_channels = 3;
  Serial.write(&num_channels, 1);

  // Stream chunks live over serial
  for (int c = 0; c < RECORD_CHUNKS; c++) {
    i2s_read(I2S_NUM_0, (char*)i2s0_raw, sizeof(i2s0_raw), &br, portMAX_DELAY);
    i2s_read(I2S_NUM_1, (char*)i2s1_raw, sizeof(i2s1_raw), &br, portMAX_DELAY);

    int idx = 0;
    for (int i = 0; i < CHUNK_SIZE; i++) {
      // INMP441: 24-bit audio left-aligned in 32-bit word -> shift >> 16 for int16 WAV
      chunk_buf[idx++] = (int16_t)(i2s0_raw[i * 2 + 1] >> 16); // Mic 1 (I2S0 Left)
      chunk_buf[idx++] = (int16_t)(i2s0_raw[i * 2]     >> 16); // Mic 2 (I2S0 Right)
      chunk_buf[idx++] = (int16_t)(i2s1_raw[i * 2 + 1] >> 16); // Mic 3 (I2S1 Left)
    }

    Serial.write((uint8_t*)chunk_buf, sizeof(chunk_buf));
  }
  Serial.flush();
}

void loop() {
  // Check for serial commands
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'R') {
      record_and_send();
      return;
    }
  }

  // Normal live monitor: read both buses and print energy levels
  size_t bytes_read0 = 0, bytes_read1 = 0;
  i2s_read(I2S_NUM_0, (char*)i2s0_raw, sizeof(i2s0_raw), &bytes_read0, portMAX_DELAY);
  i2s_read(I2S_NUM_1, (char*)i2s1_raw, sizeof(i2s1_raw), &bytes_read1, portMAX_DELAY);

  long long sum1 = 0, sum2 = 0, sum3 = 0;
  for (int i = 0; i < CHUNK_SIZE; i++) {
    sum1 += (i2s0_raw[i * 2 + 1] >> 8);
    sum2 += (i2s0_raw[i * 2]     >> 8);
    sum3 += (i2s1_raw[i * 2 + 1] >> 8);
  }
  int32_t dc1 = sum1 / CHUNK_SIZE;
  int32_t dc2 = sum2 / CHUNK_SIZE;
  int32_t dc3 = sum3 / CHUNK_SIZE;

  long long e1 = 0, e2 = 0, e3 = 0;
  for (int i = 0; i < CHUNK_SIZE; i++) {
    e1 += abs((int32_t)(i2s0_raw[i * 2 + 1] >> 8) - dc1);
    e2 += abs((int32_t)(i2s0_raw[i * 2]     >> 8) - dc2);
    e3 += abs((int32_t)(i2s1_raw[i * 2 + 1] >> 8) - dc3);
  }
  e1 /= CHUNK_SIZE;
  e2 /= CHUNK_SIZE;
  e3 /= CHUNK_SIZE;

  static unsigned long last_print = 0;
  if (millis() - last_print > 50) {
    last_print = millis();
    Serial.print("Mic1:");
    Serial.print((long)e1);
    Serial.print("  Mic2:");
    Serial.print((long)e2);
    Serial.print("  Mic3:");
    Serial.println((long)e3);
  }
}
