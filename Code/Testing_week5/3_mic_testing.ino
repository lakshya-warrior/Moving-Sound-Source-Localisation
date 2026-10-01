#include <driver/i2s.h>
#include <driver/gpio.h>
#include <soc/gpio_sig_map.h>
#include <esp_rom_gpio.h>

// Shared Clock Pins
#define SHARED_SCK 14
#define SHARED_WS  25

// Data Pins
#define I2S0_SD 32 // Mic 1 & 2
#define I2S1_SD 33 // Mic 3

#define SAMPLE_RATE 16000
#define CHUNK_SIZE  256

#define RECORD_SECONDS 5
#define RECORD_CHUNKS  ((SAMPLE_RATE * RECORD_SECONDS) / CHUNK_SIZE)
#define RECORD_SAMPLES (RECORD_CHUNKS * CHUNK_SIZE)

#define SLAVE_SCK 26   // jumper from GPIO 14
#define SLAVE_WS  27   // jumper from GPIO 25

int32_t i2s0_raw[CHUNK_SIZE * 2];
int32_t i2s1_raw[CHUNK_SIZE * 2];
int16_t chunk_buf[CHUNK_SIZE * 3];

void setup() {
  Serial.begin(1000000);
  delay(1000);
  Serial.println("--- 3-Mic Array Online (Slave I2S1) ---");

  // ---- I2S1: SLAVE (Mic 3), clocked by the shared pins ----
  i2s_config_t i2s1_config = {
    .mode = (i2s_mode_t)(I2S_MODE_SLAVE | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = CHUNK_SIZE
  };
  i2s_pin_config_t i2s1_pins = {
    .mck_io_num = I2S_PIN_NO_CHANGE,
    .bck_io_num = SLAVE_SCK,
    .ws_io_num = SLAVE_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = I2S1_SD
  };

  // ---- I2S0: MASTER (Mic 1 & 2), drives the clocks ----
  i2s_config_t i2s0_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = CHUNK_SIZE
  };
  i2s_pin_config_t i2s0_pins = {
    .mck_io_num = I2S_PIN_NO_CHANGE,
    .bck_io_num = SHARED_SCK,
    .ws_io_num = SHARED_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = I2S0_SD
  };

  // Install SLAVE first so it is waiting when the master starts clocking
  i2s_driver_install(I2S_NUM_1, &i2s1_config, 0, NULL);
  i2s_set_pin(I2S_NUM_1, &i2s1_pins);

  // Install MASTER second so it owns the pin outputs
  i2s_driver_install(I2S_NUM_0, &i2s0_config, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &i2s0_pins);

}

void record_and_send() {
  size_t br;
  for (int f = 0; f < 4; f++) {   // flush stale DMA data
    i2s_read(I2S_NUM_0, (char*)i2s0_raw, sizeof(i2s0_raw), &br, pdMS_TO_TICKS(1000));
    i2s_read(I2S_NUM_1, (char*)i2s1_raw, sizeof(i2s1_raw), &br, pdMS_TO_TICKS(1000));
  }

  const uint8_t magic[] = {0xDE, 0xAD, 0xBE, 0xEF};
  Serial.write(magic, 4);

  uint32_t num_samples = RECORD_SAMPLES;
  Serial.write((uint8_t*)&num_samples, 4);
  uint16_t sr = SAMPLE_RATE;
  Serial.write((uint8_t*)&sr, 2);
  uint8_t num_channels = 3;
  Serial.write(&num_channels, 1);

  for (int c = 0; c < RECORD_CHUNKS; c++) {
    i2s_read(I2S_NUM_0, (char*)i2s0_raw, sizeof(i2s0_raw), &br, pdMS_TO_TICKS(1000));
    i2s_read(I2S_NUM_1, (char*)i2s1_raw, sizeof(i2s1_raw), &br, pdMS_TO_TICKS(1000));

    int idx = 0;
    for (int i = 0; i < CHUNK_SIZE; i++) {
      chunk_buf[idx++] = (int16_t)(i2s0_raw[i * 2 + 1] >> 16); // Mic 1
      chunk_buf[idx++] = (int16_t)(i2s0_raw[i * 2]     >> 16); // Mic 2
      chunk_buf[idx++] = (int16_t)(i2s1_raw[i * 2 + 1] >> 16); // Mic 3
    }
    Serial.write((uint8_t*)chunk_buf, sizeof(chunk_buf));
  }
  Serial.flush();
}

void loop() {
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'R') {
      record_and_send();
    }
  }
}