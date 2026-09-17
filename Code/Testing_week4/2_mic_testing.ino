#include <driver/i2s.h>

#define I2S_SCK 14
#define I2S_WS  15
#define I2S_SD  32

#define SAMPLE_RATE 16000
#define CHUNK_SIZE  256

int32_t i2s_raw_buffer[CHUNK_SIZE * 2];

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("--- 2-Mic Test (Mic 1 & Mic 2) ---");

  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 4,
    .dma_buf_len = CHUNK_SIZE
  };

  i2s_pin_config_t pin_config = {
    .bck_io_num = I2S_SCK,
    .ws_io_num = I2S_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = I2S_SD
  };

  i2s_driver_install(I2S_NUM_0, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &pin_config);
}

void loop() {
  size_t bytes_read = 0;
  i2s_read(I2S_NUM_0, &i2s_raw_buffer, sizeof(i2s_raw_buffer), &bytes_read, portMAX_DELAY);

  if (bytes_read == 0) return;

  long sum1 = 0, sum2 = 0;
  for (int i = 0; i < CHUNK_SIZE; i++) {
    sum2 += i2s_raw_buffer[i * 2]     >> 14; // Mic 2: Right (L/R=3.3V)
    sum1 += i2s_raw_buffer[i * 2 + 1] >> 14; // Mic 1: Left  (L/R=GND)
  }
  int16_t dc1 = sum1 / CHUNK_SIZE;
  int16_t dc2 = sum2 / CHUNK_SIZE;

  long energy1 = 0, energy2 = 0;
  for (int i = 0; i < CHUNK_SIZE; i++) {
    energy1 += abs((i2s_raw_buffer[i * 2 + 1] >> 14) - dc1);
    energy2 += abs((i2s_raw_buffer[i * 2]     >> 14) - dc2);
  }
  energy1 /= CHUNK_SIZE;
  energy2 /= CHUNK_SIZE;

  static unsigned long last_print = 0;
  if (millis() - last_print > 50) {
    last_print = millis();
    Serial.print("Mic1:");
    Serial.print(energy1);
    Serial.print("  Mic2:");
    Serial.println(energy2);
  }
}