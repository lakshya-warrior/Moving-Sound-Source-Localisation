#include <stdio.h>
#include <vector>
#include "../../mic_node/mic_node.ino"
std::vector<uint8_t> out;
HardwareSerial Serial;
void delay(uint32_t) {}
void esp_restart() {}
int64_t esp_timer_get_time(void) { return 0; }
int main() {
  crc_init();
  for (int k = 0; k < 3; k++) {
    tchunk.seq = 1000 + k; tchunk.t_us = 123456 + k; tchunk.flags = F_CLIP;
    for (int i = 0; i < CHUNK * CH; i++) tchunk.d[i] = (int16_t)((i * 37 + k * 11) % 20000 - 10000);
    dropped = 5 + k;
    send_chunk(tchunk);
    // capture: our stub write discards, so rebuild via frame[] directly
    fwrite(frame, 1, FRAME_BYTES, stdout);
  }
  return 0;
}
esp_err_t i2s_driver_install(i2s_port_t, const i2s_config_t *, int, void *) { return 0; }
esp_err_t i2s_set_pin(i2s_port_t, const i2s_pin_config_t *) { return 0; }
esp_err_t i2s_read(i2s_port_t, void *, size_t, size_t *, TickType_t) { return 0; }
esp_err_t gpio_set_direction(gpio_num_t, gpio_mode_t) { return 0; }
void esp_rom_gpio_pad_select_gpio(uint32_t) {}
void esp_rom_gpio_connect_out_signal(uint32_t, uint32_t, bool, bool) {}
void esp_rom_gpio_connect_in_signal(uint32_t, uint32_t, bool) {}
QueueHandle_t xQueueCreate(UBaseType_t, UBaseType_t) { return 0; }
BaseType_t xQueueSend(QueueHandle_t, const void *, TickType_t) { return 0; }
BaseType_t xQueueReceive(QueueHandle_t, void *, TickType_t) { return 0; }
BaseType_t xQueueReset(QueueHandle_t) { return 0; }
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t, const char *, uint32_t, void *, UBaseType_t, TaskHandle_t *, BaseType_t) { return 0; }
esp_err_t i2s_stop(i2s_port_t) { return 0; }
esp_err_t i2s_start(i2s_port_t) { return 0; }
