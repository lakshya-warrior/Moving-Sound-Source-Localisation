#pragma once
#include <stdint.h>
#include <stdbool.h>
void esp_rom_gpio_pad_select_gpio(uint32_t);
void esp_rom_gpio_connect_out_signal(uint32_t, uint32_t, bool, bool);
void esp_rom_gpio_connect_in_signal(uint32_t, uint32_t, bool);
