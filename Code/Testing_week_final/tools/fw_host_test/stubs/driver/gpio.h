#pragma once
typedef enum { GPIO_NUM_26 = 26 } gpio_num_t;
typedef enum { GPIO_MODE_INPUT_OUTPUT = 3 } gpio_mode_t;
typedef int esp_err_t;
esp_err_t gpio_set_direction(gpio_num_t, gpio_mode_t);
