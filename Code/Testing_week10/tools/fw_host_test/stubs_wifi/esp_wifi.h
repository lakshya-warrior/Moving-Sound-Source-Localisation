#pragma once
#define WIFI_PS_NONE 0
static inline int esp_wifi_set_ps(int) { return 0; }
