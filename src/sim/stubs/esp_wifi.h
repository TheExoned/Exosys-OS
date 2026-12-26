#pragma once
#include <stdint.h>

typedef enum { WIFI_PS_NONE = 0, WIFI_PS_MIN_MODEM, WIFI_PS_MAX_MODEM } wifi_ps_type_t;
static inline int esp_wifi_set_ps(wifi_ps_type_t) { return 0; }
static inline int esp_wifi_set_max_tx_power(int8_t) { return 0; }
static inline int esp_wifi_stop(void) { return 0; }
static inline int esp_wifi_deinit(void) { return 0; }
