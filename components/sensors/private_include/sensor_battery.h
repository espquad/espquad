#pragma once

#include "esp_err.h"
#include "sdkconfig.h"

#if CONFIG_SENSORS_BATTERY_ADC_ENABLED

#define SENSOR_BATTERY_ENABLED 1

/* Configures ADC1 and its calibration. */
esp_err_t sensor_battery_init(void);
/* Starts the periodic battery task. */
esp_err_t sensor_battery_start(void);
/* Best-effort release of task and ADC resources; always leaves the module reset. */
void sensor_battery_deinit(void);

#else

#define SENSOR_BATTERY_ENABLED 0

/* Battery measurement disabled: no-op stubs keep the callers #if-free. */
static inline esp_err_t sensor_battery_init(void) { return ESP_OK; }
static inline esp_err_t sensor_battery_start(void) { return ESP_OK; }
static inline void sensor_battery_deinit(void) {}

#endif
