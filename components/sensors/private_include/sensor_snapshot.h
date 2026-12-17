#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "sensors.h"

/* Creates the mutex and the initial "nothing valid yet" snapshot. */
esp_err_t sensor_snapshot_init(bool battery_enabled);
void sensor_snapshot_deinit(void);

/* Publishers: each one updates the shared snapshot under the mutex. */
void sensor_snapshot_publish_imu_sample(sensor_snapshot_t *sample,
                                        uint32_t delayed_timer_periods,
                                        uint32_t fifo_overflow_count);
void sensor_snapshot_publish_imu_error(esp_err_t err,
                                       uint32_t delayed_timer_periods,
                                       uint32_t fifo_overflow_count);
void sensor_snapshot_publish_battery(esp_err_t err, float voltage_v,
                                     int64_t timestamp_us);

/* Backs the public sensors_get_snapshot(). */
esp_err_t sensor_snapshot_get(sensor_snapshot_t *snapshot);
