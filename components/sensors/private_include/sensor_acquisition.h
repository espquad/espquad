#pragma once

#include "esp_err.h"

/*
 * Starts the IMU acquisition: sensor task (core 1) plus the periodic timer
 * that wakes it every MPU6050_SAMPLE_PERIOD_US. The FIFO must already be
 * enabled. On failure the caller must call sensor_acquisition_stop().
 */
esp_err_t sensor_acquisition_start(const float gyro_bias_raw[3]);
/* Best-effort stop of timer and task; always leaves the module reset. */
void sensor_acquisition_stop(void);
