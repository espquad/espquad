#pragma once

#include "esp_err.h"

/*
 * Estimates the gyroscope bias (raw LSB, MPU axis order) from still samples
 * read with burst reads. Rejects the calibration if the IMU moves.
 */
esp_err_t gyro_calibration_run(float bias_raw[3]);
