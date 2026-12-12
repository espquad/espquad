#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#include "mpu6050_defs.h"

/*
 * Brings the MPU-6050 up: validates the Kconfig I2C GPIOs, creates the I2C
 * bus, registers the device and configures it (WHO_AM_I, clock, filter, rate,
 * ranges). On failure the module may be partially initialized: call
 * mpu6050_deinit().
 */
esp_err_t mpu6050_init(void);

/* Best-effort release of device and bus; always leaves the module reset. */
void mpu6050_deinit(void);

/* Single burst read of accel/temp/gyro (used during calibration). */
esp_err_t mpu6050_read_raw_sample(mpu6050_raw_sample_t *sample);

/* FIFO access used in normal operation. */
esp_err_t mpu6050_fifo_enable(void);
esp_err_t mpu6050_fifo_get_sample_count(size_t *sample_count);
esp_err_t mpu6050_read_fifo_sample(mpu6050_raw_sample_t *sample);
uint32_t mpu6050_get_fifo_overflow_count(void);
