#pragma once

#include <stdint.h>

/*
 * MPU-6050 constants and types shared by the driver, the gyroscope calibration
 * and the sensor-fusion module. No ESP-IDF dependency: the fusion code stays
 * independent from the hardware.
 */

/* Full-scale ranges set by mpu6050_configure(): gyro +-1000 dps, accel +-8 g. */
#define MPU6050_GYRO_SENSITIVITY_LSB_PER_DPS 32.8f
#define MPU6050_ACCEL_SENSITIVITY_LSB_PER_G 4096.0f

/* DLPF enabled (1 kHz base rate) with SMPLRT_DIV = 3 gives 250 Hz. */
#define MPU6050_SAMPLE_PERIOD_US 4000

/* Raw sample read from an I2C burst or the MPU-6050 FIFO. */
typedef struct
{
    int16_t accel[3];
    int16_t temperature;
    int16_t gyro[3];
} mpu6050_raw_sample_t;
