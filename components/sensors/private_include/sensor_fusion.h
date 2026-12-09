#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "sensors.h"

/* Raw sample read from an I2C burst or the MPU-6050 FIFO. */
typedef struct
{
    int16_t accel[3];
    int16_t temperature;
    int16_t gyro[3];
} mpu6050_raw_sample_t;

/* Persistent complementary-filter state, owned by the sensor task. */
typedef struct
{
    float roll_deg;
    float pitch_deg;
    bool initialized;
} sensor_fusion_t;

void sensor_fusion_reset(sensor_fusion_t *fusion);

/*
 * Converts a raw sample to physical units, applies the project axis mapping,
 * and updates the roll/pitch estimate. gyro_bias_raw is expressed in LSB.
 * previous_timestamp_us is updated to the timestamp of the processed sample.
 */
void sensor_fusion_process(sensor_fusion_t *fusion,
                           const mpu6050_raw_sample_t *raw,
                           const float gyro_bias_raw[3],
                           int64_t timestamp_us,
                           int64_t *previous_timestamp_us,
                           sensor_snapshot_t *sample);
