#include "sensor_fusion.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#define MPU6050_GYRO_SENSITIVITY_LSB_PER_DPS 32.8f
#define MPU6050_ACCEL_SENSITIVITY_LSB_PER_G 4096.0f
#define STANDARD_GRAVITY_M_S2 9.80665f
#define ACCEL_FILTER_MIN_G 0.85f
#define ACCEL_FILTER_MAX_G 1.15f
#define COMPLEMENTARY_FILTER_TIME_CONSTANT_S 0.198f

#define RADIANS_TO_DEGREES 57.2957795131f
#define DEGREES_TO_RADIANS 0.0174532925199f

void sensor_fusion_reset(sensor_fusion_t *fusion)
{
    if (fusion == NULL)
    {
        return;
    }

    fusion->roll_deg = 0.0f;
    fusion->pitch_deg = 0.0f;
    fusion->initialized = false;
}

void sensor_fusion_process(sensor_fusion_t *fusion,
                           const mpu6050_raw_sample_t *raw,
                           const float gyro_bias_raw[3],
                           int64_t timestamp_us,
                           int64_t *previous_timestamp_us,
                           sensor_snapshot_t *sample)
{
    if (fusion == NULL || raw == NULL || gyro_bias_raw == NULL ||
        previous_timestamp_us == NULL || sample == NULL)
    {
        return;
    }

    *sample = (sensor_snapshot_t){0};

    float accel_g[3];
    float gyro_dps[3];

    for (size_t axis = 0; axis < 3; ++axis)
    {
        accel_g[axis] = (float)raw->accel[axis] /
                        MPU6050_ACCEL_SENSITIVITY_LSB_PER_G;
        gyro_dps[axis] = ((float)raw->gyro[axis] - gyro_bias_raw[axis]) /
                         MPU6050_GYRO_SENSITIVITY_LSB_PER_DPS;

        sample->acceleration_m_s2[axis] =
            accel_g[axis] * STANDARD_GRAVITY_M_S2;
        sample->angular_rate_dps[axis] = gyro_dps[axis];

        sample->accelerometer_saturated |= raw->accel[axis] == INT16_MIN ||
                                           raw->accel[axis] == INT16_MAX;
        sample->gyroscope_saturated |= raw->gyro[axis] == INT16_MIN ||
                                       raw->gyro[axis] == INT16_MAX;
    }

    /*
     * Project frame: X=Front, Y=Right, Z=Up.
     * Physical mounting: MPU +X=Front, MPU +Y=Left, MPU +Z=Up.
     * Therefore body Y = -MPU Y, for both acceleration and angular rate.
     */
    accel_g[1] = -accel_g[1];
    gyro_dps[1] = -gyro_dps[1];
    sample->acceleration_m_s2[1] = -sample->acceleration_m_s2[1];
    sample->angular_rate_dps[1] = -sample->angular_rate_dps[1];

    const float accel_norm_g = sqrtf(accel_g[0] * accel_g[0] +
                                     accel_g[1] * accel_g[1] +
                                     accel_g[2] * accel_g[2]);
    const bool accel_trusted = isfinite(accel_norm_g) &&
                               accel_norm_g >= ACCEL_FILTER_MIN_G &&
                               accel_norm_g <= ACCEL_FILTER_MAX_G;

    float accel_roll_deg = 0.0f;
    float accel_pitch_deg = 0.0f;
    if (accel_trusted)
    {
        /* Segni definiti da docs/axis-convention.md. */
        accel_roll_deg = atan2f(-accel_g[1], accel_g[2]) * RADIANS_TO_DEGREES;
        accel_pitch_deg = atan2f(accel_g[0],
                                 sqrtf(accel_g[1] * accel_g[1] +
                                       accel_g[2] * accel_g[2])) *
                          RADIANS_TO_DEGREES;
    }

    float dt_s = 0.0f;
    bool dt_valid = (*previous_timestamp_us == 0);
    if (*previous_timestamp_us != 0 && timestamp_us > *previous_timestamp_us)
    {
        dt_s = (float)(timestamp_us - *previous_timestamp_us) / 1000000.0f;
        dt_valid = isfinite(dt_s) && dt_s > 0.0f && dt_s <= 0.1f;
    }
    else if (*previous_timestamp_us != 0)
    {
        dt_valid = false;
    }

    const float pitch_for_singularity_deg = fusion->initialized
        ? fusion->pitch_deg
        : (accel_trusted ? accel_pitch_deg : fusion->pitch_deg);
    const float pitch_rad = pitch_for_singularity_deg * DEGREES_TO_RADIANS;
    const bool euler_singular = fabsf(cosf(pitch_rad)) < 0.1f;

    if (!dt_valid || sample->gyroscope_saturated || euler_singular)
    {
        fusion->initialized = false;
    }

    if (!fusion->initialized)
    {
        if (accel_trusted && !euler_singular)
        {
            fusion->roll_deg = accel_roll_deg;
            fusion->pitch_deg = accel_pitch_deg;
            fusion->initialized = true;
        }
    }
    else
    {
        const float roll_rad = fusion->roll_deg * DEGREES_TO_RADIANS;
        const float current_pitch_rad = fusion->pitch_deg * DEGREES_TO_RADIANS;
        const float sin_roll = sinf(roll_rad);
        const float cos_roll = cosf(roll_rad);
        const float tan_pitch = tanf(current_pitch_rad);
        const float p_rad_s = gyro_dps[0] * DEGREES_TO_RADIANS;
        const float q_rad_s = gyro_dps[1] * DEGREES_TO_RADIANS;
        const float r_rad_s = gyro_dps[2] * DEGREES_TO_RADIANS;

        /* Body rates -> Euler rates per the project's left-handed convention. */
        const float roll_rate_rad_s = p_rad_s +
            sin_roll * tan_pitch * q_rad_s -
            cos_roll * tan_pitch * r_rad_s;
        const float pitch_rate_rad_s =
            cos_roll * q_rad_s + sin_roll * r_rad_s;

        const float predicted_roll = fusion->roll_deg +
            roll_rate_rad_s * dt_s * RADIANS_TO_DEGREES;
        const float predicted_pitch = fusion->pitch_deg +
            pitch_rate_rad_s * dt_s * RADIANS_TO_DEGREES;
        const float alpha = expf(-dt_s / COMPLEMENTARY_FILTER_TIME_CONSTANT_S);

        fusion->roll_deg = predicted_roll;
        fusion->pitch_deg = predicted_pitch;
        if (accel_trusted)
        {
            fusion->roll_deg += (1.0f - alpha) *
                remainderf(accel_roll_deg - predicted_roll, 360.0f);
            fusion->pitch_deg += (1.0f - alpha) *
                remainderf(accel_pitch_deg - predicted_pitch, 360.0f);
        }
        fusion->roll_deg = remainderf(fusion->roll_deg, 360.0f);
        fusion->pitch_deg = remainderf(fusion->pitch_deg, 360.0f);
    }

    sample->timestamp_us = timestamp_us;
    sample->temperature_c = (float)raw->temperature / 340.0f + 36.53f;
    sample->roll_deg = fusion->initialized ? fusion->roll_deg : 0.0f;
    sample->pitch_deg = fusion->initialized ? fusion->pitch_deg : 0.0f;
    sample->imu_valid = true;
    sample->attitude_valid = fusion->initialized && !sample->gyroscope_saturated;
    sample->imu_error = ESP_OK;

    *previous_timestamp_us = timestamp_us;
}
