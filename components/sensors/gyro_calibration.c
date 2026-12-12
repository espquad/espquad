#include "gyro_calibration.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "mpu6050.h"

#define GYRO_CALIBRATION_SAMPLES 100
#define GYRO_CALIBRATION_MIN_ACCEL_G 0.75f
#define GYRO_CALIBRATION_MAX_ACCEL_G 1.25f
#define GYRO_CALIBRATION_MAX_STDDEV_DPS 2.0f

static const char *TAG = "gyro_calibration";

/* Calculates mean gyroscope bias and rejects an unstable calibration. */
esp_err_t gyro_calibration_run(float bias_raw[3])
{
    int64_t gyro_sums[3] = {0};
    int64_t gyro_squared_sums[3] = {0};

    for (size_t i = 0; i < GYRO_CALIBRATION_SAMPLES; ++i)
    {
        mpu6050_raw_sample_t sample;
        esp_err_t err = mpu6050_read_raw_sample(&sample);
        if (err != ESP_OK)
        {
            return err;
        }

        const float ax = sample.accel[0] / MPU6050_ACCEL_SENSITIVITY_LSB_PER_G;
        const float ay = sample.accel[1] / MPU6050_ACCEL_SENSITIVITY_LSB_PER_G;
        const float az = sample.accel[2] / MPU6050_ACCEL_SENSITIVITY_LSB_PER_G;
        const float accel_norm_g = sqrtf(ax * ax + ay * ay + az * az);
        if (!isfinite(accel_norm_g) ||
            accel_norm_g < GYRO_CALIBRATION_MIN_ACCEL_G ||
            accel_norm_g > GYRO_CALIBRATION_MAX_ACCEL_G)
        {
            ESP_LOGE(TAG, "Calibration rejected: keep the IMU still");
            return ESP_ERR_INVALID_STATE;
        }

        for (size_t axis = 0; axis < 3; ++axis)
        {
            if (sample.gyro[axis] == INT16_MIN || sample.gyro[axis] == INT16_MAX)
            {
                ESP_LOGE(TAG, "Calibration rejected: gyro output is saturated");
                return ESP_ERR_INVALID_STATE;
            }
            const int64_t rate = sample.gyro[axis];
            gyro_sums[axis] += rate;
            gyro_squared_sums[axis] += rate * rate;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }

    for (size_t axis = 0; axis < 3; ++axis)
    {
        const double mean = (double)gyro_sums[axis] / GYRO_CALIBRATION_SAMPLES;
        double variance = (double)gyro_squared_sums[axis] / GYRO_CALIBRATION_SAMPLES -
                          mean * mean;
        if (variance < 0.0)
        {
            variance = 0.0;
        }

        const float stddev_dps =
            sqrtf((float)variance) / MPU6050_GYRO_SENSITIVITY_LSB_PER_DPS;
        if (stddev_dps > GYRO_CALIBRATION_MAX_STDDEV_DPS)
        {
            ESP_LOGE(TAG, "Calibration rejected: excessive gyro motion on axis %u",
                     (unsigned)axis);
            return ESP_ERR_INVALID_STATE;
        }
        bias_raw[axis] = (float)mean;
    }
    return ESP_OK;
}
