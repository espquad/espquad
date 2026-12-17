#include "sensor_acquisition.h"

#include <stddef.h>
#include <stdint.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "mpu6050.h"
#include "sensor_fusion.h"
#include "sensor_snapshot.h"

static const char *TAG = "sensor_acq";

static TaskHandle_t s_sensor_task;
static esp_timer_handle_t s_sample_timer;
static bool s_sample_timer_started;
static float s_gyro_bias[3];
static uint32_t s_delayed_timer_periods;

static void publish_imu_error(esp_err_t err)
{
    sensor_snapshot_publish_imu_error(err, s_delayed_timer_periods,
                                      mpu6050_get_fifo_overflow_count());
}

static void publish_processed_sample(sensor_snapshot_t *sample)
{
    sensor_snapshot_publish_imu_sample(sample, s_delayed_timer_periods,
                                       mpu6050_get_fifo_overflow_count());
}

/* Notifies the acquisition task when the periodic timer fires. */
static void sample_timer_callback(void *arg)
{
    (void)arg;
    const TaskHandle_t task = s_sensor_task;
    if (task != NULL)
    {
        xTaskNotifyGive(task);
    }
}

/* Drains the IMU FIFO on each notification and reports acquisition errors. */
static void sensor_task(void *arg)
{
    (void)arg;
    int64_t previous_timestamp_us = 0;
    sensor_fusion_t fusion = {0};
    bool imu_error_reported = false;

    for (;;)
    {
        /* Timer notifications may coalesce; the MPU FIFO retains the actual samples. */
        const uint32_t pending_ticks = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (pending_ticks > 1)
        {
            const uint32_t delayed = pending_ticks - 1;
            if (UINT32_MAX - s_delayed_timer_periods < delayed)
            {
                s_delayed_timer_periods = UINT32_MAX;
            }
            else
            {
                s_delayed_timer_periods += delayed;
            }
        }

        size_t sample_count = 0;
        esp_err_t err = mpu6050_fifo_get_sample_count(&sample_count);
        if (err != ESP_OK)
        {
            publish_imu_error(err);
            previous_timestamp_us = 0;
            sensor_fusion_reset(&fusion);
            if (!imu_error_reported)
            {
                ESP_LOGE(TAG, "MPU-6050 FIFO read failed: %s", esp_err_to_name(err));
                imu_error_reported = true;
            }
            continue;
        }

        if (sample_count == 0)
        {
            continue;
        }

        const int64_t latest_sample_timestamp_us = esp_timer_get_time();
        const int64_t first_sample_timestamp_us = latest_sample_timestamp_us -
            (int64_t)(sample_count - 1) * MPU6050_SAMPLE_PERIOD_US;

        for (size_t i = 0; i < sample_count; ++i)
        {
            mpu6050_raw_sample_t raw;
            err = mpu6050_read_fifo_sample(&raw);
            if (err != ESP_OK)
            {
                publish_imu_error(err);
                previous_timestamp_us = 0;
                sensor_fusion_reset(&fusion);
                if (!imu_error_reported)
                {
                    ESP_LOGE(TAG, "MPU-6050 FIFO packet read failed: %s",
                             esp_err_to_name(err));
                    imu_error_reported = true;
                }
                break;
            }

            const int64_t sample_timestamp_us = first_sample_timestamp_us +
                (int64_t)i * MPU6050_SAMPLE_PERIOD_US;
            sensor_snapshot_t sample;
            sensor_fusion_process(&fusion, &raw, s_gyro_bias,
                                  sample_timestamp_us, &previous_timestamp_us,
                                  &sample);
            publish_processed_sample(&sample);
        }

        if (err == ESP_OK && imu_error_reported)
        {
            ESP_LOGI(TAG, "MPU-6050 readings recovered");
            imu_error_reported = false;
        }
    }
}

esp_err_t sensor_acquisition_start(const float gyro_bias_raw[3])
{
    if (gyro_bias_raw == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_sensor_task != NULL || s_sample_timer != NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    s_sample_timer_started = false;
    s_delayed_timer_periods = 0;
    for (size_t axis = 0; axis < 3; ++axis)
    {
        s_gyro_bias[axis] = gyro_bias_raw[axis];
    }

    if (xTaskCreatePinnedToCore(sensor_task, "sensor_reading", 4096, NULL, 10,
                                &s_sensor_task, 1) != pdPASS)
    {
        return ESP_ERR_NO_MEM;
    }

    const esp_timer_create_args_t timer_args = {
        .callback = sample_timer_callback,
        .name = "sensor_sample",
        .dispatch_method = ESP_TIMER_TASK,
    };
    esp_err_t err = esp_timer_create(&timer_args, &s_sample_timer);
    if (err != ESP_OK)
    {
        return err;
    }
    err = esp_timer_start_periodic(s_sample_timer, MPU6050_SAMPLE_PERIOD_US);
    if (err != ESP_OK)
    {
        return err;
    }
    s_sample_timer_started = true;
    return ESP_OK;
}

void sensor_acquisition_stop(void)
{
    esp_err_t err;

    if (s_sample_timer != NULL)
    {
        if (s_sample_timer_started)
        {
            err = esp_timer_stop(s_sample_timer);
            if (err != ESP_OK)
            {
                ESP_LOGW(TAG, "Failed stopping sample timer during cleanup: %s",
                         esp_err_to_name(err));
            }
            s_sample_timer_started = false;
        }
        err = esp_timer_delete(s_sample_timer);
        if (err != ESP_OK)
        {
            ESP_LOGW(TAG, "Failed deleting sample timer during cleanup: %s",
                     esp_err_to_name(err));
        }
        s_sample_timer = NULL;
    }

    if (s_sensor_task != NULL)
    {
        vTaskDelete(s_sensor_task);
        s_sensor_task = NULL;
    }
    s_delayed_timer_periods = 0;
}
