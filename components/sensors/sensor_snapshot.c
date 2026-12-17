#include <stddef.h>

#include "sensor_snapshot.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static SemaphoreHandle_t s_snapshot_mutex;
static sensor_snapshot_t s_snapshot;

esp_err_t sensor_snapshot_init(bool battery_enabled)
{
    if (s_snapshot_mutex != NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    s_snapshot_mutex = xSemaphoreCreateMutex();
    if (s_snapshot_mutex == NULL)
    {
        return ESP_ERR_NO_MEM;
    }

    /* Until the first successful acquisition, data must not look valid. */
    s_snapshot = (sensor_snapshot_t){
        .imu_error = ESP_ERR_INVALID_STATE,
        .battery_error = ESP_ERR_NOT_SUPPORTED,
    };
    if (battery_enabled)
    {
        s_snapshot.battery_enabled = true;
        s_snapshot.battery_error = ESP_ERR_INVALID_STATE;
    }
    return ESP_OK;
}

void sensor_snapshot_deinit(void)
{
    if (s_snapshot_mutex != NULL)
    {
        vSemaphoreDelete(s_snapshot_mutex);
        s_snapshot_mutex = NULL;
    }
    s_snapshot = (sensor_snapshot_t){0};
}

/* Invalidates the latest IMU snapshot; the task also resets the filter state. */
void sensor_snapshot_publish_imu_error(esp_err_t err,
                                       uint32_t delayed_timer_periods,
                                       uint32_t fifo_overflow_count)
{
    xSemaphoreTake(s_snapshot_mutex, portMAX_DELAY);
    s_snapshot.imu_valid = false;
    s_snapshot.attitude_valid = false;
    s_snapshot.imu_error = err;
    s_snapshot.delayed_timer_periods = delayed_timer_periods;
    s_snapshot.fifo_overflow_count = fifo_overflow_count;
    xSemaphoreGive(s_snapshot_mutex);
}

/* Updates validity, error, and timestamp for the latest battery reading. */
void sensor_snapshot_publish_battery(esp_err_t err, float voltage_v,
                                     int64_t timestamp_us)
{
    xSemaphoreTake(s_snapshot_mutex, portMAX_DELAY);
    s_snapshot.battery_valid = (err == ESP_OK);
    s_snapshot.battery_error = err;
    if (err == ESP_OK)
    {
        s_snapshot.battery_voltage_v = voltage_v;
        s_snapshot.battery_timestamp_us = timestamp_us;
    }
    xSemaphoreGive(s_snapshot_mutex);
}

/* Publishes the processed snapshot while preserving concurrently updated battery fields. */
void sensor_snapshot_publish_imu_sample(sensor_snapshot_t *sample,
                                        uint32_t delayed_timer_periods,
                                        uint32_t fifo_overflow_count)
{
    sample->delayed_timer_periods = delayed_timer_periods;
    sample->fifo_overflow_count = fifo_overflow_count;

    xSemaphoreTake(s_snapshot_mutex, portMAX_DELAY);
    sample->battery_enabled = s_snapshot.battery_enabled;
    sample->battery_valid = s_snapshot.battery_valid;
    sample->battery_error = s_snapshot.battery_error;
    sample->battery_voltage_v = s_snapshot.battery_voltage_v;
    sample->battery_timestamp_us = s_snapshot.battery_timestamp_us;
    s_snapshot = *sample;
    xSemaphoreGive(s_snapshot_mutex);
}

/* Copies the latest snapshot under a mutex; data validity is indicated by its flags. */
esp_err_t sensor_snapshot_get(sensor_snapshot_t *snapshot)
{
    if (snapshot == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_snapshot_mutex == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_snapshot_mutex, pdMS_TO_TICKS(100)) != pdTRUE)
    {
        return ESP_ERR_TIMEOUT;
    }

    *snapshot = s_snapshot;
    xSemaphoreGive(s_snapshot_mutex);
    return ESP_OK;
}
