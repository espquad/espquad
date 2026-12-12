#include "sensors.h"

#include <stdbool.h>

#include "esp_log.h"

#include "gyro_calibration.h"
#include "mpu6050.h"
#include "sensor_acquisition.h"
#include "sensor_battery.h"
#include "sensor_snapshot.h"

/*
 * Public entry points of the sensing component. The work is split by part:
 *   mpu6050            chip driver: I2C bus, registers, FIFO
 *   gyro_calibration   gyroscope bias at start-up
 *   sensor_battery     battery ADC (optional)
 *   sensor_acquisition FIFO task and sampling timer
 *   sensor_fusion      raw -> physical units, roll/pitch
 *   sensor_snapshot    mutex-protected shared snapshot
 */

static const char *TAG = "sensors";

static bool s_initialized;

/*
 * Releases whatever a failed initialization managed to allocate. Every module
 * deinit is best-effort and idempotent, so this is safe after any failure and
 * leaves the component ready for a new sensors_init() call.
 */
static void cleanup_failed_initialization(void)
{
    sensor_acquisition_stop();
    sensor_battery_deinit();
    mpu6050_deinit();
    sensor_snapshot_deinit();
}

/* Initializes the bus and sensors, calibrates the gyroscope, and starts the acquisition task and timer. */
esp_err_t sensors_init(void)
{
    if (s_initialized)
    {
        return ESP_ERR_INVALID_STATE;
    }

    float gyro_bias_raw[3] = {0.0f, 0.0f, 0.0f};

    /* GPIO validation, I2C bus, device registration and chip configuration. */
    esp_err_t err = mpu6050_init();
    if (err != ESP_OK)
    {
        goto fail;
    }

    err = sensor_snapshot_init(SENSOR_BATTERY_ENABLED);
    if (err != ESP_OK)
    {
        goto fail;
    }

    err = sensor_battery_init();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Battery ADC initialization failed: %s", esp_err_to_name(err));
        goto fail;
    }

    err = gyro_calibration_run(gyro_bias_raw);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Gyroscope calibration failed: %s", esp_err_to_name(err));
        goto fail;
    }

    err = mpu6050_fifo_enable();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "MPU-6050 FIFO initialization failed: %s", esp_err_to_name(err));
        goto fail;
    }

    err = sensor_battery_start();
    if (err != ESP_OK)
    {
        goto fail;
    }

    err = sensor_acquisition_start(gyro_bias_raw);
    if (err != ESP_OK)
    {
        goto fail;
    }

    s_initialized = true;
    ESP_LOGI(TAG, "MPU-6050 ready; FIFO acquisition at 250 Hz");
    return ESP_OK;

fail:
    cleanup_failed_initialization();
    return err;
}

esp_err_t sensors_get_snapshot(sensor_snapshot_t *snapshot)
{
    return sensor_snapshot_get(snapshot);
}
