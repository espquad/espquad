#include "sensors.h"
#include "sensor_fusion.h"

#include <math.h>
#include <stdint.h>
#include <stddef.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define MPU6050_REG_SMPLRT_DIV 0x19
#define MPU6050_REG_CONFIG 0x1A
#define MPU6050_REG_GYRO_CONFIG 0x1B
#define MPU6050_REG_ACCEL_CONFIG 0x1C
#define MPU6050_REG_INT_STATUS 0x3A
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_REG_FIFO_EN 0x23
#define MPU6050_REG_FIFO_COUNTH 0x72
#define MPU6050_REG_FIFO_R_W 0x74
#define MPU6050_REG_USER_CTRL 0x6A
#define MPU6050_REG_PWR_MGMT_1 0x6B
#define MPU6050_REG_PWR_MGMT_2 0x6C
#define MPU6050_REG_WHO_AM_I 0x75

#define I2C_TRANSFER_TIMEOUT_MS 10
#define MPU6050_GYRO_SENSITIVITY_LSB_PER_DPS 32.8f
#define MPU6050_ACCEL_SENSITIVITY_LSB_PER_G 4096.0f
#define SAMPLE_PERIOD_US 4000
#define MPU6050_FIFO_PACKET_SIZE 14
#define MPU6050_FIFO_CAPACITY_BYTES 1024
#define BATTERY_SAMPLE_PERIOD_US 100000
#define BATTERY_ADC_SAMPLES 16
#define GYRO_CALIBRATION_SAMPLES 100
#define GYRO_CALIBRATION_MIN_ACCEL_G 0.75f
#define GYRO_CALIBRATION_MAX_ACCEL_G 1.25f
#define GYRO_CALIBRATION_MAX_STDDEV_DPS 2.0f

static const char *TAG = "sensors";

static i2c_master_bus_handle_t s_i2c_bus;
static i2c_master_dev_handle_t s_mpu6050;
static SemaphoreHandle_t s_snapshot_mutex;
static sensor_snapshot_t s_snapshot;
static TaskHandle_t s_sensor_task;
#if CONFIG_SENSORS_BATTERY_ADC_ENABLED
static TaskHandle_t s_battery_task;
#endif
static esp_timer_handle_t s_sample_timer;
static bool s_sample_timer_started;
static float s_gyro_bias[3];
static uint32_t s_delayed_timer_periods;
static uint32_t s_fifo_overflow_count;

#if CONFIG_SENSORS_BATTERY_ADC_ENABLED
static adc_oneshot_unit_handle_t s_battery_adc;
static adc_cali_handle_t s_battery_cali;
static adc_channel_t s_battery_channel;
#endif

/* Writes one MPU-6050 register and returns any I2C error. */
static esp_err_t mpu6050_write_register(uint8_t reg, uint8_t value)
{
    const uint8_t command[] = {reg, value};
    return i2c_master_transmit(s_mpu6050, command, sizeof(command),
                               I2C_TRANSFER_TIMEOUT_MS);
}

/* Reads a consecutive block of registers starting at the specified address. */
static esp_err_t mpu6050_read_registers(uint8_t reg, uint8_t *data, size_t length)
{
    return i2c_master_transmit_receive(s_mpu6050, &reg, sizeof(reg),
                                       data, length, I2C_TRANSFER_TIMEOUT_MS);
}

/* Converts two big-endian sensor bytes into a signed 16-bit integer. */
static int16_t decode_i16_be(const uint8_t *data)
{
    return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

/* Acquires and decodes accelerometer, temperature, and gyroscope data in one I2C burst. */
static esp_err_t mpu6050_read_raw_sample(mpu6050_raw_sample_t *sample)
{
    uint8_t data[14];
    esp_err_t err = mpu6050_read_registers(MPU6050_REG_ACCEL_XOUT_H,
                                           data, sizeof(data));
    if (err != ESP_OK)
    {
        return err;
    }

    for (size_t axis = 0; axis < 3; ++axis)
    {
        sample->accel[axis] = decode_i16_be(&data[axis * 2]);
    }
    sample->temperature = decode_i16_be(&data[6]);
    for (size_t axis = 0; axis < 3; ++axis)
    {
        sample->gyro[axis] = decode_i16_be(&data[8 + axis * 2]);
    }

    return ESP_OK;
}

/* Enables the FIFO for accelerometer, temperature, and all three gyroscope axes. */
static esp_err_t mpu6050_fifo_enable(void)
{
    esp_err_t err = mpu6050_write_register(MPU6050_REG_FIFO_EN, 0x00);
    if (err != ESP_OK)
    {
        return err;
    }
    err = mpu6050_write_register(MPU6050_REG_USER_CTRL, 0x04); /* FIFO reset */
    if (err != ESP_OK)
    {
        return err;
    }
    err = mpu6050_write_register(MPU6050_REG_USER_CTRL, 0x40); /* FIFO enable */
    if (err != ESP_OK)
    {
        return err;
    }
    return mpu6050_write_register(MPU6050_REG_FIFO_EN, 0xF8);
}

/* Reads the number of complete FIFO frames and detects hardware overflow. */
static esp_err_t mpu6050_fifo_get_sample_count(size_t *sample_count)
{
    uint8_t count_bytes[2];
    esp_err_t err = mpu6050_read_registers(MPU6050_REG_FIFO_COUNTH,
                                           count_bytes, sizeof(count_bytes));
    if (err != ESP_OK)
    {
        return err;
    }

    /* Read overflow status after the count to catch an overflow during counting. */
    uint8_t int_status = 0;
    err = mpu6050_read_registers(MPU6050_REG_INT_STATUS,
                                 &int_status, sizeof(int_status));
    if (err != ESP_OK)
    {
        return err;
    }
    if ((int_status & (1U << 4)) != 0)
    {
        if (s_fifo_overflow_count < UINT32_MAX)
        {
            ++s_fifo_overflow_count;
        }
        err = mpu6050_fifo_enable();
        return err == ESP_OK ? ESP_ERR_INVALID_STATE : err;
    }

    const size_t fifo_bytes = ((size_t)count_bytes[0] << 8) | count_bytes[1];
    if (fifo_bytes > MPU6050_FIFO_CAPACITY_BYTES)
    {
        if (s_fifo_overflow_count < UINT32_MAX)
        {
            ++s_fifo_overflow_count;
        }
        err = mpu6050_fifo_enable();
        return err == ESP_OK ? ESP_ERR_INVALID_STATE : err;
    }
    *sample_count = fifo_bytes / MPU6050_FIFO_PACKET_SIZE;
    return ESP_OK;
}

/* Reads one FIFO frame; each frame contains 14 bytes in accel/temp/gyro order. */
static esp_err_t mpu6050_read_fifo_sample(mpu6050_raw_sample_t *sample)
{
    uint8_t data[MPU6050_FIFO_PACKET_SIZE];
    esp_err_t err = mpu6050_read_registers(MPU6050_REG_FIFO_R_W,
                                           data, sizeof(data));
    if (err != ESP_OK)
    {
        const esp_err_t reset_err = mpu6050_fifo_enable();
        return reset_err == ESP_OK ? err : reset_err;
    }

    for (size_t axis = 0; axis < 3; ++axis)
    {
        sample->accel[axis] = decode_i16_be(&data[axis * 2]);
    }
    sample->temperature = decode_i16_be(&data[6]);
    for (size_t axis = 0; axis < 3; ++axis)
    {
        sample->gyro[axis] = decode_i16_be(&data[8 + axis * 2]);
    }
    return ESP_OK;
}

/* Verifies the device identity and configures its clock, filter, sample rate, and ranges. */
static esp_err_t mpu6050_configure(void)
{
    uint8_t who_am_i = 0;
    esp_err_t err = mpu6050_read_registers(MPU6050_REG_WHO_AM_I,
                                           &who_am_i, sizeof(who_am_i));
    if (err != ESP_OK)
    {
        return err;
    }
    if (who_am_i != 0x68)
    {
        ESP_LOGE(TAG, "Unexpected MPU-6050 WHO_AM_I value: 0x%02x", who_am_i);
        return ESP_ERR_NOT_FOUND;
    }

    const struct
    {
        uint8_t reg;
        uint8_t value;
    } settings[] = {
        {MPU6050_REG_PWR_MGMT_1, 0x01},
        {MPU6050_REG_PWR_MGMT_2, 0x00},
        {MPU6050_REG_CONFIG, 0x03},
        {MPU6050_REG_SMPLRT_DIV, 0x03},
        {MPU6050_REG_GYRO_CONFIG, 0x10},
        {MPU6050_REG_ACCEL_CONFIG, 0x10},
    };

    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i)
    {
        err = mpu6050_write_register(settings[i].reg, settings[i].value);
        if (err != ESP_OK)
        {
            return err;
        }
    }

    vTaskDelay(pdMS_TO_TICKS(100));
    return ESP_OK;
}

/* Calculates mean gyroscope bias and rejects an unstable calibration. */
static esp_err_t calibrate_gyro(void)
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
        s_gyro_bias[axis] = (float)mean;
    }
    return ESP_OK;
}

#if CONFIG_SENSORS_BATTERY_ADC_ENABLED
/* Configures the ADC and voltage calibration; accepts ADC1 pins only. */
static esp_err_t battery_adc_init(void)
{
    adc_unit_t unit;
    esp_err_t err = adc_oneshot_io_to_channel(CONFIG_SENSORS_BATTERY_ADC_GPIO,
                                               &unit, &s_battery_channel);
    if (err != ESP_OK)
    {
        return err;
    }
    if (unit != ADC_UNIT_1)
    {
        ESP_LOGE(TAG, "Battery voltage must use an ADC1 GPIO while Wi-Fi is active");
        return ESP_ERR_INVALID_ARG;
    }

    const adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    err = adc_oneshot_new_unit(&unit_config, &s_battery_adc);
    if (err != ESP_OK)
    {
        return err;
    }

    const adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    err = adc_oneshot_config_channel(s_battery_adc, s_battery_channel,
                                     &channel_config);
    if (err != ESP_OK)
    {
        return err;
    }

    const adc_cali_line_fitting_config_t calibration_config = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .default_vref = 1100,
    };
    return adc_cali_create_scheme_line_fitting(&calibration_config,
                                                &s_battery_cali);
}

/* Averages calibrated ADC readings and derives pack voltage from the divider. */
static esp_err_t read_battery_voltage(float *voltage_v)
{
    int64_t pin_voltage_sum_mv = 0;
    for (size_t sample = 0; sample < BATTERY_ADC_SAMPLES; ++sample)
    {
        int raw;
        esp_err_t err = adc_oneshot_read(s_battery_adc, s_battery_channel, &raw);
        if (err != ESP_OK)
        {
            return err;
        }

        int pin_voltage_mv;
        err = adc_cali_raw_to_voltage(s_battery_cali, raw, &pin_voltage_mv);
        if (err != ESP_OK)
        {
            return err;
        }
        pin_voltage_sum_mv += pin_voltage_mv;
    }

    const float top_ohms = CONFIG_SENSORS_BATTERY_DIVIDER_TOP_OHMS;
    const float bottom_ohms = CONFIG_SENSORS_BATTERY_DIVIDER_BOTTOM_OHMS;
    const float average_pin_voltage_v =
        (float)pin_voltage_sum_mv / (BATTERY_ADC_SAMPLES * 1000.0f);
    *voltage_v = average_pin_voltage_v *
                 ((top_ohms + bottom_ohms) / bottom_ohms);
    return ESP_OK;
}
#endif

/* Invalidates the latest IMU snapshot; the task also resets the filter state. */
static void publish_imu_error(esp_err_t err)
{
    xSemaphoreTake(s_snapshot_mutex, portMAX_DELAY);
    s_snapshot.imu_valid = false;
    s_snapshot.attitude_valid = false;
    s_snapshot.imu_error = err;
    s_snapshot.delayed_timer_periods = s_delayed_timer_periods;
    s_snapshot.fifo_overflow_count = s_fifo_overflow_count;
    xSemaphoreGive(s_snapshot_mutex);
}

#if CONFIG_SENSORS_BATTERY_ADC_ENABLED
/* Updates validity, error, and timestamp for the latest battery reading. */
static void publish_battery_reading(esp_err_t err, float voltage_v, int64_t timestamp_us)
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
#endif

/* Publishes the processed snapshot while preserving concurrently updated battery fields. */
static void publish_processed_sample(sensor_snapshot_t *sample)
{
    sample->delayed_timer_periods = s_delayed_timer_periods;
    sample->fifo_overflow_count = s_fifo_overflow_count;

    xSemaphoreTake(s_snapshot_mutex, portMAX_DELAY);
    sample->battery_enabled = s_snapshot.battery_enabled;
    sample->battery_valid = s_snapshot.battery_valid;
    sample->battery_error = s_snapshot.battery_error;
    sample->battery_voltage_v = s_snapshot.battery_voltage_v;
    sample->battery_timestamp_us = s_snapshot.battery_timestamp_us;
    s_snapshot = *sample;
    xSemaphoreGive(s_snapshot_mutex);
}

/* Notifies the acquisition task when the periodic timer fires. */
static void sample_timer_callback(void *arg)
{
    (void)arg;
    xTaskNotifyGive(s_sensor_task);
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
            (int64_t)(sample_count - 1) * SAMPLE_PERIOD_US;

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
                (int64_t)i * SAMPLE_PERIOD_US;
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

#if CONFIG_SENSORS_BATTERY_ADC_ENABLED
/* Battery conversions run independently so they cannot delay the 250 Hz IMU task. */
static void battery_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    bool battery_error_reported = false;

    for (;;)
    {
        float voltage_v = 0.0f;
        esp_err_t err = read_battery_voltage(&voltage_v);
        const int64_t timestamp_us = esp_timer_get_time();
        publish_battery_reading(err, voltage_v, timestamp_us);

        if (err != ESP_OK && !battery_error_reported)
        {
            ESP_LOGE(TAG, "Battery voltage read failed: %s", esp_err_to_name(err));
            battery_error_reported = true;
        }
        else if (err == ESP_OK && battery_error_reported)
        {
            ESP_LOGI(TAG, "Battery voltage readings recovered");
            battery_error_reported = false;
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BATTERY_SAMPLE_PERIOD_US / 1000));
    }
}
#endif

/* Releases allocated resources if component initialization fails. */
static void cleanup_failed_initialization(void)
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
        if (err == ESP_OK)
        {
            s_sample_timer = NULL;
        }
        else
        {
            ESP_LOGW(TAG, "Failed deleting sample timer during cleanup: %s",
                     esp_err_to_name(err));
        }
    }

#if CONFIG_SENSORS_BATTERY_ADC_ENABLED
    if (s_battery_task != NULL)
    {
        vTaskDelete(s_battery_task);
        s_battery_task = NULL;
    }
#endif
    if (s_sensor_task != NULL)
    {
        vTaskDelete(s_sensor_task);
        s_sensor_task = NULL;
    }

#if CONFIG_SENSORS_BATTERY_ADC_ENABLED
    if (s_battery_cali != NULL)
    {
        err = adc_cali_delete_scheme_line_fitting(s_battery_cali);
        if (err == ESP_OK)
        {
            s_battery_cali = NULL;
        }
        else
        {
            ESP_LOGW(TAG, "Failed deleting battery calibration during cleanup: %s",
                     esp_err_to_name(err));
        }
    }
    if (s_battery_adc != NULL)
    {
        err = adc_oneshot_del_unit(s_battery_adc);
        if (err == ESP_OK)
        {
            s_battery_adc = NULL;
        }
        else
        {
            ESP_LOGW(TAG, "Failed deleting battery ADC during cleanup: %s",
                     esp_err_to_name(err));
        }
    }
#endif

    if (s_mpu6050 != NULL)
    {
        err = i2c_master_bus_rm_device(s_mpu6050);
        if (err == ESP_OK)
        {
            s_mpu6050 = NULL;
        }
        else
        {
            ESP_LOGW(TAG, "Failed removing MPU-6050 during cleanup: %s",
                     esp_err_to_name(err));
        }
    }
    if (s_i2c_bus != NULL && s_mpu6050 == NULL)
    {
        err = i2c_del_master_bus(s_i2c_bus);
        if (err == ESP_OK)
        {
            s_i2c_bus = NULL;
        }
        else
        {
            ESP_LOGW(TAG, "Failed deleting I2C bus during cleanup: %s",
                     esp_err_to_name(err));
        }
    }

    if (s_snapshot_mutex != NULL)
    {
        vSemaphoreDelete(s_snapshot_mutex);
        s_snapshot_mutex = NULL;
    }
    s_snapshot = (sensor_snapshot_t){0};
    s_delayed_timer_periods = 0;
    s_fifo_overflow_count = 0;
}

/* Checks whether a GPIO can safely be used as an I2C output on the classic ESP32. */
static bool is_safe_i2c_gpio(int gpio_num)
{
    const bool is_flash_gpio = gpio_num >= 6 && gpio_num <= 11;
    const bool is_unbonded_gpio = gpio_num == 20 || gpio_num == 24;
    const bool is_strapping_gpio = gpio_num == 0 || gpio_num == 2 ||
                                   gpio_num == 5 || gpio_num == 12 ||
                                   gpio_num == 15;

    return GPIO_IS_VALID_OUTPUT_GPIO(gpio_num) &&
           !is_flash_gpio && !is_unbonded_gpio && !is_strapping_gpio;
}

/* Initializes the bus and sensors, calibrates the gyroscope, and starts the acquisition task and timer. */
esp_err_t sensors_init(void)
{
    bool resources_allocated = s_snapshot_mutex != NULL || s_i2c_bus != NULL ||
                               s_mpu6050 != NULL || s_sensor_task != NULL ||
                               s_sample_timer != NULL;
#if CONFIG_SENSORS_BATTERY_ADC_ENABLED
    resources_allocated = resources_allocated || s_battery_adc != NULL ||
                          s_battery_cali != NULL || s_battery_task != NULL;
#endif
    if (resources_allocated)
    {
        return ESP_ERR_INVALID_STATE;
    }

    s_sample_timer_started = false;
    s_gyro_bias[0] = 0.0f;
    s_gyro_bias[1] = 0.0f;
    s_gyro_bias[2] = 0.0f;
    s_delayed_timer_periods = 0;
    s_fifo_overflow_count = 0;

    const int sda_gpio = CONFIG_SENSORS_I2C_SDA_GPIO;
    const int scl_gpio = CONFIG_SENSORS_I2C_SCL_GPIO;
    if (sda_gpio == scl_gpio ||
        !is_safe_i2c_gpio(sda_gpio) || !is_safe_i2c_gpio(scl_gpio))
    {
        ESP_LOGE(TAG, "Invalid I2C GPIO configuration (SDA=%d, SCL=%d)",
                 CONFIG_SENSORS_I2C_SDA_GPIO, CONFIG_SENSORS_I2C_SCL_GPIO);
        return ESP_ERR_INVALID_ARG;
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
#if CONFIG_SENSORS_BATTERY_ADC_ENABLED
    s_snapshot.battery_enabled = true;
    s_snapshot.battery_error = ESP_ERR_INVALID_STATE;
#endif

    const i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = CONFIG_SENSORS_I2C_SDA_GPIO,
        .scl_io_num = CONFIG_SENSORS_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false,
    };
    esp_err_t err = i2c_new_master_bus(&bus_config, &s_i2c_bus);
    if (err != ESP_OK)
    {
        goto fail;
    }

    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = CONFIG_SENSORS_MPU6050_ADDRESS,
        .scl_speed_hz = 400000,
    };
    err = i2c_master_bus_add_device(s_i2c_bus, &device_config, &s_mpu6050);
    if (err != ESP_OK)
    {
        goto fail;
    }

    err = mpu6050_configure();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "MPU-6050 initialization failed: %s", esp_err_to_name(err));
        goto fail;
    }

#if CONFIG_SENSORS_BATTERY_ADC_ENABLED
    err = battery_adc_init();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Battery ADC initialization failed: %s", esp_err_to_name(err));
        goto fail;
    }
#endif

    err = calibrate_gyro();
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

    if (xTaskCreatePinnedToCore(sensor_task, "sensor_reading", 4096, NULL, 10,
                                &s_sensor_task, 1) != pdPASS)
    {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }
#if CONFIG_SENSORS_BATTERY_ADC_ENABLED
    if (xTaskCreatePinnedToCore(battery_task, "battery_reading", 3072, NULL, 5,
                                &s_battery_task, 1) != pdPASS)
    {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }
#endif

    const esp_timer_create_args_t timer_args = {
        .callback = sample_timer_callback,
        .name = "sensor_sample",
        .dispatch_method = ESP_TIMER_TASK,
    };
    err = esp_timer_create(&timer_args, &s_sample_timer);
    if (err != ESP_OK)
    {
        goto fail;
    }
    err = esp_timer_start_periodic(s_sample_timer, SAMPLE_PERIOD_US);
    if (err != ESP_OK)
    {
        goto fail;
    }
    s_sample_timer_started = true;

    ESP_LOGI(TAG, "MPU-6050 ready; FIFO acquisition at 250 Hz");
    return ESP_OK;

fail:
    cleanup_failed_initialization();
    return err;
}

/* Copies the latest snapshot under a mutex; data validity is indicated by its flags. */
esp_err_t sensors_get_snapshot(sensor_snapshot_t *snapshot)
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
