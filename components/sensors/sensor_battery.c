#include "sensor_battery.h"

#if CONFIG_SENSORS_BATTERY_ADC_ENABLED

#include <stddef.h>
#include <stdint.h>

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "sensor_snapshot.h"

#define BATTERY_SAMPLE_PERIOD_US 100000
#define BATTERY_ADC_SAMPLES 16

static const char *TAG = "sensor_battery";

static TaskHandle_t s_battery_task;
static adc_oneshot_unit_handle_t s_battery_adc;
static adc_cali_handle_t s_battery_cali;
static adc_channel_t s_battery_channel;

/* Configures the ADC and voltage calibration; accepts ADC1 pins only. */
esp_err_t sensor_battery_init(void)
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
        sensor_snapshot_publish_battery(err, voltage_v, timestamp_us);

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

esp_err_t sensor_battery_start(void)
{
    if (xTaskCreatePinnedToCore(battery_task, "battery_reading", 3072, NULL, 5,
                                &s_battery_task, 1) != pdPASS)
    {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void sensor_battery_deinit(void)
{
    esp_err_t err;

    if (s_battery_task != NULL)
    {
        vTaskDelete(s_battery_task);
        s_battery_task = NULL;
    }
    if (s_battery_cali != NULL)
    {
        err = adc_cali_delete_scheme_line_fitting(s_battery_cali);
        if (err != ESP_OK)
        {
            ESP_LOGW(TAG, "Failed deleting battery calibration during cleanup: %s",
                     esp_err_to_name(err));
        }
        s_battery_cali = NULL;
    }
    if (s_battery_adc != NULL)
    {
        err = adc_oneshot_del_unit(s_battery_adc);
        if (err != ESP_OK)
        {
            ESP_LOGW(TAG, "Failed deleting battery ADC during cleanup: %s",
                     esp_err_to_name(err));
        }
        s_battery_adc = NULL;
    }
}

#endif /* CONFIG_SENSORS_BATTERY_ADC_ENABLED */
