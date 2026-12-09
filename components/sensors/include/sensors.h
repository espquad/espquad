#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    int64_t timestamp_us;
    /* Estimated timestamp of the latest FIFO sample, in esp_timer_get_time() us. */
    /* Coalesced timer periods; FIFO keeps samples unless an overflow is reported. */
    uint32_t delayed_timer_periods;
    /* Number of FIFO overflows; each overflow means IMU samples were lost. */
    uint32_t fifo_overflow_count;
    /*
     * Axis order is the project body frame: X=Front, Y=Right, Z=Up.
     * Acceleration includes gravity and is expressed in m/s^2.
     * Angular velocity is bias-corrected, in degrees/s, positive by the
     * right-hand rule about each project axis.
     */
    float acceleration_m_s2[3];
    float angular_rate_dps[3];
    float temperature_c;
    /* Roll about +X and pitch about +Y (Right), in project sign convention. */
    float roll_deg;
    float pitch_deg;
    float battery_voltage_v;
    int64_t battery_timestamp_us;
    bool imu_valid;
    bool attitude_valid;
    bool accelerometer_saturated;
    bool gyroscope_saturated;
    /* Battery fields are meaningful only when battery_enabled is true. */
    bool battery_enabled;
    bool battery_valid;
    esp_err_t imu_error;
    esp_err_t battery_error;
} sensor_snapshot_t;

/**
 * Initializes the MPU-6050, calibrates the gyroscope, and starts periodic acquisition.
 * The sensor must remain stationary during calibration.
 *
 * @return ESP_OK if the sensor is configured; otherwise, the corresponding error code.
 */
esp_err_t sensors_init(void);
/**
 * Copies the latest snapshot in a thread-safe manner.
 *
 * @param snapshot Destination for the copy; must not be NULL.
 * @return ESP_OK if the copy succeeds; otherwise, an error code.
 *         Check the snapshot validity flags before using its data.
 */
esp_err_t sensors_get_snapshot(sensor_snapshot_t *snapshot);

#ifdef __cplusplus
}
#endif
