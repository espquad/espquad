# Sensing and Sensor Fusion

## 1. Purpose and responsibilities

The `components/sensors` component acquires the physical measurements needed to control the quadcopter and publishes a consistent snapshot. The rest of the firmware can access it without depending on the I2C bus or MPU-6050 implementation details.

The implementation is split into modules, one per part of the sensing chain:

| File                             | Responsibility                                                                                                                                  | Log tag            |
| -------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------- | ------------------ |
| `sensors.c`                      | Public entry points (`sensors_init()`, `sensors_get_snapshot()`), initialization sequence, cleanup after a failed initialization                | `sensors`          |
| `mpu6050.c`                      | MPU-6050 driver: GPIO validation, I2C bus, device registration, register map, configuration, burst reads, FIFO management, FIFO overflow counter | `mpu6050`          |
| `gyro_calibration.c`             | Start-up gyroscope bias calibration (`gyro_calibration_run()`)                                                                                  | `gyro_calibration` |
| `sensor_acquisition.c`           | `sensor_task()`, the 4 ms `esp_timer`, FIFO draining, timestamping, acquisition error handling                                                  | `sensor_acq`       |
| `sensor_battery.c`               | Optional battery measurement: ADC setup, divider conversion, `battery_task()`; compiles to nothing when disabled                                | `sensor_battery`   |
| `sensor_snapshot.c`              | Mutex-protected shared snapshot and its publishers (IMU sample, IMU error, battery reading)                                                     | -                  |
| `sensor_fusion.c`                | Raw-to-physical-unit conversion, mapping to the project axis frame, saturation detection, complementary-filter roll/pitch                       | -                  |
| `include/sensors.h`              | Public API and `sensor_snapshot_t` structure                                                                                                    | -                  |
| `private_include/mpu6050_defs.h` | Hardware-independent MPU-6050 constants (sensitivities, sample period) and `mpu6050_raw_sample_t`                                               | -                  |
| `private_include/*.h`            | Internal API of each module above                                                                                                               | -                  |

The flight controller must not read MPU-6050 registers directly. It should use `sensors_get_snapshot()` and check the validity flags before using the data.

### 1.1 Module structure and dependencies

Only `include/sensors.h` is public. Everything in `private_include/` is internal to the component.

Which module uses which (project modules only):

| Module                 | Depends on                                                  |
| ---------------------- | ----------------------------------------------------------- |
| `sensors.c`            | `mpu6050`, `sensor_snapshot`, `sensor_battery`, `gyro_calibration`, `sensor_acquisition` |
| `sensor_acquisition.c` | `mpu6050`, `sensor_fusion`, `sensor_snapshot`               |
| `gyro_calibration.c`   | `mpu6050`                                                   |
| `sensor_battery.c`     | `sensor_snapshot`                                           |
| `mpu6050.c`            | -                                                           |
| `sensor_snapshot.c`    | -                                                           |
| `sensor_fusion.c`      | -                                                           |

Dependency rules:

- `mpu6050.c` is the only file that touches the I2C bus and MPU-6050 registers.
- `sensor_fusion.c` includes only `mpu6050_defs.h` and the public header, so it does not depend on ESP-IDF drivers or on the bus.
- `sensor_acquisition.c` and `sensor_battery.c` write to the shared snapshot only through `sensor_snapshot_publish_*()`; the mutex never leaves `sensor_snapshot.c`.
- `sensors.c` is the only file that knows the initialization order; the other modules do not call each other's `init`.

State ownership:

| State                                                              | Owner                    |
| ------------------------------------------------------------------ | ------------------------ |
| I2C bus and MPU-6050 device handles, FIFO overflow counter         | `mpu6050.c`              |
| Sample timer, sensor task, gyro bias copy, delayed-period counter  | `sensor_acquisition.c`   |
| ADC unit, calibration handle, battery task                         | `sensor_battery.c`       |
| Snapshot and its mutex                                             | `sensor_snapshot.c`      |
| Filter state (roll/pitch)                                          | local to `sensor_task()` |

Lifecycle convention: every module that allocates resources provides a `deinit`/`stop` function that is **idempotent and best-effort**. It can be called after a partial initialization, logs a warning if a release call fails, and always resets the module's handles. Modules never track "in use" state for other modules.

## 2. Sensor and measured quantities

The sensor is the _MPU-6050_, which integrates a three-axis accelerometer, a three-axis gyroscope, a temperature sensor, and an I2C interface.

The accelerometer measures specific acceleration along its three axes. When stationary, it also measures the component due to gravity, so the vector magnitude is approximately `1 g` when the device is not moving or undergoing significant acceleration.

The gyroscope measures angular velocity about its three axes. It does not directly provide an angle: estimating orientation requires integrating angular velocity over time and correcting drift using a reference measurement. In this project, the accelerometer provides that correction for roll and pitch.

| Quantity           | Project symbols | Output units |
| ------------------ | --------------- | ------------ |
| Acceleration       | X, Y, Z         | m/s²         |
| Angular velocity   | X, Y, Z         | °/s          |
| Temperature        | —               | °C           |
| Estimated attitude | roll, pitch     | degrees      |

The MPU-6050 does not include a magnetometer. Therefore, this implementation cannot determine an absolute heading: absolute yaw is unavailable. Angular velocity about Z (`angular_rate_dps[2]`) is available.

## 3. Project axis convention

The convention is defined in `docs/axis-convention.md` and `docs/structure.txt`. Sensors, state, controllers, and mixer must all follow it.

| Project axis | Positive direction | Positive rotation |
| ------------ | ------------------ | ----------------- |
| X            | Front              | Roll              |
| Y            | Right              | Pitch             |
| Z            | Upwards            | Yaw               |

## 4. Hardware and I2C configuration

The bus is created by `mpu6050_init()` (called from `sensors_init()`) using the ESP-IDF I2C master API.

Default configuration from `Kconfig`:

| Parameter         |     Default |
| ----------------- | ----------: |
| Controller        | `I2C_NUM_0` |
| SDA               |     GPIO 21 |
| SCL               |     GPIO 22 |
| MPU-6050 address  |      `0x68` |
| I2C clock         |     400 kHz |
| Internal pull-ups |    Disabled |

The configurable address is `0x68` or `0x69`, depending on the AD0 pin level. The driver checks the `WHO_AM_I` register (`0x75`) and requires the value `0x68`; initialization fails otherwise.

### 4.1 Electrical requirements

- SDA and SCL require external pull-ups to 3.3 V.
- Check that any pull-ups already present on the breakout board do not pull the bus up to 5 V.
- The ESP32 and IMU must share a common ground.
- The selected GPIOs must be compatible with the ESP32 model in use. The driver rejects unusable pins, flash pins, and strapping pins through the `is_safe_i2c_gpio()` (`mpu6050.c`) check.

## 5. MPU-6050 configuration

As the last step of `mpu6050_init()`, the driver checks `WHO_AM_I` first, then writes these registers:

| Register                |  Value | Effect                                   |
| ----------------------- | -----: | ---------------------------------------- |
| `PWR_MGMT_1` (`0x6B`)   | `0x01` | Wake from sleep and select the PLL clock |
| `PWR_MGMT_2` (`0x6C`)   | `0x00` | Enable all sensor axes                   |
| `CONFIG` (`0x1A`)       | `0x03` | Set the DLPF to level 3                  |
| `SMPLRT_DIV` (`0x19`)   | `0x03` | Sample-rate divider                      |
| `GYRO_CONFIG` (`0x1B`)  | `0x10` | Gyroscope full scale ±1000 °/s           |
| `ACCEL_CONFIG` (`0x1C`) | `0x10` | Accelerometer full scale ±8 g            |

With the DLPF enabled, the base rate used by the divider is 1 kHz. A divider value of 3 produces:

$$
f_s = \frac{1000}{1+3}=250\ \text{Hz}
$$

The nominal interval between samples is:

$$
T_s = \frac{1}{250}=0{,}004\ \text{s}=4000\ \mu s
$$

### 5.1 Scale factors

With the full-scale ranges configured by the driver:

- accelerometer ±8 g: `4096 LSB/g`;
- gyroscope ±1000 °/s: `32.8 LSB/(°/s)`.

These factors are part of the configuration: if the register full-scale ranges change, the sensitivity constants in `private_include/mpu6050_defs.h` (shared by `sensor_fusion.c` and the calibration) must also be updated.

## 6. Raw sample acquisition

### 6.1 Register burst read

The `mpu6050_read_raw_sample()` function reads 14 consecutive bytes starting at `ACCEL_XOUT_H` (`0x3B`). The sequence is:

| Bytes | Contents        |
| ----: | --------------- |
|   0–1 | Accelerometer X |
|   2–3 | Accelerometer Y |
|   4–5 | Accelerometer Z |
|   6–7 | Temperature     |
|   8–9 | Gyroscope X     |
| 10–11 | Gyroscope Y     |
| 12–13 | Gyroscope Z     |

Each value is a signed 16-bit two's-complement integer transmitted in big-endian order. `decode_i16_be()` reconstructs the value:

```c
(int16_t)(((uint16_t)data[0] << 8) | data[1])
```

This burst read is used during initial calibration.

### 6.2 FIFO during normal operation

After calibration, normal acquisition uses the MPU-6050's internal FIFO. `mpu6050_fifo_enable()`:

1. Temporarily disables the FIFO sources.
2. Resets the FIFO.
3. Enables the FIFO in the `USER_CTRL` register.
4. Enables the accelerometer, temperature, and all three gyroscope axes using `FIFO_EN = 0xF8`.

Each FIFO frame is 14 bytes and uses the same order as the burst read.

`mpu6050_fifo_get_sample_count()` reads `FIFO_COUNTH/FIFO_COUNTL`, checks the overflow bit in `INT_STATUS`, and verifies that the byte count does not exceed the FIFO capacity assumed by the driver (1024 bytes). The number of complete frames is:

$$
N = \left\lfloor\frac{\text{FIFO\_bytes}}{14}\right\rfloor
$$

The task extracts all available complete frames. If it detects an overflow, it increments `fifo_overflow_count`, resets the FIFO, and reports the error: lost samples cannot be recovered.

## 7. Timing and FreeRTOS tasks

`MPU6050_SAMPLE_PERIOD_US` (`mpu6050_defs.h`) is 4000 µs. A periodic `esp_timer` (`sensor_acquisition.c`) notifies `sensor_task()` every 4 ms. The timer callback does not perform I2C reads; it only notifies the task using `xTaskNotifyGive()`.

The task (`sensor_reading`, pinned to core 1, priority 10) runs these steps:

1. Waits for a notification.
2. Checks the number of frames in the FIFO.
3. Reads all available frames.
4. Assigns an estimated timestamp to each frame.
5. Calls `sensor_fusion_process()`.
6. Publishes each processed sample with `sensor_snapshot_publish_imu_sample()`, which keeps the battery fields that the battery task updates concurrently.

FreeRTOS notifications can coalesce if the task is delayed. The FIFO retains samples until an overflow occurs; `delayed_timer_periods` counts coalesced periodic notifications.

### 7.1 Timestamps

When `N` samples are found, the code uses `esp_timer_get_time()` as the timestamp of the most recently read sample and reconstructs earlier timestamps by subtracting nominal intervals of 4000 µs:

$$
t_{first}=t_{latest}-(N-1)T_s
$$

$$
t_i=t_{first}+iT_s
$$

This is an **estimate based on the nominal period**, not an individual hardware timestamp generated by the MPU-6050 for each frame. Accuracy therefore depends on the regularity of the sample rate and on when the task reads the FIFO. After a FIFO or read error, the time reference and filter are reset.

## 8. Gyroscope calibration

Calibration is performed by `gyro_calibration_run()` (`gyro_calibration.c`) during `sensors_init()`, before FIFO acquisition is enabled.

Implemented procedure:

1. Acquire 100 samples using burst reads.
2. Wait 10 ms between reads.
3. Verify that acceleration magnitude is between 0.75 g and 1.25 g.
4. Reject saturated gyroscope samples (`INT16_MIN` or `INT16_MAX`).
5. Calculate the mean and standard deviation for each axis.
6. Reject calibration if the standard deviation exceeds 2 °/s.

For each axis:

$$
b=\frac{1}{N}\sum_{i=1}^{N}g_i
$$

The bias `b` is stored in raw LSB and subtracted during conversion:

$$
\omega_{dps}=\frac{gyro_{raw}-b}{32.8}
$$

Calibration nominally takes about one second, in addition to transaction and startup time. **The IMU must remain stationary during this phase**: the driver cannot distinguish real rotation from an offset if the device moves while samples are being averaged.

This procedure calibrates gyroscope bias. It does not perform a full calibration of accelerometer offsets, scale factors, or misalignment.

## 9. Physical-unit conversion and axis mapping

This section is implemented by `sensor_fusion_process()`.

### 9.1 Accelerometer

First, convert raw values to g:

$$
a_g[i]=\frac{accel_{raw}[i]}{4096}
$$

Then convert them to m/s²:

$$
a_{m/s^2}[i]=a_g[i]\cdot 9.80665
$$

The published value includes gravity. It is not a linear-acceleration measurement with gravity removed.

### 9.2 Gyroscope

For each axis:

$$
\omega_{dps}[i]=\frac{gyro_{raw}[i]-bias[i]}{32.8}
$$

The result is bias-corrected angular velocity in degrees per second.

### 9.3 Frame conversion

After converting units, the code inverts the Y component of both acceleration and angular velocity:

```c
body_x =  mpu_x;
body_y = -mpu_y;
body_z =  mpu_z;
```

The arrays exposed through the public API always use project-frame order: `[0]=X/Front`, `[1]=Y/Right`, `[2]=Z/Up`.

## 10. Roll and pitch estimation

The sensor-fusion module maintains an internal `sensor_fusion_t` state containing `roll_deg`, `pitch_deg`, and `initialized`. It does not estimate absolute yaw.

### 10.1 Accelerometer trust check

The module calculates the acceleration-vector magnitude after axis mapping:

$$
|a|=\sqrt{a_x^2+a_y^2+a_z^2}
$$

The accelerometer is considered reliable for attitude correction only when:

$$
0.85g \le |a| \le 1.15g
$$

Outside this range, the accelerometer sample is not used to correct roll and pitch. The gyroscope continues to provide the prediction if its measurement and timing are valid.

This check is a heuristic: a magnitude near 1 g does not, by itself, guarantee the absence of dynamic acceleration or vibration.

### 10.2 Angles derived from the accelerometer

When the acceleration vector is considered reliable:

$$
roll_{acc}=\operatorname{atan2}(-a_y,a_z)
$$

$$
pitch_{acc}=\operatorname{atan2}\left(a_x,\sqrt{a_y^2+a_z^2}\right)
$$

The `atan2f()` functions return radians; the code converts them to degrees by multiplying by approximately `57.29578`.

The signs follow the documented frame: positive roll about +X/Front and positive pitch about +Y/Right.

### 10.3 Gyroscope integration

The time between samples is derived from their timestamps:

$$
\Delta t=\frac{t_i-t_{i-1}}{10^6}
$$

The filter accepts a positive interval no greater than 0.1 s. An invalid interval resets attitude initialization.

The body rates `p`, `q`, and `r` are taken from `angular_rate_dps[X,Y,Z]` and converted to rad/s. For the project's left-handed frame, the code uses:

$$
\dot{\phi}=p+\sin(\phi)\tan(\theta)q-\cos(\phi)\tan(\theta)r
$$

$$
\dot{\theta}=\cos(\phi)q+\sin(\phi)r
$$

Here, `phi` is roll and `theta` is pitch. The equations are implemented in `sensor_fusion.c`; they must not be replaced with equations from a right-handed frame without re-deriving the axis and sign transformations.

The prediction is:

$$
\phi_{pred}=\phi_{prev}+\dot{\phi}\Delta t
$$

$$
\theta_{pred}=\theta_{prev}+\dot{\theta}\Delta t
$$

### 10.4 Complementary filter

The filter combines the gyroscope prediction with the accelerometer estimate. Its time constant is:

$$
\tau=0.198\ s
$$

The gyroscope weight is calculated from the actual sample interval:

$$
\alpha=e^{-\Delta t/\tau}
$$

When the accelerometer is considered reliable:

$$
\phi=\phi_{pred}+(1-\alpha)\,wrap(\phi_{acc}-\phi_{pred})
$$

$$
\theta=\theta_{pred}+(1-\alpha)\,wrap(\theta_{acc}-\theta_{pred})
$$

`wrap()` is implemented using `remainderf(..., 360)` to select the shortest angular difference. If the accelerometer is not considered reliable, the filter uses only the gyroscope prediction.

At startup or after a reset, the estimate is initialized from the accelerometer only when its vector is considered reliable. The code also handles the Euler singularity when `abs(cos(pitch)) < 0.1`: in this region, the attitude estimate is invalidated and must be reinitialized.

## 11. Saturation and validity

The module checks whether any raw value reaches `INT16_MIN` or `INT16_MAX`. If so, it sets the `accelerometer_saturated` and `gyroscope_saturated` flags.

A saturated value is clipped at the sensor's full-scale limit and no longer accurately represents the physical quantity.

The snapshot distinguishes between:

- `imu_valid`: the IMU sample was acquired and processed;
- `attitude_valid`: the roll/pitch estimate is initialized and the gyroscope is not saturated;
- `imu_error`: acquisition status or error;
- `fifo_overflow_count`: number of detected FIFO overflows;
- `delayed_timer_periods`: number of coalesced timer notifications.

`attitude_valid` does not replace checking the saturation flags: consumers must explicitly check both flags, especially `accelerometer_saturated`, before using measurements as control inputs. On a FIFO or read error, the code invalidates the IMU sample, resets the filter, and clears the time reference.

## 12. Public API and flight-controller integration

The public interface is defined in `components/sensors/include/sensors.h`.

### 12.1 Initialization

```c
esp_err_t err = sensors_init();
```

`sensors_init()` runs these steps in order and stops at the first failure:

1. `mpu6050_init()`: validates the GPIOs, creates the I2C bus, adds the MPU-6050 to the bus, verifies and configures the sensor.
2. `sensor_snapshot_init()`: creates the snapshot mutex and the initial "no valid data" snapshot.
3. `sensor_battery_init()`: configures the ADC (no-op if battery measurement is disabled).
4. `gyro_calibration_run()`: calibrates the gyroscope bias.
5. `mpu6050_fifo_enable()`: enables the FIFO.
6. `sensor_battery_start()`: starts the battery task (no-op if disabled).
7. `sensor_acquisition_start()`: creates the IMU task and the periodic timer; acquisition starts here.

Return values:

- `ESP_OK`: the component is running.
- `ESP_ERR_INVALID_STATE`: `sensors_init()` was already called successfully. There is no public deinitialization function.
- Any other error: the failing step's error code (for example `ESP_ERR_INVALID_ARG` for unsafe I2C GPIOs, `ESP_ERR_NOT_FOUND` for a wrong `WHO_AM_I`, `ESP_ERR_INVALID_STATE` for a rejected calibration).

Failure handling: if a step fails, everything allocated so far is released on a best-effort basis. A resource whose release call fails is logged and dropped, not kept, so a failed `sensors_init()` can always be retried. In that rare case the resource that could not be released is leaked.

### 12.2 Reading the snapshot

```c
sensor_snapshot_t snapshot;
esp_err_t err = sensors_get_snapshot(&snapshot);
```

The function copies the snapshot while holding a mutex. It may return `ESP_ERR_INVALID_ARG` (null pointer), `ESP_ERR_INVALID_STATE` (component not initialized, or initialization failed), or `ESP_ERR_TIMEOUT` (mutex not obtained within 100 ms); callers must check the return value before reading the structure. The function is implemented by `sensor_snapshot_get()`.

Main fields:

| Field                     | Meaning                                                    |
| ------------------------- | ---------------------------------------------------------- |
| `timestamp_us`            | Estimated sample timestamp, in microseconds                |
| `acceleration_m_s2[3]`    | X/Y/Z acceleration in the project frame, including gravity |
| `angular_rate_dps[3]`     | Bias-corrected X/Y/Z angular velocity                      |
| `temperature_c`           | Temperature converted from the MPU register                |
| `roll_deg`                | Estimated roll                                             |
| `pitch_deg`               | Estimated pitch                                            |
| `imu_valid`               | IMU sample validity                                        |
| `attitude_valid`          | Roll/pitch estimate validity                               |
| `accelerometer_saturated` | At least one accelerometer axis is at its limit            |
| `gyroscope_saturated`     | At least one gyroscope axis is at its limit                |
| `fifo_overflow_count`     | Detected overflows                                         |
| `delayed_timer_periods`   | Coalesced timer notifications                              |

Conceptual usage example:

```c
sensor_snapshot_t imu;
esp_err_t err = sensors_get_snapshot(&imu);

if (err == ESP_OK &&
    imu.imu_valid &&
    imu.attitude_valid &&
    !imu.accelerometer_saturated &&
    !imu.gyroscope_saturated)
{
    /* Outer loop: use imu.roll_deg and imu.pitch_deg. */
    /* Inner loop: use imu.angular_rate_dps[0..2]. */
}
else
{
    /* Do not use invalid or stale data: apply the failsafe policy. */
}
```

## 13. Optional battery measurement

Battery measurement is disabled by default (`CONFIG_SENSORS_BATTERY_ADC_ENABLED=n`).

When enabled:

- Uses ADC1, avoiding the conflict with Wi-Fi typically associated with ADC2.
- Accepts GPIO 32–39 on the classic ESP32.
- Uses 12 dB attenuation and line-fitting calibration.
- Performs 16 ADC conversions and averages them.
- Updates the measurement every 100 ms in a separate task (`battery_reading`, core 1, priority 5), so it cannot delay the IMU task.
- Reconstructs battery voltage from the resistive divider.

With `Rtop` between battery positive and the ADC pin, and `Rbottom` between the ADC pin and ground:

$$
V_{batt}=V_{pin}\frac{R_{top}+R_{bottom}}{R_{bottom}}
$$

The code lives in `sensor_battery.c`. When the option is disabled, the file compiles to nothing and the `sensor_battery_*()` functions are empty inline stubs in `sensor_battery.h`, so no other file needs `#if`.

Results are published with `sensor_snapshot_publish_battery()` into these snapshot fields, which are meaningful only when `battery_enabled` is true:

| Field                  | Meaning                                         |
| ---------------------- | ----------------------------------------------- |
| `battery_enabled`      | Battery measurement is compiled in              |
| `battery_valid`        | The latest reading succeeded                    |
| `battery_error`        | Status or error of the latest reading           |
| `battery_voltage_v`    | Last valid battery voltage                      |
| `battery_timestamp_us` | Timestamp of the last valid reading             |
