# Axis convention and MPU-6050 mapping

## 1. Required project body frame

The project convention is retained exactly:

| Axis | Positive direction | Rotation |
| ---- | ------------------ | -------- |
| X    | Front              | Roll     |
| Y    | Right              | Pitch    |
| Z    | Upwards            | Yaw      |

## 2. Physical MPU-6050 mounting assumption

the Driver assumes the chip is mounted with:

- MPU +X pointing Front
- MPU +Y pointing Left
- MPU +Z pointing Upwards

The project body frame is then obtained by inverting the native Y component:

```text
body X = MPU X
body Y = -MPU Y
body Z = MPU Z
```

The same mapping is applied to accelerometer and bias-corrected gyroscope
samples. This mounting assumption must be checked against the actual breakout
board orientation. If the board is mounted differently, change the axis map
in `components/sensors/sensor_fusion.c` before flight testing.

## 3. Accelerometer attitude signs

With acceleration including gravity and the mapped body components
`ax`, `ay`, `az`, the driver computes:

```text
roll_acc  = atan2(-ay, az)
pitch_acc = atan2(ax, sqrt(ay*ay + az*az))
```

These signs make a positive static tilt agree with a right-hand rotation about
body +X (Front) for roll and body +Y (Right) for pitch.

## 4. Gyroscope and Euler-angle integration

The snapshot exposes body angular rates in the project axis order:

```text
p = angular_rate_dps[X]
q = angular_rate_dps[Y]
r = angular_rate_dps[Z]
```

For the project roll `phi` and pitch `theta`, the body-rate-to-Euler-rate
conversion used by the complementary filter is:

```text
phi_dot   = p + sin(phi)*tan(theta)*q - cos(phi)*tan(theta)*r
theta_dot =     cos(phi)*q            + sin(phi)*r
```

The equations are the standard right-handed ZYX kinematics transformed through
the internal right-handed frame `(X, -Y, Z)` and then converted back to the
project's positive pitch convention. They are singular near pitch = +/-90°;
the filter invalidates/reinitializes its attitude estimate in that region.

## 5. Integration with the control architecture

The sensor component is split by responsibility (see `docs/sensing.md`,
section 1, for the file table and module dependencies):

- `components/sensors/mpu6050.c` owns the I2C bus and MPU-6050 configuration
  and FIFO access; `gyro_calibration.c` owns gyro-bias calibration;
  `sensor_acquisition.c` owns timing and the acquisition task;
  `sensor_battery.c` owns battery sampling; `sensor_snapshot.c` owns snapshot
  publication. `sensors.c` only wires them together.
- `components/sensors/sensor_fusion.c` owns raw-to-physical-unit conversion,
  project-axis mapping, saturation detection and complementary roll/pitch
  estimation. Its private interface is `private_include/sensor_fusion.h`.
