idf_component_register(SRCS "sensors.c"
                            "sensor_acquisition.c"
                            "sensor_battery.c"
                            "sensor_fusion.c"
                            "sensor_snapshot.c"
                            "mpu6050.c"
                            "gyro_calibration.c"
                    REQUIRES esp_adc esp_driver_gpio esp_driver_i2c esp_timer
                    INCLUDE_DIRS "include"
                    PRIV_INCLUDE_DIRS "private_include")
