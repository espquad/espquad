#include "mpu6050.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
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
#define MPU6050_FIFO_PACKET_SIZE 14
#define MPU6050_FIFO_CAPACITY_BYTES 1024

static const char *TAG = "mpu6050";

static i2c_master_bus_handle_t s_i2c_bus;
static i2c_master_dev_handle_t s_mpu6050;
static uint32_t s_fifo_overflow_count;

uint32_t mpu6050_get_fifo_overflow_count(void)
{
    return s_fifo_overflow_count;
}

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

/* Decodes a 14-byte accel/temp/gyro frame (burst read or FIFO packet). */
static void decode_sample(const uint8_t data[MPU6050_FIFO_PACKET_SIZE],
                          mpu6050_raw_sample_t *sample)
{
    for (size_t axis = 0; axis < 3; ++axis)
    {
        sample->accel[axis] = decode_i16_be(&data[axis * 2]);
    }
    sample->temperature = decode_i16_be(&data[6]);
    for (size_t axis = 0; axis < 3; ++axis)
    {
        sample->gyro[axis] = decode_i16_be(&data[8 + axis * 2]);
    }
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

esp_err_t mpu6050_init(void)
{
    if (s_i2c_bus != NULL || s_mpu6050 != NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }
    s_fifo_overflow_count = 0;

    /* Reject unsafe pins before allocating anything. */
    const int sda_gpio = CONFIG_SENSORS_I2C_SDA_GPIO;
    const int scl_gpio = CONFIG_SENSORS_I2C_SCL_GPIO;
    if (sda_gpio == scl_gpio ||
        !is_safe_i2c_gpio(sda_gpio) || !is_safe_i2c_gpio(scl_gpio))
    {
        ESP_LOGE(TAG, "Invalid I2C GPIO configuration (SDA=%d, SCL=%d)",
                 CONFIG_SENSORS_I2C_SDA_GPIO, CONFIG_SENSORS_I2C_SCL_GPIO);
        return ESP_ERR_INVALID_ARG;
    }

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
        return err;
    }

    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = CONFIG_SENSORS_MPU6050_ADDRESS,
        .scl_speed_hz = 400000,
    };
    err = i2c_master_bus_add_device(s_i2c_bus, &device_config, &s_mpu6050);
    if (err != ESP_OK)
    {
        return err;
    }

    err = mpu6050_configure();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "MPU-6050 initialization failed: %s", esp_err_to_name(err));
    }
    return err;
}

void mpu6050_deinit(void)
{
    esp_err_t err;

    if (s_mpu6050 != NULL)
    {
        err = i2c_master_bus_rm_device(s_mpu6050);
        if (err != ESP_OK)
        {
            ESP_LOGW(TAG, "Failed removing MPU-6050 during cleanup: %s",
                     esp_err_to_name(err));
        }
        s_mpu6050 = NULL;
    }
    if (s_i2c_bus != NULL)
    {
        err = i2c_del_master_bus(s_i2c_bus);
        if (err != ESP_OK)
        {
            ESP_LOGW(TAG, "Failed deleting I2C bus during cleanup: %s",
                     esp_err_to_name(err));
        }
        s_i2c_bus = NULL;
    }
    s_fifo_overflow_count = 0;
}

/* Acquires and decodes accelerometer, temperature, and gyroscope data in one I2C burst. */
esp_err_t mpu6050_read_raw_sample(mpu6050_raw_sample_t *sample)
{
    uint8_t data[14];
    esp_err_t err = mpu6050_read_registers(MPU6050_REG_ACCEL_XOUT_H,
                                           data, sizeof(data));
    if (err != ESP_OK)
    {
        return err;
    }

    decode_sample(data, sample);
    return ESP_OK;
}

/* Enables the FIFO for accelerometer, temperature, and all three gyroscope axes. */
esp_err_t mpu6050_fifo_enable(void)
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
esp_err_t mpu6050_fifo_get_sample_count(size_t *sample_count)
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
esp_err_t mpu6050_read_fifo_sample(mpu6050_raw_sample_t *sample)
{
    uint8_t data[MPU6050_FIFO_PACKET_SIZE];
    esp_err_t err = mpu6050_read_registers(MPU6050_REG_FIFO_R_W,
                                           data, sizeof(data));
    if (err != ESP_OK)
    {
        const esp_err_t reset_err = mpu6050_fifo_enable();
        return reset_err == ESP_OK ? err : reset_err;
    }

    decode_sample(data, sample);
    return ESP_OK;
}
