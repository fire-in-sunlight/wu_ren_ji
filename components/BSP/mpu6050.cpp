
#include "mpu6050.h"
#include "config.h"

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include <math.h>
#include <stddef.h>

static const char *TAG = "MPU6050";

static i2c_master_bus_handle_t g_bus_handle = NULL;
static i2c_master_dev_handle_t g_dev_handle = NULL;

// 初始化 I2C 总线和 MPU6050 设备
static esp_err_t i2c_master_init(void)
{
    if (g_dev_handle != NULL) {
        return ESP_OK;
    }

    i2c_master_bus_config_t bus_config = {};
    bus_config.i2c_port = I2C_NUM_0;
    bus_config.sda_io_num = MPU6050_SDA;
    bus_config.scl_io_num = MPU6050_SCL;
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;
    bus_config.flags.enable_internal_pullup = true;

    esp_err_t ret = i2c_new_master_bus(&bus_config, &g_bus_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus init failed: %s", esp_err_to_name(ret));
        g_bus_handle = NULL;
        return ret;
    }

    i2c_device_config_t dev_config = {};
    dev_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_config.device_address = MPU6050_ADDR;
    dev_config.scl_speed_hz = 100000;

    ret = i2c_master_bus_add_device(
        g_bus_handle, &dev_config, &g_dev_handle
    );

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Add MPU6050 device failed: %s",
                 esp_err_to_name(ret));
        i2c_del_master_bus(g_bus_handle);
        g_bus_handle = NULL;
        g_dev_handle = NULL;
        return ret;
    }

    return ESP_OK;
}

static esp_err_t mpu_read_reg(uint8_t reg, uint8_t *data)
{
    if (g_dev_handle == NULL || data == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    return i2c_master_transmit_receive(
        g_dev_handle, &reg, 1, data, 1, 1000
    );
}

static esp_err_t mpu_write_reg(uint8_t reg, uint8_t data)
{
    if (g_dev_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t buf[2] = {reg, data};

    return i2c_master_transmit(
        g_dev_handle, buf, sizeof(buf), 1000
    );
}

// MPU6050 初始化
esp_err_t MPU6050_Init(void)
{
    esp_err_t ret = i2c_master_init();
    if (ret != ESP_OK) {
        return ret;
    }

    // 检查设备身份
    uint8_t whoami = 0;
    ret = mpu_read_reg(0x75, &whoami);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "WHO_AM_I read failed: %s",
                 esp_err_to_name(ret));
        return ret;
    }

    if (whoami != 0x68) {
        ESP_LOGE(TAG, "Unexpected WHO_AM_I: 0x%02X", whoami);
        return ESP_ERR_NOT_FOUND;
    }

    // 软复位
    ret = mpu_write_reg(0x6B, 0x80);
    if (ret != ESP_OK) return ret;

    vTaskDelay(pdMS_TO_TICKS(100));

    // 唤醒，选择 X 轴陀螺仪 PLL 作为时钟源
    ret = mpu_write_reg(0x6B, 0x01);
    if (ret != ESP_OK) return ret;

    // 采样率分频：1000 / (1 + 4) = 200Hz
    ret = mpu_write_reg(0x19, 4);
    if (ret != ESP_OK) return ret;

    // 数字低通滤波器
    ret = mpu_write_reg(0x1A, 0x03);
    if (ret != ESP_OK) return ret;

    // 陀螺仪量程：±2000°/s
    ret = mpu_write_reg(0x1B, 0x18);
    if (ret != ESP_OK) return ret;

    // 加速度计量程：±2g
    ret = mpu_write_reg(0x1C, 0x00);
    if (ret != ESP_OK) return ret;

    ESP_LOGI(TAG, "MPU6050 initialized successfully");
    return ESP_OK;
}

// 连续读取 14 字节传感器数据
esp_err_t MPU6050_ReadRaw(MPU6050_RawData_t *raw)
{
    if (raw == NULL || g_dev_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t reg = 0x3B;
    uint8_t buf[14] = {};

    esp_err_t ret = i2c_master_transmit_receive(
        g_dev_handle, &reg, 1, buf, sizeof(buf), 1000
    );

    if (ret != ESP_OK) {
        return ret;
    }

    raw->ax = (int16_t)((uint16_t)buf[0] << 8 | buf[1]);
    raw->ay = (int16_t)((uint16_t)buf[2] << 8 | buf[3]);
    raw->az = (int16_t)((uint16_t)buf[4] << 8 | buf[5]);

    raw->temp = (int16_t)((uint16_t)buf[6] << 8 | buf[7]);

    raw->gx = (int16_t)((uint16_t)buf[8] << 8 | buf[9]);
    raw->gy = (int16_t)((uint16_t)buf[10] << 8 | buf[11]);
    raw->gz = (int16_t)((uint16_t)buf[12] << 8 | buf[13]);

    return ESP_OK;
}

// 原始值转换为物理单位
void MPU6050_Convert(const MPU6050_RawData_t *raw,
                     float *ax, float *ay, float *az,
                     float *gx, float *gy, float *gz)
{
    if (raw == NULL ||
        ax == NULL || ay == NULL || az == NULL ||
        gx == NULL || gy == NULL || gz == NULL) {
        return;
    }

    // ±2g：16384 LSB/g
    *ax = raw->ax / 16384.0f;
    *ay = raw->ay / 16384.0f;
    *az = raw->az / 16384.0f;

    // ±2000°/s：16.4 LSB/(°/s)
    *gx = raw->gx / 16.4f;
    *gy = raw->gy / 16.4f;
    *gz = raw->gz / 16.4f;
}

// 陀螺仪零偏校准
esp_err_t MPU6050_Calibrate(MPU6050_Calib_t *calib, int samples)
{
    if (calib == NULL || samples <= 0) {
        return ESP_ERR_INVALID_ARG;
    }

    float sum_gx = 0.0f;
    float sum_gy = 0.0f;
    float sum_gz = 0.0f;

    for (int i = 0; i < samples; i++) {
        MPU6050_RawData_t raw = {};

        esp_err_t ret = MPU6050_ReadRaw(&raw);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Calibration read failed at sample %d", i);
            return ret;
        }

        sum_gx += raw.gx;
        sum_gy += raw.gy;
        sum_gz += raw.gz;

        vTaskDelay(pdMS_TO_TICKS(5));
    }

    calib->gx_offset = sum_gx / samples / 16.4f;
    calib->gy_offset = sum_gy / samples / 16.4f;
    calib->gz_offset = sum_gz / samples / 16.4f;

    ESP_LOGI(TAG, "Gyro calibration completed");
    return ESP_OK;
}


// 互补滤波姿态解算
void Attitude_Update(Attitude_t *att,
                     float ax, float ay, float az,
                     float gx, float gy, float gz, float dt)
{
    if (att == NULL || !isfinite(dt) || dt <= 0.0f || dt > 0.2f) {
        return;
    }

    if (!isfinite(ax) || !isfinite(ay) || !isfinite(az) ||
        !isfinite(gx) || !isfinite(gy) || !isfinite(gz)) {
        return;
    }

    // 1. 加速度计计算姿态角
    float accel_roll =
        atan2f(ay, az) * 57.2957795f;

    float accel_pitch =
        atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2957795f;

    // 2. 当前姿态角转换为弧度
    float roll_rad = att->roll * 0.0174532925f;
    float pitch_rad = att->pitch * 0.0174532925f;

    // 3. 陀螺仪角速度转换为欧拉角变化率
    float sin_roll = sinf(roll_rad);
    float cos_roll = cosf(roll_rad);
    float sin_pitch = sinf(pitch_rad);
    float cos_pitch = cosf(pitch_rad);

    // 避免接近 ±90° 时出现数值奇异
    if (fabsf(cos_pitch) < 0.1f) {
        cos_pitch = (cos_pitch >= 0.0f) ? 0.1f : -0.1f;
    }

    float tan_pitch = sin_pitch / cos_pitch;

    float roll_rate =
        gx + sin_roll * tan_pitch * gy
           + cos_roll * tan_pitch * gz;

    float pitch_rate =
        cos_roll * gy - sin_roll * gz;

    // 4. 陀螺仪积分
    float gyro_roll = att->roll + roll_rate * dt;
    float gyro_pitch = att->pitch + pitch_rate * dt;

    // 5. 互补滤波
    const float alpha = 0.98f;

    att->roll =
        alpha * gyro_roll + (1.0f - alpha) * accel_roll;

    att->pitch =
        alpha * gyro_pitch + (1.0f - alpha) * accel_pitch;

    // 6. Roll 角度限制到 -180° ~ 180°
    while (att->roll > 180.0f) {
        att->roll -= 360.0f;
    }

    while (att->roll < -180.0f) {
        att->roll += 360.0f;
    }
}

