#include "adxl345.h"
#include <stdio.h>
#include "driver/i2c.h"
#include "esp_log.h"

// ========================================================
// HARDWARE PIN CONFIGURATION
// ========================================================
#define I2C_MASTER_SDA_IO           16               // SDA -> GPIO16
#define I2C_MASTER_SCL_IO           17               // SCL -> GPIO17
#define I2C_MASTER_NUM              I2C_NUM_1
#define I2C_MASTER_FREQ_HZ          100000           // 100 kHz Standard Mode

// ========================================================
// ADXL345 REGISTERS & PARAMETERS
// ========================================================
#define ADXL345_ADDR                0x53             // SDO tied to GND (0x53)
#define ADXL345_REG_POWER_CTL       0x2D
#define ADXL345_REG_DATA_FORMAT     0x31
#define ADXL345_REG_DATAX0          0x32             // X-axis starting data register

// Full Resolution Scale Factor: 4 mg/LSB (0.004G per least significant bit)
#define ADXL345_SCALE_FACTOR        0.004f

static const char *TAG = "ADXL345_DRIVER";

esp_err_t adxl345_init(void) {
    // 1. Initialize I2C Master Driver configuration
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
        .clk_flags = 0,
    };
    
    esp_err_t err = i2c_param_config(I2C_MASTER_NUM, &conf);
    if (err != ESP_OK) return err;
    
    err = i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
    if (err != ESP_OK) return err;
    
    ESP_LOGI(TAG, "I2C initialized successfully (SDA: %d, SCL: %d)", I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO);
    
    // Stabilize physical signals
    vTaskDelay(pdMS_TO_TICKS(50));

    // 2. Set Full Resolution Mode and +/-2g range (0x08)
    uint8_t format_config[2] = {ADXL345_REG_DATA_FORMAT, 0x08};
    err = i2c_master_write_to_device(I2C_MASTER_NUM, ADXL345_ADDR, format_config, 2, pdMS_TO_TICKS(1000));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write DATA_FORMAT register.");
        return err;
    }

    // 3. Move from Standby to Active Measurement Mode (0x08)
    uint8_t power_config[2] = {ADXL345_REG_POWER_CTL, 0x08};
    err = i2c_master_write_to_device(I2C_MASTER_NUM, ADXL345_ADDR, power_config, 2, pdMS_TO_TICKS(1000));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write POWER_CTL register.");
        return err;
    }

    ESP_LOGI(TAG, "ADXL345 configured to measurements mode.");
    return ESP_OK;
}

esp_err_t adxl345_read_vibration(float *x_g, float *y_g, float *z_g) {
    uint8_t raw_bytes[6];
    uint8_t reg_start = ADXL345_REG_DATAX0;

    // Send the starting register address
    esp_err_t err = i2c_master_write_to_device(I2C_MASTER_NUM, ADXL345_ADDR, &reg_start, 1, pdMS_TO_TICKS(1000));
    if (err != ESP_OK) return err;
    
    // Perform block reading on all 6 data registers sequentially 
    err = i2c_master_read_from_device(I2C_MASTER_NUM, ADXL345_ADDR, raw_bytes, 6, pdMS_TO_TICKS(1000));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error executing register block read transaction.");
        return err;
    }

    // Build raw values from split Low & High bytes
    int16_t raw_x = (int16_t)((raw_bytes[1] << 8) | raw_bytes[0]);
    int16_t raw_y = (int16_t)((raw_bytes[3] << 8) | raw_bytes[2]);
    int16_t raw_z = (int16_t)((raw_bytes[5] << 8) | raw_bytes[4]);

    // Apply scale conversion factor
    *x_g = (float)raw_x * ADXL345_SCALE_FACTOR;
    *y_g = (float)raw_y * ADXL345_SCALE_FACTOR;
    *z_g = (float)raw_z * ADXL345_SCALE_FACTOR;

    return ESP_OK;
}