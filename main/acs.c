#include "acs.h"
#include <stdio.h>
#include "driver/i2c.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// ========================================================
// HARDWARE PIN CONFIGURATION (XIAO ESP32-C3)
// ========================================================
#define I2C_MASTER_SDA_IO           21                // Custom SDA Pin
#define I2C_MASTER_SCL_IO           22                // Custom SCL Pin
#define I2C_MASTER_NUM              I2C_NUM_0
#define I2C_MASTER_FREQ_HZ          100000           // 100 kHz standard mode

// ========================================================
// ADS1115 & ACS758 SETTINGS (3.3V ARCHITECTURE)
// ========================================================
#define ADS1115_ADDR                0x48             // ADDR tied to GND
#define ADS1115_REG_CONV            0x00
#define ADS1115_REG_CONFIG          0x01

#define SENSITIVITY_MV_A            26.4f            
#define LSB_SIZE_MV                 0.125f           

// Tuned to perfectly hit 0.070 A on the PSU (since 0.70 was requested for a 0.080A reading)
#define CURRENT_CAL_FACTOR          1.16f            
#define CURRENT_POLARITY            1.0f             
#define CLAMP_NEGATIVE_CURRENT      1

static float measured_v_offset_mv = 1650.0f; 
static const char *TAG = "ACS758_DRIVER";

// Internal raw reader
static esp_err_t read_ads1115_raw(int16_t *out_val) {
    uint8_t raw_bytes[2];
    esp_err_t err = i2c_master_read_from_device(I2C_MASTER_NUM, ADS1115_ADDR, raw_bytes, 2, pdMS_TO_TICKS(50));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C Read Error. Check Wiring! (EMI Spike ignored)");
        return err;
    }
    *out_val = (int16_t)((raw_bytes[0] << 8) | raw_bytes[1]);
    return ESP_OK;
}

void acs_init(void) {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
        .clk_flags = 0, // CRITICAL FIX: Forces auto-selection of Wi-Fi safe internal clock source
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_MASTER_NUM, &conf));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0));
    ESP_LOGI(TAG, "I2C initialized successfully on SDA: %d, SCL: %d", I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO);

    // Configure the ADS1115 using native device writes
    uint8_t config_data[3] = {
        ADS1115_REG_CONFIG, 
        0x42, // High Byte (A0 Input, 4.096V Range)
        0x83  // Low Byte (128 SPS, Continuous Mode)
    };
    i2c_master_write_to_device(I2C_MASTER_NUM, ADS1115_ADDR, config_data, 3, pdMS_TO_TICKS(1000));
    
    uint8_t ptr_reg = ADS1115_REG_CONV;
    i2c_master_write_to_device(I2C_MASTER_NUM, ADS1115_ADDR, &ptr_reg, 1, pdMS_TO_TICKS(1000));
}

static void set_ads1115_to_A0_continuous(void) {
    uint8_t config_data[3] = {
        0x01, // REG_CONFIG
        0x42, // High Byte (A0 Input, 4.096V Range)
        0x83  // Low Byte (128 SPS, Continuous Mode)
    };
    i2c_master_write_to_device(I2C_MASTER_NUM, ADS1115_ADDR, config_data, 3, pdMS_TO_TICKS(100));
    
    uint8_t ptr_reg = 0x00; // REG_CONV
    i2c_master_write_to_device(I2C_MASTER_NUM, ADS1115_ADDR, &ptr_reg, 1, pdMS_TO_TICKS(100));
    vTaskDelay(pdMS_TO_TICKS(20)); // Give it time to switch and start converting (20ms is safe)
    
    // Flush the first reading to eliminate MUX charge injection settling noise
    uint8_t raw_bytes[2];
    i2c_master_read_from_device(I2C_MASTER_NUM, ADS1115_ADDR, raw_bytes, 2, pdMS_TO_TICKS(100));
    vTaskDelay(pdMS_TO_TICKS(10));
}

void acs_calibrate(void) {
    printf(">> Warming up ADC... Keep 12V PSU load TURNED OFF!\n");
    set_ads1115_to_A0_continuous();
    for (int i = 0; i < 10; i++) {
        int16_t dummy;
        read_ads1115_raw(&dummy);
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    printf(">> Calibrating baseline... Keep 12V PSU load TURNED OFF!\n");
    
    double total_mv = 0;
    int samples = 100;
    int successful_samples = 0;
    
    for (int i = 0; i < samples; i++) {
        int16_t raw_val = 0;
        if (read_ads1115_raw(&raw_val) == ESP_OK) {
            total_mv += ((float)raw_val * LSB_SIZE_MV); 
            successful_samples++;
        }
        vTaskDelay(pdMS_TO_TICKS(10));     
    }
    
    if (successful_samples > 0) {
        measured_v_offset_mv = (float)(total_mv / successful_samples);
    }
    
    printf(">> Calibration complete!\n");
    printf(">> True Hardware Zero-Point: %.2f mV\n", measured_v_offset_mv);
    printf("--------------------------------------------------\n\n");
}

void acs_read_telemetry(float *current_amps, float *voltage_mv, float *avg_raw_adc) {
    set_ads1115_to_A0_continuous();
    
    double sum_raw_adc = 0;
    int num_samples = 10; // Hardware averaging restored for 1-Second Pacing
    int successful_samples = 0;

    for (int s = 0; s < num_samples; s++) {
        int16_t raw_val = 0;
        if (read_ads1115_raw(&raw_val) == ESP_OK) {
            sum_raw_adc += raw_val;
            successful_samples++;
        }
        vTaskDelay(pdMS_TO_TICKS(10)); 
    }

    if (successful_samples > 0) {
        *avg_raw_adc = (float)(sum_raw_adc / successful_samples);
        *voltage_mv = (*avg_raw_adc) * LSB_SIZE_MV;
        *current_amps = ((measured_v_offset_mv - (*voltage_mv)) / SENSITIVITY_MV_A) * CURRENT_POLARITY * CURRENT_CAL_FACTOR;
    }
    // If all samples failed due to massive EMI, we safely leave *current_amps untouched 
    // so it holds its previous value instead of dropping to an error state.

#if CLAMP_NEGATIVE_CURRENT
    if (*current_amps < 0.0005f) {
        *current_amps = 0.0f;
    }
#endif
}

float acs_get_zero_point(void) {
    return measured_v_offset_mv;
}