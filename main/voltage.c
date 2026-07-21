#include "voltage.h"
#include <stdio.h>
#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Shared with acs.c
#define I2C_MASTER_NUM              I2C_NUM_0
#define ADS1115_ADDR                0x48

// Voltage sensor specific config
#define REG_CONVERSION              0x00
#define REG_CONFIG                  0x01
#define ADS1115_CONFIG_A1           0xD383 
#define DIVIDER_RATIO               11.06f 
#define NUM_SAMPLES                 3

void voltage_init(void) {
    // I2C driver is already initialized by acs_init() on the same bus.
    // No redundant initialization needed here.
}

void voltage_read(float *input_voltage_out) {
    long sum_raw = 0;
    int active_samples = 0;

    // 1. Tell ADS1115 to sample from channel A1 (Single-Shot)
    uint8_t conf_data[3] = {
        REG_CONFIG,
        (uint8_t)(ADS1115_CONFIG_A1 >> 8),
        (uint8_t)(ADS1115_CONFIG_A1 & 0xFF)
    };
    
    // Trigger a dummy conversion on A1 to flush the continuous A0 state
    i2c_master_write_to_device(I2C_MASTER_NUM, ADS1115_ADDR, conf_data, 3, pdMS_TO_TICKS(100));
    vTaskDelay(pdMS_TO_TICKS(20)); // Wait for A0 continuous to finish and A1 dummy to finish (20ms is safe)
    
    // Read and discard the dummy conversion
    uint8_t ptr = REG_CONVERSION;
    uint8_t dummy_data[2];
    i2c_master_write_read_device(I2C_MASTER_NUM, ADS1115_ADDR, &ptr, 1, dummy_data, 2, pdMS_TO_TICKS(100));

    for (int i = 0; i < NUM_SAMPLES; i++) {
        // Trigger a new conversion
        if (i2c_master_write_to_device(I2C_MASTER_NUM, ADS1115_ADDR, conf_data, 3, pdMS_TO_TICKS(100)) == ESP_OK) {
            // Wait for single-shot conversion to process (128 SPS = 7.8ms, so 10ms is perfect)
            vTaskDelay(pdMS_TO_TICKS(10));

            // Set pointer to Conversion register and Read
            uint8_t data[2] = {0};
            if (i2c_master_write_read_device(I2C_MASTER_NUM, ADS1115_ADDR, &ptr, 1, data, 2, pdMS_TO_TICKS(100)) == ESP_OK) {
                int16_t raw_signed = (int16_t)((data[0] << 8) | data[1]);
                
                // Force absolute 0 if there is raw floating line noise below ground
                if (raw_signed < 0) raw_signed = 0;
                
                sum_raw += raw_signed;
                active_samples++;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    if (active_samples > 0) {
        float avg_raw = (float)sum_raw / active_samples;

        // 4. Calculate voltage at Pin A1 (1 LSB = 125uV)
        float pin_voltage_v = avg_raw * 0.000125f;

        // 5. Calculate true input voltage
        float input_voltage = pin_voltage_v * DIVIDER_RATIO;

        // Clean up noise floor
        if (input_voltage < 0.15f) {
            input_voltage = 0.00f;
        }
        *input_voltage_out = input_voltage;
    } else {
        *input_voltage_out = 0.00f;
    }
}
