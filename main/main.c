#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"

// Hardware Module Headers
#include "acs.h"
#include "rpm.h"
#include "adxl345.h"
#include "wind_dir.h"
#include "voltage.h"

static const char *TAG = "MAIN_MASTER";

// ========================================================
// SIMPLE 1-SECOND LOGGING TASK
// ========================================================
static void data_logging_task(void *pvParameters) {
    float current_amps = 0.0f;
    float voltage_mv = 0.0f;
    float avg_raw_adc = 0.0f;
    float main_voltage_v = 0.0f;
    float shaft_rpm = 0.0f;
    float vib_x = 0.0f;
    float vib_y = 0.0f;
    float vib_z = 0.0f;
    uint32_t hall_pulses = 0;
    uint16_t wind_angle = 0;
    const char *wind_direction = "Unknown";

    while (1) {
        // Fetch ALL sensors sequentially
        acs_read_telemetry(&current_amps, &voltage_mv, &avg_raw_adc);
        voltage_read(&main_voltage_v);
        rpm_get_metrics(&hall_pulses, &shaft_rpm);
        adxl345_read_vibration(&vib_x, &vib_y, &vib_z);
        wind_dir_read(&wind_angle, &wind_direction);

        float power_watts = main_voltage_v * current_amps;

        // Print clean CSV format: DATA,Volts,Amps,Power,RPM,X,Y,Z,Angle,Dir
        printf("DATA,%.2f,%.3f,%.2f,%.2f,%.3f,%.3f,%.3f,%u,%s\n",
               main_voltage_v, current_amps, power_watts, shaft_rpm,
               vib_x, vib_y, vib_z, wind_angle, wind_direction);
    }
}

// ========================================================
// MAIN BOOT SEQUENCE
// ========================================================
void app_main(void)
{
    printf("\n================================================\n");
    printf("  Booting Simple 1-Second Serial Logger Mode \n");
    printf("================================================\n");
    
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_flash_init();
    }

    acs_init();
    rpm_init();
    voltage_init(); 
    
    if (adxl345_init() == ESP_OK) {
        printf(">> [ADXL345] Vibration analyzer online.\n");
    }
    
    if (wind_dir_init() == ESP_OK) {
        printf(">> [WIND_DIR] RS485 Wind Vane online.\n");
    }
    
    vTaskDelay(pdMS_TO_TICKS(500)); 

    acs_calibrate();
    vTaskDelay(pdMS_TO_TICKS(1000));

    // Create the simple logging task
    xTaskCreate(data_logging_task, "log_task", 4096, NULL, 5, NULL); 

    ESP_LOGI(TAG, "Simple 1-Second Logger Started! Check the Python Logger.");
}
