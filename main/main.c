#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "mqtt_client.h"

// Hardware Module Headers
#include "acs.h"
#include "rpm.h"
#include "adxl345.h"
#include "wind_dir.h" // Added our new Wind Vane Modbus driver!
#include "voltage.h"  // Added ADS1115 A1 voltage sensor driver!

// ========================================================
// NETWORKING & UNIFIED ACCESS TOKEN CONFIGURATION
// ========================================================
#define WIFI_SSID           "Aayush"         
#define WIFI_PASS           "Aayush@12"      
#define THINGSBOARD_HOST    "thingsboard.cloud"     
#define THINGSBOARD_PORT    1883
#define THINGSBOARD_TOKEN   "Sy477wDTTlJor51TdmRD" // Unified platform access token

// Master Loop Pacing (1 tick = 10ms. ACS758 already takes 500ms, bringing total to 0.5s speed)
#define TELEMETRY_LOOP_DELAY_TICKS  1 

static const char *TAG = "MAIN_MASTER";

static EventGroupHandle_t wifi_event_group;
#define WIFI_CONNECTED_BIT BIT0
static int s_retry_num = 0;
#define WIFI_MAXIMUM_RETRY 5

static esp_mqtt_client_handle_t mqtt_client = NULL;
static bool mqtt_connected = false;

void mqtt_app_start(void);

static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < WIFI_MAXIMUM_RETRY) {
            esp_wifi_connect();
            s_retry_num++;
        } else {
            ESP_LOGI(TAG, "WiFi connection failed.");
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        s_retry_num = 0;
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);
        if (mqtt_client == NULL) {
            mqtt_app_start();
        }
    }
}

void wifi_init_sta(void) {
    wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, &instance_got_ip));

    wifi_config_t wifi_config = {
        .sta = {
            .threshold.rssi = -127,
            .pmf_cfg = { .capable = true, .required = false },
        },
    };
    strncpy((char*)wifi_config.sta.ssid, WIFI_SSID, sizeof(wifi_config.sta.ssid));
    strncpy((char*)wifi_config.sta.password, WIFI_PASS, sizeof(wifi_config.sta.password));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    
    esp_wifi_set_ps(WIFI_PS_NONE); 
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data) {
    esp_mqtt_event_handle_t event = event_data;
    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            mqtt_connected = true;
            break;
        case MQTT_EVENT_DISCONNECTED:
            mqtt_connected = false;
            break;
        default:
            break;
    }
}

void mqtt_app_start(void) {
    static char uri[64];
    snprintf(uri, sizeof(uri), "mqtt://%s", THINGSBOARD_HOST);

    esp_mqtt_client_config_t mqtt_cfg = {
        .broker = { .address = { .uri = uri, .port = THINGSBOARD_PORT } },
        .credentials = { .username = THINGSBOARD_TOKEN },
        .network = { .reconnect_timeout_ms = 30000 }
    };

    mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
    esp_mqtt_client_register_event(mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(mqtt_client);
}

void app_main(void)
{
    printf("\n================================================\n");
    printf("     Booting Consolidated Quad-Sensor Framework  \n");
    printf("================================================\n");
    
    // 1. Initialize Driver Arrays sequentially
    acs_init();
    rpm_init();
    voltage_init(); // Uses shared I2C bus

    // Initialize ADXL345 Accelerometer (I2C)
    if (adxl345_init() == ESP_OK) {
        printf(">> [ADXL345] Vibration analyzer engaged successfully.\n");
    } else {
        printf(">> [ADXL345] Failed to initialize accelerometer hardware!\n");
    }
    
    // Initialize Modbus Wind Vane Sensor (UART RS485)
    if (wind_dir_init() == ESP_OK) {
        printf(">> [WIND_DIR] Wind Vane analyzer engaged successfully.\n");
    } else {
        printf(">> [WIND_DIR] Failed to initialize RS485 interface!\n");
    }
    
    vTaskDelay(pdMS_TO_TICKS(500)); 

    // 2. Clear out storage flash memory maps
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    
    printf(">> Activating Network Layers (WIFI_PS_NONE)...\n");
    wifi_init_sta();

    EventBits_t bits = xEventGroupWaitBits(wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, pdMS_TO_TICKS(15000));
    if (bits & WIFI_CONNECTED_BIT) {
        printf(">> WiFi online. Stabilizing line parameters...\n");
        vTaskDelay(pdMS_TO_TICKS(2000));
    } else {
        printf(">> Network timeout. Initializing stack defaults.\n");
    }

    // 3. Trigger baseline voltage reference acquisition
    acs_calibrate();
    vTaskDelay(pdMS_TO_TICKS(1000));

    // Telemetry value storage pools
    float current_amps = 0.0f;
    float voltage_mv = 0.0f;
    float avg_raw_adc = 0.0f;
    
    uint32_t hall_pulses = 0;
    float shaft_rpm = 0.0f;

    float vib_x = 0.0f;
    float vib_y = 0.0f;
    float vib_z = 0.0f;

    uint16_t wind_angle = 0;
    const char *wind_direction = "N/A";

    float main_voltage_v = 0.0f;

    // ========================================================
    // COMBINED MASTER ACQUISITION LOOP
    // ========================================================
    while (1) {
        // Fetch values safely from driver modules
        acs_read_telemetry(&current_amps, &voltage_mv, &avg_raw_adc);
        voltage_read(&main_voltage_v); // Reads from A1 using the restored multiplexer
        rpm_get_metrics(&hall_pulses, &shaft_rpm);
        adxl345_read_vibration(&vib_x, &vib_y, &vib_z);
        wind_dir_read(&wind_angle, &wind_direction);

        float power_watts = main_voltage_v * current_amps;

        // Print aggregated complete profile to terminal exactly as requested
        printf("Volts: %5.2f V | Amps: %6.3f A | Power: %6.2f W | RPM: %6.2f | X: %+6.3f G | Y: %+6.3f G | Z: %+6.3f G | Wind: %3d° (%s)\n", 
               main_voltage_v, current_amps, power_watts, shaft_rpm, vib_x, vib_y, vib_z, wind_angle, wind_direction);

        // Transmit consolidated JSON payload to ThingsBoard (only the final processed metrics)
        if (mqtt_connected && mqtt_client != NULL) {
            char payload[256]; 
            snprintf(payload, sizeof(payload), 
                     "{\"voltage\":%.2f,\"current\":%.3f,\"power\":%.2f,\"shaft_rpm\":%.2f,\"vib_x\":%.3f,\"vib_y\":%.3f,\"vib_z\":%.3f,\"wind_angle\":%u,\"wind_dir\":\"%s\"}", 
                     main_voltage_v, current_amps, power_watts, shaft_rpm, vib_x, vib_y, vib_z, wind_angle, wind_direction);
            
            esp_mqtt_client_publish(mqtt_client, "v1/devices/me/telemetry", payload, 0, 1, 0);
        }

        // Delay to throttle sample frequency to defined constant (50 ticks / 500ms)
        vTaskDelay(TELEMETRY_LOOP_DELAY_TICKS);
    }
}