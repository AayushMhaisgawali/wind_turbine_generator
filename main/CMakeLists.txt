idf_component_register(SRCS "wind_dir.c" "adxl345.c" "main.c" "acs.c" "rpm.c" "voltage.c"
                    INCLUDE_DIRS "."
                    REQUIRES driver esp_timer freertos esp_wifi nvs_flash esp_netif mqtt)