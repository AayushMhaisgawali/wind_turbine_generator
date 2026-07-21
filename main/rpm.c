#include "rpm.h"
#include <stdio.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define HALL_GPIO_PIN        GPIO_NUM_18 
#define MAGNETS_PER_REV      1
#define SAMPLE_INTERVAL_MS   1000 
// Minimum 3ms gap between pulses to filter EMI false triggers (supports up to 20,000 RPM)
#define MIN_PULSE_GAP_US     3000 

static const char *TAG = "RPM_DRIVER";

// Thread-safe isolation registers
static volatile uint32_t pulse_count = 0;
static volatile int64_t last_pulse_time_us = 0;
static uint32_t filtered_pulses = 0;
static float calculated_rpm = 0.0f;

static portMUX_TYPE rpm_spinlock = portMUX_INITIALIZER_UNLOCKED;

static void IRAM_ATTR hall_isr_handler(void *arg) {
    int64_t now_us = esp_timer_get_time();
    if ((now_us - last_pulse_time_us) >= MIN_PULSE_GAP_US) {
        last_pulse_time_us = now_us;
        portENTER_CRITICAL_ISR(&rpm_spinlock);
        pulse_count++;
        portEXIT_CRITICAL_ISR(&rpm_spinlock);
    }
}

static void rpm_calculation_task(void *pvParameters) {
    TickType_t last_wake_time = xTaskGetTickCount();
    const TickType_t interval_ticks = pdMS_TO_TICKS(SAMPLE_INTERVAL_MS);

    while (1) {
        vTaskDelayUntil(&last_wake_time, interval_ticks);

        // Atomic capture and shift buffer
        portENTER_CRITICAL(&rpm_spinlock);
        uint32_t captured_pulses = pulse_count;
        pulse_count = 0;
        portEXIT_CRITICAL(&rpm_spinlock);

        float rpm_value = ((float)captured_pulses * 60.0f) / MAGNETS_PER_REV;

        // Save safely into global module memory
        portENTER_CRITICAL(&rpm_spinlock);
        filtered_pulses = captured_pulses;
        calculated_rpm = rpm_value;
        portEXIT_CRITICAL(&rpm_spinlock);
    }
}

void rpm_init(void) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << HALL_GPIO_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,   
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE    
    };
    gpio_config(&io_conf);

    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Failed to initialize ISR service framework.");
    }

    gpio_isr_handler_add(HALL_GPIO_PIN, hall_isr_handler, NULL);

    xTaskCreate(rpm_calculation_task, "rpm_calc_thread", 3072, NULL, 5, NULL);
    ESP_LOGI(TAG, "Tachometer subsystem configured on GPIO 18 successfully.");
}

void rpm_get_metrics(uint32_t *pulses, float *rpm) {
    portENTER_CRITICAL(&rpm_spinlock);
    *pulses = filtered_pulses;
    *rpm = calculated_rpm;
    portEXIT_CRITICAL(&rpm_spinlock);
}