#include "rpm.h"
#include <stdio.h>
#include <stdbool.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define HALL_GPIO_PIN        GPIO_NUM_18
#define MAGNETS_PER_REV      1
#define SAMPLE_WINDOW_US     1000000
#define STABLE_STATE_US      10000

static const char *TAG = "RPM_DRIVER";
static portMUX_TYPE rpm_spinlock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t latest_pulses = 0;
static float latest_rpm = 0.0f;

static uint32_t rpm_count_stable_pulses(void) {
    uint32_t captured_pulses = 0;
    int last_level = gpio_get_level(HALL_GPIO_PIN);
    int64_t state_start_us = esp_timer_get_time();
    int64_t window_start_us = state_start_us;
    bool armed_for_low = (last_level == 1);

    while ((esp_timer_get_time() - window_start_us) < SAMPLE_WINDOW_US) {
        int64_t now_us = esp_timer_get_time();
        int level = gpio_get_level(HALL_GPIO_PIN);

        if (level != last_level) {
            last_level = level;
            state_start_us = now_us;
        }

        if (level == 1 && (now_us - state_start_us) >= STABLE_STATE_US) {
            armed_for_low = true;
        }

        if (level == 0 && armed_for_low && (now_us - state_start_us) >= STABLE_STATE_US) {
            captured_pulses++;
            armed_for_low = false;
        }

        vTaskDelay(1);
    }

    return captured_pulses;
}

static void rpm_measurement_task(void *pvParameters) {
    while (1) {
        uint32_t captured_pulses = rpm_count_stable_pulses();
        float calculated_rpm = (captured_pulses * 60.0f) / MAGNETS_PER_REV;

        portENTER_CRITICAL(&rpm_spinlock);
        latest_pulses = captured_pulses;
        latest_rpm = calculated_rpm;
        portEXIT_CRITICAL(&rpm_spinlock);
    }
}

void rpm_init(void) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << HALL_GPIO_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    xTaskCreate(rpm_measurement_task, "rpm_task", 3072, NULL, 5, NULL);

    ESP_LOGI(TAG, "Hall sensor RPM measurement configured on GPIO %d with stable-state filtering.", HALL_GPIO_PIN);
}

void rpm_get_metrics(uint32_t *pulses, float *rpm) {
    portENTER_CRITICAL(&rpm_spinlock);
    uint32_t captured_pulses = latest_pulses;
    float captured_rpm = latest_rpm;
    portEXIT_CRITICAL(&rpm_spinlock);

    if (pulses != NULL) {
        *pulses = captured_pulses;
    }

    if (rpm != NULL) {
        *rpm = captured_rpm;
    }
}
