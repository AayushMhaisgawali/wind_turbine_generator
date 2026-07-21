#include "wind_dir.h"
#include <string.h>
#include "driver/uart.h"
#include "esp_log.h"

// ========================================================
// HARDWARE UART CONFIGURATION
// ========================================================
#define UART_PORT           UART_NUM_1
#define TX_PIN              25
#define RX_PIN              26
#define RTS_PIN             27
#define BUF_SIZE            256
#define BAUD                4800

static const char *TAG = "WIND_DRIVER";

// Array of static compass direction strings
static const char *directions[] = {
    "North",
    "North-East",
    "East",
    "South-East",
    "South",
    "South-West",
    "West",
    "North-West"
};

/**
 * @brief Standard Modbus RTU LSB-first CRC16 polynomial algorithm
 */
static uint16_t crc16(const uint8_t *buf, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (int p = 0; p < len; p++) {
        crc ^= buf[p];
        for (int i = 0; i < 8; i++) {
            crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
        }
    }
    return crc;
}

esp_err_t wind_dir_init(void) {
    uart_config_t cfg = {
        .baud_rate = BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(UART_PORT, BUF_SIZE, BUF_SIZE, 0, NULL, 0);
    if (err != ESP_OK) return err;

    err = uart_param_config(UART_PORT, &cfg);
    if (err != ESP_OK) return err;

    err = uart_set_pin(UART_PORT, TX_PIN, RX_PIN, RTS_PIN, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) return err;

    err = uart_set_mode(UART_PORT, UART_MODE_RS485_HALF_DUPLEX);
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "RS485 initialized successfully on UART %d (TX: %d, RX: %d, RTS: %d)", 
             UART_PORT, TX_PIN, RX_PIN, RTS_PIN);
    return ESP_OK;
}

esp_err_t wind_dir_read(uint16_t *out_angle, const char **out_direction) {
    // 1. Modbus Request Frame: Read Holding Register 0x0001 (1 register length) from Slave Address 0x01
    uint8_t req[8] = {0x01, 0x03, 0x00, 0x01, 0x00, 0x01, 0, 0};

    // Append standard Modbus CRC16 values to end of query array
    uint16_t crc = crc16(req, 6);
    req[6] = crc & 0xFF;
    req[7] = crc >> 8;

    uint8_t resp[32];
    memset(resp, 0, sizeof(resp));

    // Clear hardware buffers to eliminate physical bus echo residue
    uart_flush(UART_PORT);

    // Send Modbus RTU Command Frame over Half-Duplex Line
    uart_write_bytes(UART_PORT, (const char *)req, 8);

    // Read response (Modbus Read Holding Register returns exactly 7 bytes). 
    // By asking for exactly 7 bytes, the function returns IMMEDIATELY the moment the 7th byte arrives.
    // The 200ms timeout provides plenty of room for slow sensors without permanently hanging the loop.
    int len = uart_read_bytes(UART_PORT, resp, 7, pdMS_TO_TICKS(200));

    if (len >= 5) {
        // Calculate raw wind angle (High Byte and Low Byte shifted)
        uint16_t angle = (resp[3] << 8) | resp[4];
        *out_angle = angle;

        // Convert angle calculation directly to descriptive compass segment index
        int index = (angle + 22) / 45;
        index %= 8;
        *out_direction = directions[index];

        return ESP_OK;
    }

    ESP_LOGW(TAG, "RS485 Wind Vane transaction timeout or frame corrupted");
    *out_angle = 0;
    *out_direction = "Unknown/Error";
    return ESP_ERR_TIMEOUT;
}