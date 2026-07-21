#ifndef WIND_DIR_H
#define WIND_DIR_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initializes the RS485 UART port (UART_NUM_1) for the wind vane sensor.
 * 
 * @return esp_err_t ESP_OK on success, or underlying UART driver error code.
 */
esp_err_t wind_dir_init(void);

/**
 * @brief Sends a Modbus RTU request frame, reads the response, and calculates 
 *        the physical wind direction angle and descriptive compass sector.
 * 
 * @param[out] out_angle Pointer to float/uint16 where the wind direction angle (0 to 359°) is stored.
 * @param[out] out_direction Pointer to a string literal reference (e.g., "North-East") matching the angle.
 * @return esp_err_t ESP_OK on success, ESP_ERR_TIMEOUT if device fails to respond, 
 *                   or ESP_FAIL if framing is corrupted.
 */
esp_err_t wind_dir_read(uint16_t *out_angle, const char **out_direction);

#ifdef __cplusplus
}
#endif

#endif // WIND_DIR_H