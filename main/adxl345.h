#ifndef ADXL345_H
#define ADXL345_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initializes the I2C Master interface and configures the ADXL345 
 *        accelerometer to Active Measurement Mode at Full Resolution.
 * 
 * @return esp_err_t ESP_OK on success, ESP_FAIL or underlying driver error on failure.
 */
esp_err_t adxl345_init(void);

/**
 * @brief Reads the raw 3-axis output registers and converts the values directly 
 *        to physical acceleration units (G-forces).
 * 
 * @param[out] x_g Pointer to float where the converted X-axis acceleration will be stored.
 * @param[out] y_g Pointer to float where the converted Y-axis acceleration will be stored.
 * @param[out] z_g Pointer to float where the converted Z-axis acceleration will be stored.
 * @return esp_err_t ESP_OK on success, or failure status code.
 */
esp_err_t adxl345_read_vibration(float *x_g, float *y_g, float *z_g);

#ifdef __cplusplus
}
#endif

#endif // ADXL345_H