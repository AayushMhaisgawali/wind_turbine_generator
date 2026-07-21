#ifndef ACS_H
#define ACS_H

#include <stdint.h>

/**
 * @brief Initializes the custom I2C master bus and configures the ADS1115 ADC converter.
 * Includes the structural clock flags fix for Wi-Fi power domain stability.
 */
void acs_init(void);

/**
 * @brief Performs automatic zero-point calibration.
 * Measures the baseline env factors under static RF power sag conditions.
 */
void acs_calibrate(void);

/**
 * @brief Reads a highly filtered, downsampled block of precision data.
 * @param[out] current_amps Clamped and calibrated current calculation.
 * @param[out] voltage_mv Converted real-world millivolt measurement.
 * @param[out] avg_raw_adc The mathematically downsampled average steps from the ADC.
 */
void acs_read_telemetry(float *current_amps, float *voltage_mv, float *avg_raw_adc);

/**
 * @brief Getter to fetch the calibrated hard baseline zero point.
 */
float acs_get_zero_point(void);

#endif // ACS_H