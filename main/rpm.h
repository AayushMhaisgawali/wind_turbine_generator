#ifndef RPM_H
#define RPM_H

#include <stdint.h>

/**
 * @brief Initializes the Hall sensor GPIO input.
 */
void rpm_init(void);

/**
 * @brief Measures one 1-second Hall pulse frame using stable LOW-state detection.
 * @param[out] pulses Number of stable Hall pulses counted in the 1-second frame.
 * @param[out] rpm Calculated revolutions per minute.
 */
void rpm_get_metrics(uint32_t *pulses, float *rpm);

#endif // RPM_H
