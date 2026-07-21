#ifndef RPM_H
#define RPM_H

#include <stdint.h>

/**
 * @brief Initializes GPIO 18, attaches the low-latency negative edge ISR handler,
 * and launches the atomic tracking thread on Core 1.
 */
void rpm_init(void);

/**
 * @brief Thread-safe ingestion function to pull the latest computed RPM numbers.
 * @param[out] pulses Number of negative-edge pulses counted in the last 1-second frame.
 * @param[out] rpm Calculated revolutions per minute.
 */
void rpm_get_metrics(uint32_t *pulses, float *rpm);

#endif // RPM_H