#ifndef VOLTAGE_H
#define VOLTAGE_H

#ifdef __cplusplus
extern "C" {
#endif

void voltage_init(void);
void voltage_read(float *input_voltage_out);

#ifdef __cplusplus
}
#endif

#endif // VOLTAGE_H
