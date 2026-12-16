#ifndef MOTOR_FOC_TRANSFER_PROBE_H
#define MOTOR_FOC_TRANSFER_PROBE_H
#include <stdbool.h>
void motor_foc_transfer_probe_prepare(unsigned mode,unsigned index);
bool motor_foc_transfer_probe_step(void);
#endif
