#ifndef MOTOR_FOC_CHAIN_PROBE_H
#define MOTOR_FOC_CHAIN_PROBE_H
#include <stdbool.h>
#include <stdint.h>
#ifndef FOC_TRANSFER_CHAIN_PROFILE
#define FOC_TRANSFER_CHAIN_PROFILE 1
#endif
extern uint32_t motor_foc_chain_probe_profile[8];
uint32_t motor_foc_chain_probe_clock(void);
unsigned motor_foc_chain_probe_stage(void);
bool motor_foc_chain_probe_reset(unsigned mode);
void motor_foc_chain_probe_prepare(unsigned index);
bool motor_foc_chain_probe_step(void);
#endif
