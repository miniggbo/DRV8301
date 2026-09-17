#ifndef FOC_H
#define FOC_H

#include "main.h"
#include "motor_control_logic.h"
#include <stdbool.h>
#include <stdint.h>

#define PWM_PERIOD 5999U
#define MOTOR_START_DUTY (PWM_PERIOD / 20U)
#define MOTOR_ALIGN_TIME_MS 300U
#define MOTOR_RAMP_STEPS 300U
#define MOTOR_RAMP_START_US 20000U
#define MOTOR_RAMP_END_US 5000U

void foc_init(void);
bool foc_enable_driver(void);
void foc_disable_driver(void);
bool foc_apply_six_step(uint8_t step, uint16_t duty);
bool foc_startup_run(void);
void foc_emergency_stop(motor_fault_t fault);
bool foc_clear_faults(void);
uint32_t foc_fault_flags(void);

#endif
