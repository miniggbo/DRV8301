#ifndef FOC_H
#define FOC_H

#include "main.h"
#include <stdint.h>
#include <math.h>
#include "foc_math.h"

// 电机参数
#define MOTOR_PP            5       // 极对数 (12槽10极 = 5对极)
#define MOTOR_SLOTS         12      // 槽数
#define MOTOR_V_MAX         12.0f   // 最大电压 (V)
#define MOTOR_VOLTAGE       12.0f   // 供电电压 (V)

// PWM 参数
#define PWM_PERIOD          5999    // TIM1 周期
#define PWM_MAX             5999    // 最大 PWM 值

// 函数声明
#include "motor_control_logic.h"

void foc_init(void);
void foc_enable_driver(void);
void foc_disable_driver(void);
void foc_set_phase_voltage(float va, float vb, float vc);
void foc_svpwm(float alpha, float beta, float angle_el, ThreePhase *out);
void foc_openloop_speed(float speed, float voltage, ThreePhase *out);
void foc_startup_run(void);
void foc_emergency_stop(motor_fault_t fault);
uint32_t foc_fault_flags(void);
bool foc_clear_faults(void);

// 数学函数
float foc_electrical_angle(float angle_mech);

#endif /* FOC_H */
