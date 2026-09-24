#ifndef FOC_H
#define FOC_H

#include "main.h"
#include <stdint.h>
#include <math.h>

// 电机参数
#define MOTOR_PP            5       // 极对数 (12槽10极 = 5对极)
#define MOTOR_SLOTS         12      // 槽数
#define MOTOR_V_MAX         12.0f   // 最大电压 (V)
#define MOTOR_VOLTAGE       12.0f   // 供电电压 (V)

// PWM 参数
#define PWM_PERIOD          5999    // TIM1 周期
#define PWM_MAX             5999    // 最大 PWM 值

// 两相静止坐标系
typedef struct {
    float alpha;
    float beta;
} AlphaBeta;

// 旋转坐标系
typedef struct {
    float d;
    float q;
} DQ;

// 三相输出
typedef struct {
    float a;
    float b;
    float c;
} ThreePhase;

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
void foc_clarke_transform(float a, float b, float c, AlphaBeta *out);
void foc_park_transform(float alpha, float beta, float angle, DQ *out);
void foc_inv_park_transform(float d, float q, float angle, AlphaBeta *out);
void foc_inv_clarke_transform(float alpha, float beta, ThreePhase *out);

#endif /* FOC_H */
