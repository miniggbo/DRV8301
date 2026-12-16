#ifndef MOTOR_BEMF_LAG_H
#define MOTOR_BEMF_LAG_H
#include "motor_bemf_pll.h"
typedef struct {
 uint32_t period,midpoint_cycle;
 float angle,lag;
 motor_bemf_voltage_source_t source;
 bool valid,nominal_only,hardware_qualified;
} motor_bemf_lag_output_t;
/* 仅20kHz名义稳态滤波补偿诊断，不修正模型偏差，不预测PWM时刻，不授予接管资格。
 * 输入PLL保持原样；失败清空输出。cutoff单位Hz、angle/lag单位rad。 */
bool motor_bemf_lag_nominal(const motor_bemf_pll_output_t *input,float cutoff_hz,
 uint32_t clock_hz,uint32_t period_cycles,motor_bemf_lag_output_t *output);
#endif
