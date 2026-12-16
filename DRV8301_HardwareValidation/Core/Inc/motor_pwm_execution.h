#ifndef MOTOR_PWM_EXECUTION_H
#define MOTOR_PWM_EXECUTION_H
#include "motor_pwm_voltage.h"
typedef struct {
  uint16_t period_ticks,cycles_per_tick,trigger,ready,close,margin_ticks,deadtime_ticks;
  uint32_t jitter_cycles,bus_max_age_cycles;
  float minimum_bus_v,maximum_bus_v,current_sign_threshold;
} motor_pwm_execution_config_t;
typedef struct {
  uint32_t period,cycle,command_period,bus_begin,bus_end;
  uint16_t counter,compare[3];
  float current[3],bus_v;
  motor_pwm_voltage_source_t source;
  bool valid,bus_valid,submission_confirmed,update_observed,bridge_enabled,bridge_continuous;
} motor_pwm_execution_input_t;
typedef struct {
  motor_pwm_execution_config_t config;
  motor_pwm_execution_config_t prepared_config;
  motor_pwm_execution_input_t previous;
  float soft_current_a,prepared_soft_current_a;
  bool initialized,have_previous;
} motor_pwm_execution_t;
typedef enum {MOTOR_PWM_EXECUTION_REJECTED=0,MOTOR_PWM_EXECUTION_WARMUP,MOTOR_PWM_EXECUTION_READY} motor_pwm_execution_result_t;
bool motor_pwm_execution_init(motor_pwm_execution_t *state,const motor_pwm_execution_config_t *config);
/* 仅初始化后、首次预热前启用；宽度为候选参数，不是电流保护阈值。 */
bool motor_pwm_execution_set_soft_current(motor_pwm_execution_t *state,float full_current_a);
/* 仅执行模型，不冒充旧严格ledger的锁存/孔径确认。
 * 相邻响应点都在三相共同低区，区间只含当前周期完整高脉冲。
 * submission/update/桥连续性由调用方提供真实记录；合成来源须明确标记。
 * 母线按周期常值近似，deadtime只补已知TIM死区，器件/驱动压降仍未知。
 * 时间为响应区间模型；measured/hardware_qualified恒false，无驱动接口。 */
motor_pwm_execution_result_t motor_pwm_execution_step(motor_pwm_execution_t *state,
  const motor_pwm_execution_input_t *input,motor_pwm_voltage_output_t *output);
/* 初始化后配置须与快照逐字一致；动态输入门和输出算式与通用入口共用。 */
motor_pwm_execution_result_t motor_pwm_execution_step_prepared(motor_pwm_execution_t *state,
  const motor_pwm_execution_input_t *input,motor_pwm_voltage_output_t *output);
#endif
