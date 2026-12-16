#ifndef MOTOR_PWM_PLAN_H
#define MOTOR_PWM_PLAN_H
#include "motor_current_pi.h"
typedef struct {
  uint16_t period, conversion_ticks, margin_ticks, minimum_on_ticks;
  /* ADC预算就绪至周期更新的完整处理预留，单位为计数器tick；不得省略。 */
  uint16_t post_sample_ticks;
} motor_pwm_config_t;
typedef struct {
  uint16_t duty[3];
  motor_current_window_t sample;
  float applied_vd, applied_vq;
  uint32_t source_period, target_period, cycle;
  bool limited, valid, shadow_only;
} motor_pwm_plan_t;
bool motor_pwm_voltage_budget(const motor_pwm_config_t *config, float bus_v, float *limit_v);
/* 仅计算PWM1向上计数布局，不写CCR/MOE；下一周期标签不是装载截止证明。 */
bool motor_pwm_plan_shadow(const motor_pwm_config_t *config, const motor_current_pi_output_t *voltage,
  const motor_foc_angle_t *angle, const motor_current_pi_bus_t *bus, motor_pwm_plan_t *out);
/* rotation仅接同次观测输出；NULL保留原有独立三角计算。 */
bool motor_pwm_plan_shadow_rotation(const motor_pwm_config_t *config, const motor_current_pi_output_t *voltage,
  const motor_foc_angle_t *angle, const motor_current_pi_bus_t *bus, const motor_foc_rotation_t *rotation, motor_pwm_plan_t *out);
#endif
