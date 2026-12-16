#ifndef MOTOR_FOC_SHADOW_H
#define MOTOR_FOC_SHADOW_H
#include "motor_pwm_plan.h"
typedef enum {
  MOTOR_FOC_SHADOW_OK = 0,
  MOTOR_FOC_SHADOW_CONFIG,
  MOTOR_FOC_SHADOW_FRAME,
  MOTOR_FOC_SHADOW_ANGLE,
  MOTOR_FOC_SHADOW_BUS,
  MOTOR_FOC_SHADOW_PI,
  MOTOR_FOC_SHADOW_PWM
} motor_foc_shadow_fault_t;
typedef struct {
  motor_current_pi_config_t pi;
  motor_pwm_config_t pwm;
  uint32_t frame_max_age_cycles;
} motor_foc_shadow_config_t;
typedef struct {
  motor_foc_shadow_config_t config;
  motor_current_pi_t pi;
  motor_foc_shadow_fault_t fault;
  bool initialized;
} motor_foc_shadow_t;
typedef struct {
  motor_foc_observation_t observation;
  motor_current_pi_output_t pi;
  motor_pwm_plan_t pwm;
  bool valid, shadow_only;
} motor_foc_shadow_output_t;
typedef struct {
  uint32_t cycle[6];
  uint8_t count;
} motor_foc_shadow_profile_t;
typedef uint32_t (*motor_foc_shadow_clock_t)(void);
bool motor_foc_shadow_init(motor_foc_shadow_t *state, const motor_foc_shadow_config_t *config);
void motor_foc_shadow_reset(motor_foc_shadow_t *state);
/* 全链只输出影子规划，不具备驱动授权、周期装载或实际执行接口。 */
bool motor_foc_shadow_step(motor_foc_shadow_t *state, const motor_current_frame_t *frame, uint32_t vdda_mv,
  const motor_foc_angle_t *angle, const motor_current_pi_bus_t *bus, float reference_d, float reference_q,
  uint32_t now_cycle, motor_foc_shadow_output_t *out);
/* 完整初始化后使用；PI配置须与初始化快照逐字一致，变化即拒绝。 */
bool motor_foc_shadow_step_prepared(motor_foc_shadow_t *state, const motor_current_frame_t *frame, uint32_t vdda_mv,
  const motor_foc_angle_t *angle, const motor_current_pi_bus_t *bus, float reference_d, float reference_q,
  uint32_t now_cycle, motor_foc_shadow_output_t *out);
bool motor_foc_shadow_step_profiled(motor_foc_shadow_t *state, const motor_current_frame_t *frame, uint32_t vdda_mv,
  const motor_foc_angle_t *angle, const motor_current_pi_bus_t *bus, float reference_d, float reference_q,
  uint32_t now_cycle, motor_foc_shadow_output_t *out, motor_foc_shadow_clock_t clock, motor_foc_shadow_profile_t *profile);
/* 紧凑入口只返回规划，不归档观测/PI大结构，保护与诊断入口共用；仍禁止实际下发。 */
bool motor_foc_shadow_step_realtime(motor_foc_shadow_t *state, const motor_current_frame_t *frame, uint32_t vdda_mv,
  const motor_foc_angle_t *angle, const motor_current_pi_bus_t *bus, float reference_d, float reference_q,
  uint32_t now_cycle, motor_pwm_plan_t *out);
#endif
