#ifndef MOTOR_CURRENT_PI_H
#define MOTOR_CURRENT_PI_H
#include "motor_foc_observation.h"
#include "motor_foc_handover.h"
typedef enum {
  MOTOR_CURRENT_PI_OK = 0,
  MOTOR_CURRENT_PI_CONFIG,
  MOTOR_CURRENT_PI_INPUT,
  MOTOR_CURRENT_PI_SEQUENCE,
  MOTOR_CURRENT_PI_BUS,
  MOTOR_CURRENT_PI_ANGLE_SOURCE,
  MOTOR_CURRENT_PI_NUMERIC
} motor_current_pi_fault_t;
typedef struct {
  float kp_d, kp_q, ki_d, ki_q;
  uint32_t core_hz, period_cycles, jitter_cycles, bus_max_age_cycles;
  float current_limit_a, voltage_limit_v, bus_min_v, bus_max_v;
} motor_current_pi_config_t;
typedef struct {
  float volts;
  uint32_t cycle;
  bool valid;
} motor_current_pi_bus_t;
typedef struct {
  float vd, vq, limit_v;
  uint32_t period_id, cycle;
  motor_foc_angle_source_t angle_source;
  bool saturated, valid, shadow_only;
} motor_current_pi_output_t;
typedef struct {
  motor_current_pi_config_t config;
  /* 初始化缓存；调用方不得直接改写，变更参数须重新init。 */
  motor_current_pi_config_t prepared_config;
  float nominal_dt;
  float integral_d, integral_q;
  uint32_t last_period, last_cycle;
  motor_foc_angle_source_t last_source;
  motor_current_pi_fault_t fault;
  bool initialized, have_frame;
} motor_current_pi_t;
bool motor_current_pi_init(motor_current_pi_t *pi, const motor_current_pi_config_t *config);
void motor_current_pi_reset(motor_current_pi_t *pi);
/* 仅影子计算：输入A、输出V，没有PWM下发接口；失败锁存，须显式复位。 */
bool motor_current_pi_shadow_step(motor_current_pi_t *pi, const motor_foc_observation_t *observation,
  float reference_d, float reference_q, const motor_current_pi_bus_t *bus, motor_current_pi_output_t *out);
/* 动态上限只可收紧固定限值；无效上限同样清积分并锁存。 */
bool motor_current_pi_shadow_step_limited(motor_current_pi_t *pi, const motor_foc_observation_t *observation,
  float reference_d, float reference_q, const motor_current_pi_bus_t *bus, float voltage_cap_v, motor_current_pi_output_t *out);
bool motor_current_pi_shadow_step_prepared(motor_current_pi_t *pi, const motor_foc_observation_t *observation,
  float reference_d, float reference_q, const motor_current_pi_bus_t *bus, float voltage_cap_v, motor_current_pi_output_t *out);
/* 仅影子来源交接：observation须由event.angle计算，混合已完成且坐标连续。
 * 不重置积分、不修改普通来源保护；事件须同帧且只接受一次COMMAND→ESTIMATE。 */
bool motor_current_pi_shadow_handover(motor_current_pi_t *pi,const motor_foc_observation_t *observation,
  float reference_d,float reference_q,const motor_current_pi_bus_t *bus,float voltage_cap_v,
  const motor_foc_handover_output_t *event,motor_current_pi_output_t *out);
#endif
