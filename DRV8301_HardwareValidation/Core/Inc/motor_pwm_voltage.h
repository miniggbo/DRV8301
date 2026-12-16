#ifndef MOTOR_PWM_VOLTAGE_H
#define MOTOR_PWM_VOLTAGE_H
#include <stdbool.h>
#include <stdint.h>
typedef enum {
  MOTOR_PWM_VOLTAGE_UNAVAILABLE=0,
  /* 与观测器实测来源值域分离，避免直接复制枚举被误认为APPLIED。 */
  MOTOR_PWM_VOLTAGE_SYNTHETIC=16,
  MOTOR_PWM_VOLTAGE_EXECUTION_MODEL=17
} motor_pwm_voltage_source_t;
typedef enum {MOTOR_PWM_VOLTAGE_UP_PWM1=1} motor_pwm_voltage_mode_t;
typedef struct {
  uint16_t period_ticks, core_cycles_per_tick;
  uint32_t bus_max_age_cycles;
  float minimum_bus_v, maximum_bus_v;
} motor_pwm_voltage_config_t;
typedef struct {
  uint32_t period, start_cycle, bus_cycle;
  uint16_t compare[3];
  float bus_v;
  motor_pwm_voltage_source_t source;
  motor_pwm_voltage_mode_t mode;
  bool valid, bus_valid, latch_confirmed, epoch_confirmed, bridge_continuous, shadow_only;
} motor_pwm_voltage_record_t;
typedef struct {
  uint32_t period, cycle, offset_cycles;
  bool valid, aperture_confirmed;
} motor_pwm_voltage_sample_t;
typedef struct {
  uint32_t from_period, to_period, begin_cycle, end_cycle, duration_cycles;
  float phase[3], alpha, beta;
  motor_pwm_voltage_source_t source;
  bool valid, measured, hardware_qualified;
} motor_pwm_voltage_output_t;
/* 单一PWM1上计数、三路高有效互补模式，周期号和cycle允许u32回绕。
 * record必须是整个相应周期模式/桥状态不变的锁存账本，不是CCR预装载读回。
 * sample偏移以核心周期表示，cycle必须对应孔径而非ADC软件回调。
 * 确认位是调用者证据契约，本模块不能验证其真实来源。
 * 母线按每周期常值近似，忽略死区/器件压降；结果不是实测电压。
 * 不提供到BEMF_APPLIED的自动转换，measured/hardware_qualified恒为false。 */
bool motor_pwm_voltage_reconstruct(const motor_pwm_voltage_config_t *config,
  const motor_pwm_voltage_record_t *before,const motor_pwm_voltage_record_t *after,
  const motor_pwm_voltage_sample_t *from,const motor_pwm_voltage_sample_t *to,
  motor_pwm_voltage_output_t *output);
#endif
