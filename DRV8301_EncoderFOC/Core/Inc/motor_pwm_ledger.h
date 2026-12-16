#ifndef MOTOR_PWM_LEDGER_H
#define MOTOR_PWM_LEDGER_H
#include "motor_pwm_voltage.h"

typedef struct {
  uint32_t source_period, target_period, cycle, sample_cycle;
  uint16_t compare[3];
  bool valid;
} motor_pwm_ledger_command_t;
typedef enum {
  MOTOR_PWM_LEDGER_REJECTED=0,
  MOTOR_PWM_LEDGER_WARMUP,
  MOTOR_PWM_LEDGER_READY
} motor_pwm_ledger_result_t;
typedef struct {
  motor_pwm_voltage_config_t config;
  uint32_t submit_margin_cycles;
  motor_pwm_voltage_record_t before, active;
  motor_pwm_voltage_sample_t sample;
  motor_pwm_ledger_command_t pending;
  bool initialized, have_active, have_before, have_sample, have_pending;
} motor_pwm_ledger_t;

/* 纯软件事件账本；不写PWM，不生成锁存/孔径确认，不授予实机资格。
 * 锁存和孔径输入须由调用者提供独立证据，不能以CCR预装载或IRQ时刻代替。
 * margin单位为CPU周期；提交必须严格早于周期末减去margin。
 * sample_cycle须匹配当期已接收的合格采样，提交不得早于该采样。
 * 任一拒绝清除连续性；预热与拒绝均不输出可用电压。
 * 每实例仅允许串行调用，跨IRQ/前台的同步由适配层负责。 */
bool motor_pwm_ledger_init(motor_pwm_ledger_t *state, const motor_pwm_voltage_config_t *config,
  uint32_t submit_margin_cycles);
bool motor_pwm_ledger_submit(motor_pwm_ledger_t *state, const motor_pwm_ledger_command_t *command);
bool motor_pwm_ledger_latch(motor_pwm_ledger_t *state, const motor_pwm_voltage_record_t *record);
motor_pwm_ledger_result_t motor_pwm_ledger_sample(motor_pwm_ledger_t *state,
  const motor_pwm_voltage_sample_t *sample, motor_pwm_voltage_output_t *output);
#endif
