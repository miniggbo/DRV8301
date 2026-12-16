#ifndef MOTOR_TIMER_BOUNDS_H
#define MOTOR_TIMER_BOUNDS_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
  uint16_t period_ticks, core_cycles_per_tick;
  uint32_t assumed_counter_age_cycles;
} motor_timer_bounds_config_t;
typedef struct {
  uint32_t period, epoch_before, epoch_after, before_cycle, after_cycle;
  uint16_t counter;
  bool valid;
} motor_timer_snapshot_t;
typedef struct {
  uint32_t period, earliest, latest, width_cycles;
  bool valid, model_only, hardware_qualified, aperture_confirmed;
} motor_timer_bounds_t;
/* 寄存器读数模型，不是ADC孔径或实测更新时刻。
 * 假定CNT读数时刻位于[before-age,after]，未知tick相位覆盖0..ratio-1。
 * age必须由调用者显式给出；0仅表示名义无额外读数年龄，不能授予硬件资格。
 * earliest/latest为u32环上的闭区间，宽度严格小于一个PWM周期。
 * 不取中点，不替换现有时间戳，资格字段恒false。 */
bool motor_timer_bounds_build(const motor_timer_bounds_config_t *config,
  const motor_timer_snapshot_t *snapshot, motor_timer_bounds_t *output);
#endif
