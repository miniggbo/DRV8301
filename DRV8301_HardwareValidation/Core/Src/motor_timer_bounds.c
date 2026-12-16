#include "motor_timer_bounds.h"
bool motor_timer_bounds_build(const motor_timer_bounds_config_t *c,
  const motor_timer_snapshot_t *s, motor_timer_bounds_t *out)
{
  if (!out) return false;
  *out=(motor_timer_bounds_t){0};
  if (!c || !s || !s->valid || !c->period_ticks || !c->core_cycles_per_tick ||
      s->counter>=c->period_ticks || s->epoch_before!=s->period || s->epoch_after!=s->period) return false;
  const uint64_t period=(uint64_t)c->period_ticks*c->core_cycles_per_tick;
  if (period>=0x40000000ULL || c->assumed_counter_age_cycles>=period) return false;
  const uint32_t span=s->after_cycle-s->before_cycle;
  const uint64_t width=(uint64_t)span+c->assumed_counter_age_cycles+c->core_cycles_per_tick-1U;
  if (width>=period) return false;
  const uint32_t offset=(uint32_t)s->counter*c->core_cycles_per_tick;
  *out=(motor_timer_bounds_t){.period=s->period,
    .earliest=s->before_cycle-offset-c->assumed_counter_age_cycles-(c->core_cycles_per_tick-1U),
    .latest=s->after_cycle-offset,.width_cycles=(uint32_t)width,.valid=true,.model_only=true};
  return true;
}
