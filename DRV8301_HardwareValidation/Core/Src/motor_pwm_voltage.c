#include "motor_pwm_voltage.h"
#include <math.h>
static bool config_valid(const motor_pwm_voltage_config_t *c)
{
  return c && c->period_ticks && c->core_cycles_per_tick && c->bus_max_age_cycles &&
    c->bus_max_age_cycles<0x80000000U &&
    (uint64_t)c->period_ticks*c->core_cycles_per_tick<0x40000000ULL &&
    isfinite(c->minimum_bus_v) && c->minimum_bus_v>0 &&
    isfinite(c->maximum_bus_v) && c->maximum_bus_v>c->minimum_bus_v;
}
static bool record_valid(const motor_pwm_voltage_config_t *c,const motor_pwm_voltage_record_t *r)
{
  if (!r || !r->valid || !r->bus_valid || !r->latch_confirmed || !r->epoch_confirmed ||
      !r->bridge_continuous || r->shadow_only || r->mode!=MOTOR_PWM_VOLTAGE_UP_PWM1 ||
      (r->source!=MOTOR_PWM_VOLTAGE_SYNTHETIC && r->source!=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL) ||
      !isfinite(r->bus_v) || r->bus_v<c->minimum_bus_v || r->bus_v>c->maximum_bus_v) return false;
  for (unsigned leg=0;leg<3;leg++) if (r->compare[leg]>c->period_ticks) return false;
  return true;
}
static bool sample_valid(const motor_pwm_voltage_record_t *r,const motor_pwm_voltage_sample_t *s,uint32_t period)
{
  return s && s->valid && s->aperture_confirmed && s->period==r->period && s->offset_cycles<period &&
    s->cycle==r->start_cycle+s->offset_cycles;
}
static bool bus_fresh(const motor_pwm_voltage_config_t *c,const motor_pwm_voltage_record_t *r,
  uint32_t begin,uint32_t end)
{
  return begin-r->bus_cycle<0x80000000U && end-r->bus_cycle<=c->bus_max_age_cycles;
}
static uint32_t high_cycles(uint32_t begin,uint32_t end,uint32_t edge)
{
  const uint32_t stop=end<edge ? end : edge;
  return stop>begin ? stop-begin : 0;
}
bool motor_pwm_voltage_reconstruct(const motor_pwm_voltage_config_t *c,
  const motor_pwm_voltage_record_t *before,const motor_pwm_voltage_record_t *after,
  const motor_pwm_voltage_sample_t *from,const motor_pwm_voltage_sample_t *to,
  motor_pwm_voltage_output_t *out)
{
  if (!out) return false;
  *out=(motor_pwm_voltage_output_t){0};
  if (!config_valid(c) || !record_valid(c,before) || !record_valid(c,after)) return false;
  const uint32_t period=(uint32_t)c->period_ticks*c->core_cycles_per_tick;
  if (after->period-before->period!=1U || after->start_cycle-before->start_cycle!=period ||
      before->source!=after->source || !sample_valid(before,from,period) || !sample_valid(after,to,period) ||
      !bus_fresh(c,before,from->cycle,after->start_cycle) ||
      !bus_fresh(c,after,after->start_cycle,to->cycle)) return false;
  const uint32_t duration=period-from->offset_cycles+to->offset_cycles;
  if (to->cycle-from->cycle!=duration) return false;
  float pole[3];
  for (unsigned leg=0;leg<3;leg++) {
    const uint32_t before_edge=(uint32_t)before->compare[leg]*c->core_cycles_per_tick;
    const uint32_t after_edge=(uint32_t)after->compare[leg]*c->core_cycles_per_tick;
    const uint32_t tail=high_cycles(from->offset_cycles,period,before_edge);
    const uint32_t head=high_cycles(0,to->offset_cycles,after_edge);
    pole[leg]=((float)tail/(float)duration)*before->bus_v+((float)head/(float)duration)*after->bus_v;
    if (!isfinite(pole[leg])) return false;
  }
  const float mean=pole[0]/3+pole[1]/3+pole[2]/3;
  const float beta=(pole[1]-pole[2])/1.7320508075688772f;
  float phase[3];
  for (unsigned leg=0;leg<3;leg++) {
    phase[leg]=pole[leg]-mean;
    if (!isfinite(phase[leg])) return false;
  }
  if (!isfinite(beta)) return false;
  *out=(motor_pwm_voltage_output_t){.from_period=from->period,.to_period=to->period,
    .begin_cycle=from->cycle,.end_cycle=to->cycle,.duration_cycles=duration,
    .phase={phase[0],phase[1],phase[2]},.alpha=phase[0],.beta=beta,.source=before->source,.valid=true};
  return true;
}
