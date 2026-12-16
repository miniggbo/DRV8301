#include "motor_pwm_ledger.h"
#include <math.h>

static bool reject(motor_pwm_ledger_t *s)
{
  if (s) {
    const motor_pwm_voltage_config_t config=s->config;
    const uint32_t margin=s->submit_margin_cycles;
    const bool initialized=s->initialized;
    *s=(motor_pwm_ledger_t){.config=config,.submit_margin_cycles=margin,.initialized=initialized};
  }
  return false;
}
static uint32_t period_cycles(const motor_pwm_ledger_t *s)
{
  return (uint32_t)s->config.period_ticks*s->config.core_cycles_per_tick;
}
bool motor_pwm_ledger_init(motor_pwm_ledger_t *s, const motor_pwm_voltage_config_t *c, uint32_t margin)
{
  if (!s) return false;
  const motor_pwm_voltage_config_t config=c ? *c : (motor_pwm_voltage_config_t){0};
  *s=(motor_pwm_ledger_t){0};
  const uint64_t period=(uint64_t)config.period_ticks*config.core_cycles_per_tick;
  if (!period || period>=0x40000000ULL || !margin || margin>=period || !config.bus_max_age_cycles ||
      config.bus_max_age_cycles>=0x80000000U || !isfinite(config.minimum_bus_v) ||
      config.minimum_bus_v<=0 || !isfinite(config.maximum_bus_v) ||
      config.maximum_bus_v<=config.minimum_bus_v) return false;
  *s=(motor_pwm_ledger_t){.config=config,.submit_margin_cycles=margin,.initialized=true};
  return true;
}
bool motor_pwm_ledger_submit(motor_pwm_ledger_t *s, const motor_pwm_ledger_command_t *c)
{
  if (!s || !s->initialized || !s->have_active || !s->have_sample || s->have_pending || !c || !c->valid ||
      s->sample.period!=s->active.period || c->sample_cycle!=s->sample.cycle ||
      c->cycle-c->sample_cycle>=0x80000000U ||
      c->source_period!=s->active.period || c->target_period-c->source_period!=1U ||
      c->cycle-s->active.start_cycle>=period_cycles(s)-s->submit_margin_cycles) return reject(s);
  for (unsigned leg=0;leg<3;leg++) if (c->compare[leg]>s->config.period_ticks) return reject(s);
  s->pending=*c;
  s->have_pending=true;
  return true;
}
bool motor_pwm_ledger_latch(motor_pwm_ledger_t *s, const motor_pwm_voltage_record_t *r)
{
  if (!s || !s->initialized || !r || !r->valid || !r->bus_valid || !r->latch_confirmed ||
      !r->epoch_confirmed || !r->bridge_continuous || r->shadow_only ||
      r->mode!=MOTOR_PWM_VOLTAGE_UP_PWM1 ||
      (r->source!=MOTOR_PWM_VOLTAGE_SYNTHETIC && r->source!=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL) ||
      !isfinite(r->bus_v) || r->bus_v<s->config.minimum_bus_v || r->bus_v>s->config.maximum_bus_v ||
      r->start_cycle-r->bus_cycle>s->config.bus_max_age_cycles) return reject(s);
  for (unsigned leg=0;leg<3;leg++) if (r->compare[leg]>s->config.period_ticks) return reject(s);
  if (s->have_active) {
    if (!s->have_pending || r->period-s->active.period!=1U ||
        r->start_cycle-s->active.start_cycle!=period_cycles(s) || r->source!=s->active.source ||
        r->period!=s->pending.target_period) return reject(s);
    for (unsigned leg=0;leg<3;leg++) if (r->compare[leg]!=s->pending.compare[leg]) return reject(s);
    s->before=s->active;
    s->have_before=true;
  }
  s->active=*r;
  s->have_active=true;
  s->pending=(motor_pwm_ledger_command_t){0};
  s->have_pending=false;
  return true;
}
motor_pwm_ledger_result_t motor_pwm_ledger_sample(motor_pwm_ledger_t *s,
  const motor_pwm_voltage_sample_t *sample, motor_pwm_voltage_output_t *out)
{
  if (out) *out=(motor_pwm_voltage_output_t){0};
  if (!s || !s->initialized || !s->have_active || !sample || !out || !sample->valid ||
      !sample->aperture_confirmed || sample->period!=s->active.period ||
      sample->offset_cycles>=period_cycles(s) || sample->cycle!=s->active.start_cycle+sample->offset_cycles) {
    reject(s);
    return MOTOR_PWM_LEDGER_REJECTED;
  }
  if (!s->have_sample) {
    s->sample=*sample;
    s->have_sample=true;
    return MOTOR_PWM_LEDGER_WARMUP;
  }
  if (!s->have_before || !motor_pwm_voltage_reconstruct(&s->config,&s->before,&s->active,&s->sample,sample,out)) {
    reject(s);
    return MOTOR_PWM_LEDGER_REJECTED;
  }
  s->sample=*sample;
  return MOTOR_PWM_LEDGER_READY;
}
