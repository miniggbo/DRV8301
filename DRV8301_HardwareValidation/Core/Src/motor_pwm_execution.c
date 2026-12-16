#include "motor_pwm_execution.h"
#include "motor_foc_memory.h"
#include "mesc_config_equal.h"
#include <math.h>
#include "motor_float_finite.h"
#include <string.h>
_Static_assert(sizeof(motor_pwm_execution_config_t)==36U,"配置快照须覆盖全部九个字");
_Static_assert(_Alignof(motor_pwm_execution_config_t)>=_Alignof(motor_foc_alias_word_t),"配置快照须按字对齐");
static bool config_equal(const motor_pwm_execution_config_t *a,const motor_pwm_execution_config_t *b)
{
  return mesc_config_equal(a,b,sizeof(*a));
}
static bool config_valid(const motor_pwm_execution_config_t *c)
{
  const uint64_t period=c?(uint64_t)c->period_ticks*c->cycles_per_tick:0U;
  return c && period && period<0x40000000ULL && c->jitter_cycles<period && c->bus_max_age_cycles &&
    c->bus_max_age_cycles<0x80000000U && c->margin_ticks && c->deadtime_ticks<=c->margin_ticks &&
    c->margin_ticks<c->trigger && c->trigger<c->ready && c->ready<c->close && c->close<c->period_ticks &&
    motor_float_finite(c->minimum_bus_v) && c->minimum_bus_v>0 && motor_float_finite(c->maximum_bus_v) &&
    c->maximum_bus_v>c->minimum_bus_v && motor_float_finite(c->current_sign_threshold) && c->current_sign_threshold>0;
}
bool motor_pwm_execution_init(motor_pwm_execution_t *s,const motor_pwm_execution_config_t *c)
{
  if (!s) return false;
  const motor_pwm_execution_config_t copy=c?*c:(motor_pwm_execution_config_t){0};
  *s=(motor_pwm_execution_t){0};
  if (!c || !config_valid(&copy)) return false;
  s->config=copy;memcpy(&s->prepared_config,&s->config,sizeof(s->config));s->initialized=true;return true;
}
bool motor_pwm_execution_set_soft_current(motor_pwm_execution_t *s,float full_current_a)
{
  if (!s || !s->initialized || s->have_previous || s->soft_current_a!=0 || s->prepared_soft_current_a!=0 ||
      !config_equal(&s->config,&s->prepared_config) || !motor_float_finite(full_current_a) ||
      full_current_a<=s->config.current_sign_threshold || full_current_a>2) return false;
  s->soft_current_a=s->prepared_soft_current_a=full_current_a;return true;
}
static motor_pwm_execution_result_t reject(motor_pwm_execution_t *s)
{
  if (s) s->have_previous=false;
  return MOTOR_PWM_EXECUTION_REJECTED;
}
static motor_pwm_execution_result_t step(motor_pwm_execution_t *s,
  const motor_pwm_execution_input_t *in,motor_pwm_voltage_output_t *out,bool prepared)
{
  if (out) motor_foc_clear(out,sizeof(*out));
  if (!s || !out || !s->initialized || s->soft_current_a!=s->prepared_soft_current_a ||
      (prepared?!config_equal(&s->config,&s->prepared_config):!config_valid(&s->config)) || !in || !in->valid ||
      !in->bus_valid || !in->submission_confirmed || !in->update_observed || in->command_period!=in->period ||
      (in->source!=MOTOR_PWM_VOLTAGE_SYNTHETIC && in->source!=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL)) return reject(s);
  const motor_pwm_execution_config_t *c=&s->config;
  if (!motor_float_finite(in->bus_v) || in->bus_v<c->minimum_bus_v || in->bus_v>c->maximum_bus_v ||
      in->cycle-in->bus_end>=0x80000000U || in->bus_end-in->bus_begin>c->bus_max_age_cycles ||
      in->cycle-in->bus_begin>c->bus_max_age_cycles || in->counter<c->ready || in->counter>=c->close) return reject(s);
  for (unsigned leg=0U;leg<3U;++leg)
    if (!motor_float_finite(in->current[leg]) || in->compare[leg]<c->margin_ticks ||
        (uint32_t)in->compare[leg]+c->margin_ticks>c->trigger) return reject(s);
  if (!in->bridge_enabled) {s->have_previous=false;return MOTOR_PWM_EXECUTION_WARMUP;}
  if (!s->have_previous || !in->bridge_continuous) {
    s->previous=*in;s->have_previous=true;return MOTOR_PWM_EXECUTION_WARMUP;
  }
  const uint32_t period=(uint32_t)c->period_ticks*c->cycles_per_tick;
  const uint32_t elapsed=in->cycle-s->previous.cycle;
  const int64_t expected=(int64_t)period+((int32_t)in->counter-s->previous.counter)*c->cycles_per_tick;
  if (in->period-s->previous.period!=1U || in->source!=s->previous.source ||
      elapsed<period-c->jitter_cycles || elapsed>period+c->jitter_cycles ||
      (int64_t)elapsed-expected>(int64_t)c->jitter_cycles || expected-(int64_t)elapsed>(int64_t)c->jitter_cycles)
    return reject(s);
  float pole[3];
  const float inverse=s->soft_current_a>0?1.0f/s->soft_current_a:0;
  float model_deadtime_ticks=c->deadtime_ticks;
#if MESC_HOLD_DEADTIME_CURVE
  /* 只缩放电压模型，三相峰值恢复后沿用原补偿。 */
  float peak=fabsf(in->current[0]);
  const float v_abs=fabsf(in->current[1]),w_abs=fabsf(in->current[2]);
  if (v_abs>peak) peak=v_abs;
  if (w_abs>peak) peak=w_abs;
  if (peak<.32f)
    model_deadtime_ticks*=peak<=.16f?.40f:.40f+(peak-.16f)*3.75f;
#endif
  for (unsigned leg=0U;leg<3U;++leg) {
    float ticks=in->compare[leg];
    if (s->soft_current_a>0) {
      float fraction=in->current[leg]*inverse;
      if (fraction>1) fraction=1;
      if (fraction<-1) fraction=-1;
      ticks-=model_deadtime_ticks*fraction;
    } else {
      if (in->current[leg]>c->current_sign_threshold) ticks-=c->deadtime_ticks;
      if (in->current[leg]<-c->current_sign_threshold) ticks+=c->deadtime_ticks;
    }
    pole[leg]=(ticks*(float)c->cycles_per_tick/(float)elapsed)*in->bus_v;
    if (!motor_float_finite(pole[leg])) return reject(s);
  }
  const float mean=pole[0]/3.0f+pole[1]/3.0f+pole[2]/3.0f;
  const float phase[3]={pole[0]-mean,pole[1]-mean,pole[2]-mean};
  const float beta=(pole[1]-pole[2])/1.7320508075688772f;
  if (!motor_float_finite(phase[0]) || !motor_float_finite(phase[1]) || !motor_float_finite(phase[2]) || !motor_float_finite(beta)) return reject(s);
  out->from_period=s->previous.period;out->to_period=in->period;
  out->begin_cycle=s->previous.cycle;out->end_cycle=in->cycle;out->duration_cycles=elapsed;
  for (unsigned leg=0U;leg<3U;++leg) out->phase[leg]=phase[leg];
  out->alpha=phase[0];out->beta=beta;out->source=in->source;out->valid=true;
  s->previous=*in;
  return MOTOR_PWM_EXECUTION_READY;
}
motor_pwm_execution_result_t motor_pwm_execution_step(motor_pwm_execution_t *s,
  const motor_pwm_execution_input_t *in,motor_pwm_voltage_output_t *out)
{return step(s,in,out,false);}
motor_pwm_execution_result_t motor_pwm_execution_step_prepared(motor_pwm_execution_t *s,
  const motor_pwm_execution_input_t *in,motor_pwm_voltage_output_t *out)
{return step(s,in,out,true);}
