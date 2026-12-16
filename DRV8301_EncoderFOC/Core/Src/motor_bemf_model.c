#include "motor_bemf_model.h"
#include "motor_emf_norm.h"
#include "motor_foc_memory.h"
#include <math.h>
#include "motor_float_finite.h"
#include <stddef.h>
_Static_assert(sizeof(motor_bemf_model_config_t)==24U,"配置快照须覆盖全部六个字");
_Static_assert(_Alignof(motor_bemf_model_config_t)>=_Alignof(motor_foc_alias_word_t),"配置快照须按字对齐");
static bool config_equal(const motor_bemf_model_config_t *a,const motor_bemf_model_config_t *b)
{
  const motor_foc_alias_word_t *left=(const void *)a,*right=(const void *)b;
  return ((left[0]^right[0])|(left[1]^right[1])|(left[2]^right[2])|
    (left[3]^right[3])|(left[4]^right[4])|(left[5]^right[5]))==0U;
}
static bool config_valid(const motor_bemf_model_config_t *c)
{
  return c && motor_float_finite(c->resistance) && c->resistance>0 &&
    motor_float_finite(c->inductance) && c->inductance>0 &&
    motor_float_finite(c->minimum_emf) && c->minimum_emf>0 && c->clock_hz &&
    c->nominal_cycles && c->nominal_cycles<0x80000000U &&
    c->jitter_cycles<c->nominal_cycles &&
    c->nominal_cycles+c->jitter_cycles<0x80000000U;
}
bool motor_bemf_model_init(motor_bemf_model_t *s,const motor_bemf_model_config_t *c)
{
  if (!s) return false;
  if (!config_valid(c)) { *s=(motor_bemf_model_t){0};return false; }
  const motor_bemf_model_config_t copy=*c;
  *s=(motor_bemf_model_t){.config=copy,.prepared_config=copy,.initialized=true};
  return true;
}
static void remember(motor_bemf_model_t *s,const motor_bemf_model_input_t *in)
{
  s->period=in->period;s->cycle=in->cycle;
  s->current_alpha=in->current_alpha;s->current_beta=in->current_beta;
  s->source=in->voltage_source;s->have_previous=true;
}
static bool step(motor_bemf_model_t *s,const motor_bemf_model_input_t *in,
  motor_bemf_model_output_t *out,bool prepared)
{
  if (out) *out=(motor_bemf_model_output_t){0};
  if (!s) return false;
  if (!out || !in || !s->initialized ||
      (prepared?!config_equal(&s->config,&s->prepared_config):!config_valid(&s->config)) || !in->valid ||
      !motor_float_finite(in->current_alpha) || !motor_float_finite(in->current_beta) ||
      !motor_float_finite(in->voltage_alpha) || !motor_float_finite(in->voltage_beta) ||
      !motor_bemf_source_valid(in->voltage_source)) {
    s->have_previous=false;return false;
  }
  if (!s->have_previous) {remember(s,in);return false;}
  const uint32_t elapsed=in->cycle-s->cycle;
  const motor_bemf_model_config_t *c=&s->config;
  if (in->period-s->period!=1U || in->previous_period!=s->period ||
      in->previous_cycle!=s->cycle || in->voltage_source!=s->source ||
      elapsed<c->nominal_cycles-c->jitter_cycles ||
      elapsed>c->nominal_cycles+c->jitter_cycles) {
    s->have_previous=false;return false;
  }
  const float inverse_dt=(float)c->clock_hz/(float)elapsed;
  const float ea=in->voltage_alpha-c->resistance*(0.5f*s->current_alpha+0.5f*in->current_alpha)-
    c->inductance*(in->current_alpha-s->current_alpha)*inverse_dt;
  const float eb=in->voltage_beta-c->resistance*(0.5f*s->current_beta+0.5f*in->current_beta)-
    c->inductance*(in->current_beta-s->current_beta)*inverse_dt;
  const float magnitude=motor_emf_norm(ea,eb,c->minimum_emf);
  if (!motor_float_finite(ea) || !motor_float_finite(eb) || !motor_float_finite(magnitude)) {
    s->have_previous=false;return false;
  }
  *out=(motor_bemf_model_output_t){.period=in->period,.cycle=in->cycle,
    .previous_cycle=s->cycle,.emf_alpha=ea,.emf_beta=eb,.magnitude=magnitude,
    .source=in->voltage_source,.valid=true,.observable=magnitude>=c->minimum_emf};
  remember(s,in);
  return true;
}
bool motor_bemf_model_step(motor_bemf_model_t *s,const motor_bemf_model_input_t *in,
  motor_bemf_model_output_t *out)
{return step(s,in,out,false);}
bool motor_bemf_model_step_prepared(motor_bemf_model_t *s,const motor_bemf_model_input_t *in,
  motor_bemf_model_output_t *out)
{return step(s,in,out,true);}
