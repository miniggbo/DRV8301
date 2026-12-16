#include "motor_bemf_track.h"
#include "motor_emf_norm.h"
#include <math.h>
_Static_assert(sizeof(motor_bemf_track_config_t)==28U,"配置缓存比较要求无填充布局");
_Static_assert(sizeof(motor_bemf_track_output_t)==(sizeof(motor_bemf_voltage_source_t)==1U?20U:28U),"诊断字段不得扩大输出布局");
static const float track_pi=3.14159265358979323846f;
static const float track_tau=6.28318530717958647692f;
static bool config_valid(const motor_bemf_track_config_t *c)
{
  return c && c->clock_hz && c->nominal_cycles && c->nominal_cycles<0x80000000U &&
    c->jitter_cycles<c->nominal_cycles && c->nominal_cycles+c->jitter_cycles<0x80000000U &&
    c->confirm_frames>=2 && isfinite(c->minimum_emf) && c->minimum_emf>0 &&
    isfinite(c->minimum_speed) && c->minimum_speed>0 &&
    isfinite(c->maximum_speed) && c->maximum_speed>c->minimum_speed &&
    c->maximum_speed*((float)c->nominal_cycles+(float)c->jitter_cycles)/(float)c->clock_hz<track_pi*.5f;
}
bool motor_bemf_track_init(motor_bemf_track_t *s,const motor_bemf_track_config_t *c)
{
  if (!s) return false;
  if (!config_valid(c)) { *s=(motor_bemf_track_t){0};return false; }
  const motor_bemf_track_config_t copy=*c;
  *s=(motor_bemf_track_t){.config=copy,.prepared_config=copy,.initialized=true};
  s->window_qualified=((uint64_t)copy.nominal_cycles+copy.jitter_cycles)*MOTOR_BEMF_SPEED_WINDOW_FRAMES<0x80000000ULL &&
    copy.maximum_speed*((float)copy.nominal_cycles+copy.jitter_cycles)/(float)copy.clock_hz*MOTOR_BEMF_SPEED_WINDOW_FRAMES<track_pi*.5f;
  return true;
}
static bool invalidate(motor_bemf_track_t *s,motor_bemf_track_output_t *out,uint8_t rejection)
{
  if (out) out->rejection=rejection;
  if (s) {s->have_previous=false;s->confirm_count=0;s->direction=0;s->window_count=s->window_head=0U;}
  return false;
}
static void remember(motor_bemf_track_t *s,const motor_bemf_model_output_t *in,uint32_t width,float phase)
{
  s->period=in->period;s->cycle=in->cycle;s->width=width;s->phase=phase;
  s->source=in->source;s->have_previous=true;
  if (s->windowed) {
    const unsigned head=s->window_head;
    s->window_phase[head]=phase;s->window_cycle[head]=in->cycle;s->window_width[head]=width;
    s->window_head=(uint8_t)((head+1U)%MOTOR_BEMF_SPEED_WINDOW_FRAMES);
    if (s->window_count<MOTOR_BEMF_SPEED_WINDOW_FRAMES) ++s->window_count;
  }
}
static bool step(motor_bemf_track_t *s,const motor_bemf_model_output_t *in,
  motor_bemf_track_output_t *out,bool prepared,bool windowed)
{
  if (out) *out=(motor_bemf_track_output_t){0};
  if (!s) return invalidate(s,out,MOTOR_BEMF_REJECT_TRACK_INPUT);
  if (!out || !in || !s->initialized ||
      (prepared?!motor_bemf_track_config_equal(&s->config,&s->prepared_config):!config_valid(&s->config)) || !in->valid || !in->observable ||
      !isfinite(in->emf_alpha) || !isfinite(in->emf_beta) ||
      !motor_bemf_source_valid(in->source)) return invalidate(s,out,MOTOR_BEMF_REJECT_TRACK_INPUT);
  if ((windowed && !s->window_qualified) || (s->have_previous && s->windowed!=windowed))
    return invalidate(s,out,MOTOR_BEMF_REJECT_TRACK_INPUT);
  s->windowed=windowed;
  const motor_bemf_track_config_t *c=&s->config;
  const uint32_t width=in->cycle-in->previous_cycle;
  const float magnitude=motor_emf_norm(in->emf_alpha,in->emf_beta,c->minimum_emf);
  if (width<c->nominal_cycles-c->jitter_cycles || width>c->nominal_cycles+c->jitter_cycles)
    return invalidate(s,out,MOTOR_BEMF_REJECT_INTERVAL);
  if (!isfinite(magnitude) || magnitude<c->minimum_emf) return invalidate(s,out,MOTOR_BEMF_REJECT_MAGNITUDE);
  const float phase=atan2f(in->emf_beta,in->emf_alpha);
  if (!s->have_previous) {
    s->window_count=s->window_head=0U;
    remember(s,in,width,phase);out->status=MOTOR_BEMF_TRACK_WARMUP;return false;
  }
  if (in->period-s->period!=1U || in->previous_cycle!=s->cycle || in->source!=s->source)
    return invalidate(s,out,MOTOR_BEMF_REJECT_SEQUENCE);
  if (windowed && s->window_count<MOTOR_BEMF_SPEED_WINDOW_FRAMES) {
    remember(s,in,width,phase);out->status=MOTOR_BEMF_TRACK_WARMUP;return false;
  }
  const unsigned head=s->window_head;
  float delta=phase-(windowed?s->window_phase[head]:s->phase);
  if (delta>track_pi) delta-=track_tau;
  if (delta<-track_pi) delta+=track_tau;
  const float span=windowed?(float)(in->cycle-s->window_cycle[head])+
    .5f*((float)s->window_width[head]-(float)width):.5f*(float)s->width+.5f*(float)width;
  const float midpoint_dt=span/(float)c->clock_hz;
  const float speed=delta/midpoint_dt;
  const int8_t direction=speed>0 ? 1 : -1;
  if (!isfinite(speed) || fabsf(speed)<c->minimum_speed || fabsf(speed)>c->maximum_speed) {
    out->speed_rejection=!isfinite(speed)?MOTOR_BEMF_SPEED_NONFINITE:
      fabsf(speed)<c->minimum_speed?MOTOR_BEMF_SPEED_BELOW:MOTOR_BEMF_SPEED_ABOVE;
    return invalidate(s,out,MOTOR_BEMF_REJECT_TRACK_SPEED);
  }
  if (s->direction && s->direction!=direction) return invalidate(s,out,MOTOR_BEMF_REJECT_DIRECTION);
  s->direction=direction;
  if (s->confirm_count<c->confirm_frames) ++s->confirm_count;
  remember(s,in,width,phase);
  if (s->confirm_count<c->confirm_frames) {out->status=MOTOR_BEMF_TRACK_WARMUP;return false;}
  float angle=phase-direction*(track_pi*.5f);
  if (angle<0) angle+=track_tau;
  if (angle>=track_tau) angle-=track_tau;
  *out=(motor_bemf_track_output_t){.period=in->period,.midpoint_cycle=in->cycle-width/2,
    .angle=angle,.speed=speed,.source=in->source,.status=MOTOR_BEMF_TRACK_CANDIDATE,.valid=true};
  return true;
}
bool motor_bemf_track_step(motor_bemf_track_t *s,const motor_bemf_model_output_t *in,motor_bemf_track_output_t *out)
{return step(s,in,out,false,false);}
bool motor_bemf_track_step_prepared(motor_bemf_track_t *s,const motor_bemf_model_output_t *in,motor_bemf_track_output_t *out)
{return step(s,in,out,true,false);}
bool motor_bemf_track_step_windowed_prepared(motor_bemf_track_t *s,const motor_bemf_model_output_t *in,motor_bemf_track_output_t *out)
{return step(s,in,out,true,true);}
