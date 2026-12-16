#include "motor_bemf_pll.h"
#include <math.h>
#if FOC_OBSERVER_PROFILE
#include "main.h"
uint32_t motor_bemf_pll_profile[5];
#define PLL_PROFILE(n) do {motor_bemf_pll_profile[n]=DWT->CYCCNT;motor_bemf_pll_profile[4]=(n)+1U;} while (0)
#else
#define PLL_PROFILE(n) ((void)0)
#endif
_Static_assert(sizeof(motor_bemf_pll_config_t)==44U,"配置缓存比较要求无填充布局");
_Static_assert(sizeof(motor_bemf_pll_output_t)==(sizeof(motor_bemf_voltage_source_t)==1U?24U:32U),"诊断字段不得扩大输出布局");
static const float pll_pi=3.14159265358979323846f;
static const float pll_tau=6.28318530717958647692f;
static bool config_equal(const motor_bemf_pll_config_t *a,const motor_bemf_pll_config_t *b)
{
  return motor_bemf_track_config_equal(&a->track,&b->track) && a->kp==b->kp && a->ki==b->ki &&
    a->maximum_phase_error==b->maximum_phase_error && a->confirm_frames==b->confirm_frames;
}
static bool config_valid(const motor_bemf_pll_config_t *c)
{
  motor_bemf_track_t check;
  if (!c || !motor_bemf_track_init(&check,&c->track)) return false;
  const float dt=((float)c->track.nominal_cycles+(float)c->track.jitter_cycles)/(float)c->track.clock_hz;
  return isfinite(c->kp) && c->kp>0 && isfinite(c->ki) && c->ki>0 &&
    isfinite(c->maximum_phase_error) && c->maximum_phase_error>0 && c->maximum_phase_error<pll_pi*.5f &&
    c->confirm_frames>=2 && c->kp*dt<=.25f && c->ki*dt*dt<=.01f;
}
bool motor_bemf_pll_init(motor_bemf_pll_t *s,const motor_bemf_pll_config_t *c)
{
  if (!s) return false;
  if (!config_valid(c)) { *s=(motor_bemf_pll_t){0};return false; }
  const motor_bemf_pll_config_t copy=*c;
  *s=(motor_bemf_pll_t){.config=copy,.prepared_config=copy,.initialized=true};
  return motor_bemf_track_init(&s->track,&copy.track);
}
static void clear_pll(motor_bemf_pll_t *s)
{
  s->angle=0;s->speed=0;s->width=0;s->confirm_count=0;s->seeded=false;
}
static bool invalidate(motor_bemf_pll_t *s,motor_bemf_pll_output_t *out,uint8_t rejection)
{
  if (out) out->rejection=rejection;
  if (s) {clear_pll(s);s->track.have_previous=false;s->track.confirm_count=0;s->track.direction=0;
    s->track.window_count=s->track.window_head=0U;}
  return false;
}
static float wrap_angle(float angle)
{
  if (angle>=0 && angle<pll_tau) return angle;
  if (angle>=pll_tau && angle<2*pll_tau) return angle-pll_tau;
  if (angle<0 && angle>=-pll_tau) {
    angle+=pll_tau;
    return angle>=pll_tau?0:angle;
  }
  angle=fmodf(angle,pll_tau);
  if (angle<0) angle+=pll_tau;
  if (angle>=pll_tau) angle=0;
  return angle;
}
static bool step(motor_bemf_pll_t *s,const motor_bemf_model_output_t *in,
  motor_bemf_pll_output_t *out,bool prepared,bool windowed)
{
  PLL_PROFILE(0);
  if (out) *out=(motor_bemf_pll_output_t){0};
  if (!s) return invalidate(s,out,MOTOR_BEMF_REJECT_PLL_CONFIG);
  if (!out || !in || !s->initialized ||
      (prepared?!config_equal(&s->config,&s->prepared_config):!config_valid(&s->config))) return invalidate(s,out,MOTOR_BEMF_REJECT_PLL_CONFIG);
  motor_bemf_track_output_t raw;
  PLL_PROFILE(1);
  const bool tracked=windowed?motor_bemf_track_step_windowed_prepared(&s->track,in,&raw):
    prepared?motor_bemf_track_step_prepared(&s->track,in,&raw):motor_bemf_track_step(&s->track,in,&raw);
  PLL_PROFILE(2);
  if (!tracked) {
    clear_pll(s);out->status=raw.status;out->rejection=raw.rejection;out->speed_rejection=raw.speed_rejection;return false;
  }
  const uint32_t width=in->cycle-in->previous_cycle;
  if (!s->seeded) {
    s->angle=raw.angle;s->speed=raw.speed;s->width=width;s->seeded=true;
    out->status=MOTOR_BEMF_TRACK_WARMUP;return false;
  }
  const motor_bemf_pll_config_t *c=&s->config;
  const float dt=(.5f*(float)s->width+.5f*(float)width)/(float)c->track.clock_hz;
  const float prediction=wrap_angle(s->angle+s->speed*dt);
  float error=raw.angle-prediction;
  if (error>pll_pi) error-=pll_tau;
  if (error<-pll_pi) error+=pll_tau;
  if (!isfinite(error) || fabsf(error)>c->maximum_phase_error) return invalidate(s,out,MOTOR_BEMF_REJECT_PLL_PHASE);
  const float speed=s->speed+c->ki*dt*error;
  const float angle=wrap_angle(prediction+c->kp*dt*error);
  if (!isfinite(speed) || !isfinite(angle) || fabsf(speed)<c->track.minimum_speed ||
      fabsf(speed)>c->track.maximum_speed || signbit(speed)!=signbit(raw.speed)) return invalidate(s,out,MOTOR_BEMF_REJECT_PLL_SPEED);
  s->angle=angle;s->speed=speed;s->width=width;
  PLL_PROFILE(3);
  if (s->confirm_count<c->confirm_frames) ++s->confirm_count;
  if (s->confirm_count<c->confirm_frames) {out->status=MOTOR_BEMF_TRACK_WARMUP;return false;}
  *out=(motor_bemf_pll_output_t){.period=raw.period,.midpoint_cycle=raw.midpoint_cycle,
    .angle=angle,.speed=speed,.phase_error=error,.source=raw.source,
    .status=MOTOR_BEMF_TRACK_CANDIDATE,.valid=true};
  return true;
}
bool motor_bemf_pll_step(motor_bemf_pll_t *s,const motor_bemf_model_output_t *in,motor_bemf_pll_output_t *out)
{return step(s,in,out,false,false);}
bool motor_bemf_pll_step_prepared(motor_bemf_pll_t *s,const motor_bemf_model_output_t *in,motor_bemf_pll_output_t *out)
{return step(s,in,out,true,false);}
bool motor_bemf_pll_step_windowed_prepared(motor_bemf_pll_t *s,const motor_bemf_model_output_t *in,motor_bemf_pll_output_t *out)
{return step(s,in,out,true,true);}
