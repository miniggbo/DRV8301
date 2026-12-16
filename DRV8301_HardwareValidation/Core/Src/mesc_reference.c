#include "mesc_reference.h"
#include "mesc_probe_profile.h"
#include "motor_float_finite.h"
#include "motor_foc_memory.h"
#include "mesc_config_equal.h"
#include "motor_timing.h"
#include <float.h>
#include <math.h>
#include <string.h>
static float clamp(float value,float limit){return fmaxf(-limit,fminf(limit,value));}
static bool ready(const mesc_reference_t *s)
{return s && s->initialized && !s->fault && mesc_config_equal(&s->config,&s->prepared,sizeof(s->config));}
static bool fail(mesc_reference_t *s,float *d,float *q)
{
 if(s){s->fault=true;s->d=s->q=s->integral_q=0;}
 if(d)*d=0;if(q)*q=0;return false;
}
static bool speed_valid(const mesc_reference_t *s,float speed)
{return motor_float_finite(speed) && fabsf(speed)>=5 && fabsf(speed)<=s->config.maximum_hz && speed*s->config.target_hz>0;}
static bool bounded(float d,float q,float limit,float tolerance)
{const double radius=(double)limit*tolerance;return motor_float_finite(d) && motor_float_finite(q) && (double)d*d+(double)q*q<=radius*radius;}
static void project(float *d,float *q,float limit)
{
 if(!bounded(*d,*q,limit,1.f)){
  const double square=(double)*d * *d+(double)*q * *q;
  const double scale=(double)limit*(1-4*FLT_EPSILON)/sqrt(square);
  *d=(float)(*d*scale);*q=(float)(*q*scale);
 }
}
bool mesc_reference_init(mesc_reference_t *s,const mesc_reference_config_t *c)
{
 if(!s)return false;
 const mesc_reference_config_t copy=c?*c:(mesc_reference_config_t){0};motor_foc_clear(s,sizeof(*s));c=&copy;
 const float values[]={c->alignment_a,c->current_limit_a,c->target_hz,c->maximum_hz,c->kp_hz,c->ki_hz,c->slew_a_s};
 for(unsigned i=0;i<sizeof(values)/sizeof(*values);i++)if(!motor_float_finite(values[i]))return false;
 if(!c->ramp_frames || !c->hold_frames || (uint64_t)c->ramp_frames+c->hold_frames>400000U ||
  c->current_limit_a<1e-6f || c->current_limit_a>MESC_PROBE_CURRENT_A || c->alignment_a<=0 || c->alignment_a>c->current_limit_a ||
  fabsf(c->target_hz)<5 || fabsf(c->target_hz)>c->maximum_hz || c->maximum_hz>100 ||
  c->kp_hz<0 || c->kp_hz>.1f || c->ki_hz<0 || c->ki_hz>1 || c->slew_a_s<=0 || c->slew_a_s>10000)return false;
 s->config=*c;memcpy(&s->prepared,&s->config,sizeof(s->config));s->initialized=true;return true;
}
bool mesc_reference_align(mesc_reference_t *s,uint32_t frame,float *d,float *q)
{
 if(!ready(s) || !d || !q || s->tracking || frame>s->config.ramp_frames+s->config.hold_frames ||
  (!s->have_alignment && frame) || (s->have_alignment && frame-s->alignment_index!=1U))return fail(s,d,q);
 s->d=s->config.alignment_a*(frame<s->config.ramp_frames?(float)frame/s->config.ramp_frames:1.f);s->q=0;
 s->alignment_index=frame;s->have_alignment=true;*d=s->d;*q=s->q;return true;
}
bool mesc_reference_enter(mesc_reference_t *s,float d,float q,float speed)
{
 if(!ready(s) || s->tracking || !s->have_alignment ||
  s->alignment_index+1U<s->config.ramp_frames+s->config.hold_frames || !speed_valid(s,speed) ||
  !motor_float_finite(d) || !motor_float_finite(q))return fail(s,NULL,NULL);
 const double square=(double)d*d+(double)q*q,limit=s->config.current_limit_a;
 const double tolerated=limit*(1+4*FLT_EPSILON);
 if(square>tolerated*tolerated)return fail(s,NULL,NULL);
 if(square>limit*limit){const double scale=limit*(1-4*FLT_EPSILON)/sqrt(square);d=(float)(d*scale);q=(float)(q*scale);}
 s->d=d;s->q=q;
 s->integral_q=clamp(q-s->config.kp_hz*(s->config.target_hz-speed),s->config.current_limit_a);
 s->tracking=true;return true;
}
bool mesc_reference_step(mesc_reference_t *s,float speed,float dt,float *d,float *q)
{
 if(!ready(s) || !s->tracking || !d || !q || !speed_valid(s,speed) || !motor_float_finite(dt) ||
  dt<(float)(MOTOR_FOC_PERIOD_CYCLES-MOTOR_FOC_JITTER_CYCLES)/MOTOR_CORE_CLOCK_HZ ||
  dt>(float)(MOTOR_FOC_PERIOD_CYCLES+MOTOR_FOC_JITTER_CYCLES)/MOTOR_CORE_CLOCK_HZ ||
  !motor_float_finite(s->integral_q) || fabsf(s->integral_q)>s->config.current_limit_a ||
  !bounded(s->d,s->q,s->config.current_limit_a,1.f))return fail(s,d,q);
 const float error=s->config.target_hz-speed,limit=s->config.current_limit_a;
 const float candidate=clamp(s->integral_q+s->config.ki_hz*error*dt,limit);
 const float raw=s->config.kp_hz*error+candidate;
 if(!((raw>limit && error>0) || (raw<-limit && error<0)))s->integral_q=candidate;
 const float target=clamp(s->config.kp_hz*error+s->integral_q,limit);
 const float distance=fabsf(s->d)+fabsf(target-s->q),change=s->config.slew_a_s*dt;
 const float fraction=distance>change?change/distance:1.f;
 s->d+=fraction*(-s->d);s->q+=fraction*(target-s->q);project(&s->d,&s->q,limit);
 *d=s->d;*q=s->q;return true;
}
