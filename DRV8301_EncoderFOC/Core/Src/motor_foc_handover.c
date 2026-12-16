#include "motor_foc_handover.h"
#include "motor_foc_memory.h"
#include "motor_angle_difference.h"
#include <math.h>
#include "motor_float_finite.h"
static const float handover_pi=3.14159265358979323846f;
static const float handover_tau=6.28318530717958647692f;
static bool configuration_valid(const motor_foc_handover_config_t *c)
{
  return c && c->core_hz && c->period_cycles && c->jitter_cycles<c->period_cycles &&
    (uint64_t)c->period_cycles+c->jitter_cycles<0x80000000ULL && c->maximum_age_cycles &&
    c->maximum_age_cycles<=c->period_cycles && c->confirm_frames>=2U && c->blend_frames &&
    motor_float_finite(c->minimum_speed) && c->minimum_speed>0 && motor_float_finite(c->maximum_speed) &&
    c->maximum_speed>c->minimum_speed && motor_float_finite(c->maximum_speed_error) && c->maximum_speed_error>=0 &&
    motor_float_finite(c->maximum_phase_error) && c->maximum_phase_error>0 && c->maximum_phase_error<handover_pi &&
    motor_float_finite(c->maximum_correction_step) && c->maximum_correction_step>0 &&
    c->maximum_correction_step<=c->maximum_phase_error &&
    c->maximum_speed*((float)c->period_cycles+c->jitter_cycles)/c->core_hz<handover_pi;
}
bool motor_foc_handover_init(motor_foc_handover_t *s,const motor_foc_handover_config_t *c)
{
  if (!s) return false;
  if (!configuration_valid(c)) {*s=(motor_foc_handover_t){0};return false;}
  const motor_foc_handover_config_t copy=*c;
  *s=(motor_foc_handover_t){.config=copy,.prepared_config=copy,.initialized=true};
  return true;
}
static float wrap(float angle)
{
  // 已校验的预测及混合角只跨一圈，其他输入保留通用取余。
  if(angle>=handover_tau && angle<2*handover_tau)angle-=handover_tau;
  else if(!(angle>-handover_tau && angle<handover_tau))angle=fmodf(angle,handover_tau);
  if (angle<0) angle+=handover_tau;
  return angle>=handover_tau?0:angle;
}
static bool fail(motor_foc_handover_t *s,motor_foc_handover_output_t *out)
{
  if (s) {s->stage=MOTOR_FOC_HANDOVER_FAULT;s->confirm_count=s->blend_count=0;}
  if (out) *out=(motor_foc_handover_output_t){.stage=MOTOR_FOC_HANDOVER_FAULT,
    .stop_requested=true,.shadow_only=true};
  return false;
}
static bool prepared_config_equal(const motor_foc_handover_t *s)
{
  _Static_assert(sizeof(motor_foc_handover_config_t)==44U,"交接配置须为11个完整字");
  const motor_foc_alias_word_t *a=(const void *)&s->config,*b=(const void *)&s->prepared_config;
  uint32_t changed=0;
  for(unsigned i=0;i<8;i+=4)changed|=(a[i]^b[i])|(a[i+1]^b[i+1])|(a[i+2]^b[i+2])|(a[i+3]^b[i+3]);
  changed|=(a[8]^b[8])|(a[9]^b[9])|(a[10]^b[10]);
  return !changed;
}
static bool step(motor_foc_handover_t *s,const motor_foc_angle_t *command,
  float speed,const motor_bemf_pll_output_t *observer,motor_foc_handover_output_t *out,bool prepared,bool tracking)
{
#if FOC_SAME_FRAME_DRY
  const bool autonomous=tracking && s && s->stage==MOTOR_FOC_HANDOVER_ESTIMATE;
#else
  (void)tracking;const bool autonomous=false;
#endif
  if (out) *out=(motor_foc_handover_output_t){.shadow_only=true};
  if (!s || !out || !s->initialized || (prepared?!prepared_config_equal(s):!configuration_valid(&s->config)) ||
      s->stage==MOTOR_FOC_HANDOVER_FAULT || !command || !command->valid ||
      command->source!=MOTOR_FOC_ANGLE_COMMAND || (!autonomous && (!motor_float_finite(command->radians) ||
      command->radians<0 || command->radians>=handover_tau || !motor_float_finite(speed) ||
      fabsf(speed)>s->config.maximum_speed))) return fail(s,out);
  const motor_foc_handover_config_t *c=&s->config;
  const uint32_t dt=command->cycle-s->cycle;
  if (s->have_frame && (command->period_id-s->period!=1U ||
      dt<c->period_cycles-c->jitter_cycles || dt>c->period_cycles+c->jitter_cycles)) return fail(s,out);
  s->period=command->period_id;s->cycle=command->cycle;s->have_frame=true;
  const uint32_t age=observer?command->cycle-observer->midpoint_cycle:UINT32_MAX;
  bool negative=signbit(speed)!=0;
#if FOC_SAME_FRAME_DRY
  if(autonomous){
    if(s->direction!=1 && s->direction!=-1)return fail(s,out);
    negative=s->direction<0;
  }
#endif
  bool candidate=observer && observer->valid && observer->status==MOTOR_BEMF_TRACK_CANDIDATE &&
    observer->period==command->period_id && age<=c->maximum_age_cycles &&
    motor_bemf_source_valid(observer->source) &&
    motor_float_finite(observer->angle) && observer->angle>=0 && observer->angle<handover_tau &&
    motor_float_finite(observer->phase_error) && motor_float_finite(observer->speed) &&
    fabsf(observer->speed)>=c->minimum_speed && fabsf(observer->speed)<=c->maximum_speed &&
    (signbit(observer->speed)!=0)==negative &&
    (autonomous || (fabsf(speed)>=c->minimum_speed && fabsf(observer->speed-speed)<=c->maximum_speed_error));
  float predicted=0,error=0;
  if (candidate) {
    predicted=wrap(observer->angle+observer->speed*((float)age/c->core_hz));
    if(!autonomous){
      error=motor_angle_difference(predicted-command->radians);
      candidate=motor_float_finite(error) && fabsf(error)<=c->maximum_phase_error;
    }
  }
  const bool blending=s->stage==MOTOR_FOC_HANDOVER_BLEND || s->stage==MOTOR_FOC_HANDOVER_ESTIMATE;
  if (blending && (!candidate || observer->source!=s->source)) return fail(s,out);
  out->angle=*command;
  if (!candidate) {
#if FOC_SAME_FRAME_DRY
    s->direction=0;
#endif
    s->confirm_count=0;s->correction=0;s->source=MOTOR_BEMF_UNAVAILABLE;s->stage=MOTOR_FOC_HANDOVER_OPENLOOP;
  } else if (!blending) {
    if (s->source!=observer->source) s->confirm_count=0;
    s->source=observer->source;
#if FOC_SAME_FRAME_DRY
    s->direction=negative?-1:1;
#endif
    if (s->confirm_count<c->confirm_frames) ++s->confirm_count;
    s->stage=s->confirm_count==c->confirm_frames?MOTOR_FOC_HANDOVER_BLEND:MOTOR_FOC_HANDOVER_CONFIRM;
  } else {
    if (s->stage==MOTOR_FOC_HANDOVER_BLEND) {
      if (s->blend_count<c->blend_frames) ++s->blend_count;
      const float weight=(float)s->blend_count/c->blend_frames;
      const float target=error*weight,delta=target-s->correction;
      if (fabsf(delta)<=c->maximum_correction_step) s->correction=target;
      else s->correction+=copysignf(c->maximum_correction_step,delta);
      out->angle.radians=wrap(command->radians+s->correction);
      if (s->blend_count==c->blend_frames && s->correction==error) {
        s->stage=MOTOR_FOC_HANDOVER_ESTIMATE;out->source_changed=true;
      }
    } else {
      const float innovation=motor_angle_difference(predicted-s->last_angle-observer->speed*((float)dt/c->core_hz));
      if (!motor_float_finite(innovation) || fabsf(innovation)>c->maximum_correction_step) return fail(s,out);
      out->angle.radians=predicted;
    }
    if (s->stage==MOTOR_FOC_HANDOVER_ESTIMATE) out->angle.source=MOTOR_FOC_ANGLE_ESTIMATE;
  }
  s->last_angle=out->angle.radians;
  out->stage=s->stage;out->valid=true;
  return true;
}
bool motor_foc_handover_step(motor_foc_handover_t *s,const motor_foc_angle_t *command,
  float speed,const motor_bemf_pll_output_t *observer,motor_foc_handover_output_t *out)
{return step(s,command,speed,observer,out,false,false);}
bool motor_foc_handover_step_prepared(motor_foc_handover_t *s,const motor_foc_angle_t *command,
  float speed,const motor_bemf_pll_output_t *observer,motor_foc_handover_output_t *out)
{return step(s,command,speed,observer,out,true,false);}
#if FOC_SAME_FRAME_DRY
bool motor_foc_handover_step_tracking_prepared(motor_foc_handover_t *s,const motor_foc_angle_t *command,
  float speed,const motor_bemf_pll_output_t *observer,motor_foc_handover_output_t *out)
{return step(s,command,speed,observer,out,true,true);}
#endif
