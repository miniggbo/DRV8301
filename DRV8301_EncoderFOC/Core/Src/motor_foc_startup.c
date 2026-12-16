#include "motor_foc_startup.h"
#include "motor_foc_memory.h"
#include <math.h>
static const float startup_tau=6.28318530717958647692f;
bool motor_foc_startup_init(motor_foc_startup_t *s,const motor_foc_startup_config_t *c)
{
  if (!s) return false;
  const motor_foc_startup_config_t copy=c?*c:(motor_foc_startup_config_t){0};
  *s=(motor_foc_startup_t){0};
  if (!c || !motor_foc_handover_init(&s->handover,&copy.handover) || !copy.align_frames ||
      copy.maximum_frames<=copy.align_frames || copy.maximum_frames>=0x80000000U ||
      !isfinite(copy.initial_angle) || copy.initial_angle<0 || copy.initial_angle>=startup_tau ||
      !isfinite(copy.target_speed) || fabsf(copy.target_speed)<copy.handover.minimum_speed ||
      fabsf(copy.target_speed)>copy.handover.maximum_speed ||
      !isfinite(copy.acceleration) || copy.acceleration<=0 ||
      !isfinite(copy.acceleration*((float)copy.handover.period_cycles+copy.handover.jitter_cycles)/copy.handover.core_hz))
    return false;
  s->config=copy;s->angle=copy.initial_angle;s->initialized=true;
  return true;
}
static bool fail(motor_foc_startup_t *s,motor_foc_startup_output_t *out)
{
  if (s) {s->fault=true;s->handover.stage=MOTOR_FOC_HANDOVER_FAULT;}
  if (out) *out=(motor_foc_startup_output_t){.selection={.stage=MOTOR_FOC_HANDOVER_FAULT,
    .stop_requested=true,.shadow_only=true}};
  return false;
}
static bool advance(motor_foc_startup_t *s,uint32_t period,uint32_t cycle,motor_foc_angle_t *command)
{
  if (!s || !command || !s->initialized || s->fault) return fail(s,NULL);
  const motor_foc_startup_config_t *c=&s->config;
  const uint32_t elapsed=s->have_frame?cycle-s->cycle:c->handover.period_cycles;
  if ((s->have_frame && (period-s->period!=1U || elapsed<c->handover.period_cycles-c->handover.jitter_cycles ||
      elapsed>c->handover.period_cycles+c->handover.jitter_cycles)) ||
      (s->frames>=c->maximum_frames && s->handover.stage!=MOTOR_FOC_HANDOVER_ESTIMATE)) return fail(s,NULL);
  const bool aligned=s->frames>=c->align_frames;
  if (aligned) {
    const float dt=(float)elapsed/c->handover.core_hz,previous=s->speed;
    const float target=fabsf(c->target_speed),change=c->acceleration*dt;
    s->speed=copysignf(fminf(target,fabsf(previous)+change),c->target_speed);
    // 初始化已限制单帧角增量小于π，相邻角至多跨一次周期。
    s->angle+=(previous+s->speed)*(.5f*dt);
    if (s->angle<0) s->angle+=startup_tau;
    if (s->angle>=startup_tau) s->angle-=startup_tau;
  }
  *command=(motor_foc_angle_t){.period_id=period,.cycle=cycle,.radians=s->angle,
    .source=MOTOR_FOC_ANGLE_COMMAND,.valid=true};
  s->period=period;s->cycle=cycle;s->have_frame=true;
  if (s->frames<c->maximum_frames) ++s->frames;
  return true;
}
bool motor_foc_startup_step(motor_foc_startup_t *s,uint32_t period,uint32_t cycle,
  const motor_bemf_pll_output_t *observer,motor_foc_startup_output_t *out)
{
  if(out)motor_foc_clear(out,sizeof(*out));
  if (!out || !advance(s,period,cycle,&out->command)) return fail(s,out);
  out->speed=s->speed;
  if (!motor_foc_handover_step(&s->handover,&out->command,s->speed,
      s->frames>s->config.align_frames?observer:0,&out->selection)) return fail(s,out);
  return true;
}
bool motor_foc_startup_command_step(motor_foc_startup_t *s,uint32_t period,uint32_t cycle,motor_foc_angle_t *angle)
{
  if (angle) *angle=(motor_foc_angle_t){0};
  if (!s || !angle || s->handover.stage!=MOTOR_FOC_HANDOVER_OPENLOOP) return false;
  return advance(s,period,cycle,angle);
}
