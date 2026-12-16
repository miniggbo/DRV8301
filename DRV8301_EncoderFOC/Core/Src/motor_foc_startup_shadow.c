#include "motor_foc_startup_shadow.h"
#include <math.h>
static bool fail(motor_foc_startup_t *startup,motor_foc_shadow_t *controller,
  motor_foc_startup_output_t *trajectory,motor_foc_shadow_output_t *out,motor_foc_shadow_fault_t fault)
{
  if (startup) {startup->fault=true;startup->handover.stage=MOTOR_FOC_HANDOVER_FAULT;}
  if (controller) {
    controller->pi.integral_d=controller->pi.integral_q=0;controller->pi.have_frame=false;
    if (controller->fault==MOTOR_FOC_SHADOW_OK) controller->fault=fault;
  }
  if (trajectory) *trajectory=(motor_foc_startup_output_t){.selection={.stage=MOTOR_FOC_HANDOVER_FAULT,
    .stop_requested=true,.shadow_only=true}};
  if (out) *out=(motor_foc_shadow_output_t){.shadow_only=true};
  return false;
}
bool motor_foc_startup_shadow_step(motor_foc_startup_t *startup,motor_foc_shadow_t *controller,
  const motor_current_frame_t *frame,uint32_t vdda_mv,const motor_bemf_pll_output_t *observer,
  const motor_current_pi_bus_t *bus,float reference_d,float reference_q,uint32_t now_cycle,
  motor_foc_startup_output_t *trajectory,motor_foc_shadow_output_t *out)
{
  if (out) *out=(motor_foc_shadow_output_t){.shadow_only=true};
  if (!startup || !controller || !trajectory || !out || !controller->initialized ||
      controller->fault!=MOTOR_FOC_SHADOW_OK ||
      startup->config.handover.core_hz!=controller->config.pi.core_hz ||
      startup->config.handover.period_cycles!=controller->config.pi.period_cycles ||
      startup->config.handover.jitter_cycles!=controller->config.pi.jitter_cycles)
    return fail(startup,controller,trajectory,out,MOTOR_FOC_SHADOW_CONFIG);
  if (!frame || !frame->valid || now_cycle-frame->cycle>controller->config.frame_max_age_cycles)
    return fail(startup,controller,trajectory,out,MOTOR_FOC_SHADOW_FRAME);
  if (!motor_foc_startup_step(startup,frame->period_id,frame->cycle,observer,trajectory))
    return fail(startup,controller,trajectory,out,MOTOR_FOC_SHADOW_ANGLE);
  const motor_foc_angle_t *angle=&trajectory->selection.angle;
  if (!trajectory->selection.source_changed) {
    if (!motor_foc_shadow_step(controller,frame,vdda_mv,angle,bus,reference_d,reference_q,now_cycle,out))
      return fail(startup,controller,trajectory,out,MOTOR_FOC_SHADOW_PI);
    return true;
  }
  // 仅来源交接当帧走此分支，其余帧复用既有完整影子路径。
  motor_foc_rotation_t rotation;
  float budget;
  if (!motor_foc_observe_rotation(frame,vdda_mv,angle,&out->observation,&rotation))
    return fail(startup,controller,trajectory,out,MOTOR_FOC_SHADOW_FRAME);
  if (!bus || !motor_pwm_voltage_budget(&controller->config.pwm,bus->volts,&budget))
    return fail(startup,controller,trajectory,out,MOTOR_FOC_SHADOW_BUS);
  const float cap=fminf(controller->config.pi.voltage_limit_v,budget*.99999f);
  if (!motor_current_pi_shadow_handover(&controller->pi,&out->observation,reference_d,reference_q,
      bus,cap,&trajectory->selection,&out->pi))
    return fail(startup,controller,trajectory,out,MOTOR_FOC_SHADOW_PI);
  if (!motor_pwm_plan_shadow_rotation(&controller->config.pwm,&out->pi,angle,bus,&rotation,&out->pwm) || out->pwm.limited)
    return fail(startup,controller,trajectory,out,MOTOR_FOC_SHADOW_PWM);
  out->valid=true;
  return true;
}
