#include "motor_foc_same_frame.h"
#include "motor_foc_frame_transfer.h"
#include "motor_foc_memory.h"
#include "motor_bemf_lag_impl.h"
#include "motor_angle_difference.h"
#include "motor_timing.h"
#include <math.h>
#include "motor_float_finite.h"
#if FOC_SAME_FRAME_STIMULUS
#include "motor_foc_same_frame_stimulus.h"
#endif
#if !FOC_SAME_FRAME_DRY || !FOC_PHASE_CHAIN || !FOC_OBSERVER_LAG_CANDIDATE
#error 同帧整合仅允许独立关桥流式PLL配置
#endif
extern void sincosf(float,float *,float *);
#if FOC_SAME_FRAME_STIMULUS && FOC_SAME_FRAME_COST_PROFILE
#include "main.h"
volatile uint32_t motor_same_frame_cost[7];
#define SAME_COST(n) (motor_same_frame_cost[n]=DWT->CYCCNT)
#else
#define SAME_COST(n) ((void)0)
#endif
static bool fail(motor_foc_same_frame_t *state,motor_foc_shadow_t *control,motor_foc_same_frame_output_t *out,unsigned reason)
{
  if(state && !state->fault)state->fault=reason;
  if(control){control->pi.integral_d=control->pi.integral_q=0;control->pi.have_frame=false;}
  if(out){motor_foc_clear(out,sizeof(*out));out->control.shadow_only=true;}
  return false;
}
bool motor_foc_same_frame_init(motor_foc_same_frame_t *state)
{
  if(!state)return false;
  *state=(motor_foc_same_frame_t){0};
  const motor_foc_handover_config_t gate={MOTOR_CORE_CLOCK_HZ,MOTOR_FOC_PERIOD_CYCLES,MOTOR_FOC_JITTER_CYCLES,
    MOTOR_FOC_PERIOD_CYCLES,32,100,6,314.15927f,10,.4f,.02f};
  state->initialized=motor_foc_handover_init(&state->handover,&gate);return state->initialized;
}
__attribute__((flatten)) bool motor_foc_same_frame_step(motor_foc_same_frame_t *state,motor_foc_shadow_t *control,
  motor_foc_run_shadow_t *rotation,motor_pwm_execution_t *execution,const motor_current_frame_t *frame,
  uint32_t vdda_mv,const motor_current_pi_bus_t *bus,const motor_pwm_execution_input_t *applied,
  float reference,uint32_t now,motor_foc_same_frame_output_t *out)
{
  if(!state || !state->initialized || state->fault || !control || !control->initialized || control->fault ||
     !rotation || !execution || !out || !frame || !frame->valid || !bus || !bus->valid ||
     !motor_float_finite(reference) || reference<0 || reference>control->config.pi.current_limit_a ||
     now-frame->cycle>control->config.frame_max_age_cycles)return fail(state,control,out,1);
  out->valid=false;out->control.valid=false;out->control.shadow_only=true;out->control.pwm.valid=false;
  SAME_COST(0);
  if(!motor_foc_run_angle(rotation,frame,&out->command))return fail(state,control,out,2);
  SAME_COST(1);
  motor_foc_observation_t current;
  if(!motor_foc_observe(frame,vdda_mv,NULL,&current))return fail(state,control,out,3);
  if(applied){
    if(applied->source!=MOTOR_PWM_VOLTAGE_SYNTHETIC)return fail(state,control,out,4);
    motor_pwm_execution_input_t model=*applied;
    model.current[0]=current.phase_a;model.current[1]=current.phase_b;model.current[2]=current.phase_c;
    if(motor_pwm_execution_step_prepared(execution,&model,&out->voltage)==MOTOR_PWM_EXECUTION_REJECTED)return fail(state,control,out,4);
  }else{
    if(execution->have_previous)return fail(state,control,out,4);
    motor_foc_clear(&out->voltage,sizeof(out->voltage));
  }
#if FOC_SAME_FRAME_STIMULUS
  if(out->voltage.valid){
    const float midpoint=out->command.radians-rotation->startup.speed*
      (.5f*(float)out->voltage.duration_cycles/MOTOR_CORE_CLOCK_HZ)+.1f;
    if(!motor_foc_same_frame_stimulus(&out->voltage,midpoint,rotation->startup.speed))return fail(state,control,out,4);
  }
#endif
  if(!motor_foc_run_observe(rotation,frame,&current,&out->voltage,&out->observer))return fail(state,control,out,5);
  SAME_COST(2);
  motor_bemf_pll_output_t candidate=out->observer.pll;
  if(candidate.valid){
    motor_bemf_lag_output_t lag;
    if(!motor_bemf_lag_input_valid_inline(&candidate,50,MOTOR_CORE_CLOCK_HZ,MOTOR_FOC_PERIOD_CYCLES) ||
       !motor_bemf_lag_50hz_validated_inline(&candidate,&lag))return fail(state,control,out,6);
    candidate.angle=lag.angle;
  }
  const bool was_estimated=state->handover.stage==MOTOR_FOC_HANDOVER_ESTIMATE;
  if(!motor_foc_handover_step_tracking_prepared(&state->handover,&out->command,rotation->startup.speed,&candidate,&out->selection) ||
     out->selection.stop_requested)return fail(state,control,out,7);
  SAME_COST(3);
  motor_foc_frame_vectors_t vectors;
  if(was_estimated){
    if(reference!=state->command_reference){
      state->reference_start_d=state->reference_d;state->reference_start_q=state->reference_q;state->reference_blend=0;
    }
    if(state->reference_blend<MOTOR_FOC_REFERENCE_BLEND_FRAMES)++state->reference_blend;
    const float weight=(float)state->reference_blend/MOTOR_FOC_REFERENCE_BLEND_FRAMES;
    const float target=state->handover.direction<0?-reference:reference;
    vectors=(motor_foc_frame_vectors_t){state->reference_start_d*(1-weight),
      state->reference_start_q*(1-weight)+target*weight,control->pi.integral_d,control->pi.integral_q};
  }else{
    if(!state->have_reference || reference!=state->command_reference){
      if(state->correction==0){state->reference_d=reference;state->reference_q=0;}
      else{float sine,cosine;sincosf(state->correction,&sine,&cosine);state->reference_d=reference*cosine;state->reference_q=-reference*sine;}
      state->command_reference=reference;state->have_reference=true;
    }
    const float correction=motor_angle_difference(out->selection.angle.radians-out->command.radians);
    const motor_foc_frame_vectors_t input={state->reference_d,state->reference_q,control->pi.integral_d,control->pi.integral_q};
    const float delta=motor_angle_difference(correction-state->correction);
    // 交接前保持坐标连续；接管后参考与积分留在转子dq系。
    if(delta==0)vectors=input;
    else if(!motor_foc_frame_transfer(&input,delta,control->config.pi.current_limit_a,
       control->config.pi.voltage_limit_v,&vectors))return fail(state,control,out,8);
    state->correction=correction;
    if(out->selection.source_changed){
      state->reference_start_d=vectors.reference_d;state->reference_start_q=vectors.reference_q;state->reference_blend=0;
    }
  }
  state->command_reference=reference;state->reference_d=vectors.reference_d;state->reference_q=vectors.reference_q;
  control->pi.integral_d=vectors.integral_d;control->pi.integral_q=vectors.integral_q;
  SAME_COST(4);
  // 本地电流已由observe验证，选角已由handover验证，直接复用同帧结果做Park。
  motor_foc_rotation_t transform={.angle=out->selection.angle,.valid=true};
  sincosf(transform.angle.radians,&transform.sine,&transform.cosine);
  DQ dq;foc_park_transform_sincos(current.alpha,current.beta,transform.sine,transform.cosine,&dq);
  out->control.observation=current;out->control.observation.d=dq.d;out->control.observation.q=dq.q;
  out->control.observation.dq_valid=true;out->control.observation.angle_source=transform.angle.source;
  float budget;if(!motor_pwm_voltage_budget(&control->config.pwm,bus->volts,&budget))return fail(state,control,out,10);
  const float cap=fminf(control->config.pi.voltage_limit_v,budget*.99999f);
  const bool valid=out->selection.source_changed?
    motor_current_pi_shadow_handover(&control->pi,&out->control.observation,vectors.reference_d,vectors.reference_q,bus,cap,&out->selection,&out->control.pi):
    motor_current_pi_shadow_step_prepared(&control->pi,&out->control.observation,vectors.reference_d,vectors.reference_q,bus,cap,&out->control.pi);
  if(!valid)return fail(state,control,out,11);
  SAME_COST(5);
  if(!motor_pwm_plan_shadow_rotation(&control->config.pwm,&out->control.pi,&out->selection.angle,bus,&transform,&out->control.pwm) ||
     out->control.pwm.limited)return fail(state,control,out,12);
  SAME_COST(6);
  out->control.valid=true;out->valid=true;return true;
}
