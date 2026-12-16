#include "mesc_control.h"
#include "motor_timing.h"
#include "motor_foc_memory.h"
#include "motor_float_finite.h"
#include "mesc_current_reuse.h"
#include <math.h>
#include <string.h>
static bool pwm_config_valid(const motor_pwm_config_t *p)
{return p && p->period==6000 && p->conversion_ticks==420 && p->margin_ticks==180 && p->minimum_on_ticks==180 && p->post_sample_ticks==2400;}
bool mesc_control_init(mesc_control_t *s,const mesc_control_config_t *c,motor_pwm_voltage_source_t source)
{
 if(!s)return false;
 const mesc_control_config_t copy=c?*c:(mesc_control_config_t){0};memset(s,0,sizeof(*s));c=&copy;
 if(!pwm_config_valid(&c->pwm) || c->pi.core_hz!=MOTOR_CORE_CLOCK_HZ || c->pi.period_cycles!=MOTOR_FOC_PERIOD_CYCLES ||
  c->pi.jitter_cycles!=MOTOR_FOC_JITTER_CYCLES || c->pi.bus_max_age_cycles>MOTOR_FOC_PERIOD_CYCLES ||
  c->pi.current_limit_a>2 || c->pi.voltage_limit_v>.6f || c->pi.bus_min_v<4 || c->pi.bus_max_v>14 ||
  c->pi.kp_d!=c->pi.kp_q || c->pi.ki_d!=c->pi.ki_q ||
  c->startup.current_limit>c->pi.current_limit_a || c->startup.voltage_limit!=c->pi.voltage_limit_v ||
  c->startup.minimum_hz<c->observer.minimum_hz || c->startup.maximum_hz>c->observer.maximum_hz ||
  !motor_float_finite(c->reference_d) || !motor_float_finite(c->reference_q))return false;
 const motor_foc_frame_vectors_t references={c->reference_d,c->reference_q,0,0};motor_foc_frame_vectors_t checked;
 if(!motor_foc_frame_transfer(&references,0,c->startup.current_limit,c->pi.voltage_limit_v,&checked))return false;
 if(!mesc_observer_init(&s->observer,&c->observer,source,c->initial_angle) ||
  !mesc_startup_init(&s->startup,&c->startup,source,c->initial_angle) || !motor_current_pi_init(&s->pi,&c->pi))return false;
 const motor_pwm_execution_config_t ec={.period_ticks=6000,.cycles_per_tick=4,.trigger=2790,.ready=3210,.close=5820,
  .margin_ticks=180,.deadtime_ticks=60,.jitter_cycles=200,.bus_max_age_cycles=24000,
  .minimum_bus_v=c->pi.bus_min_v,.maximum_bus_v=c->pi.bus_max_v,.current_sign_threshold=.02f};
 if(!motor_pwm_execution_init(&s->execution,&ec))return false;
 s->pwm=c->pwm;s->reference_d=c->reference_d;s->reference_q=c->reference_q;s->initialized=true;return true;
}
static bool finish(mesc_control_t *s,mesc_control_output_t *out,bool fault)
{
 const mesc_startup_stage_t stage=fault?MESC_STARTUP_FAULT:MESC_STARTUP_STOPPED;
 if(s){s->fault=fault;s->stopped=true;if(fault)s->observer.fault=true;s->startup.stage=stage;s->pi.integral_d=s->pi.integral_q=0;s->pi.have_frame=false;}
 if(out){const uint32_t cycles=out->compute_cycles;motor_foc_clear(out,sizeof(*out));out->compute_cycles=cycles;out->shadow_only=true;out->stop_requested=true;out->stage=stage;}
 return false;
}
static bool fail(mesc_control_t *s,mesc_control_output_t *out){return finish(s,out,true);}
bool mesc_control_stop(mesc_control_t *s,mesc_control_output_t *out)
{
 if(out)motor_foc_clear(out,sizeof(*out));
 return finish(s,out,!s || s->fault || s->observer.fault || s->observer.input.fault ||
  s->pi.fault!=MOTOR_CURRENT_PI_OK || s->startup.stage==MESC_STARTUP_FAULT);
}
bool mesc_control_abort(mesc_control_t *s,mesc_control_output_t *out)
{
 if(out)motor_foc_clear(out,sizeof(*out));
 return fail(s,out);
}
typedef struct {mesc_control_t *state;const motor_pwm_execution_input_t *record;motor_pwm_voltage_output_t voltage;mesc_current_reuse_t reuse;void *reuse_context;} execution_context_t;
static bool provide_current(void *pointer,const motor_current_frame_t *frame,uint32_t vdda,motor_current_milliamps_t *current)
{execution_context_t *c=pointer;return c->reuse(c->reuse_context,frame,vdda,current);}
static bool provide_execution(void *pointer,const motor_current_milliamps_t *current,const motor_pwm_voltage_output_t **voltage)
{
 execution_context_t *context=pointer;motor_pwm_execution_input_t input=*context->record;
 input.current[0]=current->u_ma*.001f;input.current[1]=current->v_ma*.001f;input.current[2]=current->w_ma*.001f;
 const motor_pwm_execution_result_t result=motor_pwm_execution_step_prepared(&context->state->execution,&input,&context->voltage);
 if(result==MOTOR_PWM_EXECUTION_REJECTED)return false;
 *voltage=result==MOTOR_PWM_EXECUTION_READY?&context->voltage:NULL;return true;
}
static bool step(mesc_control_t *s,const motor_current_frame_t *frame,uint32_t vdda,
 const motor_pwm_voltage_output_t *voltage,const motor_pwm_execution_input_t *execution,unsigned mode,const motor_current_pi_bus_t *bus,uint32_t now,
 uint32_t (*clock_read)(void),mesc_current_reuse_t reuse,void *reuse_context,mesc_control_output_t *out)
{
 const uint32_t begin=clock_read?clock_read():0;
 if(out){motor_foc_clear(out,sizeof(*out));out->shadow_only=true;}
 if(!s || !out || !s->initialized || s->fault)return fail(s,out);
 if(s->stopped)return finish(s,out,false);
 if(!clock_read || !frame || !frame->valid ||
  now-frame->cycle>=MOTOR_FOC_PERIOD_CYCLES || !pwm_config_valid(&s->pwm) || !bus || !bus->valid ||
  !motor_float_finite(bus->volts) || bus->volts<4 || bus->volts>14 ||
  frame->cycle-bus->cycle>MOTOR_FOC_PERIOD_CYCLES || now-bus->cycle>MOTOR_FOC_PERIOD_CYCLES)return fail(s,out);
 if(s->input_mode && s->input_mode!=mode)return fail(s,out);
 s->input_mode=mode;
 mesc_observer_output_t estimate;mesc_startup_output_t selection;
 if(mode==2){
  if(!execution || execution->period!=frame->period_id || execution->cycle!=frame->cycle ||
   execution->source!=s->observer.input.source || execution->bus_v!=bus->volts || execution->bus_begin!=bus->cycle)return fail(s,out);
  execution_context_t context;context.state=s;context.record=execution;context.reuse=reuse;context.reuse_context=reuse_context;
  const bool observed=reuse?mesc_observer_step_reused(&s->observer,frame,vdda,provide_current,provide_execution,&context,&estimate):
   mesc_observer_step_model(&s->observer,frame,vdda,provide_execution,&context,&estimate);
  if(!observed)return fail(s,out);
 }else if(!mesc_observer_step(&s->observer,frame,vdda,voltage,&estimate))return fail(s,out);
 const motor_foc_frame_vectors_t vectors={s->reference_d,s->reference_q,s->pi.integral_d,s->pi.integral_q};
 if(!
#if MESC_BRIDGE_ROTATE
  mesc_startup_step_command
#else
  mesc_startup_step
#endif
  (&s->startup,frame->period_id,frame->cycle,&estimate,&vectors,&selection))
  return selection.stage==MESC_STARTUP_STOPPED?finish(s,out,false):fail(s,out);
 const motor_foc_angle_t angle={frame->period_id,frame->cycle,selection.angle,
  selection.stage==MESC_STARTUP_TRACK?MOTOR_FOC_ANGLE_ESTIMATE:MOTOR_FOC_ANGLE_COMMAND,true};
 const float alpha=s->observer.motor.FOC.Iab.a,beta=s->observer.motor.FOC.Iab.b;
 const float phase_b=(1.7320508075688772f*beta-alpha)*.5f;
 const motor_foc_observation_t current={.period_id=frame->period_id,.cycle=frame->cycle,
  .phase_a=alpha,.phase_b=phase_b,.phase_c=-alpha-phase_b,.alpha=alpha,.beta=beta,.current_valid=true};
 motor_foc_observation_t observation;motor_foc_rotation_t rotation;
 if(!motor_foc_observation_reframe(&current,&angle,&observation,&rotation) || !observation.dq_valid)return fail(s,out);
 /* 固定几何且母线至少4V时，原PWM预算大于1V；初始化PI上限不超过0.6V。
  * PI配置快照与规划器的独立门仍在后面逐帧校验。 */
 const float cap=s->pi.config.voltage_limit_v;
 s->pi.integral_d=selection.vectors.integral_d;s->pi.integral_q=selection.vectors.integral_q;
 s->reference_d=selection.vectors.reference_d;s->reference_q=selection.vectors.reference_q;
 motor_current_pi_output_t pi;
 if(selection.source_changed){
  const motor_foc_handover_output_t event={.angle=angle,.stage=MOTOR_FOC_HANDOVER_ESTIMATE,.valid=true,
   .source_changed=true,.shadow_only=true};
  if(!motor_current_pi_shadow_handover(&s->pi,&observation,s->reference_d,s->reference_q,bus,cap,&event,&pi))return fail(s,out);
 }else if(!motor_current_pi_shadow_step_prepared(&s->pi,&observation,s->reference_d,s->reference_q,bus,cap,&pi))return fail(s,out);
 if(!motor_pwm_plan_shadow_rotation(&s->pwm,&pi,&angle,bus,&rotation,&out->plan) || out->plan.limited)return fail(s,out);
 for(unsigned i=0;i<3;i++)if(out->plan.duty[i]<180 || (uint32_t)out->plan.duty[i]+180>2790)return fail(s,out);
 /* 规划器只负责电压布局；硬件固定触发不随规划器的候选采样点改变。 */
 out->plan.sample=(motor_current_window_t){6000,2790,3210,5820};
 out->observer_speed_hz=estimate.speed_hz;
 out->compute_cycles=clock_read()-begin;
 if(!out->compute_cycles || out->compute_cycles>=MOTOR_FOC_BUDGET_CYCLES ||
  (uint64_t)(now-frame->cycle)+out->compute_cycles>=MOTOR_FOC_PERIOD_CYCLES)return fail(s,out);
 out->angle=angle;out->stage=selection.stage;out->saturated=pi.saturated;out->source_changed=selection.source_changed;out->observer_valid=estimate.valid;out->valid=true;return true;
}
bool mesc_control_step(mesc_control_t *s,const motor_current_frame_t *frame,uint32_t vdda,
 const motor_pwm_voltage_output_t *voltage,const motor_current_pi_bus_t *bus,uint32_t now,
 uint32_t (*clock_read)(void),mesc_control_output_t *out)
{return step(s,frame,vdda,voltage,NULL,1,bus,now,clock_read,NULL,NULL,out);}
bool mesc_control_step_execution(mesc_control_t *s,const motor_current_frame_t *frame,uint32_t vdda,
 const motor_pwm_execution_input_t *execution,const motor_current_pi_bus_t *bus,uint32_t now,
 uint32_t (*clock_read)(void),mesc_control_output_t *out)
{return step(s,frame,vdda,NULL,execution,2,bus,now,clock_read,NULL,NULL,out);}
bool mesc_control_step_execution_reused(mesc_control_t *s,const motor_current_frame_t *frame,uint32_t vdda,
 const motor_pwm_execution_input_t *execution,const motor_current_pi_bus_t *bus,uint32_t now,
 uint32_t (*clock_read)(void),mesc_current_reuse_t reuse,void *context,mesc_control_output_t *out)
{return reuse?step(s,frame,vdda,NULL,execution,2,bus,now,clock_read,reuse,context,out):fail(s,out);}
bool mesc_control_poll(mesc_control_t *s,uint32_t now,mesc_control_output_t *out)
{
 if(out){motor_foc_clear(out,sizeof(*out));out->shadow_only=true;}
 if(!s || !out || !s->initialized || s->fault)return fail(s,out);
 if(s->stopped)return finish(s,out,false);
 mesc_startup_output_t status;
 if(!mesc_startup_poll(&s->startup,now,&status))return status.stage==MESC_STARTUP_STOPPED?finish(s,out,false):fail(s,out);
 out->stage=status.stage;return true;
}
