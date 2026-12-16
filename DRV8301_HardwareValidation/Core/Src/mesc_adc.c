#include "motor_float_finite.h"
#include "mesc_adc.h"
#include "mesc_startup.h"
#include "motor_pwm_execution.h"
#include "mesc_current_reuse.h"
#include "motor_foc_memory.h"
#include "mesc_probe_profile.h"
#include <math.h>
#if MESC_CONTROL_ADC_DRY
#if MESC_BRIDGE_PWM_DRY || MESC_BRIDGE_PROBE
static mesc_bridge_t bridge;
#if MESC_ROTATE_TRACE
enum {ROTATE_TRACE_CAPACITY=128,ROTATE_FLUX_CAPACITY=512,ROTATE_FLUX_STRIDE=16};
typedef struct {
 uint32_t period,cycle;
 float alpha_v,beta_v,bus_v,observer_hz,command_angle;
 int16_t delta_u,delta_v;
 uint16_t compare[3],vdda_mv,observer_angle,flags;
} rotate_trace_sample_t;
_Static_assert(sizeof(rotate_trace_sample_t)==44,"旋转记录布局变化");
static volatile rotate_trace_sample_t rotate_trace[ROTATE_TRACE_CAPACITY];
typedef struct {
 uint32_t period,cycle;
 float flux_alpha_wb,flux_beta_wb,observer_hz;
 uint16_t observer_angle,flags;
 float integral_alpha_wb,integral_beta_wb,current_alpha_a,current_beta_a,command_angle_rad;
 uint16_t valid_intervals,reserved;
} rotate_flux_sample_t;
_Static_assert(sizeof(rotate_flux_sample_t)==48,"磁链轨迹布局变化");
static volatile rotate_flux_sample_t rotate_flux_path[ROTATE_FLUX_CAPACITY];
static volatile uint32_t rotate_trace_count;
static float rotate_integral_alpha,rotate_integral_beta;
static uint16_t rotate_integral_intervals;
#endif
#if MESC_BRIDGE_HOLD && !FOC_INDUCTANCE_DRY
enum {HOLD_FIRST_FRAME=10000,HOLD_END_FRAME=34000,HOLD_SAMPLE_STEP=32};
typedef struct {
 uint32_t frame,cycles;
 float bus_v;
 int16_t current_ma[3];
 uint16_t compare[3];
} hold_sample_t;
_Static_assert(sizeof(hold_sample_t)==24,"定角记录布局变化");
/* 停机后经 SWD 导出，避免运行中串口写入。 */
static volatile hold_sample_t hold_samples[(HOLD_END_FRAME-HOLD_FIRST_FRAME)/HOLD_SAMPLE_STEP];
static volatile uint32_t hold_sample_count;
#endif
#else
static mesc_control_t control;
#endif
extern uint32_t mesc_adc_clock(void);
#else
static mesc_observer_t observer;
static mesc_startup_t startup;
static motor_pwm_execution_t execution;
static motor_foc_frame_vectors_t vectors;
#endif
static mesc_adc_result_t result;
static bool initialized,primed;
static struct {motor_current_frame_t frame;motor_current_milliamps_t current;uint32_t vdda;bool valid;} cached;
#if MESC_CONTROL_PWM_DRY
static struct {int32_t offset_u,offset_v;uint32_t vdda;bool valid;} calibration;
#endif
void mesc_adc_reset(void)
{
#if !MESC_BRIDGE_PROBE
 motor_inductance_capture_reset();
#endif
 result=(mesc_adc_result_t){0};primed=false;cached.valid=false;
#if MESC_ROTATE_TRACE
 rotate_trace_count=0;
 rotate_integral_alpha=rotate_integral_beta=0.f;
 rotate_integral_intervals=0U;
#endif
#if MESC_BRIDGE_HOLD && !FOC_INDUCTANCE_DRY
 hold_sample_count=0;
#endif
#if MESC_CONTROL_PWM_DRY
 calibration.valid=false;
#endif
#if MESC_BRIDGE_PWM_DRY || MESC_BRIDGE_PROBE
 mesc_bridge_config_t config=mesc_bridge_default();
#if MESC_BRIDGE_ROTATE
 config.control.startup.target_hz=config.reference.target_hz=5;
 config.control.startup.maximum_frames=MESC_PROBE_FRAMES;
#endif
#if MESC_BRIDGE_HOLD
 config.control.startup.align_frames=MESC_PROBE_FRAMES;
 config.reference.hold_frames=MESC_PROBE_FRAMES-config.reference.ramp_frames;
#endif
 initialized=mesc_bridge_init(&bridge,&config);
#if MESC_BRIDGE_PROBE
 /* 仅Probe使用连续低电流模型；200mA待实机验证，硬件死区不改。 */
 if(initialized)initialized=motor_pwm_execution_set_soft_current(&bridge.control.execution,.2f);
#endif
#else
 const mesc_observer_config_t oc={.resistance_ohm=.2421f,.inductance_h=.0000075f,.flux_wb=.001f,
  .minimum_flux_ratio=.2f,.minimum_emf_v=.02f,.emf_tau_s=.001f,.minimum_hz=5,.maximum_hz=100,.qualify_frames=32};
 const mesc_startup_config_t sc={.align_frames=4,.maximum_frames=20000,.confirm_frames=16,.blend_frames=64,
  .target_hz=30,.acceleration_hz_s=2,.minimum_hz=5,.maximum_hz=100,.maximum_speed_error_hz=3,
  .maximum_phase_error=.4f,.maximum_correction_step=.01f,.current_limit=2,.voltage_limit=.4f};
#if MESC_CONTROL_ADC_DRY
 const mesc_control_config_t cc={.observer=oc,.startup=sc,
  .pi={.kp_d=.0471239f,.kp_q=.0471239f,.ki_d=282.743f,.ki_q=282.743f,.core_hz=480000000,.period_cycles=24000,.jitter_cycles=200,.bus_max_age_cycles=24000,.current_limit_a=2,.voltage_limit_v=.4f,.bus_min_v=4,.bus_max_v=14},
  .pwm={6000,420,180,180,2400},.reference_d=.4f};
 initialized=mesc_control_init(&control,&cc,MOTOR_PWM_VOLTAGE_SYNTHETIC);
#else
 const motor_pwm_execution_config_t ec={.period_ticks=6000,.cycles_per_tick=4,.trigger=2790,.ready=3210,.close=5820,
  .margin_ticks=180,.deadtime_ticks=60,.jitter_cycles=200,.bus_max_age_cycles=24000,
  .minimum_bus_v=4,.maximum_bus_v=14,.current_sign_threshold=.02f};
 vectors=(motor_foc_frame_vectors_t){.reference_q=.4f};
 initialized=mesc_observer_init(&observer,&oc,MOTOR_PWM_VOLTAGE_SYNTHETIC,0) &&
  mesc_startup_init(&startup,&sc,MOTOR_PWM_VOLTAGE_SYNTHETIC,0) && motor_pwm_execution_init(&execution,&ec);
#endif
#endif
 result.fault=!initialized;
}
static bool fail(void){result.fault=true;cached.valid=false;return false;}
bool mesc_adc_observe(const motor_current_frame_t *frame,uint32_t vdda,const motor_foc_angle_t *angle,motor_foc_observation_t *out)
{
 cached.valid=false;
#if MESC_CONTROL_ADC_DRY
 if(!angle){
  if(!out)return false;
  *out=(motor_foc_observation_t){0};motor_current_milliamps_t ma;
  if(!motor_current_frame_to_milliamps(frame,vdda,&ma))return false;
  out->period_id=frame->period_id;out->cycle=frame->cycle;
  out->phase_a=ma.u_ma/1000.f;out->phase_b=ma.v_ma/1000.f;out->phase_c=ma.w_ma/1000.f;
  AlphaBeta ab;foc_clarke_transform(out->phase_a,out->phase_b,out->phase_c,&ab);
  out->alpha=ab.alpha;out->beta=ab.beta;out->current_valid=true;
  if(initialized && !result.fault && ma.u_ma>=-2000 && ma.u_ma<=2000 && ma.v_ma>=-2000 && ma.v_ma<=2000){
   cached.frame=*frame;cached.vdda=vdda;cached.current=ma;cached.valid=true;
  }
  return true;
 }
#endif
 if(!motor_foc_observe(frame,vdda,angle,out))return false;
 if(!initialized || result.fault || angle || !out->current_valid)return true;
 const float u=out->phase_a*1000.f,v=out->phase_b*1000.f;
 if(!motor_float_finite(u) || !motor_float_finite(v) || fabsf(u)>2000.5f || fabsf(v)>2000.5f)return true;
 const int32_t ma_u=(int32_t)(u+(u<0?-.5f:.5f)),ma_v=(int32_t)(v+(v<0?-.5f:.5f));
 cached.frame=*frame;cached.vdda=vdda;
 cached.current=(motor_current_milliamps_t){.u_ma=ma_u,.v_ma=ma_v,.w_ma=-ma_u-ma_v,.valid=true};cached.valid=true;return true;
}
static bool reuse_current(void *context,const motor_current_frame_t *f,uint32_t vdda,motor_current_milliamps_t *out)
{
 (void)context;const bool valid=cached.valid;cached.valid=false;
 const motor_current_frame_t *c=&cached.frame;
 if(!valid || cached.vdda!=vdda || c->period_id!=f->period_id || c->cycle!=f->cycle || c->raw_u!=f->raw_u ||
  c->raw_v!=f->raw_v || c->delta_u!=f->delta_u || c->delta_v!=f->delta_v || c->delta_w!=f->delta_w || c->valid!=f->valid)return false;
 *out=cached.current;return true;
}
#if !MESC_CONTROL_ADC_DRY
typedef struct {const motor_inductance_record_t *record;motor_pwm_voltage_output_t voltage;motor_pwm_execution_result_t model;} model_context_t;
static bool provide_voltage(void *pointer,const motor_current_milliamps_t *ma,const motor_pwm_voltage_output_t **voltage)
{
 model_context_t *context=pointer;const motor_inductance_record_t *r=context->record;
 /* bridge_enabled只描述影子执行模型，source固定SYNTHETIC，不代表真实通桥。 */
 motor_pwm_execution_input_t input={.period=r->period,.cycle=r->frame_cycle,.command_period=r->applied_period,
  .bus_begin=r->bus_begin,.bus_end=r->bus_end,.counter=r->counter,.bus_v=r->bus_mv*.001f,
  .current={ma->u_ma*.001f,ma->v_ma*.001f,ma->w_ma*.001f},.source=MOTOR_PWM_VOLTAGE_SYNTHETIC,
  .valid=true,.bus_valid=true,.submission_confirmed=r->submitted_valid!=0,.update_observed=true,
  .bridge_enabled=true,.bridge_continuous=true};
 for(unsigned i=0;i<3;i++)input.compare[i]=r->compare[i];
 const motor_pwm_execution_result_t model=motor_pwm_execution_step_prepared(&execution,&input,&context->voltage);
 if(model==MOTOR_PWM_EXECUTION_REJECTED)return false;
 if(!primed){
  if(model!=MOTOR_PWM_EXECUTION_WARMUP)return false;
  primed=true;
 }else if(model!=MOTOR_PWM_EXECUTION_READY)return false;
 context->model=model;*voltage=model==MOTOR_PWM_EXECUTION_READY?&context->voltage:NULL;return true;
}
#endif
bool mesc_adc_push(const motor_inductance_record_t *r)
{
#if MESC_BRIDGE_PWM_DRY || MESC_BRIDGE_PROBE
 (void)r;return fail();
#else
 if(!initialized || result.fault || !motor_inductance_capture_push(r))return fail();
 result.records++;if(!r->applied_valid){cached.valid=false;return true;}
 const int32_t u=(int32_t)r->raw_u-r->offset_u,v=(int32_t)r->raw_v-r->offset_v;
 const motor_current_frame_t frame={.period_id=r->period,.cycle=r->frame_cycle,.raw_u=r->raw_u,.raw_v=r->raw_v,
  .delta_u=u,.delta_v=v,.delta_w=-u-v,.valid=true};
#if MESC_CONTROL_ADC_DRY
 /* 1500仅为模拟记录，既不等于CCR读回，也不把新PI计划假称为实际执行。 */
 motor_pwm_execution_input_t input={.period=r->period,.cycle=r->frame_cycle,.command_period=r->applied_period,
  .bus_begin=r->bus_begin,.bus_end=r->bus_end,.counter=r->counter,.bus_v=r->bus_mv*.001f,
  .source=MOTOR_PWM_VOLTAGE_SYNTHETIC,.valid=true,.bus_valid=true,.submission_confirmed=r->submitted_valid!=0,
  .update_observed=true,.bridge_enabled=true,.bridge_continuous=true};
 for(unsigned i=0;i<3;i++)input.compare[i]=r->compare[i];
 const motor_current_pi_bus_t bus={input.bus_v,r->bus_begin,true};mesc_control_output_t out;
 if(!mesc_control_step_execution_reused(&control,&frame,r->vdda_mv,&input,&bus,mesc_adc_clock(),mesc_adc_clock,reuse_current,NULL,&out))return fail();
 if(!out.valid || !out.plan.valid || !out.shadow_only || out.drive_authorized)return fail();
 result.plans++;result.saturated+=out.saturated;if(out.compute_cycles>result.math_max)result.math_max=out.compute_cycles;
 if(primed)result.math_frames++;else primed=true;
 if(out.observer_valid)result.valid_frames++;else result.low_frames++;
 result.stage=(uint32_t)out.stage;return true;
#else
 /* voltage由执行模型完整清零/填写，避免在此重复清零同一块输出。 */
 model_context_t context;context.record=r;context.model=MOTOR_PWM_EXECUTION_REJECTED;
 mesc_observer_output_t estimate;mesc_startup_output_t selection;
 if(!mesc_observer_step_reused(&observer,&frame,r->vdda_mv,reuse_current,provide_voltage,&context,&estimate))return fail();
 if(!mesc_startup_step(&startup,r->period,r->frame_cycle,&estimate,&vectors,&selection))return fail();
 if(context.model==MOTOR_PWM_EXECUTION_READY)result.math_frames++;
 if(estimate.valid)result.valid_frames++;else result.low_frames++;
 if(!selection.shadow_only || selection.drive_authorized || estimate.hardware_qualified)return fail();
 result.stage=(uint32_t)selection.stage;vectors=selection.vectors;return true;
#endif
#endif
}
unsigned mesc_adc_math_frames(void){return result.math_frames;}
void mesc_adc_result(mesc_adc_result_t *out)
{
 if(out){*out=result;
#if MESC_BRIDGE_PROBE
  out->model_deadtime_ticks=bridge.control.execution.config.deadtime_ticks;
  out->model_soft_current_ma=(uint16_t)(bridge.control.execution.soft_current_a*1000.f+.5f);
#if MESC_BRIDGE_ROTATE
  out->open_frames=bridge.control.startup.frames>bridge.control.startup.config.align_frames?
   bridge.control.startup.frames-bridge.control.startup.config.align_frames:0;
  const float speed=bridge.control.startup.speed_hz;
  out->command_millihz=motor_float_finite(speed) && speed>=0 && speed<=20?(uint32_t)(speed*1000.f+.5f):0;
#endif
#endif
 }
}
unsigned mesc_adc_record_count(void){return result.records;}
#if MESC_CONTROL_PWM_DRY
bool mesc_adc_plan(const motor_current_frame_t *frame,uint32_t vdda,const motor_pwm_execution_input_t *execution,
 const motor_current_pi_bus_t *bus,uint32_t now,motor_pwm_plan_t *plan)
{
 if(!plan)return fail();
#if MESC_BRIDGE_PROBE
 motor_foc_clear(plan,sizeof(*plan));plan->shadow_only=true;
#else
 *plan=(motor_pwm_plan_t){.shadow_only=true};
#endif
 if(!initialized || result.fault || !frame || !frame->valid)return fail();
 const int64_t offset_u=(int64_t)frame->raw_u-frame->delta_u,offset_v=(int64_t)frame->raw_v-frame->delta_v;
 if(offset_u<0 || offset_u>65535 || offset_v<0 || offset_v>65535 ||
    (calibration.valid && (calibration.offset_u!=offset_u || calibration.offset_v!=offset_v || calibration.vdda!=vdda)))return fail();
#if MESC_BRIDGE_PWM_DRY || MESC_BRIDGE_PROBE
#if MESC_BRIDGE_HOLD && !FOC_INDUCTANCE_DRY
 const uint32_t slot=result.math_frames;
 const bool sample=slot>=HOLD_FIRST_FRAME && slot<HOLD_END_FRAME && (slot-HOLD_FIRST_FRAME)%HOLD_SAMPLE_STEP==0;
 const uint32_t previous_cycle=sample?bridge.control.execution.previous.cycle:0;
#endif
 mesc_bridge_output_t wrapped;
 if(!mesc_bridge_step_reused(&bridge,frame,vdda,execution,bus,now,mesc_adc_clock,reuse_current,NULL,&wrapped))return fail();
 const mesc_control_output_t *out=&wrapped.control;
 if(wrapped.simulated || wrapped.drive_authorized)return fail();
#if MESC_BRIDGE_PROBE
 if(
#if MESC_BRIDGE_ROTATE
  (out->stage!=MESC_STARTUP_ALIGN && out->stage!=MESC_STARTUP_OPEN) ||
#else
  out->stage!=MESC_STARTUP_ALIGN ||
#endif
  out->source_changed || out->angle.source!=MOTOR_FOC_ANGLE_COMMAND || bridge.control.startup.frames>MESC_PROBE_FRAMES)return fail();
#endif
#if !MESC_BRIDGE_PROBE
 if(!wrapped.neutral_only || wrapped.first_on)return fail();
#endif
#else
 mesc_control_output_t direct;
 if(!mesc_control_step_execution_reused(&control,frame,vdda,execution,bus,now,mesc_adc_clock,reuse_current,NULL,&direct))return fail();
 const mesc_control_output_t *out=&direct;
#endif
 if(!out->valid || !out->plan.valid || !out->shadow_only || out->drive_authorized)return fail();
#if MESC_BRIDGE_HOLD && !FOC_INDUCTANCE_DRY
 if(sample && !wrapped.neutral_only && !wrapped.first_on && hold_sample_count<sizeof(hold_samples)/sizeof(*hold_samples)){
  const motor_pwm_execution_input_t *confirmed=&bridge.control.execution.previous;
  const uint32_t index=hold_sample_count;
  hold_samples[index]=(hold_sample_t){slot,confirmed->cycle-previous_cycle,confirmed->bus_v,
   {cached.current.u_ma,cached.current.v_ma,cached.current.w_ma},
   {confirmed->compare[0],confirmed->compare[1],confirmed->compare[2]}};
  hold_sample_count=index+1;
 }
#endif
 calibration.offset_u=(int32_t)offset_u;calibration.offset_v=(int32_t)offset_v;calibration.vdda=vdda;calibration.valid=true;
 result.records++;result.plans++;result.saturated+=out->saturated;
 if(out->compute_cycles>result.math_max)result.math_max=out->compute_cycles;
#if MESC_BRIDGE_PWM_DRY || MESC_BRIDGE_PROBE
 #if MESC_BRIDGE_PROBE
 result.math_frames=bridge.control.startup.frames;
 if(!wrapped.neutral_only){if(out->observer_valid)result.valid_frames++;else result.low_frames++;}
#else
 if(bridge.control.startup.frames || bridge.control.pi.have_frame || bridge.control.observer.input.primed || bridge.control.execution.have_previous)return fail();
#endif
#else
 if(primed)result.math_frames++;else primed=true;
 if(out->observer_valid)result.valid_frames++;else result.low_frames++;
#endif
#if MESC_ROTATE_TRACE
 /* 只记录原控制链接受的帧，关桥和预热记录不标记为有效电压。 */
 const bool model_valid=!wrapped.neutral_only && !wrapped.first_on;
 const MESCfoc_s *observer=&bridge.control.observer.motor.FOC;
 const uint32_t index=rotate_trace_count;
 const uint16_t flags=(uint16_t)((model_valid?1U:0U)|(out->observer_valid?2U:0U)|(execution->submission_confirmed?4U:0U));
 rotate_trace[index&(ROTATE_TRACE_CAPACITY-1U)]=(rotate_trace_sample_t){
  frame->period_id,frame->cycle,model_valid?observer->Vab.a:0,model_valid?observer->Vab.b:0,
  execution->bus_v,out->observer_speed_hz,out->angle.radians,
  (int16_t)frame->delta_u,(int16_t)frame->delta_v,
  {execution->compare[0],execution->compare[1],execution->compare[2]},(uint16_t)vdda,
  observer->FOCAngle,flags};
 /* 只累加本帧积分输入；电感项在主机上用窗口两端电流差补齐。 */
 if(model_valid){
  const float r=bridge.control.observer.config.resistance_ohm;
  const float dt=observer->pwm_period;
  rotate_integral_alpha+=(observer->Vab.a-r*observer->Iab.a)*dt;
  rotate_integral_beta+=(observer->Vab.b-r*observer->Iab.b)*dt;
  rotate_integral_intervals++;
 }
 if(index%ROTATE_FLUX_STRIDE==0U){
  const uint32_t slot=(index/ROTATE_FLUX_STRIDE)&(ROTATE_FLUX_CAPACITY-1U);
  rotate_flux_path[slot]=(rotate_flux_sample_t){frame->period_id,frame->cycle,
   observer->flux_a,observer->flux_b,out->observer_speed_hz,observer->FOCAngle,flags,
   rotate_integral_alpha,rotate_integral_beta,observer->Iab.a,observer->Iab.b,out->angle.radians,
   rotate_integral_intervals,0U};
  rotate_integral_alpha=rotate_integral_beta=0.f;
  rotate_integral_intervals=0U;
 }
 rotate_trace_count=index+1U;
#endif
 result.stage=(uint32_t)out->stage;*plan=out->plan;return true;
}
#endif
#if MESC_BRIDGE_PWM_DRY || MESC_BRIDGE_PROBE
void mesc_adc_finish(uint32_t reason)
{
 cached.valid=false;
 if(reason){mesc_bridge_abort(&bridge,NULL);result.fault=true;}else mesc_bridge_stop(&bridge,NULL);
 result.stage=bridge.control.startup.stage;
}
#endif

#if MESC_BRIDGE_PROBE
bool mesc_adc_can_open(uint32_t period,const uint16_t compare[3])
{
 if(!initialized || result.fault || result.records!=1 || bridge.fault || bridge.stage!=MESC_BRIDGE_WAIT_ON ||
  bridge.control.startup.frames || bridge.control.pi.have_frame || bridge.control.observer.input.primed ||
  !bridge.last_plan.valid || bridge.last_plan.target_period!=period || !compare)return false;
 for(unsigned i=0;i<3;i++)if(compare[i]!=1500 || bridge.last_plan.duty[i]!=compare[i])return false;
 return true;
}
#endif
