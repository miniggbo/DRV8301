#include "mesc_bridge.h"
#include "mesc_probe_profile.h"
#include "mesc_current_reuse.h"
#include "motor_foc_memory.h"
#include "mesc_config_equal.h"
#include "motor_float_finite.h"
#include "motor_timing.h"
#include <math.h>
#include <string.h>
_Static_assert(sizeof(mesc_startup_config_t)%4==0 && sizeof(mesc_reference_config_t)%4==0 && sizeof(motor_current_pi_config_t)%4==0,"配置快照必须为整字长");
mesc_bridge_config_t mesc_bridge_default(void)
{
#if MESC_HOLD_R101
 const float resistance_ohm=.0505f; /* 线间 101 mΩ 换算为每相等效电阻 */
#else
 const float resistance_ohm=.2421f;
#endif
 return (mesc_bridge_config_t){.control={
  .observer={.resistance_ohm=resistance_ohm,.inductance_h=.0000075f,.flux_wb=.001f,.minimum_flux_ratio=.2f,.minimum_emf_v=.02f,.emf_tau_s=.001f,.minimum_hz=5,.maximum_hz=100,.qualify_frames=32},
  .startup={.align_frames=6000,.maximum_frames=200000,.confirm_frames=200,.blend_frames=2000,.target_hz=10,.acceleration_hz_s=2,.minimum_hz=5,.maximum_hz=20,.maximum_speed_error_hz=3,.maximum_phase_error=.4f,.maximum_correction_step=.002f,.current_limit=MESC_PROBE_CURRENT_A,.voltage_limit=.4f},
  .pi={.kp_d=.0471239f,.kp_q=.0471239f,.ki_d=282.743f,.ki_q=282.743f,.core_hz=480000000,.period_cycles=24000,.jitter_cycles=200,.bus_max_age_cycles=24000,.current_limit_a=2,.voltage_limit_v=.4f,.bus_min_v=4,.bus_max_v=14},
  .pwm={6000,420,180,180,2400}},
  .reference={.ramp_frames=2000,.hold_frames=4000,.alignment_a=MESC_PROBE_CURRENT_A,.current_limit_a=MESC_PROBE_CURRENT_A,.target_hz=10,.maximum_hz=20,.kp_hz=.02f,.ki_hz=.01f,.slew_a_s=.4f},.maximum_off_frames=64};
}
static void clear_output(const mesc_bridge_t *s,mesc_bridge_output_t *out)
{
 if(out){motor_foc_clear(out,sizeof(*out));out->shadow_only=true;out->simulated=s && s->simulated;out->control.shadow_only=true;}
}
static bool end(mesc_bridge_t *s,mesc_bridge_output_t *out,mesc_bridge_fault_t reason)
{
 clear_output(s,out);
 if(s){
  if(reason==MESC_BRIDGE_OK && (s->control.fault || s->control.observer.fault || s->control.observer.input.fault ||
   s->control.pi.fault!=MOTOR_CURRENT_PI_OK || s->control.startup.stage==MESC_STARTUP_FAULT))reason=MESC_BRIDGE_CONTROL;
  if(reason==MESC_BRIDGE_OK && s->reference.fault)reason=MESC_BRIDGE_REFERENCE;
  if(reason!=MESC_BRIDGE_OK){s->fault=true;if(s->reason==MESC_BRIDGE_OK)s->reason=reason;}
  s->stage=s->fault?MESC_BRIDGE_FAULT:MESC_BRIDGE_STOPPED;s->last_plan.valid=false;
  s->reference.d=s->reference.q=s->reference.integral_q=0;
  if(s->fault)mesc_control_abort(&s->control,out?&out->control:NULL);else mesc_control_stop(&s->control,out?&out->control:NULL);
 }
 if(out){
  out->stage=s?s->stage:MESC_BRIDGE_FAULT;out->reason=s?s->reason:MESC_BRIDGE_CONFIG;
  out->control.stop_requested=true;out->control.stage=out->stage==MESC_BRIDGE_FAULT?MESC_STARTUP_FAULT:MESC_STARTUP_STOPPED;
 }
 return false;
}
bool mesc_bridge_stop(mesc_bridge_t *s,mesc_bridge_output_t *out){return end(s,out,s?MESC_BRIDGE_OK:MESC_BRIDGE_CONFIG);}
bool mesc_bridge_abort(mesc_bridge_t *s,mesc_bridge_output_t *out){return end(s,out,MESC_BRIDGE_EXTERNAL);}
static bool init(mesc_bridge_t *s,const mesc_bridge_config_t *c,bool simulated)
{
 if(!s)return false;
 const mesc_bridge_config_t copy=c?*c:(mesc_bridge_config_t){0};memset(s,0,sizeof(*s));c=&copy;s->simulated=simulated;
 if(!c->maximum_off_frames || c->maximum_off_frames>2000 || c->control.reference_d!=0 || c->control.reference_q!=0 ||
  (uint64_t)c->reference.ramp_frames+c->reference.hold_frames!=c->control.startup.align_frames ||
  c->reference.target_hz!=c->control.startup.target_hz || c->reference.maximum_hz!=c->control.startup.maximum_hz ||
  c->reference.current_limit_a!=c->control.startup.current_limit || c->reference.current_limit_a>c->control.pi.current_limit_a || c->control.pi.voltage_limit_v>.4f ||
  (!simulated && (c->reference.ramp_frames<2000 || c->reference.hold_frames<2000 || c->reference.slew_a_s>.4f ||
   fabsf(c->control.startup.target_hz)>10 || c->control.startup.maximum_hz>20 || c->control.startup.acceleration_hz_s>2 ||
   c->control.startup.confirm_frames<200 || c->control.startup.blend_frames<2000 || c->control.startup.maximum_frames>200000 ||
   c->control.startup.maximum_phase_error>.4f || c->control.startup.maximum_correction_step>.002f || c->control.startup.maximum_speed_error_hz>3)) ||
  !mesc_reference_init(&s->reference,&c->reference) || !mesc_control_init(&s->control,&c->control,MOTOR_PWM_VOLTAGE_EXECUTION_MODEL))return end(s,NULL,MESC_BRIDGE_CONFIG);
 s->startup_snapshot=s->control.startup.config;s->maximum_off_frames=s->prepared_off_frames=c->maximum_off_frames;s->initialized=true;return true;
}
bool mesc_bridge_init(mesc_bridge_t *s,const mesc_bridge_config_t *c){return init(s,c,false);}
bool mesc_bridge_init_simulated(mesc_bridge_t *s,const mesc_bridge_config_t *c){return init(s,c,true);}
static bool unchanged(const mesc_bridge_t *s)
{
 const motor_pwm_config_t *p=&s->control.pwm;
 return s->control.initialized && !s->control.fault && s->control.startup.stage!=MESC_STARTUP_FAULT && !s->control.observer.fault && !s->control.observer.input.fault &&
  s->control.pi.initialized && s->control.pi.fault==MOTOR_CURRENT_PI_OK && s->reference.initialized && !s->reference.fault &&
  s->maximum_off_frames==s->prepared_off_frames && s->maximum_off_frames &&
  mesc_config_equal(&s->control.startup.config,&s->startup_snapshot,sizeof(s->startup_snapshot)) &&
  mesc_config_equal(&s->reference.config,&s->reference.prepared,sizeof(s->reference.config)) &&
  mesc_config_equal(&s->control.pi.config,&s->control.pi.prepared_config,sizeof(s->control.pi.config)) &&
  p->period==6000 && p->conversion_ticks==420 && p->margin_ticks==180 && p->minimum_on_ticks==180 && p->post_sample_ticks==2400;
}
static bool acknowledge(const mesc_bridge_t *s,const motor_current_frame_t *f,const motor_pwm_execution_input_t *r)
{
 if(!s->have_frame || !s->last_plan.valid || s->last_plan.target_period!=f->period_id ||
  !r->submission_confirmed || !r->update_observed || r->command_period!=f->period_id)return false;
 for(unsigned i=0;i<3;i++)if(r->compare[i]!=s->last_plan.duty[i])return false;
 return true;
}
static bool step(mesc_bridge_t *s,const motor_current_frame_t *f,uint32_t vdda,const motor_pwm_execution_input_t *r,
 const motor_current_pi_bus_t *bus,uint32_t now,uint32_t (*clock_read)(void),mesc_current_reuse_t reuse,void *context,mesc_bridge_output_t *out)
{
 const uint32_t begin=clock_read?clock_read():0;
 /* 控制入口和故障出口各自清理control，避免同一帧重复清零。 */
 if(out){out->stage=MESC_BRIDGE_WAIT_OFF;out->reason=MESC_BRIDGE_OK;out->neutral_only=out->first_on=false;
  out->simulated=s && s->simulated;out->shadow_only=true;out->drive_authorized=false;}
 if(!s || !out || !s->initialized)return end(s,out,MESC_BRIDGE_CONFIG);
 if(s->fault || s->stage==MESC_BRIDGE_STOPPED)return end(s,out,MESC_BRIDGE_OK);
 if(s->control.stopped)return end(s,out,MESC_BRIDGE_OK);
 if(!unchanged(s))return end(s,out,MESC_BRIDGE_CONFIG);
 if(!clock_read || !f || !f->valid || !r || !r->valid || !r->bus_valid || !bus || !bus->valid ||
  r->source!=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL || r->period!=f->period_id || r->cycle!=f->cycle ||
  !motor_float_finite(bus->volts) || bus->volts<4 || bus->volts>14 || r->bus_v!=bus->volts || r->bus_begin!=bus->cycle ||
  now-f->cycle>=24000U || f->cycle-r->bus_begin>24000U || now-r->bus_begin>24000U ||
  f->cycle-r->bus_end>=0x80000000U || r->bus_end-r->bus_begin>24000U || r->counter<3210 || r->counter>=5820 ||
  vdda<2700 || vdda>3600 || !f->raw_u || !f->raw_v || f->raw_u==65535 || f->raw_v==65535 ||
  (int64_t)f->delta_w!=-(int64_t)f->delta_u-f->delta_v)return end(s,out,MESC_BRIDGE_INPUT);
 const int32_t raw[3]={f->delta_u,f->delta_v,f->delta_w};
 for(unsigned i=0;i<3;i++)if(raw[i]<-3500 || raw[i]>3500)return end(s,out,MESC_BRIDGE_INPUT);
 const int64_t u=(int64_t)f->raw_u-f->delta_u,v=(int64_t)f->raw_v-f->delta_v;
 if(u<0 || u>65535 || v<0 || v>65535 ||
  (s->have_calibration && (s->offset_u!=u || s->offset_v!=v || s->vdda!=vdda)))return end(s,out,MESC_BRIDGE_INPUT);
 const uint32_t elapsed=s->have_frame?f->cycle-s->last_cycle:24000U;
 if(s->have_frame){
  const int64_t expected=24000+((int32_t)r->counter-s->last_counter)*4;
  if(f->period_id-s->last_period!=1U || elapsed<23800U || elapsed>24200U ||
   (int64_t)elapsed-expected>200 || expected-(int64_t)elapsed>200)return end(s,out,MESC_BRIDGE_SEQUENCE);
 }
 if(!r->bridge_enabled){
  motor_foc_clear(&out->control,sizeof(out->control));out->control.shadow_only=true;
  if(s->stage==MESC_BRIDGE_ON)return end(s,out,MESC_BRIDGE_LOST);
  if(r->bridge_continuous || s->control.pi.have_frame || s->control.pi.integral_d!=0 || s->control.pi.integral_q!=0 ||
   s->control.startup.frames || s->control.observer.input.primed || s->control.execution.have_previous)return end(s,out,MESC_BRIDGE_ADMISSION);
  if(r->submission_confirmed){if(!acknowledge(s,f,r))return end(s,out,MESC_BRIDGE_ADMISSION);}
  else if(r->command_period || r->compare[0] || r->compare[1] || r->compare[2])return end(s,out,MESC_BRIDGE_ADMISSION);
  motor_current_milliamps_t ma;
  if(!(reuse?reuse(context,f,vdda,&ma):motor_current_frame_to_milliamps(f,vdda,&ma)) || !ma.valid ||
   (int64_t)ma.w_ma!=-(int64_t)ma.u_ma-ma.v_ma)return end(s,out,MESC_BRIDGE_INPUT);
  const int32_t currents[3]={ma.u_ma,ma.v_ma,ma.w_ma};
  for(unsigned i=0;i<3;i++)if(currents[i]<-2000 || currents[i]>2000)return end(s,out,MESC_BRIDGE_INPUT);
  const float alpha=ma.u_ma*.001f,beta=(ma.u_ma+2.f*ma.v_ma)*.0005773502691896258f;
  if(hypotf(alpha,beta)>s->control.pi.config.current_limit_a)return end(s,out,MESC_BRIDGE_INPUT);
  if(++s->off_frames>s->maximum_off_frames)return end(s,out,MESC_BRIDGE_TIMEOUT);
  out->control.plan=(motor_pwm_plan_t){.duty={1500,1500,1500},.sample={6000,2790,3210,5820},
   .source_period=f->period_id,.target_period=f->period_id+1U,.cycle=f->cycle,.valid=true,.shadow_only=true};
  out->control.angle=(motor_foc_angle_t){f->period_id,f->cycle,s->control.startup.command.FOC.FOCAngle*(6.283185307179586f/65536.f),MOTOR_FOC_ANGLE_COMMAND,true};
  out->control.valid=true;out->control.stage=MESC_STARTUP_ALIGN;out->neutral_only=true;s->stage=MESC_BRIDGE_WAIT_ON;
 }else{
  const bool first=s->stage!=MESC_BRIDGE_ON;
  if(!acknowledge(s,f,r) || r->bridge_continuous==first)return end(s,out,MESC_BRIDGE_ADMISSION);
  if(first && (s->last_plan.duty[0]!=1500 || s->last_plan.duty[1]!=1500 || s->last_plan.duty[2]!=1500))return end(s,out,MESC_BRIDGE_ADMISSION);
  if(s->control.startup.stage==MESC_STARTUP_ALIGN){
   if(!mesc_reference_align(&s->reference,s->control.startup.frames,&s->control.reference_d,&s->control.reference_q))return end(s,out,MESC_BRIDGE_REFERENCE);
  }else if(s->control.startup.stage==MESC_STARTUP_TRACK){
   if(!mesc_reference_step(&s->reference,s->last_speed_hz,(float)elapsed/MOTOR_CORE_CLOCK_HZ,&s->control.reference_d,&s->control.reference_q))return end(s,out,MESC_BRIDGE_REFERENCE);
  }
  const bool good=reuse?mesc_control_step_execution_reused(&s->control,f,vdda,r,bus,now,clock_read,reuse,context,&out->control):
   mesc_control_step_execution(&s->control,f,vdda,r,bus,now,clock_read,&out->control);
  if(!good){const uint32_t cycles=out->control.compute_cycles;end(s,out,s->control.stopped && !s->control.fault?MESC_BRIDGE_OK:MESC_BRIDGE_CONTROL);out->control.compute_cycles=cycles;return false;}
  if(out->control.observer_valid && fabsf(out->control.observer_speed_hz)>s->reference.config.maximum_hz)return end(s,out,MESC_BRIDGE_OVERSPEED);
  if(out->control.source_changed && !mesc_reference_enter(&s->reference,s->control.reference_d,s->control.reference_q,out->control.observer_speed_hz))return end(s,out,MESC_BRIDGE_REFERENCE);
  s->last_speed_hz=out->control.observer_speed_hz;s->stage=MESC_BRIDGE_ON;out->first_on=first;
 }
 out->control.compute_cycles=clock_read()-begin;
 if(!out->control.compute_cycles || out->control.compute_cycles>=6000U ||
  (uint64_t)(now-f->cycle)+out->control.compute_cycles>=24000U){const uint32_t cycles=out->control.compute_cycles;end(s,out,MESC_BRIDGE_TIMING);out->control.compute_cycles=cycles;return false;}
 s->offset_u=(int32_t)u;s->offset_v=(int32_t)v;s->vdda=vdda;s->have_calibration=true;
 s->last_period=f->period_id;s->last_cycle=f->cycle;s->last_counter=r->counter;s->have_frame=true;s->last_plan=out->control.plan;
 out->stage=s->stage;return true;
}
bool mesc_bridge_step(mesc_bridge_t *s,const motor_current_frame_t *f,uint32_t vdda,const motor_pwm_execution_input_t *r,
 const motor_current_pi_bus_t *bus,uint32_t now,uint32_t (*clock_read)(void),mesc_bridge_output_t *out)
{return step(s,f,vdda,r,bus,now,clock_read,NULL,NULL,out);}
bool mesc_bridge_step_reused(mesc_bridge_t *s,const motor_current_frame_t *f,uint32_t vdda,const motor_pwm_execution_input_t *r,
 const motor_current_pi_bus_t *bus,uint32_t now,uint32_t (*clock_read)(void),mesc_current_reuse_t reuse,void *context,mesc_bridge_output_t *out)
{return reuse?step(s,f,vdda,r,bus,now,clock_read,reuse,context,out):end(s,out,MESC_BRIDGE_INPUT);}
bool mesc_bridge_poll(mesc_bridge_t *s,uint32_t now,mesc_bridge_output_t *out)
{
 clear_output(s,out);
 if(!s || !out || !s->initialized)return end(s,out,MESC_BRIDGE_CONFIG);
 if(s->fault || s->stage==MESC_BRIDGE_STOPPED)return end(s,out,MESC_BRIDGE_OK);
 if(s->control.stopped)return end(s,out,MESC_BRIDGE_OK);
 if(!unchanged(s))return end(s,out,MESC_BRIDGE_CONFIG);
 if(s->have_frame && now-s->last_cycle>=72000U)return end(s,out,MESC_BRIDGE_TIMEOUT);
 out->stage=s->stage;return true;
}
