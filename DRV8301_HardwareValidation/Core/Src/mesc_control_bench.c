#include "mesc_control_bench.h"
#include "motor_timing.h"
#include <math.h>
static mesc_control_t control;
static mesc_control_config_t config(int sign)
{
 return (mesc_control_config_t){
  .observer={.resistance_ohm=.2421f,.inductance_h=.0000075f,.flux_wb=.001f,.minimum_flux_ratio=.2f,.minimum_emf_v=.02f,.emf_tau_s=.001f,.minimum_hz=5,.maximum_hz=100,.qualify_frames=32},
  .startup={.align_frames=4,.maximum_frames=20000,.confirm_frames=16,.blend_frames=64,.target_hz=sign*30,.acceleration_hz_s=10000,.minimum_hz=5,.maximum_hz=100,.maximum_speed_error_hz=3,.maximum_phase_error=.4f,.maximum_correction_step=.01f,.current_limit=2,.voltage_limit=.4f},
  .pi={.kp_d=.0471239f,.kp_q=.0471239f,.ki_d=282.743f,.ki_q=282.743f,.core_hz=480000000,.period_cycles=24000,.jitter_cycles=200,.bus_max_age_cycles=24000,.current_limit_a=2,.voltage_limit_v=.4f,.bus_min_v=4,.bus_max_v=14},
  .pwm={6000,420,180,180,2400},.reference_d=.4f};
}
static bool accept(const mesc_control_output_t *out,mesc_control_bench_result_t *r)
{
 if(out->compute_cycles>r->maximum_cycles)r->maximum_cycles=out->compute_cycles;
 if(!out->valid || !out->shadow_only || out->drive_authorized || !out->plan.valid || !out->plan.shadow_only ||
  !out->compute_cycles || out->compute_cycles>=MOTOR_FOC_BUDGET_CYCLES ||
  out->plan.sample.trigger!=2790 || out->plan.sample.ready!=3210 || out->plan.sample.close!=5820)return false;
 for(unsigned i=0;i<3;i++)if(out->plan.duty[i]<180 || out->plan.duty[i]+180>2790)return false;
 r->track_frames+=out->stage==MESC_STARTUP_TRACK;r->saturated_frames+=out->saturated;r->source_changes+=out->source_changed;
 return true;
}
bool mesc_control_bench_run(uint32_t (*clock_read)(void),bool (*power_locked)(void),mesc_control_bench_result_t *r)
{
 if(!r)return false;
 *r=(mesc_control_bench_result_t){0};
 if(!clock_read || !power_locked || !power_locked())return false;
 const float tau=6.283185307179586f,dt=.00005f,flux=.001f;
 mesc_control_output_t out;
 for(int sign=-1;sign<=1;sign+=2){
  const mesc_control_config_t c=config(sign);
  if(!mesc_control_init(&control,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC))return false;
  float last_a=flux,last_b=0;
  for(uint32_t n=0;n<12000;n++){
   if(!power_locked())return false;
   const float t=n<4?0:(n-3)*dt,theta=sign*tau*(t<=.003f?5000*t*t:.045f+30*(t-.003f));
   const float a=flux*cosf(theta),b=flux*sinf(theta);
   const motor_current_frame_t frame={.period_id=n,.cycle=n*24000U,.raw_u=32768,.raw_v=32768,.valid=true};
   const motor_pwm_voltage_output_t voltage={.from_period=n-1U,.to_period=n,.begin_cycle=(n-1U)*24000U,
    .end_cycle=n*24000U,.duration_cycles=24000,.alpha=(a-last_a)/dt,.beta=(b-last_b)/dt,.source=MOTOR_PWM_VOLTAGE_SYNTHETIC,.valid=true};
   const motor_current_pi_bus_t bus={12,frame.cycle,true};
   const bool good=mesc_control_step(&control,&frame,3300,n?&voltage:NULL,&bus,frame.cycle,clock_read,&out);
   r->trajectory_frames++;
   if(!good || !accept(&out,r) || !power_locked())return false;
   last_a=a;last_b=b;
  }
 }
 mesc_control_config_t c=config(1);c.startup.align_frames=1000;
 if(!mesc_control_init(&control,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC))return false;
 uint16_t applied[3]={1500,1500,1500};
 for(uint32_t n=0;n<512;n++){
  if(!power_locked())return false;
  const motor_current_frame_t frame={.period_id=n,.cycle=n*24000U,.raw_u=32768,.raw_v=32768,.valid=true};
  motor_pwm_execution_input_t record={.period=n,.cycle=frame.cycle,.command_period=n,.bus_begin=frame.cycle-200,.bus_end=frame.cycle-100,
   .counter=3300,.bus_v=12,.source=MOTOR_PWM_VOLTAGE_SYNTHETIC,.valid=true,.bus_valid=true,
   .submission_confirmed=true,.update_observed=true,.bridge_enabled=true,.bridge_continuous=true};
  for(unsigned i=0;i<3;i++)record.compare[i]=applied[i];
  const motor_current_pi_bus_t bus={12,record.bus_begin,true};
  const bool good=mesc_control_step_execution(&control,&frame,3300,&record,&bus,frame.cycle,clock_read,&out);
  r->execution_frames++;
  if(!good || !accept(&out,r) || !power_locked())return false;
  for(unsigned i=0;i<3;i++)applied[i]=out.plan.duty[i];
 }
 r->passed=r->trajectory_frames==24000 && r->execution_frames==512 && r->track_frames>20000 && r->source_changes==2 && r->saturated_frames>1000;
 return r->passed;
}
