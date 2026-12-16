#include "mesc_bridge_bench.h"
#include "mesc_bridge.h"
#include <math.h>
static mesc_bridge_t bridge;
static bool stimulus_active;
static float stimulus_alpha,stimulus_beta;
static volatile float model_checksum;
motor_pwm_execution_result_t mesc_bridge_bench_execution(motor_pwm_execution_t *,const motor_pwm_execution_input_t *,motor_pwm_voltage_output_t *);
/* 仅本关桥基准目标重命名原模型；正常关桥CLI仍使用原模型结果。 */
motor_pwm_execution_result_t motor_pwm_execution_step_prepared(motor_pwm_execution_t *s,const motor_pwm_execution_input_t *in,motor_pwm_voltage_output_t *out)
{
 const motor_pwm_execution_result_t result=mesc_bridge_bench_execution(s,in,out);
 if(result==MOTOR_PWM_EXECUTION_READY && stimulus_active){
  model_checksum=out->alpha+out->beta;
  out->alpha=stimulus_alpha;out->beta=stimulus_beta;
 }
 return result;
}
static bool finish(mesc_bridge_bench_result_t *r,bool passed)
{
 stimulus_active=false;r->failed_stage=bridge.control.startup.stage;r->fault_reason=bridge.reason;
 mesc_bridge_stop(&bridge,NULL);r->passed=passed;return passed;
}
bool mesc_bridge_bench_run(uint32_t (*clock_read)(void),bool (*power_locked)(void),mesc_bridge_bench_result_t *r)
{
 if(!r)return false;
 *r=(mesc_bridge_bench_result_t){0};stimulus_active=false;
 if(!clock_read || !power_locked || !power_locked())return false;
 const float dt=.00005f,tau=6.283185307179586f,flux=.001f;
 for(int sign=-1;sign<=1;sign+=2){
  mesc_bridge_config_t config=mesc_bridge_default();config.control.startup.target_hz=config.reference.target_hz=sign*10;
  if(!mesc_bridge_init_simulated(&bridge,&config))return finish(r,false);
  float last_a=flux,last_b=0;mesc_bridge_output_t out;uint32_t changes=0,tracks=0;
  stimulus_active=true;
  for(uint32_t n=0;n<120000;n++){
   if(!power_locked())return finish(r,false);
   const float t=n<=6000?0:(n-6000)*dt;
   const float theta=sign*tau*(t<=5?t*t:25+10*(t-5));
   const float a=flux*cosf(theta),b=flux*sinf(theta);
   stimulus_alpha=(a-last_a)/dt;stimulus_beta=(b-last_b)/dt;
   const motor_current_frame_t f={.period_id=n,.cycle=100000U+n*24000U,.raw_u=32768,.raw_v=32768,.valid=true};
   motor_pwm_execution_input_t in={.period=n,.cycle=f.cycle,.command_period=n,
    .bus_begin=f.cycle-200,.bus_end=f.cycle-100,.counter=3300,.bus_v=12,.source=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL,
    .valid=true,.bus_valid=true,.submission_confirmed=n!=0,.update_observed=n!=0,.bridge_enabled=n!=0,.bridge_continuous=n>1};
   if(n)for(unsigned i=0;i<3;i++)in.compare[i]=bridge.last_plan.duty[i];
   const motor_current_pi_bus_t bus={12,in.bus_begin,true};
   const bool good=mesc_bridge_step(&bridge,&f,3300,&in,&bus,f.cycle,clock_read,&out);r->frames++;
   if(out.control.compute_cycles>r->maximum_cycles)r->maximum_cycles=out.control.compute_cycles;
   if(!good || !power_locked() || !out.simulated || out.drive_authorized || !out.shadow_only ||
    !out.control.plan.valid || !out.control.plan.shadow_only || out.control.drive_authorized ||
    !out.control.compute_cycles || out.control.compute_cycles>=6000)return finish(r,false);
   if(out.first_on!=(n==1) || out.neutral_only!=(n==0))return finish(r,false);
   for(unsigned i=0;i<3;i++)if(out.control.plan.duty[i]<180 || out.control.plan.duty[i]+180>2790)return finish(r,false);
   if(hypotf(bridge.control.reference_d,bridge.control.reference_q)>.400001f)return finish(r,false);
   changes+=out.control.source_changed;
   if(out.control.stage==MESC_STARTUP_TRACK){
    tracks++;if(out.control.compute_cycles>r->maximum_track_cycles)r->maximum_track_cycles=out.control.compute_cycles;
    bridge.control.startup.command.FOC.FOCAngle=12345;bridge.control.startup.speed_hz=NAN;bridge.control.startup.step_fraction=NAN;
   }
   last_a=a;last_b=b;
  }
  r->source_changes+=changes;r->track_frames+=tracks;
  if(changes!=1 || tracks<50000 || !bridge.reference.tracking || fabsf(bridge.control.reference_d)>.001f)return finish(r,false);
  mesc_bridge_stop(&bridge,&out);if(bridge.fault || out.stage!=MESC_BRIDGE_STOPPED || out.control.plan.valid)return finish(r,false);
 }
 return finish(r,r->frames==240000 && r->source_changes==2 && r->track_frames>100000);
}
