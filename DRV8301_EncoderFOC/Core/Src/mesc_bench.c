#include "mesc_bench.h"
#include "motor_timing.h"
#include <math.h>
static mesc_observer_t observer;
static mesc_startup_t startup;
bool mesc_bench_run(uint32_t (*clock_read)(void),bool (*power_locked)(void),mesc_bench_result_t *result)
{
 if(!result)return false;
 *result=(mesc_bench_result_t){0};
 if(!clock_read || !power_locked || !power_locked())return false;
 const float tau=6.283185307179586f,dt=.00005f,flux=.001f;
 const mesc_observer_config_t oc={.resistance_ohm=.2421f,.inductance_h=.0000075f,.flux_wb=flux,
  .minimum_flux_ratio=.2f,.minimum_emf_v=.02f,.emf_tau_s=.001f,.minimum_hz=5,.maximum_hz=100,.qualify_frames=32};
 for(int sign=-1;sign<=1;sign+=2){
  /* 以下仅是已知合成信号参数，不是真实电机启动配置。 */
  const mesc_startup_config_t sc={.align_frames=4,.maximum_frames=20000,.confirm_frames=16,.blend_frames=64,
   .target_hz=sign*30,.acceleration_hz_s=10000,.minimum_hz=5,.maximum_hz=100,.maximum_speed_error_hz=3,
   .maximum_phase_error=.4f,.maximum_correction_step=.01f,.current_limit=2,.voltage_limit=.4f};
  if(!mesc_observer_init(&observer,&oc,MOTOR_PWM_VOLTAGE_SYNTHETIC,0) ||
     !mesc_startup_init(&startup,&sc,MOTOR_PWM_VOLTAGE_SYNTHETIC,0))return false;
  float last_a=flux,last_b=0;motor_foc_frame_vectors_t vectors={.reference_q=.4f};
  for(uint32_t n=0;n<12000;n++){
   if(!power_locked())return false;
   const float t=n<4?0:(n-3)*dt,limit=.003f;
   const float theta=sign*tau*(t<=limit?5000*t*t:5000*limit*limit+30*(t-limit));
   const float a=flux*cosf(theta),b=flux*sinf(theta);
   const motor_current_frame_t frame={.period_id=n,.cycle=n*24000U,.valid=true};
   const motor_pwm_voltage_output_t voltage={.from_period=n-1U,.to_period=n,.begin_cycle=(n-1U)*24000U,
    .end_cycle=n*24000U,.duration_cycles=24000,.alpha=(a-last_a)/dt,.beta=(b-last_b)/dt,
    .source=MOTOR_PWM_VOLTAGE_SYNTHETIC,.valid=true};
   mesc_observer_output_t estimate;mesc_startup_output_t output;
   const uint32_t begin=clock_read();
   const bool good=mesc_observer_step(&observer,&frame,3300,n?&voltage:NULL,&estimate) &&
    mesc_startup_step(&startup,n,n*24000U,&estimate,&vectors,&output);
   const uint32_t elapsed=clock_read()-begin;
   result->frames++;if(elapsed>result->maximum_cycles)result->maximum_cycles=elapsed;
   if(!good || !elapsed || elapsed>=MOTOR_FOC_BUDGET_CYCLES || !power_locked() ||
      !output.shadow_only || output.drive_authorized || estimate.hardware_qualified)return false;
   if(output.stage==MESC_STARTUP_TRACK)result->track_frames++;
   vectors=output.vectors;last_a=a;last_b=b;
  }
 }
 result->passed=result->frames==24000U && result->track_frames>20000U;return result->passed;
}
