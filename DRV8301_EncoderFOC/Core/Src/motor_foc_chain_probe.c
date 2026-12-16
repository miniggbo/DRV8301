#include "motor_foc_chain_probe.h"
#include "motor_foc_frame_transfer.h"
#include "motor_angle_difference.h"
#include "motor_foc_shadow.h"
#include "motor_foc_run_shadow.h"
#include "motor_pwm_execution.h"
#include "motor_bemf_lag_impl.h"
#include <math.h>
static motor_foc_shadow_t control;
static motor_foc_run_shadow_t observer;
static motor_pwm_execution_t execution;
static motor_foc_handover_t handover;
static motor_current_frame_t frame;
static motor_foc_angle_t command;
static motor_current_pi_bus_t bus;
static motor_pwm_execution_input_t applied;
static motor_foc_angle_source_t previous_source;
static float previous_correction,reference_d,reference_q;
static unsigned scenario;
static bool prepared;
uint32_t motor_foc_chain_probe_profile[8];
#if FOC_TRANSFER_CHAIN_PROFILE
#define MARK(n) (motor_foc_chain_probe_profile[n]=motor_foc_chain_probe_clock())
#else
#define MARK(n) ((void)0)
#endif
unsigned motor_foc_chain_probe_stage(void){return (unsigned)handover.stage;}
bool motor_foc_chain_probe_reset(unsigned mode)
{
 const motor_foc_shadow_config_t config={.pi={.kp_d=.0471239f,.kp_q=.0471239f,.ki_d=282.743f,.ki_q=282.743f,
 .core_hz=480000000,.period_cycles=24000,.jitter_cycles=200,.bus_max_age_cycles=24000,.current_limit_a=2,.voltage_limit_v=.4f,.bus_min_v=4,.bus_max_v=14},
 .pwm={6000,420,180,180,2400},.frame_max_age_cycles=24000};
 const motor_pwm_execution_config_t exec={6000,4,2790,3210,5820,180,60,200,24000,4,14,.02f};
 const motor_foc_handover_config_t gate={480000000,24000,200,24000,32,100,6,314.15927f,10,.4f,.02f};
 prepared=false;scenario=mode;previous_source=MOTOR_FOC_ANGLE_COMMAND;
 previous_correction=0;reference_d=.4f;reference_q=0;
 return mode<3 && motor_foc_shadow_init(&control,&config) && motor_foc_run_shadow_init_duration(&observer,1,10000) &&
  motor_pwm_execution_init(&execution,&exec) && motor_foc_handover_init(&handover,&gate);
}
void motor_foc_chain_probe_prepare(unsigned index)
{
 const unsigned period=index+1U;const uint32_t cycle=period*24000U;
 const float theta=fmodf(125.663706f*index*.00005f,6.28318530718f);
 float angle=theta+(scenario==1?-.1f:scenario==2?.2f:.1f);
 if(angle<0)angle+=6.28318530718f;
 if(angle>=6.28318530718f)angle-=6.28318530718f;
 frame=(motor_current_frame_t){.period_id=period,.cycle=cycle,.raw_u=32768,.raw_v=32768,.valid=true};
 command=(motor_foc_angle_t){period,cycle,angle,MOTOR_FOC_ANGLE_COMMAND,true};
 bus=(motor_current_pi_bus_t){11,cycle-12000U,true};
 const float alpha=-.2f*sinf(theta),beta=.2f*cosf(theta);
 const float phase[3]={alpha,-.5f*alpha+.866025404f*beta,-.5f*alpha-.866025404f*beta};
 applied=(motor_pwm_execution_input_t){.period=period,.cycle=cycle,.command_period=period,.bus_begin=cycle-12000U,.bus_end=cycle-1U,
  .counter=3300,.bus_v=11,.source=MOTOR_PWM_VOLTAGE_SYNTHETIC,.valid=true,.bus_valid=true,
  .submission_confirmed=true,.update_observed=true,.bridge_enabled=true,.bridge_continuous=true};
 for(unsigned i=0;i<3;i++)applied.compare[i]=(uint16_t)lroundf(1500+phase[i]*6000/11);
 // 三种固定积分夹具只用于计算路径覆盖，不模拟真实闭环电机。
 control.pi.integral_d=scenario?.39f:.2f;control.pi.integral_q=scenario?0:-.1f;
 control.pi.have_frame=true;control.pi.last_period=period-1U;control.pi.last_cycle=cycle-24000U;control.pi.last_source=previous_source;
 prepared=true;
}
bool motor_foc_chain_probe_step(void)
{
 if(!prepared)return false;
 prepared=false;MARK(0);
 motor_foc_observation_t measured,selected;motor_foc_rotation_t rotation;
 if(!motor_foc_observe(&frame,3300,NULL,&measured))return false;
 MARK(1);
 applied.current[0]=measured.phase_a;applied.current[1]=measured.phase_b;applied.current[2]=measured.phase_c;
 motor_pwm_voltage_output_t voltage;
 if(motor_pwm_execution_step_prepared(&execution,&applied,&voltage)==MOTOR_PWM_EXECUTION_REJECTED)return false;
 MARK(2);
 motor_foc_run_observer_output_t observation;
 if(!motor_foc_run_observe(&observer,&frame,&measured,&voltage,&observation))return false;
 MARK(3);
 motor_bemf_pll_output_t candidate=observation.pll;
 if(candidate.valid){
  motor_bemf_lag_output_t lag;
  if(!motor_bemf_lag_input_valid_inline(&candidate,50,480000000,24000) || !motor_bemf_lag_50hz_validated_inline(&candidate,&lag))return false;
  candidate.angle=lag.angle;
 }
 motor_foc_handover_output_t selection;
 if(!motor_foc_handover_step_prepared(&handover,&command,125.663706f,&candidate,&selection) || selection.stop_requested)return false;
 MARK(4);
 const float correction=motor_angle_difference(selection.angle.radians-command.radians);
 motor_foc_frame_vectors_t input={reference_d,reference_q,control.pi.integral_d,control.pi.integral_q},rotated;
 if(!motor_foc_frame_transfer(&input,motor_angle_difference(correction-previous_correction),2,.4f,&rotated))return false;
 previous_correction=correction;reference_d=rotated.reference_d;reference_q=rotated.reference_q;
 MARK(5);
 control.pi.integral_d=rotated.integral_d;control.pi.integral_q=rotated.integral_q;
 if(!motor_foc_observation_reframe(&measured,&selection.angle,&selected,&rotation))return false;
 float budget;if(!motor_pwm_voltage_budget(&control.config.pwm,bus.volts,&budget))return false;
 const float cap=fminf(.4f,budget*.99999f);motor_current_pi_output_t pi;
 const bool valid=selection.source_changed?
  motor_current_pi_shadow_handover(&control.pi,&selected,reference_d,reference_q,&bus,cap,&selection,&pi):
  motor_current_pi_shadow_step_prepared(&control.pi,&selected,reference_d,reference_q,&bus,cap,&pi);
 if(!valid)return false;
 MARK(6);
 motor_pwm_plan_t plan;
 if(!motor_pwm_plan_shadow_rotation(&control.config.pwm,&pi,&selection.angle,&bus,&rotation,&plan) || plan.limited)return false;
 MARK(7);
 previous_source=selection.angle.source;return plan.valid && plan.shadow_only;
}
