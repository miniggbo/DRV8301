#include "motor_foc_transfer_probe.h"
#include "motor_foc_frame_transfer.h"
#include "motor_current_pi.h"
#include <math.h>
static motor_current_pi_t controller;
static motor_foc_observation_t observation;
static motor_current_pi_bus_t bus;
static motor_foc_handover_output_t event;
static motor_foc_frame_vectors_t vectors;
static float delta;
static bool prepared;
void motor_foc_transfer_probe_prepare(unsigned mode,unsigned index)
{
 const motor_current_pi_config_t cfg={.kp_d=.0471239f,.kp_q=.0471239f,.ki_d=282.743f,.ki_q=282.743f,
  .core_hz=480000000,.period_cycles=24000,.jitter_cycles=200,.bus_max_age_cycles=24000,
  .current_limit_a=2,.voltage_limit_v=.4f,.bus_min_v=4,.bus_max_v=14};
 prepared=mode<3 && motor_current_pi_init(&controller,&cfg);
 controller.have_frame=true;controller.last_period=index;controller.last_cycle=index*24000U;
 controller.last_source=MOTOR_FOC_ANGLE_COMMAND;
 controller.integral_d=mode?.39f:.2f;controller.integral_q=mode?0:-.1f;
 delta=index&1U?-.02f:.02f;
 const float current=mode==1?.2f:mode==2?.5f:.35f,q=mode?0:.03f,c=cosf(delta),s=sinf(delta);
 observation=(motor_foc_observation_t){.period_id=index+1U,.cycle=(index+1U)*24000U,
  .d=current*c+q*s,.q=q*c-current*s,.current_valid=true,.dq_valid=true,.angle_source=MOTOR_FOC_ANGLE_ESTIMATE};
 bus=(motor_current_pi_bus_t){11,observation.cycle-12000U,true};
 event=(motor_foc_handover_output_t){.angle={observation.period_id,observation.cycle,delta<0?delta+6.28318530718f:delta,MOTOR_FOC_ANGLE_ESTIMATE,true},
  .stage=MOTOR_FOC_HANDOVER_ESTIMATE,.valid=true,.source_changed=true,.shadow_only=true};
 vectors=(motor_foc_frame_vectors_t){.4f,0,controller.integral_d,controller.integral_q};
}
bool motor_foc_transfer_probe_step(void)
{
 motor_foc_frame_vectors_t rotated;motor_current_pi_output_t output;
 if(!prepared || !motor_foc_frame_transfer(&vectors,delta,2,.4f,&rotated))return false;
 controller.integral_d=rotated.integral_d;controller.integral_q=rotated.integral_q;
 return motor_current_pi_shadow_handover(&controller,&observation,rotated.reference_d,rotated.reference_q,&bus,.4f,&event,&output) && output.valid;
}
