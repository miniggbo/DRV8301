#include "motor_float_finite.h"
#include "mesc_input.h"
#include "motor_timing.h"
#include "mesc_current_reuse.h"
#include <math.h>
static bool source_valid(motor_pwm_voltage_source_t source)
{return source==MOTOR_PWM_VOLTAGE_SYNTHETIC || source==MOTOR_PWM_VOLTAGE_EXECUTION_MODEL;}
bool mesc_input_init(mesc_input_t *state,motor_pwm_voltage_source_t source)
{
 if(!state)return false;
 *state=(mesc_input_t){0};
 if(!source_valid(source))return false;
 state->source=source;state->initialized=true;return true;
}
static mesc_input_result_t reject(mesc_input_t *state)
{if(state)state->fault=true;return MESC_INPUT_REJECTED;}
static mesc_input_result_t prepare(mesc_input_t *state,const motor_current_frame_t *frame,
 uint32_t vdda_mv,const motor_pwm_voltage_output_t *voltage,mesc_voltage_provider_t provider,mesc_current_reuse_t reuse,void *context,MESC_motor_typedef *motor)
{
 if(!state || !state->initialized || state->fault || !source_valid(state->source) || !frame || !motor)
  return reject(state);
 const int32_t raw[3]={frame->delta_u,frame->delta_v,frame->delta_w};
 if(!frame->valid || vdda_mv<2700 || vdda_mv>3600 || (int64_t)frame->delta_w!=-(int64_t)frame->delta_u-frame->delta_v)return reject(state);
 for(unsigned i=0;i<3;i++)if(raw[i]<-3500 || raw[i]>3500)return reject(state);
 motor_current_milliamps_t current;
 if(!(reuse?reuse(context,frame,vdda_mv,&current):motor_current_frame_to_milliamps(frame,vdda_mv,&current)) || !current.valid)return reject(state);
 const int32_t ma[3]={current.u_ma,current.v_ma,current.w_ma};
 if((int64_t)ma[2]!=-(int64_t)ma[0]-ma[1])return reject(state);
 for(unsigned i=0;i<3;i++)
  if(ma[i]<-2000 || ma[i]>2000)return reject(state);
 if(provider && !provider(context,&current,&voltage))return reject(state);
 const float alpha=current.u_ma*.001f,beta=(current.u_ma+2.f*current.v_ma)*.0005773502691896258f;
 if(!state->primed){
  if(voltage)return reject(state);
  motor->FOC.Iab.a=alpha;motor->FOC.Iab.b=beta;
  motor->FOC.Ia_last=alpha;motor->FOC.Ib_last=beta;
  motor->FOC.Vab.a=0;motor->FOC.Vab.b=0;motor->FOC.pwm_period=0;
  state->last_period=frame->period_id;state->last_cycle=frame->cycle;state->primed=true;
  return MESC_INPUT_WARMUP;
 }
 const uint32_t elapsed=frame->cycle-state->last_cycle;
 if(frame->period_id-state->last_period!=1U || elapsed<MOTOR_FOC_PERIOD_CYCLES-MOTOR_FOC_JITTER_CYCLES ||
    elapsed>MOTOR_FOC_PERIOD_CYCLES+MOTOR_FOC_JITTER_CYCLES || !voltage || !voltage->valid ||
    voltage->source!=state->source || voltage->measured || voltage->hardware_qualified ||
    voltage->from_period!=state->last_period || voltage->to_period!=frame->period_id ||
    voltage->begin_cycle!=state->last_cycle || voltage->end_cycle!=frame->cycle ||
    voltage->duration_cycles!=elapsed || !motor_float_finite(voltage->alpha) || !motor_float_finite(voltage->beta))return reject(state);
 motor->FOC.Iab.a=alpha;motor->FOC.Iab.b=beta;
 motor->FOC.Vab.a=voltage->alpha;motor->FOC.Vab.b=voltage->beta;
 motor->FOC.pwm_period=(float)elapsed/(float)MOTOR_CORE_CLOCK_HZ;
 state->last_period=frame->period_id;state->last_cycle=frame->cycle;
 return MESC_INPUT_READY;
}
mesc_input_result_t mesc_input_prepare(mesc_input_t *s,const motor_current_frame_t *f,
 uint32_t vdda,const motor_pwm_voltage_output_t *v,MESC_motor_typedef *m)
{return prepare(s,f,vdda,v,NULL,NULL,NULL,m);}
mesc_input_result_t mesc_input_prepare_model(mesc_input_t *s,const motor_current_frame_t *f,
 uint32_t vdda,mesc_voltage_provider_t provider,void *context,MESC_motor_typedef *m)
{return provider?prepare(s,f,vdda,NULL,provider,NULL,context,m):reject(s);}
mesc_input_result_t mesc_input_prepare_reused(mesc_input_t *s,const motor_current_frame_t *f,uint32_t vdda,
 mesc_current_reuse_t current,mesc_voltage_provider_t voltage,void *context,MESC_motor_typedef *m)
{return current && voltage?prepare(s,f,vdda,NULL,voltage,current,context,m):reject(s);}
