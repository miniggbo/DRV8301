#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "mesc_input.h"
#include "MESCfluxobs.h"
#include "motor_pwm_execution.h"
static motor_current_frame_t frame(uint32_t period,uint32_t cycle,int32_t u,int32_t v)
{return (motor_current_frame_t){.period_id=period,.cycle=cycle,.delta_u=u,.delta_v=v,.delta_w=-u-v,.valid=true};}
static motor_pwm_voltage_output_t voltage(uint32_t period,uint32_t cycle)
{return (motor_pwm_voltage_output_t){.from_period=period-1U,.to_period=period,.begin_cycle=cycle-24000U,.end_cycle=cycle,.duration_cycles=24000U,.alpha=.1f,.beta=.2f,.source=MOTOR_PWM_VOLTAGE_SYNTHETIC,.valid=true};}
typedef struct {motor_pwm_voltage_output_t voltage;unsigned calls;bool warmup,reject;} provider_context_t;
static bool provide(void *pointer,const motor_current_milliamps_t *current,const motor_pwm_voltage_output_t **out)
{
 provider_context_t *context=pointer;context->calls++;assert(current->valid && current->u_ma>0);
 *out=context->warmup?NULL:&context->voltage;return !context->reject;
}
static void provider(void)
{
 mesc_input_t s;MESC_motor_typedef motor={0};provider_context_t context={.warmup=true};
 assert(mesc_input_init(&s,MOTOR_PWM_VOLTAGE_SYNTHETIC));motor_current_frame_t f=frame(0,0,100,-50);
 assert(mesc_input_prepare_model(&s,&f,3300,provide,&context,&motor)==MESC_INPUT_WARMUP);
 context.warmup=false;context.voltage=voltage(1,24000);f=frame(1,24000,100,-50);
 assert(mesc_input_prepare_model(&s,&f,3300,provide,&context,&motor)==MESC_INPUT_READY);assert(context.calls==2);
 context.reject=true;context.voltage=voltage(2,48000);f=frame(2,48000,100,-50);
 assert(mesc_input_prepare_model(&s,&f,3300,provide,&context,&motor)==MESC_INPUT_REJECTED);
 context.reject=false;assert(mesc_input_prepare_model(&s,&f,3300,provide,&context,&motor)==MESC_INPUT_REJECTED);assert(context.calls==3);
 assert(mesc_input_init(&s,MOTOR_PWM_VOLTAGE_SYNTHETIC));f=frame(0,0,4000,-2000);
 assert(mesc_input_prepare_model(&s,&f,3300,provide,&context,&motor)==MESC_INPUT_REJECTED);assert(context.calls==3);
}
static void boundaries(void)
{
 mesc_input_t state;MESC_motor_typedef motor={0};
 assert(!mesc_input_init(&state,MOTOR_PWM_VOLTAGE_UNAVAILABLE));
 for(unsigned problem=0;problem<12;problem++){
  assert(mesc_input_init(&state,MOTOR_PWM_VOLTAGE_SYNTHETIC));
  motor_current_frame_t first=frame(UINT32_MAX,UINT32_MAX-12000U,100,-40);
  motor.FOC.flux_a=.0002f;motor.FOC.flux_b=-.0003f;motor.FOC.FOCAngle=12345;
  assert(mesc_input_prepare(&state,&first,3300,NULL,&motor)==MESC_INPUT_WARMUP);
  motor_current_milliamps_t initial;assert(motor_current_frame_to_milliamps(&first,3300,&initial));
  assert(fabsf(motor.FOC.Ia_last-initial.u_ma*.001f)<1e-7f);
  assert(fabsf(motor.FOC.Ib_last-(initial.u_ma+2.f*initial.v_ma)*.001f/sqrtf(3.f))<1e-7f);
  assert(motor.FOC.Iab.a==motor.FOC.Ia_last && motor.FOC.Iab.b==motor.FOC.Ib_last);
  assert(motor.FOC.pwm_period==0 && motor.FOC.Vab.a==0 && motor.FOC.Vab.b==0);
  assert(motor.FOC.flux_a==.0002f && motor.FOC.flux_b==-.0003f && motor.FOC.FOCAngle==12345);
  motor_current_frame_t next=frame(0U,first.cycle+24000U,200,-80);
  motor_pwm_voltage_output_t v=voltage(next.period_id,next.cycle);
  switch(problem){
   case 1:next.period_id++;break;
   case 2:next.cycle++;break;
   case 3:v.source=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL;break;
   case 4:v.alpha=NAN;break;
   case 5:v.valid=false;break;
   case 6:next.delta_u=3501;next.delta_v=0;next.delta_w=-3501;break;
   case 7:next.delta_u=2000;next.delta_v=2000;next.delta_w=-4000;break;
   case 8:next.delta_w++;break;
   case 9:v.duration_cycles++;break;
   case 10:v.measured=true;break;
   case 11:v.begin_cycle++;break;
  }
  MESC_motor_typedef saved=motor;
  mesc_input_result_t result=mesc_input_prepare(&state,&next,3300,&v,&motor);
  if(problem){
   assert(result==MESC_INPUT_REJECTED);assert(memcmp(&saved,&motor,sizeof motor)==0);
   next=frame(0U,first.cycle+24000U,200,-80);v=voltage(0U,next.cycle);
   assert(mesc_input_prepare(&state,&next,3300,&v,&motor)==MESC_INPUT_REJECTED);
  }else{
   motor_current_milliamps_t ma;assert(motor_current_frame_to_milliamps(&next,3300,&ma));
   assert(result==MESC_INPUT_READY);assert(fabsf(motor.FOC.Iab.a-ma.u_ma*.001f)<1e-7f);
   assert(fabsf(motor.FOC.Iab.b-(ma.u_ma+2.f*ma.v_ma)*.001f/sqrtf(3.f))<1e-7f);
   assert(fabsf(motor.FOC.pwm_period-.00005f)<1e-10f);
   assert(motor.FOC.Vab.a==.1f && motor.FOC.Vab.b==.2f);
  }
 }
 assert(mesc_input_init(&state,MOTOR_PWM_VOLTAGE_SYNTHETIC));
 motor_current_frame_t f=frame(1,1000,0,0);
 assert(mesc_input_prepare(&state,&f,2600,NULL,&motor)==MESC_INPUT_REJECTED);
 assert(mesc_input_init(&state,MOTOR_PWM_VOLTAGE_SYNTHETIC));
 assert(mesc_input_prepare(&state,&f,3300,NULL,&motor)==MESC_INPUT_WARMUP);
 f=frame(2,25000,0,0);assert(mesc_input_prepare(&state,&f,3300,NULL,&motor)==MESC_INPUT_REJECTED);
}
static motor_current_frame_t synthetic(uint32_t i,float theta)
{
 const float gain=3300.f*1.0161f/(65535.f*.1f);
 const int32_t u=lroundf(-.4f*sinf(theta)*1000.f/gain);
 const int32_t v=lroundf((.4f*cosf(theta)*sqrtf(3.f)+.4f*sinf(theta))*.5f*1000.f/gain);
 return frame(i,24000U*i,u,v);
}
static void upstream(void)
{
 const float pi=3.14159265358979323846f,dt=.00005f,flux=.001f;
 for(int direction=-1;direction<=1;direction+=2){
  MESC_motor_typedef motor={0};mesc_input_t state;
  motor.options.observer_type=MXLEMMING;motor.m.R=.2421f;motor.m.L_D=.0000075f;motor.m.L_Q=.0000075f;motor.FOC.flux_observed=flux;
  assert(mesc_input_init(&state,MOTOR_PWM_VOLTAGE_SYNTHETIC));
  motor_current_frame_t f=synthetic(0,0);
  assert(mesc_input_prepare(&state,&f,3300,NULL,&motor)==MESC_INPUT_WARMUP);
  float last_a=motor.FOC.Iab.a,last_b=motor.FOC.Iab.b,last_fa=flux,last_fb=0,max_error=0;
  for(uint32_t i=1;i<=16000;i++){
   float theta=direction*2*pi*30*dt*i;f=synthetic(i,theta);
   motor_current_milliamps_t ma;assert(motor_current_frame_to_milliamps(&f,3300,&ma));
   float a=ma.u_ma*.001f,b=(ma.u_ma+2.f*ma.v_ma)*.001f/sqrtf(3.f);
   motor_pwm_voltage_output_t v=voltage(i,f.cycle);
   v.alpha=motor.m.R*a+motor.m.L_D*(a-last_a)/dt+(flux*cosf(theta)-last_fa)/dt;
   v.beta=motor.m.R*b+motor.m.L_D*(b-last_b)/dt+(flux*sinf(theta)-last_fb)/dt;
   assert(mesc_input_prepare(&state,&f,3300,&v,&motor)==MESC_INPUT_READY);
   MESCfluxobs_run(&motor);
   float error=fabsf(remainderf(motor.FOC.FOCAngle*(2*pi/65536.f)-theta,2*pi));
   assert(isfinite(motor.FOC.flux_a) && isfinite(motor.FOC.flux_b));
   if(i>12000 && error>max_error)max_error=error;
   last_a=a;last_b=b;last_fa=flux*cosf(theta);last_fb=flux*sinf(theta);
  }
  assert(max_error<.03f);printf("适配层→原版MESC 合成方向=%d 最大角误差=%.9g rad\n",direction,max_error);
 }
}
static void execution_model(void)
{
 for(int mode=0;mode<2;mode++){
  const motor_pwm_voltage_source_t source=mode?MOTOR_PWM_VOLTAGE_EXECUTION_MODEL:MOTOR_PWM_VOLTAGE_SYNTHETIC;
  mesc_input_t adapter;MESC_motor_typedef motor={0};motor_pwm_execution_t model;
  motor_pwm_execution_config_t config={.period_ticks=6000,.cycles_per_tick=4,.trigger=2790,.ready=3210,.close=5820,
   .margin_ticks=120,.deadtime_ticks=40,.jitter_cycles=200,.bus_max_age_cycles=24000,
   .minimum_bus_v=4,.maximum_bus_v=14,.current_sign_threshold=.05f};
  assert(mesc_input_init(&adapter,source));assert(motor_pwm_execution_init(&model,&config));
  motor_pwm_execution_input_t in={.period=10,.cycle=1000,.command_period=10,.counter=3300,.compare={1500,1400,1300},
   .bus_begin=900,.bus_end=950,.bus_v=12,.source=source,.valid=true,.bus_valid=true,.submission_confirmed=true,
   .update_observed=true,.bridge_enabled=true,.bridge_continuous=true};
  motor_pwm_voltage_output_t out;motor_current_frame_t f=frame(in.period,in.cycle,0,0);
  assert(motor_pwm_execution_step(&model,&in,&out)==MOTOR_PWM_EXECUTION_WARMUP);
  assert(mesc_input_prepare(&adapter,&f,3300,NULL,&motor)==MESC_INPUT_WARMUP);
  in.period++;in.command_period++;in.cycle+=24000;in.bus_begin+=24000;in.bus_end+=24000;f=frame(in.period,in.cycle,0,0);
  assert(motor_pwm_execution_step(&model,&in,&out)==MOTOR_PWM_EXECUTION_READY);
  assert(mesc_input_prepare(&adapter,&f,3300,&out,&motor)==MESC_INPUT_READY);
  assert(fabsf(motor.FOC.Vab.a-.2f)<1e-6f);assert(fabsf(motor.FOC.Vab.b-.11547005f)<1e-6f);
 }
 for(int jitter=-201;jitter<=201;jitter++){
  mesc_input_t adapter;MESC_motor_typedef motor={0};assert(mesc_input_init(&adapter,MOTOR_PWM_VOLTAGE_SYNTHETIC));
  motor_current_frame_t f=frame(1,1000,0,0);assert(mesc_input_prepare(&adapter,&f,3300,NULL,&motor)==MESC_INPUT_WARMUP);
  f=frame(2,25000+jitter,0,0);motor_pwm_voltage_output_t v=voltage(2,f.cycle);v.begin_cycle=1000;v.duration_cycles=24000+jitter;
  const mesc_input_result_t expected=(jitter>=-200 && jitter<=200)?MESC_INPUT_READY:MESC_INPUT_REJECTED;
  assert(mesc_input_prepare(&adapter,&f,3300,&v,&motor)==expected);
  if(expected==MESC_INPUT_READY)assert(fabsf(motor.FOC.pwm_period-(24000.f+jitter)/480000000.f)<1e-10f);
 }
}
int main(void){provider();boundaries();execution_model();upstream();return 0;}
