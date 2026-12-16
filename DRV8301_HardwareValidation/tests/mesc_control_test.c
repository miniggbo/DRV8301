#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "mesc_control.h"
static const float tau=6.283185307179586f,dt=.00005f;
static uint32_t clock_value,clock_step=100;
static uint32_t clock_read(void){clock_value+=clock_step;return clock_value;}
static mesc_control_config_t config(int sign)
{
 return (mesc_control_config_t){
  .observer={.resistance_ohm=.2421f,.inductance_h=.0000075f,.flux_wb=.001f,.minimum_flux_ratio=.2f,.minimum_emf_v=.02f,.emf_tau_s=.001f,.minimum_hz=5,.maximum_hz=100,.qualify_frames=32},
  .startup={.align_frames=4,.maximum_frames=20000,.confirm_frames=16,.blend_frames=64,.target_hz=sign*30,.acceleration_hz_s=10000,.minimum_hz=5,.maximum_hz=100,.maximum_speed_error_hz=3,.maximum_phase_error=.4f,.maximum_correction_step=.01f,.current_limit=2,.voltage_limit=.4f},
  .pi={.kp_d=.0471239f,.kp_q=.0471239f,.ki_d=282.743f,.ki_q=282.743f,.core_hz=480000000,.period_cycles=24000,.jitter_cycles=200,.bus_max_age_cycles=24000,.current_limit_a=2,.voltage_limit_v=.4f,.bus_min_v=4,.bus_max_v=14},
  .pwm={6000,420,180,180,2400},.reference_d=.4f};
}
static motor_current_frame_t frame(uint32_t n,float a,float b)
{
 const float scale=65535.f*.1f/(3.3f*1.0161f);
 const int32_t u=lroundf(a*scale),v=lroundf((sqrtf(3.f)*b-a)*.5f*scale);
 return (motor_current_frame_t){.period_id=n,.cycle=n*24000U,.raw_u=32768+u,.raw_v=32768+v,.delta_u=u,.delta_v=v,.delta_w=-u-v,.valid=true};
}
static motor_pwm_voltage_output_t voltage(uint32_t n,float a,float b)
{return (motor_pwm_voltage_output_t){.from_period=n-1,.to_period=n,.begin_cycle=(n-1)*24000U,.end_cycle=n*24000U,.duration_cycles=24000,.alpha=a,.beta=b,.source=MOTOR_PWM_VOLTAGE_SYNTHETIC,.valid=true};}
static float theta(uint32_t n,int sign)
{float t=n<4?0:(n-3)*dt;return sign*tau*(t<=.003f?5000*t*t:.045f+30*(t-.003f));}
static void trajectory(void)
{
 for(int sign=-1;sign<=1;sign+=2){
  mesc_control_t s;mesc_control_output_t out;mesc_control_config_t c=config(sign);
  assert(mesc_control_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC));
  float last_fa=.001f,last_fb=0,last_a=.2f,last_b=0;unsigned tracks=0,changed=0,saturated=0;
  for(uint32_t n=0;n<8000;n++){
   float angle=theta(n,sign),fa=.001f*cosf(angle),fb=.001f*sinf(angle);
   motor_current_frame_t f=frame(n,.2f*cosf(angle),.2f*sinf(angle));motor_current_milliamps_t ma;
   assert(motor_current_frame_to_milliamps(&f,3300,&ma));
   float a=ma.u_ma*.001f,b=(ma.u_ma+2.f*ma.v_ma)*.001f/sqrtf(3.f);
   motor_pwm_voltage_output_t v=voltage(n,c.observer.resistance_ohm*a+c.observer.inductance_h*(a-last_a)/dt+(fa-last_fa)/dt,
    c.observer.resistance_ohm*b+c.observer.inductance_h*(b-last_b)/dt+(fb-last_fb)/dt);
   motor_current_pi_bus_t bus={12,f.cycle,true};
   assert(mesc_control_step(&s,&f,3300,n?&v:NULL,&bus,f.cycle,clock_read,&out));
   assert(out.valid && out.shadow_only && !out.drive_authorized && out.plan.valid && out.plan.shadow_only);
   assert(out.plan.source_period==n && out.plan.target_period==n+1 && out.plan.sample.trigger==2790 && out.plan.sample.ready==3210 && out.plan.sample.close==5820);
   for(unsigned j=0;j<3;j++)assert(out.plan.duty[j]>=180 && out.plan.duty[j]+180<=2790);
   assert(hypotf(out.plan.applied_vd,out.plan.applied_vq)<=.40001f);
   changed+=out.source_changed;saturated+=out.saturated;
   if(out.stage==MESC_STARTUP_TRACK){tracks++;assert(out.angle.source==MOTOR_FOC_ANGLE_ESTIMATE);s.startup.command.FOC.FOCAngle=12345;s.startup.speed_hz=NAN;s.startup.step_fraction=NAN;}
   last_a=a;last_b=b;last_fa=fa;last_fb=fb;
  }
  assert(changed==1 && tracks>7000 && saturated>1000);
  printf("完整影子链 方向=%d TRACK=%u 饱和=%u 来源切换=%u\n",sign,tracks,saturated,changed);
 }
}
static void faults(void)
{
 mesc_control_t s;mesc_control_output_t out;mesc_control_config_t c=config(1);
 c.pi.kp_q*=2;assert(!mesc_control_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC));
 c=config(1);c.reference_d=1.2f;c.reference_q=1.6f;assert(!mesc_control_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC));
 c=config(1);c.pi.voltage_limit_v=.7f;assert(!mesc_control_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC));
 for(unsigned problem=0;problem<7;problem++){
  c=config(1);assert(mesc_control_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC));
  motor_current_frame_t f=frame(0,0,0);motor_current_pi_bus_t bus={12,0,true};clock_step=100;
  if(problem==0)clock_step=6000;
  if(problem==1)bus.volts=14.1f;if(problem==2)bus.valid=false;
  if(problem==3)f.delta_u=4000,f.delta_v=0,f.delta_w=-4000;
  if(problem==4)s.pwm.margin_ticks=1;
  if(problem==5)bus.volts=NAN;
  if(problem==6)f.cycle=24001;
  assert(!mesc_control_step(&s,&f,3300,NULL,&bus,0,clock_read,&out));
  assert(out.stop_requested && !out.valid && !out.plan.valid && !out.drive_authorized);
  clock_step=100;f=frame(0,0,0);bus=(motor_current_pi_bus_t){12,0,true};
  assert(!mesc_control_step(&s,&f,3300,NULL,&bus,0,clock_read,&out));
 }
 c=config(1);c.startup.maximum_frames=128;assert(mesc_control_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC));
 for(uint32_t n=0;n<=128;n++){
  motor_current_frame_t f=frame(n,0,0);motor_pwm_voltage_output_t v=voltage(n,0,0);motor_current_pi_bus_t bus={12,f.cycle,true};
  bool ok=mesc_control_step(&s,&f,3300,n?&v:NULL,&bus,f.cycle,clock_read,&out);
  if(n<128)assert(ok);else assert(!ok && !s.fault && out.stop_requested && out.stage==MESC_STARTUP_STOPPED);
 }
}
static void averaged_rl(void)
{
 mesc_control_t s;mesc_control_output_t out;mesc_control_config_t c=config(1);c.startup.align_frames=1000;
 assert(mesc_control_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC));
 float a=0,b=0,va=0,vb=0;const float decay=expf(-c.observer.resistance_ohm*dt/c.observer.inductance_h);
 for(uint32_t n=0;n<600;n++){
  if(n){a=a*decay+va/c.observer.resistance_ohm*(1-decay);b=b*decay+vb/c.observer.resistance_ohm*(1-decay);}
  motor_current_frame_t f=frame(n,a,b);motor_pwm_voltage_output_t v=voltage(n,va,vb);motor_current_pi_bus_t bus={12,f.cycle,true};
  assert(mesc_control_step(&s,&f,3300,n?&v:NULL,&bus,f.cycle,clock_read,&out));
  float pole[3];for(unsigned i=0;i<3;i++)pole[i]=12.f*out.plan.duty[i]/6000.f;
  va=(2*pole[0]-pole[1]-pole[2])/3.f;vb=(pole[1]-pole[2])/sqrtf(3.f);
 }
 assert(fabsf(a-.4f)<.02f && fabsf(b)<.02f);printf("平均电压RL静止电流闭环 Id=%.6f A\n",a);
}
static motor_pwm_execution_input_t record(uint32_t n,const uint16_t duty[3])
{
 motor_pwm_execution_input_t r={.period=n,.cycle=n*24000U,.command_period=n,.bus_begin=n*24000U-200,.bus_end=n*24000U-100,
  .counter=3300,.bus_v=12,.current={NAN,NAN,NAN},.source=MOTOR_PWM_VOLTAGE_SYNTHETIC,.valid=true,.bus_valid=true,
  .submission_confirmed=true,.update_observed=true,.bridge_enabled=true,.bridge_continuous=true};
 for(unsigned i=0;i<3;i++)r.compare[i]=duty[i];return r;
}
static void execution(void)
{
 mesc_control_t s;mesc_control_output_t out;mesc_control_config_t c=config(1);c.startup.align_frames=1000;
 assert(mesc_control_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC));uint16_t applied[3]={1500,1500,1500};
 for(uint32_t n=0;n<100;n++){
  motor_current_frame_t f=frame(n,0,0);motor_pwm_execution_input_t r=record(n,applied);
  motor_current_pi_bus_t bus={12,r.bus_begin,true};
  assert(mesc_control_step_execution(&s,&f,3300,&r,&bus,f.cycle,clock_read,&out));
  if(n){float a=12.f*(2.f*applied[0]-applied[1]-applied[2])/18000.f;
   float b=12.f*((int)applied[1]-applied[2])/(6000.f*sqrtf(3.f));
   assert(fabsf(s.observer.motor.FOC.Vab.a-a)<1e-6f && fabsf(s.observer.motor.FOC.Vab.b-b)<1e-6f);
  }
  for(unsigned i=0;i<3;i++)applied[i]=out.plan.duty[i];
 }
 for(unsigned problem=0;problem<6;problem++){
  assert(mesc_control_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC));motor_current_frame_t f=frame(0,0,0);
  motor_pwm_execution_input_t r=record(0,applied);motor_current_pi_bus_t bus={12,r.bus_begin,true};
  assert(mesc_control_step_execution(&s,&f,3300,&r,&bus,0,clock_read,&out));f=frame(1,0,0);r=record(1,out.plan.duty);bus=(motor_current_pi_bus_t){12,r.bus_begin,true};
  if(problem==0)r.submission_confirmed=false;if(problem==1)r.command_period=0;
  if(problem==2)r.source=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL;if(problem==3)r.counter=5820;
  if(problem==4)r.cycle++;if(problem==5)bus.volts=11;
  assert(!mesc_control_step_execution(&s,&f,3300,&r,&bus,f.cycle,clock_read,&out));assert(out.stop_requested && !out.plan.valid);
 }
 puts("PWM执行记录→同帧观测→电流PI→下一周期计划通过");
}
int main(void){trajectory();faults();averaged_rl();execution();return 0;}
