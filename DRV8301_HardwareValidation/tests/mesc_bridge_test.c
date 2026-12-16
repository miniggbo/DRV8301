#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "mesc_bridge.h"
static uint32_t ticks,clock_step=100;
static uint32_t clock_read(void){ticks+=clock_step;return ticks;}
static motor_current_frame_t frame(uint32_t n,float a,float b)
{
 const float scale=65535.f*.1f/(3.3f*1.0161f);int32_t u=lroundf(a*scale),v=lroundf((1.7320508075688772f*b-a)*.5f*scale);
 return (motor_current_frame_t){.period_id=n,.cycle=100000+n*24000U,.raw_u=32768+u,.raw_v=32768+v,.delta_u=u,.delta_v=v,.delta_w=-u-v,.valid=true};
}
static motor_pwm_execution_input_t record(const motor_current_frame_t *f,const motor_pwm_plan_t *p,bool on,bool continuous)
{
 motor_pwm_execution_input_t r={.period=f->period_id,.cycle=f->cycle,.command_period=p?p->target_period:0,
  .bus_begin=f->cycle-200,.bus_end=f->cycle-100,.counter=3300,.bus_v=12,.source=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL,
  .valid=true,.bus_valid=true,.submission_confirmed=p!=NULL,.update_observed=true,.bridge_enabled=on,.bridge_continuous=continuous};
 for(unsigned i=0;i<3;i++)r.compare[i]=p?p->duty[i]:0;return r;
}
static bool step(mesc_bridge_t *s,uint32_t n,bool on,bool continuous,float a,mesc_bridge_output_t *out)
{
 motor_current_frame_t f=frame(n,a,0);motor_pwm_execution_input_t r=record(&f,s->have_frame?&s->last_plan:NULL,on,continuous);
 motor_current_pi_bus_t bus={r.bus_v,r.bus_begin,true};return mesc_bridge_step(s,&f,3300,&r,&bus,f.cycle,clock_read,out);
}
static void setup(mesc_bridge_t *s)
{mesc_bridge_config_t c=mesc_bridge_default();clock_step=100;assert(mesc_bridge_init(s,&c));}
static void progression(void)
{
 mesc_bridge_t s;mesc_bridge_output_t out;setup(&s);
 for(unsigned n=0;n<3;n++){
  assert(step(&s,n,false,false,.05f,&out));assert(out.neutral_only && !out.first_on && !out.drive_authorized && out.shadow_only);
  assert(s.control.startup.frames==0 && !s.control.pi.have_frame && s.control.pi.integral_d==0 && !s.control.observer.input.primed);
  for(unsigned i=0;i<3;i++)assert(out.control.plan.duty[i]==1500);
 }
 assert(step(&s,3,true,false,.2f,&out));assert(out.first_on && !out.neutral_only && s.control.startup.frames==1);
 assert(s.control.observer.input.primed && s.control.execution.have_previous && !out.control.observer_valid);
 assert(fabsf(s.control.observer.motor.FOC.Ia_last-.2f)<.002f && s.control.reference_d==0);
 float integral=s.control.pi.integral_d;
 assert(step(&s,4,true,true,.2f,&out));assert(!out.first_on && s.control.startup.frames==2);
 assert(s.control.pi.integral_d!=0 && s.control.pi.integral_d!=integral && s.control.reference_d>0);
 assert(s.control.observer.input.last_period==4 && !s.fault);
 mesc_bridge_stop(&s,&out);assert(!s.fault && out.stage==MESC_BRIDGE_STOPPED && out.control.stop_requested && !out.control.plan.valid);
 assert(!step(&s,5,true,true,0,&out) && !s.fault);
}
static void admission_faults(void)
{
 for(unsigned problem=0;problem<16;problem++){
  mesc_bridge_t s;mesc_bridge_output_t out;setup(&s);assert(step(&s,0,false,false,0,&out));
  motor_current_frame_t f=frame(1,0,0);motor_pwm_execution_input_t r=record(&f,&s.last_plan,true,false);motor_current_pi_bus_t bus={12,r.bus_begin,true};uint32_t now=f.cycle,vdda=3300;
  if(problem==0)r.source=MOTOR_PWM_VOLTAGE_SYNTHETIC;if(problem==1)r.submission_confirmed=false;if(problem==2)r.update_observed=false;
  if(problem==3)r.compare[0]++;if(problem==4)r.bridge_continuous=true;if(problem==5)f.period_id++;
  if(problem==6)f.delta_u=4000,f.delta_w=-4000;if(problem==7)bus.volts=r.bus_v=14.1f;
  if(problem==8)clock_step=6000;if(problem==9)vdda=3299;if(problem==10)f.raw_u++;
  if(problem==11)now+=24000;if(problem==12)r.counter=5820;if(problem==13)r.command_period--;
  if(problem==14)r.cycle++;if(problem==15)s.last_plan.valid=false;
  assert(!mesc_bridge_step(&s,&f,vdda,&r,&bus,now,clock_read,&out));
  assert(s.fault && out.stage==MESC_BRIDGE_FAULT && out.control.stop_requested && !out.control.plan.valid && !out.drive_authorized);
  assert(s.control.pi.integral_d==0 && s.control.pi.integral_q==0);clock_step=100;
  assert(!step(&s,1,true,false,0,&out));mesc_bridge_stop(&s,&out);assert(s.fault && out.stage==MESC_BRIDGE_FAULT);
 }
 for(unsigned problem=0;problem<3;problem++){
  mesc_bridge_t s;mesc_bridge_output_t out;setup(&s);assert(step(&s,0,false,false,0,&out));assert(step(&s,1,true,false,0,&out));
  if(problem==2)s.last_plan.target_period++;
  assert(!step(&s,2,problem!=0,problem==2,0,&out));assert(s.fault);
 }
 mesc_bridge_t s;mesc_bridge_output_t out;setup(&s);assert(!step(&s,0,true,false,0,&out));
 setup(&s);motor_current_frame_t f=frame(0,1.7f,1.2f);motor_pwm_execution_input_t r=record(&f,NULL,false,false);motor_current_pi_bus_t bus={12,r.bus_begin,true};
 assert(!mesc_bridge_step(&s,&f,3300,&r,&bus,f.cycle,clock_read,&out));
 setup(&s);assert(step(&s,0,false,false,0,&out));assert(mesc_bridge_poll(&s,100000+71999,&out));
 assert(!mesc_bridge_poll(&s,100000+72000,&out) && s.fault);
}
static void profiles(void)
{
 mesc_bridge_t s;mesc_bridge_config_t c=mesc_bridge_default();mesc_bridge_output_t out;
 c.reference.ramp_frames=2;c.reference.hold_frames=2;c.control.startup.align_frames=4;
 assert(!mesc_bridge_init(&s,&c));assert(mesc_bridge_init_simulated(&s,&c));assert(s.simulated);
 c=mesc_bridge_default();c.control.reference_d=.1f;assert(!mesc_bridge_init(&s,&c));
 c=mesc_bridge_default();c.control.startup.current_limit=2;assert(!mesc_bridge_init(&s,&c));
 setup(&s);assert(step(&s,0,false,false,0,&out));s.reference.config.current_limit_a=.5f;assert(!step(&s,1,true,false,0,&out));
 setup(&s);mesc_control_abort(&s.control,&out.control);mesc_bridge_stop(&s,&out);assert(s.fault && out.stage==MESC_BRIDGE_FAULT);
 setup(&s);s.reference.fault=true;mesc_bridge_stop(&s,&out);assert(s.fault && out.stage==MESC_BRIDGE_FAULT);
 for(unsigned fault=0;fault<4;fault++){
  setup(&s);
  if(fault==0)s.control.startup.stage=MESC_STARTUP_FAULT;
  if(fault==1)s.control.observer.fault=true;
  if(fault==2)s.control.observer.input.fault=true;
  if(fault==3)s.control.pi.fault=MOTOR_CURRENT_PI_INPUT;
  mesc_bridge_stop(&s,&out);assert(s.fault && out.stage==MESC_BRIDGE_FAULT && s.control.fault);
  setup(&s);
  if(fault==0)s.control.startup.stage=MESC_STARTUP_FAULT;
  if(fault==1)s.control.observer.fault=true;
  if(fault==2)s.control.observer.input.fault=true;
  if(fault==3)s.control.pi.fault=MOTOR_CURRENT_PI_INPUT;
  mesc_control_stop(&s.control,&out.control);assert(s.control.fault && out.control.stage==MESC_STARTUP_FAULT);
 }
}
int main(void){
 mesc_bridge_t bridge;setup(&bridge);
 assert(fabsf(bridge.control.observer.motor.m.R-EXPECTED_RESISTANCE)<1e-7f);
 assert(bridge.reference.config.alignment_a==EXPECTED_REFERENCE);
 assert(bridge.control.startup.config.current_limit==EXPECTED_REFERENCE);
 assert(bridge.control.pi.config.current_limit_a==2.f && bridge.control.pi.config.voltage_limit_v==.4f);
 progression();admission_faults();profiles();puts("实桥OFF→确认中性→首次ON预热→连续区间及锁存保护通过");return 0;}
