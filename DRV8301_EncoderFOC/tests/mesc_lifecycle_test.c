#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <float.h>
#include "mesc_observer.h"
#include "mesc_startup.h"
static const float tau=6.283185307179586f,dt=.00005f;
static mesc_observer_config_t config(void)
{return (mesc_observer_config_t){.resistance_ohm=.2421f,.inductance_h=.0000075f,.flux_wb=.001f,
 .minimum_flux_ratio=.2f,.minimum_emf_v=.02f,.emf_tau_s=.001f,.minimum_hz=5,.maximum_hz=100,.qualify_frames=32};}
static motor_current_frame_t frame(uint32_t n)
{return (motor_current_frame_t){.period_id=n,.cycle=n*24000U,.valid=true};}
static motor_current_frame_t phase_frame(uint32_t n,float theta)
{
 motor_current_frame_t f=frame(n);const float scale=65535.f*.1f/(3.3f*1.0161f);
 f.delta_u=lroundf(-.4f*sinf(theta)*scale);
 f.delta_v=lroundf(.2f*(sqrtf(3.f)*cosf(theta)+sinf(theta))*scale);f.delta_w=-f.delta_u-f.delta_v;return f;
}
static motor_pwm_voltage_output_t voltage(uint32_t n,float a,float b)
{return (motor_pwm_voltage_output_t){.from_period=n-1U,.to_period=n,.begin_cycle=(n-1U)*24000U,.end_cycle=n*24000U,
 .duration_cycles=24000,.alpha=a,.beta=b,.source=MOTOR_PWM_VOLTAGE_SYNTHETIC,.valid=true};}
static void low_signal(void)
{
 mesc_observer_t s;mesc_observer_output_t out;mesc_observer_config_t c=config();
 c.flux_wb=0;assert(!mesc_observer_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC,0));
 c=config();c.minimum_emf_v=FLT_MIN;assert(!mesc_observer_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC,0));
 c=config();assert(mesc_observer_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC,0));
 motor_current_frame_t missing=frame(0);assert(!mesc_observer_step_model(&s,&missing,3300,NULL,NULL,&out));assert(out.stop_requested);
 assert(mesc_observer_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC,0));
 motor_current_frame_t f=frame(0);assert(mesc_observer_step(&s,&f,3300,NULL,&out));assert(!out.valid);
 for(uint32_t i=1;i<2000;i++){
  f=frame(i);motor_pwm_voltage_output_t v=voltage(i,0,0);
  assert(mesc_observer_step(&s,&f,3300,&v,&out));assert(!out.valid && !out.stop_requested);
 }
 assert(isfinite(s.motor.FOC.flux_a) && isfinite(s.motor.FOC.flux_b));
 assert(mesc_observer_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC,0));
 f=frame(0);assert(mesc_observer_step(&s,&f,3300,NULL,&out));
 s.motor.FOC.flux_a=s.motor.FOC.flux_b=0;
 f=frame(1);motor_pwm_voltage_output_t v=voltage(1,0,0);
 assert(mesc_observer_step(&s,&f,3300,&v,&out));assert(!out.valid && isfinite(out.angle));
 v=voltage(2,NAN,0);f=frame(2);assert(!mesc_observer_step(&s,&f,3300,&v,&out));assert(out.stop_requested);
 v=voltage(2,0,0);assert(!mesc_observer_step(&s,&f,3300,&v,&out));
}
static void rotating(void)
{
 for(int trial=0;trial<4;trial++){
  const int sign=(trial%2)?1:-1;const float hz=trial<2?30:650;
  mesc_observer_t s;mesc_observer_output_t out;mesc_observer_config_t c=config();
  assert(mesc_observer_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC,0));
  motor_current_frame_t f=phase_frame(0,0);f.period_id+=UINT32_MAX-99U;f.cycle+=UINT32_MAX-1000000U;
  assert(mesc_observer_step(&s,&f,3300,NULL,&out));
  if(trial==1)s.position=UINT32_MAX-100U;
  float last_a=c.flux_wb,last_b=0,max_error=0,last_ia=s.motor.FOC.Iab.a,last_ib=s.motor.FOC.Iab.b;
  unsigned valid=0;bool boundary=false;
  for(uint32_t i=1;i<=8000;i++){
   float theta=sign*tau*hz*dt*i,a=c.flux_wb*cosf(theta),b=c.flux_wb*sinf(theta);
   f=phase_frame(i,theta);f.period_id+=UINT32_MAX-99U;f.cycle+=UINT32_MAX-1000000U;
   motor_current_milliamps_t ma;assert(motor_current_frame_to_milliamps(&f,3300,&ma));
   const float ia=ma.u_ma*.001f,ib=(ma.u_ma+2.f*ma.v_ma)*.001f/sqrtf(3.f);
   motor_pwm_voltage_output_t v=voltage(i,(a-last_a)/dt+c.resistance_ohm*ia+c.inductance_h*(ia-last_ia)/dt,
    (b-last_b)/dt+c.resistance_ohm*ib+c.inductance_h*(ib-last_ib)/dt);
   v.from_period=f.period_id-1U;v.to_period=f.period_id;v.begin_cycle=f.cycle-24000U;v.end_cycle=f.cycle;
   assert(mesc_observer_step(&s,&f,3300,&v,&out));assert(!out.hardware_qualified && out.shadow_only);
   if(s.good_count==c.qualify_frames-1U){assert(!out.valid);boundary=true;}
   if(i>4000){assert(out.valid==(hz==30));if(out.valid)valid++;float error=fabsf(remainderf(out.angle-theta,tau));if(error>max_error)max_error=error;assert(fabsf(out.speed_hz-sign*hz)<.2f);}
   last_a=a;last_b=b;last_ia=ia;last_ib=ib;
  }
  assert(valid==(hz==30?4000U:0U) && max_error<.01f);if(hz==30)assert(boundary);
  for(uint32_t i=8001;i<=8100;i++){
   f.period_id++;f.cycle+=24000U;
   motor_pwm_voltage_output_t v=voltage(i,c.resistance_ohm*last_ia,c.resistance_ohm*last_ib);
   v.from_period=f.period_id-1U;v.to_period=f.period_id;v.begin_cycle=f.cycle-24000U;v.end_cycle=f.cycle;
   assert(mesc_observer_step(&s,&f,3300,&v,&out));
  }
  assert(!out.valid && s.good_count==0 && s.history_count==0 && !s.have_angle);
  printf("原版MESC生命周期 方向=%d 尾段有效帧=%u 最大角误差=%.8g\n",sign,valid,max_error);
 }
}
static mesc_startup_config_t startup_config(int sign)
{return (mesc_startup_config_t){.align_frames=4,.maximum_frames=20000,.confirm_frames=16,.blend_frames=64,
 .target_hz=sign*30,.acceleration_hz_s=10000,.minimum_hz=5,.maximum_hz=100,.maximum_speed_error_hz=3,
 .maximum_phase_error=.4f,.maximum_correction_step=.01f,.current_limit=2,.voltage_limit=.4f};}
static float truth(uint32_t n,const mesc_startup_config_t *c)
{
 float t=n<c->align_frames?0:(n-c->align_frames+1)*dt;
 float limit=fabsf(c->target_hz)/c->acceleration_hz_s;
 return copysignf(tau*(t<=limit?.5f*c->acceleration_hz_s*t*t:.5f*c->acceleration_hz_s*limit*limit+fabsf(c->target_hz)*(t-limit)),c->target_hz);
}
static mesc_observer_output_t fake_observer(uint32_t n,float angle,float hz)
{return (mesc_observer_output_t){.period=n,.cycle=n*24000U,.angle=angle,.speed_hz=hz,.emf_square=.04f,.flux_square=.000001f,
 .source=MOTOR_PWM_VOLTAGE_SYNTHETIC,.status=MESC_OBSERVER_VALID,.valid=true,.shadow_only=true};}
static void startup(void)
{
 for(int sign=-1;sign<=1;sign+=2){
  mesc_startup_t s;mesc_startup_output_t out;mesc_startup_config_t c=startup_config(sign);
  assert(mesc_startup_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC,0));
  motor_foc_frame_vectors_t vectors={.reference_d=.1f,.reference_q=.3f,.integral_d=.02f,.integral_q=.1f};
  unsigned transfers=0;bool tracked=false;
  for(uint32_t n=0;n<2000;n++){
   float theta=truth(n,&c),speed=n<c.align_frames?0:sign*fminf(30,(n-c.align_frames+1)*dt*c.acceleration_hz_s);
   mesc_observer_output_t obs=fake_observer(n,remainderf(theta+.05f,tau),speed);
   if(obs.angle<0)obs.angle+=tau;
   assert(mesc_startup_step(&s,n,n*24000U,&obs,&vectors,&out));
   assert(!out.drive_authorized && out.shadow_only && fabsf(out.correction_delta)<=c.maximum_correction_step+1e-6f);
   const float d=vectors.reference_d*cosf(out.correction_delta)+vectors.reference_q*sinf(out.correction_delta);
   const float q=vectors.reference_q*cosf(out.correction_delta)-vectors.reference_d*sinf(out.correction_delta);
   assert(fabsf(out.vectors.reference_d-d)<1e-6f && fabsf(out.vectors.reference_q-q)<1e-6f);
   vectors=out.vectors;transfers+=out.source_changed;
   if(out.stage==MESC_STARTUP_TRACK){
    tracked=true;assert(fabsf(remainderf(out.angle-obs.angle,tau))<1e-6f);
    /* 接管后破坏指令状态，输出仍必须来自独立估角。 */
    s.command.FOC.FOCAngle=23456;s.speed_hz=NAN;s.step_fraction=NAN;
   }
  }
  assert(tracked && transfers==1);
  mesc_observer_output_t lost=fake_observer(2000,0,sign*30);lost.valid=false;lost.status=MESC_OBSERVER_LOW_SIGNAL;
  assert(!mesc_startup_step(&s,2000,2000*24000U,&lost,&vectors,&out));assert(out.stop_requested && out.stage==MESC_STARTUP_FAULT);
  lost.valid=true;assert(!mesc_startup_step(&s,2000,2000*24000U,&lost,&vectors,&out));
 }
 mesc_startup_t s;mesc_startup_output_t out;mesc_startup_config_t c=startup_config(1);
 motor_foc_frame_vectors_t vectors={0};assert(mesc_startup_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC,0));
 mesc_observer_output_t obs=fake_observer(0,0,0);assert(mesc_startup_step(&s,0,0,&obs,&vectors,&out));
 assert(!mesc_startup_poll(&s,72001U,&out));assert(out.stop_requested);
 assert(mesc_startup_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC,0));
 assert(mesc_startup_step(&s,0,0,&obs,&vectors,&out));obs=fake_observer(2,0,0);
 assert(!mesc_startup_step(&s,2,48000,&obs,&vectors,&out));assert(out.stop_requested);
 c.maximum_frames=256;assert(mesc_startup_init(&s,&c,MOTOR_PWM_VOLTAGE_SYNTHETIC,0));
 bool tracked=false;
 for(uint32_t n=0;n<=256;n++){
  obs=fake_observer(n,truth(n,&c),fminf(30,n*dt*c.acceleration_hz_s));obs.angle=fmodf(obs.angle,tau);
  bool ok=mesc_startup_step(&s,n,n*24000U,&obs,&vectors,&out);
  if(n<256){assert(ok);tracked|=out.stage==MESC_STARTUP_TRACK;}
  else assert(!ok && tracked && out.stage==MESC_STARTUP_STOPPED && out.stop_requested);
 }
 puts("正反启动→渐变→独立估角、坐标衔接、失锁与超时测试通过");
}
static void pipeline(void)
{
 for(int sign=-1;sign<=1;sign+=2){
  mesc_observer_t observer;mesc_observer_config_t oc=config();mesc_observer_output_t estimate;
  mesc_startup_t control;mesc_startup_config_t sc=startup_config(sign);mesc_startup_output_t output;
  assert(mesc_observer_init(&observer,&oc,MOTOR_PWM_VOLTAGE_SYNTHETIC,0));
  assert(mesc_startup_init(&control,&sc,MOTOR_PWM_VOLTAGE_SYNTHETIC,0));
  motor_foc_frame_vectors_t vectors={.reference_q=.4f};float last_a=oc.flux_wb,last_b=0;unsigned tracks=0;
  for(uint32_t n=0;n<12000;n++){
   float theta=truth(n,&sc),a=oc.flux_wb*cosf(theta),b=oc.flux_wb*sinf(theta);
   motor_current_frame_t f=frame(n);motor_pwm_voltage_output_t v=voltage(n,(a-last_a)/dt,(b-last_b)/dt);
   assert(mesc_observer_step(&observer,&f,3300,n?&v:NULL,&estimate));
   assert(mesc_startup_step(&control,n,n*24000U,&estimate,&vectors,&output));
   vectors=output.vectors;if(output.stage==MESC_STARTUP_TRACK){tracks++;assert(estimate.valid);}
   last_a=a;last_b=b;
  }
  assert(tracks>10000);printf("真实MESC→启动交接全链 方向=%d 影子TRACK帧=%u\n",sign,tracks);
 }
}
int main(void){low_signal();rotating();startup();pipeline();return 0;}
