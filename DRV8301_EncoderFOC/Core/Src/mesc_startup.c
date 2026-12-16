#include "motor_float_finite.h"
#include "mesc_startup.h"
#include "motor_timing.h"
#include "motor_foc_memory.h"
#include <math.h>
#include <string.h>
static const float tau=6.283185307179586f;
/* 调用处角差限定在[-2π,2π]，混合角限定在(-π,3π)，只需单次约简。 */
static float difference(float value)
{if(value>3.141592653589793f)value-=tau;else if(value<-3.141592653589793f)value+=tau;return value;}
static float wrap(float value)
{if(value<0)value+=tau;else if(value>=tau)value-=tau;return value;}
static bool config_valid(const mesc_startup_config_t *c)
{
 if(!c)return false;
 const float positive[]={c->acceleration_hz_s,c->minimum_hz,c->maximum_hz,c->maximum_speed_error_hz,
  c->maximum_phase_error,c->maximum_correction_step,c->current_limit,c->voltage_limit};
 for(unsigned i=0;i<sizeof(positive)/sizeof(*positive);i++)if(!motor_float_finite(positive[i]) || positive[i]<=0)return false;
 return c->align_frames && c->confirm_frames && c->blend_frames && c->maximum_frames<=400000U &&
  (uint64_t)c->align_frames+c->confirm_frames+c->blend_frames<c->maximum_frames &&
  motor_float_finite(c->target_hz) && fabsf(c->target_hz)>=c->minimum_hz && fabsf(c->target_hz)<=c->maximum_hz &&
  c->maximum_hz<=200 && c->acceleration_hz_s<=10000 && c->maximum_phase_error<=.7853982f &&
  c->maximum_correction_step<=.02f && c->current_limit<=2 && c->voltage_limit<=.6f;
}
bool mesc_startup_init(mesc_startup_t *s,const mesc_startup_config_t *c,
 motor_pwm_voltage_source_t source,uint16_t initial_angle)
{
 if(!s)return false;
 const mesc_startup_config_t copy=c?*c:(mesc_startup_config_t){0};memset(s,0,sizeof(*s));
 if(!config_valid(&copy) || (source!=MOTOR_PWM_VOLTAGE_SYNTHETIC && source!=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL))return false;
 s->config=copy;s->source=source;s->command.FOC.FOCAngle=initial_angle;
 s->direction=copy.target_hz<0?-1:1;s->initialized=true;return true;
}
static bool fail(mesc_startup_t *s,mesc_startup_output_t *out)
{
 if(s)s->stage=MESC_STARTUP_FAULT;
 if(out){out->valid=false;out->source_changed=false;out->stage=MESC_STARTUP_FAULT;out->stop_requested=true;}
 return false;
}
static void advance(mesc_startup_t *s,float dt)
{
 const float previous=s->speed_hz;
 const float magnitude=fminf(fabsf(s->config.target_hz),fabsf(previous)+s->config.acceleration_hz_s*dt);
 s->speed_hz=s->direction*magnitude;
 const float steps=(previous+s->speed_hz)*.5f*dt*65536.f+s->step_fraction;
 const int32_t whole=(int32_t)steps;s->step_fraction=steps-whole;
 s->command.FOC.openloop_step=(uint16_t)whole;OLGenerateAngle(&s->command);
}
static bool step(mesc_startup_t *s,uint32_t period,uint32_t cycle,
 const mesc_observer_output_t *obs,const motor_foc_frame_vectors_t *vectors,mesc_startup_output_t *out,bool command_only)
{
 if(out){motor_foc_clear(out,sizeof(*out));out->period=period;out->cycle=cycle;out->shadow_only=true;}
 if(!s || !out || !s->initialized || s->stage==MESC_STARTUP_FAULT || !obs || obs->stop_requested ||
    obs->status==MESC_OBSERVER_FAULT || obs->period!=period || obs->cycle!=cycle ||
    obs->source!=s->source || !obs->shadow_only || obs->hardware_qualified)return fail(s,out);
 if(s->stage==MESC_STARTUP_STOPPED){out->stage=s->stage;out->stop_requested=true;return false;}
 if(command_only && s->stage!=MESC_STARTUP_ALIGN && s->stage!=MESC_STARTUP_OPEN)return fail(s,out);
 const uint32_t elapsed=s->have_frame?cycle-s->last_cycle:MOTOR_FOC_PERIOD_CYCLES;
 if(s->have_frame && (period-s->last_period!=1U || elapsed<MOTOR_FOC_PERIOD_CYCLES-MOTOR_FOC_JITTER_CYCLES ||
    elapsed>MOTOR_FOC_PERIOD_CYCLES+MOTOR_FOC_JITTER_CYCLES))return fail(s,out);
 s->last_period=period;s->last_cycle=cycle;s->have_frame=true;
 if(++s->frames>s->config.maximum_frames){s->stage=MESC_STARTUP_STOPPED;out->stage=s->stage;out->stop_requested=true;return false;}
 const float dt=(float)elapsed/MOTOR_CORE_CLOCK_HZ;
 bool candidate=!command_only && obs->valid && obs->status==MESC_OBSERVER_VALID && motor_float_finite(obs->angle) && obs->angle>=0 && obs->angle<tau &&
  motor_float_finite(obs->speed_hz) && fabsf(obs->speed_hz)>=s->config.minimum_hz && fabsf(obs->speed_hz)<=s->config.maximum_hz &&
  (obs->speed_hz<0?-1:1)==s->direction;
 float angle=0,delta=0;
 if(s->stage==MESC_STARTUP_TRACK){
  if(!candidate)return fail(s,out);
  angle=obs->angle;
 }else{
  if(s->frames<=s->config.align_frames)s->stage=MESC_STARTUP_ALIGN;
  else{if(s->stage==MESC_STARTUP_ALIGN)s->stage=MESC_STARTUP_OPEN;advance(s,dt);}
  const float command=s->command.FOC.FOCAngle*(tau/65536.f);
  const float error=candidate?difference(obs->angle-command):0;
  candidate=candidate && s->stage!=MESC_STARTUP_ALIGN && fabsf(obs->speed_hz-s->speed_hz)<=s->config.maximum_speed_error_hz &&
   fabsf(error)<=s->config.maximum_phase_error;
  if(s->stage==MESC_STARTUP_BLEND && !candidate)return fail(s,out);
  if(s->stage==MESC_STARTUP_OPEN){
   if(candidate)s->confirm_count++;else s->confirm_count=0;
   if(s->confirm_count>=s->config.confirm_frames)s->stage=MESC_STARTUP_BLEND;
  }
  if(s->stage==MESC_STARTUP_BLEND){
   if(s->blend_count<s->config.blend_frames)s->blend_count++;
   const float target=error*((float)s->blend_count/s->config.blend_frames);
   delta=fmaxf(-s->config.maximum_correction_step,fminf(s->config.maximum_correction_step,target-s->correction));
   s->correction+=delta;
   if(s->blend_count==s->config.blend_frames && fabsf(error-s->correction)<1e-6f){
    s->stage=MESC_STARTUP_TRACK;out->source_changed=true;
   }
  }
  angle=wrap(command+s->correction);
 }
 if(s->frames>1 && fabsf(difference(angle-s->last_angle))>tau*s->config.maximum_hz*dt+s->config.maximum_correction_step+1e-5f)
  return fail(s,out);
 if(!motor_foc_frame_transfer(vectors,delta,s->config.current_limit,s->config.voltage_limit,&out->vectors))return fail(s,out);
 s->last_angle=angle;out->angle=angle;out->correction_delta=delta;out->stage=s->stage;out->valid=true;return true;
}
bool mesc_startup_step(mesc_startup_t *s,uint32_t period,uint32_t cycle,
 const mesc_observer_output_t *obs,const motor_foc_frame_vectors_t *vectors,mesc_startup_output_t *out)
{return step(s,period,cycle,obs,vectors,out,false);}
bool mesc_startup_step_command(mesc_startup_t *s,uint32_t period,uint32_t cycle,
 const mesc_observer_output_t *obs,const motor_foc_frame_vectors_t *vectors,mesc_startup_output_t *out)
{return step(s,period,cycle,obs,vectors,out,true);}
bool mesc_startup_poll(mesc_startup_t *s,uint32_t cycle,mesc_startup_output_t *out)
{
 if(out){motor_foc_clear(out,sizeof(*out));out->shadow_only=true;}
 if(!s || !out || !s->initialized || s->stage==MESC_STARTUP_FAULT)return fail(s,out);
 if(s->stage==MESC_STARTUP_STOPPED){out->stage=s->stage;out->stop_requested=true;return false;}
 if(s->have_frame && cycle-s->last_cycle>72000U)return fail(s,out);
 out->stage=s->stage;return true;
}
