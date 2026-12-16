#include "motor_float_finite.h"
#include "mesc_observer.h"
#include "MESCfluxobs.h"
#include "motor_timing.h"
#include "motor_foc_memory.h"
#include "mesc_current_reuse.h"
#include <math.h>
#include <string.h>
static const float tau=6.283185307179586f;
static bool config_valid(const mesc_observer_config_t *c)
{
 return c && motor_float_finite(c->resistance_ohm) && c->resistance_ohm>0 && c->resistance_ohm<=100 &&
  motor_float_finite(c->inductance_h) && c->inductance_h>0 && c->inductance_h<=1 &&
  motor_float_finite(c->flux_wb) && c->flux_wb>=1e-8f && c->flux_wb<=1 &&
  motor_float_finite(c->minimum_flux_ratio) && c->minimum_flux_ratio>0 && c->minimum_flux_ratio<1 &&
  motor_float_finite(c->minimum_emf_v) && c->minimum_emf_v>0 && c->minimum_emf_v<=14 &&
  motor_float_finite(c->emf_tau_s) && c->emf_tau_s>=.00005f && c->emf_tau_s<=1 &&
  motor_float_finite(c->minimum_hz) && c->minimum_hz>0 && motor_float_finite(c->maximum_hz) &&
  c->maximum_hz>c->minimum_hz && c->maximum_hz<=200 && c->qualify_frames && c->qualify_frames<=20000;
}
bool mesc_observer_init(mesc_observer_t *s,const mesc_observer_config_t *c,
 motor_pwm_voltage_source_t source,uint16_t initial_angle)
{
 if(!s)return false;
 const mesc_observer_config_t copy=c?*c:(mesc_observer_config_t){0};
 memset(s,0,sizeof(*s));
 if(!config_valid(&copy) || !mesc_input_init(&s->input,source))return false;
 s->config=copy;s->motor.options.observer_type=MXLEMMING;
 const float minimum_flux=copy.flux_wb*copy.minimum_flux_ratio,maximum_flux=copy.flux_wb*1.5f;
 s->minimum_flux_square=minimum_flux*minimum_flux;s->maximum_flux_square=maximum_flux*maximum_flux;
 s->minimum_emf_square=copy.minimum_emf_v*copy.minimum_emf_v;s->maximum_step_rate=copy.maximum_hz*65536.f;
 if(s->minimum_flux_square<=0 || s->minimum_emf_square<=0)return false;
 s->motor.m.R=copy.resistance_ohm;s->motor.m.L_D=s->motor.m.L_Q=copy.inductance_h;
 s->motor.m.flux_linkage=s->motor.FOC.flux_observed=copy.flux_wb;
 const float angle=initial_angle*(tau/65536.f);
 s->motor.FOC.flux_a=copy.flux_wb*cosf(angle);s->motor.FOC.flux_b=copy.flux_wb*sinf(angle);
 s->motor.FOC.FOCAngle=initial_angle;s->initialized=true;return true;
}
static bool fail(mesc_observer_t *s,mesc_observer_output_t *out)
{
 if(s)s->fault=true;
 if(out){out->valid=false;out->stop_requested=true;out->status=MESC_OBSERVER_FAULT;}
 return false;
}
static bool step(mesc_observer_t *s,const motor_current_frame_t *frame,uint32_t vdda_mv,
 const motor_pwm_voltage_output_t *voltage,mesc_voltage_provider_t provider,mesc_current_reuse_t reuse,void *context,mesc_observer_output_t *out)
{
 if(out){motor_foc_clear(out,sizeof(*out));out->shadow_only=true;}
 if(!out || !s || !s->initialized || s->fault)return fail(s,out);
 const mesc_observer_config_t *c=&s->config;
 if(s->motor.options.observer_type!=MXLEMMING || s->motor.m.R!=c->resistance_ohm ||
    s->motor.m.L_D!=c->inductance_h || s->motor.m.L_Q!=c->inductance_h ||
    s->motor.FOC.flux_observed!=c->flux_wb)return fail(s,out);
 const mesc_input_result_t input=reuse?mesc_input_prepare_reused(&s->input,frame,vdda_mv,reuse,provider,context,&s->motor):
  provider?mesc_input_prepare_model(&s->input,frame,vdda_mv,provider,context,&s->motor):
  mesc_input_prepare(&s->input,frame,vdda_mv,voltage,&s->motor);
 if(input==MESC_INPUT_REJECTED)return fail(s,out);
 out->period=frame->period_id;out->cycle=frame->cycle;out->source=s->input.source;
 out->angle=s->motor.FOC.FOCAngle*(tau/65536.f);
 if(input==MESC_INPUT_WARMUP)return true;
 MESCfoc_s *f=&s->motor.FOC;
 const float dt=f->pwm_period;
 const float ea=f->Vab.a-c->resistance_ohm*f->Iab.a-c->inductance_h*(f->Iab.a-f->Ia_last)/dt;
 const float eb=f->Vab.b-c->resistance_ohm*f->Iab.b-c->inductance_h*(f->Iab.b-f->Ib_last)/dt;
 /* 只预测零向量/溢出风险；实际磁链仍由下方原版核心积分。 */
 const float pa=f->flux_a+(f->Vab.a-c->resistance_ohm*f->Iab.a)*dt-c->inductance_h*(f->Iab.a-f->Ia_last);
 const float pb=f->flux_b+(f->Vab.b-c->resistance_ohm*f->Iab.b)*dt-c->inductance_h*(f->Iab.b-f->Ib_last);
 if(!motor_float_finite(ea) || !motor_float_finite(eb) || !motor_float_finite(pa) || !motor_float_finite(pb) ||
    fabsf(f->Vab.a)>14 || fabsf(f->Vab.b)>14)return fail(s,out);
 const bool angle_safe=fabsf(pa)>1e-12f || fabsf(pb)>1e-12f;
 /* 上游此标志仅跳过估角；本库不链接HFI驱动或任何硬件入口。 */
 s->motor.HFI.inject=angle_safe?0:1;MESCfluxobs_run(&s->motor);s->motor.HFI.inject=0;
 if(!motor_float_finite(f->flux_a) || !motor_float_finite(f->flux_b))return fail(s,out);
 out->angle=f->FOCAngle*(tau/65536.f);
 const float filter=dt/(c->emf_tau_s+dt);
 s->emf_a+=filter*(ea-s->emf_a);s->emf_b+=filter*(eb-s->emf_b);
 const float emf_square=s->emf_a*s->emf_a+s->emf_b*s->emf_b;
 const float flux_square=f->flux_a*f->flux_a+f->flux_b*f->flux_b;
 if(!motor_float_finite(emf_square) || !motor_float_finite(flux_square))return fail(s,out);
 out->emf_square=emf_square;out->flux_square=flux_square;
 /* 低信号无可用相位历史；积分已完成，恢复后重新预热估速窗口。 */
 if(!angle_safe || emf_square<s->minimum_emf_square || flux_square<s->minimum_flux_square || flux_square>s->maximum_flux_square){
  s->good_count=0;s->history_count=0;s->history_index=0;s->have_angle=false;s->position=0;
  out->status=MESC_OBSERVER_LOW_SIGNAL;return true;
 }
 bool speed_ready=false,step_safe=true;
 if(angle_safe){
  const uint32_t index=s->history_index;
  if(s->have_angle){
   int32_t step=(uint16_t)(f->FOCAngle-s->last_angle);if(step>=32768)step-=65536;
   s->position+=(uint32_t)step;
   step_safe=fabsf((float)step)<=s->maximum_step_rate*dt+2.f;
  }
  s->last_angle=f->FOCAngle;s->have_angle=true;
  if(s->history_count==MESC_OBSERVER_SPEED_WINDOW){
   const uint32_t elapsed=frame->cycle-s->cycles[index];
   const uint32_t delta=s->position-s->positions[index];
   /* 32拍、每拍有符号16位增量；模差幅度必不超过2^20。 */
   if(delta>1048576U && delta<UINT32_MAX-1048575U)return fail(s,out);
   const int32_t difference=delta>INT32_MAX?-(int32_t)(0U-delta):(int32_t)delta;
   out->speed_hz=(float)difference/65536.f*((float)MOTOR_CORE_CLOCK_HZ/elapsed);speed_ready=true;
  }else s->history_count++;
  s->positions[index]=s->position;s->cycles[index]=frame->cycle;
  s->history_index=(index+1U)%MESC_OBSERVER_SPEED_WINDOW;
 }else{s->history_count=0;s->history_index=0;s->have_angle=false;s->position=0;}
 const bool good=step_safe && speed_ready && fabsf(out->speed_hz)>=c->minimum_hz && fabsf(out->speed_hz)<=c->maximum_hz;
 if(good){if(s->good_count<c->qualify_frames)s->good_count++;}else s->good_count=0;
 out->valid=s->good_count==c->qualify_frames;
 out->status=out->valid?MESC_OBSERVER_VALID:good?MESC_OBSERVER_QUALIFY:MESC_OBSERVER_LOW_SIGNAL;
 return true;
}
bool mesc_observer_step(mesc_observer_t *s,const motor_current_frame_t *f,uint32_t vdda,
 const motor_pwm_voltage_output_t *v,mesc_observer_output_t *out)
{return step(s,f,vdda,v,NULL,NULL,NULL,out);}
bool mesc_observer_step_model(mesc_observer_t *s,const motor_current_frame_t *f,uint32_t vdda,
 mesc_voltage_provider_t provider,void *context,mesc_observer_output_t *out)
{
 if(!provider){if(out){motor_foc_clear(out,sizeof(*out));out->shadow_only=true;}return fail(s,out);}
 return step(s,f,vdda,NULL,provider,NULL,context,out);
}
bool mesc_observer_step_reused(mesc_observer_t *s,const motor_current_frame_t *f,uint32_t vdda,
 mesc_current_reuse_t current,mesc_voltage_provider_t voltage,void *context,mesc_observer_output_t *out)
{
 if(!current || !voltage){if(out){motor_foc_clear(out,sizeof(*out));out->shadow_only=true;}return fail(s,out);}
 return step(s,f,vdda,NULL,voltage,current,context,out);
}
