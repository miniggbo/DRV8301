/* 分帧PLL旁路候选，仅独立配置接入，不授予控制角或驱动资格。 */
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include "../Core/Inc/motor_float_finite.h"
#include <string.h>
#include "../Core/Inc/motor_phase_capture_candidate.h"
#ifdef _WIN32
#define PHASE_EXPORT __declspec(dllexport)
#else
#define PHASE_EXPORT
#endif
static const float phase_pi=3.14159265358979323846f;
static const float phase_tau=6.28318530717958647692f;
static inline float phase_reduce(float value)
{
#if PHASE_STREAM_CAPTURE
 /* 相位范围及速度/时序门保证一次加减即可归约。 */
 const float original=value;
 if(value>phase_pi)value-=phase_tau;
 else if(value<-phase_pi)value+=phase_tau;
 return value==0?copysignf(0,original):value;
#else
 return remainderf(value,phase_tau);
#endif
}
PHASE_EXPORT float phase_wrap_pi(float value){return phase_reduce(value);}
static phase_context_t default_state;
#if PHASE_STREAM_CAPTURE
PHASE_EXPORT unsigned phase_capture_checks(void){return default_state.capture_checks;}
PHASE_EXPORT unsigned phase_capture_stage(void)
{return default_state.seeded?3U:default_state.capture_count<511U?0U:default_state.capture_count==511U?1U:2U;}
static int capture_step(phase_context_t *s,uint32_t cycle,float phase)
{
 if(s->capture_count<SEED_FRAMES){
  const unsigned i=s->capture_count++;
  if(!i){s->capture_first_cycle=cycle;s->capture_first_phase=phase;}
  const float t=(float)(cycle-s->capture_first_cycle)/(24000.f*SEED_FRAMES);
  const float p=phase-s->capture_first_phase;
  s->capture_cycles[i]=cycle;s->capture_phases[i]=p;
  s->sum_t+=t;s->sum_p+=p;s->sum_tt+=t*t;s->sum_tp+=t*p;
  if(s->capture_count<SEED_FRAMES)return 0;
  const float denominator=s->sum_tt-s->sum_t*s->sum_t/SEED_FRAMES;
  const float slope=(s->sum_tp-s->sum_t*s->sum_p/SEED_FRAMES)/denominator;
  s->fit_speed=slope/(.00005f*SEED_FRAMES);
  s->fit_intercept=(s->sum_p-slope*s->sum_t)/SEED_FRAMES;
  if(!motor_float_finite(denominator) || denominator<=0 || !motor_float_finite(s->fit_speed) ||
     fabsf(s->fit_speed)<6 || fabsf(s->fit_speed)>314.15927f)return -PHASE_REJECT_CAPTURE_SPEED;
  return 0;
 }
 const float now=(float)(cycle-s->capture_first_cycle)/480000000.f;
 if(fabsf(phase-s->capture_first_phase-(s->fit_intercept+s->fit_speed*now))>.5f)return -PHASE_REJECT_CAPTURE_RESIDUAL;
 for(unsigned i=0;i<MOTOR_PHASE_VALIDATION_POINTS;i++){
  const unsigned index=s->capture_checked++;
  ++s->capture_checks;
  const float t=(float)(s->capture_cycles[index]-s->capture_first_cycle)/480000000.f;
  if(fabsf(s->capture_phases[index]-(s->fit_intercept+s->fit_speed*t))>.5f)return -PHASE_REJECT_CAPTURE_RESIDUAL;
 }
 return s->capture_checked==SEED_FRAMES?1:0;
}
#endif
PHASE_EXPORT size_t phase_context_size(void){return sizeof(phase_context_t);}
PHASE_EXPORT void phase_context_reset(phase_context_t *context)
{
 if(!context)return;
#if PHASE_STREAM_CAPTURE
 /* 数组只在写满后读取，失效时只撤销元数据，避免集中清空两个窗口。 */
 context->period=context->cycle=0;
 context->unwrapped=context->measured=context->phase=context->speed=0;
 context->head=context->count=context->confirm=0;
 context->direction=0;context->have_previous=context->seeded=false;
 context->capture_first_cycle=0;context->capture_first_phase=0;
 context->sum_t=context->sum_p=context->sum_tt=context->sum_tp=0;
 context->fit_speed=context->fit_intercept=0;
 context->capture_count=context->capture_checked=context->capture_checks=0;
 context->rejection=PHASE_REJECT_NONE;
#else
 memset(context,0,sizeof(*context));
#endif
}
PHASE_EXPORT void phase_reset(void){phase_context_reset(&default_state);}
static int phase_reject(phase_context_t *context,uint8_t reason)
{phase_context_reset(context);if(context)context->rejection=reason;return 0;}
static bool speed_valid(float speed){return motor_float_finite(speed) && fabsf(speed)>=6 && fabsf(speed)<=314.15927f;}
static int context_step(phase_context_t *context,uint32_t period,uint32_t midpoint_cycle,float alpha,float beta,float known_magnitude,bool prepared,float output[4])
{
 if(!output)return phase_reject(context,PHASE_REJECT_INPUT);
 memset(output,0,4U*sizeof(float));
 if(!context)return 0;
 context->rejection=PHASE_REJECT_NONE;
#if PHASE_STREAM_CAPTURE
 context->capture_checks=0;
#endif
#define state (*context)
#define reject(reason) phase_reject(context,reason)
 const float magnitude=prepared?known_magnitude:hypotf(alpha,beta);
 if(!motor_float_finite(alpha) || !motor_float_finite(beta) || !motor_float_finite(magnitude))return reject(PHASE_REJECT_INPUT);
 if(magnitude<.02f)return reject(PHASE_REJECT_MAGNITUDE);
 const uint32_t elapsed=state.have_previous?midpoint_cycle-state.cycle:24000U;
 if(state.have_previous && period-state.period!=1U)return reject(PHASE_REJECT_SEQUENCE);
 if(state.have_previous && (elapsed<23800U || elapsed>24200U))return reject(PHASE_REJECT_INTERVAL);
 const float measured=atan2f(beta,alpha);
 state.unwrapped=state.have_previous?state.unwrapped+phase_reduce(measured-state.measured):measured;
 state.period=period;state.cycle=midpoint_cycle;state.measured=measured;state.have_previous=true;
 state.cycles[state.head]=midpoint_cycle;state.phases[state.head]=state.unwrapped;
 state.head=(state.head+1U)%SEED_FRAMES;
 if(state.count<SEED_FRAMES)++state.count;
 if(!state.seeded){
#if PHASE_STREAM_CAPTURE
  const int ready=capture_step(context,midpoint_cycle,state.unwrapped);
  if(ready<0)return reject((uint8_t)-ready);
  if(!ready)return 0;
  const float speed=state.fit_speed;
#else
  if(state.count<SEED_FRAMES)return 0;
  const unsigned first=state.head;
  const uint32_t first_cycle=state.cycles[first];
  const float first_phase=state.phases[first];
  float mean_time=0,mean_phase=0;
  for(unsigned i=0;i<SEED_FRAMES;i++){
   mean_time+=(float)(state.cycles[i]-first_cycle)/480000000.f;
   mean_phase+=state.phases[i]-first_phase;
  }
  mean_time/=SEED_FRAMES;mean_phase/=SEED_FRAMES;
  float numerator=0,denominator=0;
  for(unsigned i=0;i<SEED_FRAMES;i++){
   const float time=(float)(state.cycles[i]-first_cycle)/480000000.f-mean_time;
   numerator+=time*(state.phases[i]-first_phase-mean_phase);denominator+=time*time;
  }
  const float speed=numerator/denominator;
  if(!speed_valid(speed))return reject(PHASE_REJECT_CAPTURE_SPEED);
  for(unsigned i=0;i<SEED_FRAMES;i++){
   const float time=(float)(state.cycles[i]-first_cycle)/480000000.f;
   if(fabsf(state.phases[i]-first_phase-(mean_phase+speed*(time-mean_time)))>.5f)return reject(PHASE_REJECT_CAPTURE_RESIDUAL);
  }
#endif
  state.speed=speed;state.direction=speed>0?1:-1;state.phase=measured;state.seeded=true;
  return 0;
 }
 const float span=(float)(midpoint_cycle-state.cycles[state.head])/480000000.f;
 const float motion_speed=(state.unwrapped-state.phases[state.head])/span;
 if(!speed_valid(motion_speed))return reject(PHASE_REJECT_MOTION_SPEED);
 if(motion_speed*state.direction<=0)return reject(PHASE_REJECT_DIRECTION);
 const float dt=(float)elapsed/480000000.f;
 const float prediction=state.phase+state.speed*dt;
 const float error=phase_reduce(measured-prediction);
 if(!motor_float_finite(error) || fabsf(error)>.5f)return reject(PHASE_REJECT_PLL_PHASE);
 const float speed=state.speed+2500.f*dt*error;
 if(!speed_valid(speed) || speed*state.direction<=0)return reject(PHASE_REJECT_PLL_SPEED);
 state.phase=phase_reduce(prediction+100.f*dt*error);state.speed=speed;
 if(state.confirm<32U)++state.confirm;
 if(state.confirm<32U)return 0;
#if PHASE_STREAM_CAPTURE
 float angle=state.phase-state.direction*phase_pi*.5f;
#else
 float angle=fmodf(state.phase-state.direction*phase_pi*.5f,phase_tau);
#endif
 if(angle<0)angle+=phase_tau;
 output[0]=angle;output[1]=speed;output[2]=error;output[3]=0;
 return 1;
}
#undef state
#undef reject
PHASE_EXPORT int phase_context_step(phase_context_t *context,uint32_t period,uint32_t midpoint_cycle,float alpha,float beta,float output[4])
{return context_step(context,period,midpoint_cycle,alpha,beta,0,false,output);}
PHASE_EXPORT int phase_context_step_magnitude(phase_context_t *context,uint32_t period,uint32_t midpoint_cycle,float alpha,float beta,float magnitude,float output[4])
{return context_step(context,period,midpoint_cycle,alpha,beta,magnitude,true,output);}
PHASE_EXPORT int phase_step(uint32_t period,uint32_t midpoint_cycle,float alpha,float beta,float output[4])
{return phase_context_step(&default_state,period,midpoint_cycle,alpha,beta,output);}
