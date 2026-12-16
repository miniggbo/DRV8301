#ifndef MOTOR_BEMF_LAG_IMPL_H
#define MOTOR_BEMF_LAG_IMPL_H
#include "motor_bemf_lag.h"
#include "motor_float_finite.h"
#include <math.h>
#include <string.h>
/* 使固定配置在编译期折叠；动态输入检查与通用入口完全共用。 */
static inline __attribute__((always_inline)) float motor_bemf_lag_small_atan(float value)
{
 float z=fabsf(value),base=0;
 const bool inverted=z>1;
 if(inverted)z=1/z;
 if(z>.414213562373095f){z=(z-1)/(z+1);base=.7853981633974483f;}
 const float square=z*z;
 float result=base+z*(1+square*(-1.f/3+square*(1.f/5+square*(-1.f/7+
   square*(1.f/9+square*(-1.f/11+square/13))))));
 if(inverted)result=1.5707963267948966f-result;
 return copysignf(result,value);
}
static inline __attribute__((always_inline)) bool motor_bemf_lag_publish_inline(
 const motor_bemf_pll_output_t *in,float lag,motor_bemf_lag_output_t *out)
{
 const float tau=6.28318530717958647692f;
 float angle=in->angle+lag;
 if(angle>=tau)angle-=tau;
 if(angle<0)angle+=tau;
 if(angle>=tau)angle=0;
 if(!motor_float_finite(lag) || !motor_float_finite(angle)){memset(out,0,sizeof(*out));return false;}
 *out=(motor_bemf_lag_output_t){.period=in->period,.midpoint_cycle=in->midpoint_cycle,
  .angle=angle,.lag=lag,.source=in->source,.valid=true,.nominal_only=true,.hardware_qualified=false};
 return true;
}
extern const float motor_bemf_lag_50hz_table[257];
/* 仅内部使用：20kHz、50Hz及PLL资格已验证，速度绝对值不超过314.15927rad/s。 */
static inline __attribute__((always_inline)) bool motor_bemf_lag_50hz_validated_inline(
 const motor_bemf_pll_output_t *in,motor_bemf_lag_output_t *out)
{
 const float position=fabsf(in->speed)*(256.f/314.15927f);
 const uint32_t index=(uint32_t)position;
 float lag;
 if(index>=256U)lag=motor_bemf_lag_50hz_table[256];
 else {
  const float first=motor_bemf_lag_50hz_table[index];
  lag=first+(position-(float)index)*(motor_bemf_lag_50hz_table[index+1U]-first);
 }
 return motor_bemf_lag_publish_inline(in,copysignf(lag,in->speed),out);
}
/* 仅内部使用：非空指针、20kHz、合格cutoff及PLL全部动态资格须已在调用栈校验。 */
static inline __attribute__((always_inline)) bool motor_bemf_lag_validated_inline(
 const motor_bemf_pll_output_t *in,float cutoff,motor_bemf_lag_output_t *out)
{
 const float tau=6.28318530717958647692f;
 const float dt=.00005f;
 const float omega_dt=tau*cutoff*dt;
 const float gain=omega_dt/(1+omega_dt),pole=1-gain,phase=in->speed*dt;
 /* 20kHz及速度上限保证|phase|<=0.015708；避免cos相减及通用三角函数。 */
 const float square=phase*phase;
 const float sine=phase*(1+square*(-1.f/6+square/120));
 const float cosine_drop=square*(.5f-square/24);
 const float lag=motor_bemf_lag_small_atan(pole*sine/(gain+pole*cosine_drop));
 return motor_bemf_lag_publish_inline(in,lag,out);
}
static inline __attribute__((always_inline)) bool motor_bemf_lag_input_valid_inline(
 const motor_bemf_pll_output_t *in,float cutoff,uint32_t clock,uint32_t period)
{
 const float tau=6.28318530717958647692f;
 if(!in || !in->valid || in->hardware_qualified || in->status!=MOTOR_BEMF_TRACK_CANDIDATE ||
    (in->source!=MOTOR_BEMF_SYNTHETIC && in->source!=MOTOR_BEMF_EXECUTION_MODEL) ||
    in->rejection || in->speed_rejection || !motor_float_finite(in->phase_error) || fabsf(in->phase_error)>.5f ||
    !motor_float_finite(in->angle) || in->angle<0 || in->angle>=tau || !motor_float_finite(in->speed) ||
    fabsf(in->speed)<6 || fabsf(in->speed)>314.15927f || !motor_float_finite(cutoff) || cutoff<20 || cutoff>300 ||
    !period || !clock || (uint64_t)period*20000U!=clock)return false;
 return true;
}
static inline __attribute__((always_inline)) bool motor_bemf_lag_nominal_inline(
 const motor_bemf_pll_output_t *in,float cutoff,uint32_t clock,uint32_t period,motor_bemf_lag_output_t *out)
{
 if(!out)return false;
 memset(out,0,sizeof(*out));
 if(!motor_bemf_lag_input_valid_inline(in,cutoff,clock,period))return false;
 return motor_bemf_lag_validated_inline(in,cutoff,out);
}
#endif
