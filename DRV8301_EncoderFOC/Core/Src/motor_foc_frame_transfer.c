#include "motor_foc_frame_transfer.h"
#include <float.h>
#include <math.h>
#include "motor_float_finite.h"
#if MESC_CONTROL_ADC_DRY
static bool motor_foc_frame_l1_certificate(float d,float q,float limit)
{
 if(limit<1e-6f || limit>1e6f)return false;
 // |向量|不大于L1范数；预留四个epsilon覆盖正数加法和右侧乘法舍入。
 return fabsf(d)+fabsf(q)<=limit*(1-4*FLT_EPSILON);
}
#endif
static bool within(float d,float q,float limit)
{
 if(!q)return fabsf(d)<=limit;
 if(!d)return fabsf(q)<=limit;
#if MESC_CONTROL_ADC_DRY
 if(motor_foc_frame_l1_certificate(d,q,limit))return true;
#endif
 // 常用范围内的0.7方框严格在圆内；边界及极小值仍用双精度判定。
 if(limit>=1e-6f && limit<=1e6f && fabsf(d)<=limit*.7f && fabsf(q)<=limit*.7f)return true;
 return (double)d*d+(double)q*q<=(double)limit*limit;
}
static void rotate(float d,float q,double cosine,double sine,float limit,float *next_d,float *next_q)
{
 *next_d=(float)(d*cosine+q*sine);*next_q=(float)(q*cosine-d*sine);
 if(!within(*next_d,*next_q,limit)){
  const double square=(double)*next_d * *next_d+(double)*next_q * *next_q;
  const double scale=(double)limit*(1-2*FLT_EPSILON)/sqrt(square);
  *next_d=(float)(*next_d*scale);*next_q=(float)(*next_q*scale);
 }
}
bool motor_foc_frame_transfer(const motor_foc_frame_vectors_t *input,float delta,
 float current_limit,float voltage_limit,motor_foc_frame_vectors_t *output)
{
 if(!output)return false;
 const motor_foc_frame_vectors_t value=input?*input:(motor_foc_frame_vectors_t){0};
 *output=(motor_foc_frame_vectors_t){0};
 if(!input || !motor_float_finite(delta) || fabsf(delta)>.02f || !motor_float_finite(current_limit) || current_limit<=0 ||
    !motor_float_finite(voltage_limit) || voltage_limit<=0 || !motor_float_finite(value.reference_d) || !motor_float_finite(value.reference_q) ||
    !motor_float_finite(value.integral_d) || !motor_float_finite(value.integral_q) ||
    !within(value.reference_d,value.reference_q,current_limit) ||
    !within(value.integral_d,value.integral_q,voltage_limit))return false;
 if(delta==0){*output=value;return true;}
 // |delta|<=.02：截断误差分别小于9e-14与3e-16，仍保留双精度中间量。
 const double x=delta,square=x*x;
 const double cosine=1+square*(-.5+square*(1.0/24)),sine=x*(1+square*(-1.0/6+square*(1.0/120)));
 rotate(value.reference_d,value.reference_q,cosine,sine,current_limit,&output->reference_d,&output->reference_q);
 rotate(value.integral_d,value.integral_q,cosine,sine,voltage_limit,&output->integral_d,&output->integral_q);
 return true;
}
