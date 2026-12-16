#ifndef MOTOR_ANGLE_DIFFERENCE_H
#define MOTOR_ANGLE_DIFFERENCE_H
#include <math.h>
#include "motor_float_finite.h"
/* 一圈内与remainderf逐位一致，其他范围保留原库处理及半圈平局规则。 */
static inline float motor_angle_difference(float value)
{
 const float pi=3.14159265358979323846f,tau=6.28318530717958647692f;
 if(fabsf(value)>tau || !motor_float_finite(value))return remainderf(value,tau);
 const float original=value;
 if(value>pi)value-=tau;
 else if(value<-pi)value+=tau;
 return value==0?copysignf(0,original):value;
}
#endif
