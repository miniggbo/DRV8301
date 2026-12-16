#ifndef MOTOR_EMF_NORM_H
#define MOTOR_EMF_NORM_H
#include <math.h>
static inline float motor_emf_norm(float a,float b,float threshold)
{
  const float x=fabsf(a),y=fabsf(b);
  if (x==0 && y==0) return 0;
  // 主量平方正常，微小分量不影响门限；阈值邻域保留原hypot判定。
  if (x<=1e8f && y<=1e8f && (x>=1e-8f || y>=1e-8f)) {
    const float norm=sqrtf(a*a+b*b);
    if (fabsf(norm-threshold)>threshold*.00001f) return norm;
  }
  return hypotf(a,b);
}
#endif
