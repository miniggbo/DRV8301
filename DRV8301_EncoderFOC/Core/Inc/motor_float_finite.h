#ifndef MOTOR_FLOAT_FINITE_H
#define MOTOR_FLOAT_FINITE_H
#include <stdbool.h>
#include <stdint.h>
#include <float.h>
#include <math.h>
static inline __attribute__((always_inline)) bool motor_float_finite(float value)
{
#if FOC_SAME_FRAME_DRY || MESC_ADC_DRY
  _Static_assert(sizeof(float)==sizeof(uint32_t) && FLT_RADIX==2 && FLT_MANT_DIG==24 && FLT_MAX_EXP==128,"仅支持IEEE二进制单精度");
  const union {float value;uint32_t bits;} sample={.value=value};
  return (sample.bits&UINT32_C(0x7f800000))!=UINT32_C(0x7f800000);
#else
  return isfinite(value);
#endif
}
#endif
