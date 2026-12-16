#ifndef MOTOR_BEMF_FILTER_GAIN_50HZ_H
#define MOTOR_BEMF_FILTER_GAIN_50HZ_H
#include <stdint.h>
#include <string.h>
_Static_assert(sizeof(float)==sizeof(uint32_t),"精确系数表要求32位float");
extern const uint8_t motor_bemf_filter_gain_50hz_correction[801];
/* 索引须为两段有效时长之和减47600，范围0..800；线性位预测加精确残差。 */
static inline float motor_bemf_filter_gain_50hz_lookup(uint32_t index)
{
 const uint32_t bits=1014713555U+((681U*index)>>1)+motor_bemf_filter_gain_50hz_correction[index];
 float gain;memcpy(&gain,&bits,sizeof(gain));return gain;
}
#endif
