#ifndef FOC_ADC_RANK1_H
#define FOC_ADC_RANK1_H
#include <adc.h>
/* 调用前保留原ADC状态/模式门；完整断言构建仍走原HAL参数检查。 */
static inline __attribute__((always_inline)) uint16_t foc_adc_read_rank1(ADC_HandleTypeDef *adc)
{
#ifdef USE_FULL_ASSERT
  return (uint16_t)HAL_ADCEx_InjectedGetValue(adc,ADC_INJECTED_RANK_1);
#else
  return (uint16_t)adc->Instance->JDR1;
#endif
}
#endif
