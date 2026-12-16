#include "foc_pwm_probe.h"
#include "motor_timing.h"
#include <tim.h>
#include <adc.h>
#include <foc_current.h>
static bool safe(void)
{
  return htim1.Instance->CCER==0U && (htim1.Instance->BDTR&TIM_BDTR_MOE)==0U &&
    htim8.Instance->CCER==0U && (htim8.Instance->BDTR&TIM_BDTR_MOE)==0U &&
    (DRV1_EN_GATE_GPIO_Port->IDR&DRV1_EN_GATE_Pin)==0U &&
    (DRV2_EN_GATE_GPIO_Port->IDR&DRV2_EN_GATE_Pin)==0U &&
    (USER_KEY4_N_GPIO_Port->IDR&USER_KEY4_N_Pin)!=0U &&
    (DRV1_NFAULT_GPIO_Port->IDR&DRV1_NFAULT_Pin)!=0U;
}
static bool mode_valid(void)
{
  return (htim1.Instance->CR1&(TIM_CR1_CMS|TIM_CR1_DIR|TIM_CR1_UDIS|TIM_CR1_OPM))==0U &&
    htim1.Instance->SMCR==0U && htim1.Instance->PSC==0U && htim1.Instance->ARR==5999U &&
    htim1.Instance->RCR==0U && htim1.Instance->DIER==0U &&
    (htim1.Instance->CCMR1&0x0101FFFFU)==0x6868U &&
    (htim1.Instance->CCMR2&0x000100FFU)==0x68U;
}
static bool update(void)
{
  htim1.Instance->SR=0U;
  __DSB();
  htim1.Instance->EGR=TIM_EGR_UG;
  for (unsigned attempt=0U;attempt<64U;++attempt) {
    __DSB();
    if ((htim1.Instance->SR&TIM_SR_UIF)!=0U) {
      htim1.Instance->SR=0U;
      __DSB();
      return (htim1.Instance->SR&TIM_SR_UIF)==0U;
    }
  }
  return false;
}
bool foc_pwm_probe_run(foc_pwm_probe_result_t *result)
{
  if (!result) return false;
  *result=(foc_pwm_probe_result_t){0};
  if (foc_current_active() || SystemCoreClock!=MOTOR_CORE_CLOCK_HZ || !safe() || !mode_valid() ||
      (RCC->APB1LENR&RCC_APB1LENR_TIM2EN)!=0U || (htim1.Instance->CR1&TIM_CR1_CEN)!=0U ||
      (htim1.Instance->CR2&TIM_CR2_MMS)!=TIM_TRGO_UPDATE ||
      htim1.Instance->CCR1 || htim1.Instance->CCR2 || htim1.Instance->CCR3) {
    result->reason=FOC_PWM_PROBE_REFUSED;return false;
  }
  if (HAL_ADCEx_InjectedStop_IT(&hadc1)!=HAL_OK || HAL_ADCEx_InjectedStop(&hadc2)!=HAL_OK) {
    result->reason=FOC_PWM_PROBE_ADC;return false;
  }
  const uint32_t saved_cr2=htim1.Instance->CR2;
  const uint32_t sources[3]={TIM_TRGO_OC1REF,TIM_TRGO_OC2REF,TIM_TRGO_OC3REF};
  const uint16_t pattern[6]={900U,4200U,1100U,3900U,1300U,3500U};
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM2_FORCE_RESET();
  __HAL_RCC_TIM2_RELEASE_RESET();
  for (unsigned channel=0U;channel<3U && !result->reason;++channel) {
    CLEAR_BIT(htim1.Instance->CR1,TIM_CR1_CEN);
    TIM2->CR1=0U;
    htim1.Instance->CCR1=htim1.Instance->CCR2=htim1.Instance->CCR3=0U;
    volatile uint32_t *compare=channel==0U?&htim1.Instance->CCR1:channel==1U?&htim1.Instance->CCR2:&htim1.Instance->CCR3;
    *compare=pattern[0];
    htim1.Instance->CNT=0U;
    if (!update()) {result->reason=FOC_PWM_PROBE_UPDATE;break;}
    htim1.Instance->CR2=(saved_cr2&~TIM_CR2_MMS)|sources[channel];
    TIM2->CR1=TIM2->CR2=TIM2->SMCR=TIM2->DIER=TIM2->CCER=0U;
    TIM2->PSC=0U;TIM2->ARR=UINT32_MAX;TIM2->EGR=TIM_EGR_UG;
    TIM2->SR=TIM2->CNT=0U;TIM2->SMCR=TIM_TS_ITR0|TIM_SLAVEMODE_GATED;
    const uint32_t begin=DWT->CYCCNT;
    SET_BIT(TIM2->CR1,TIM_CR1_CEN);
    SET_BIT(htim1.Instance->CR1,TIM_CR1_CEN);
    uint32_t previous_total=0U,previous_counter=0U;
    unsigned sample=0U;
    bool ready=true;
    for (unsigned attempt=0U;attempt<65536U && sample<6U;++attempt) {
      const uint32_t now=DWT->CYCCNT;
      if (now-begin>MOTOR_CORE_CLOCK_HZ/1000U) {result->reason=FOC_PWM_PROBE_TIMEOUT;break;}
      if (!safe() || !mode_valid() || (htim1.Instance->CR2&TIM_CR2_MMS)!=sources[channel] ||
          TIM2->SMCR!=(TIM_TS_ITR0|TIM_SLAVEMODE_GATED) || TIM2->CR1!=TIM_CR1_CEN ||
          TIM2->PSC!=0U || TIM2->ARR!=UINT32_MAX || TIM2->DIER!=0U || TIM2->CCER!=0U) {
        result->reason=FOC_PWM_PROBE_SAFETY;break;
      }
      const uint32_t before=htim1.Instance->CNT;
      if (!ready) {if (before<previous_counter) ready=true;else continue;}
      if (before<(uint32_t)pattern[sample]+600U || before>(uint32_t)pattern[sample]+1200U) continue;
      const uint32_t total=TIM2->CNT;
      __DSB();
      const uint32_t after=htim1.Instance->CNT;
      if (after<before || after>=5800U) {result->reason=FOC_PWM_PROBE_SAFETY;break;}
      foc_pwm_probe_record_t *record=&result->records[result->count++];
      const uint32_t measured=total-previous_total;
      *record=(foc_pwm_probe_record_t){.cycle=now,.total=total,.measured=sample?measured:0U,
        .expected=pattern[sample],.counter=(uint16_t)after,.channel=(uint8_t)(channel+1U),
        .index=(uint8_t)sample,.valid=sample!=0U};
      if (sample && (measured+2U<pattern[sample] || measured>(uint32_t)pattern[sample]+2U)) {
        record->valid=false;result->reason=FOC_PWM_PROBE_WIDTH;break;
      }
      previous_total=total;previous_counter=after;ready=false;
      if (++sample<6U) {
        *compare=pattern[sample];
        __DSB();
        const uint32_t written=htim1.Instance->CNT;
        if (*compare!=pattern[sample] || written<after || written>=5800U) {
          result->reason=FOC_PWM_PROBE_SAFETY;break;
        }
      }
    }
    if (sample<6U && !result->reason) result->reason=FOC_PWM_PROBE_TIMEOUT;
  }
  // 先停主定时器，再释放测量资源；任何路径都不打开驱动。
  CLEAR_BIT(htim1.Instance->CR1,TIM_CR1_CEN);
  CLEAR_BIT(htim1.Instance->BDTR,TIM_BDTR_MOE);htim1.Instance->CCER=0U;
  CLEAR_BIT(htim8.Instance->BDTR,TIM_BDTR_MOE);htim8.Instance->CCER=0U;
  HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port,DRV1_EN_GATE_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(DRV2_EN_GATE_GPIO_Port,DRV2_EN_GATE_Pin,GPIO_PIN_RESET);
  TIM2->CR1=0U;
  __HAL_RCC_TIM2_FORCE_RESET();
  __HAL_RCC_TIM2_RELEASE_RESET();
  __HAL_RCC_TIM2_CLK_DISABLE();
  htim1.Instance->CR2=saved_cr2;
  htim1.Instance->CCR1=htim1.Instance->CCR2=htim1.Instance->CCR3=0U;
  htim1.Instance->CNT=0U;
  result->restored=update();
  if (!result->restored && !result->reason) result->reason=FOC_PWM_PROBE_RESTORE;
  return result->reason==0U;
}
