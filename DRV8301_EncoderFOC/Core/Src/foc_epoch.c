#include "foc_epoch.h"
#include <tim.h>
static bool epoch_owned;
#if FOC_ENABLE_TRIGGER_PROBE
static bool trigger_owned;
static uint32_t trigger_saved_cr2;
static bool trigger_configuration(void)
{
  return epoch_owned && trigger_owned &&
    (RCC->APB1LENR&(RCC_APB1LENR_TIM2EN|RCC_APB1LENR_TIM5EN))==(RCC_APB1LENR_TIM2EN|RCC_APB1LENR_TIM5EN) &&
    TIM2->CR1==TIM_CR1_CEN && TIM2->CR2==0U && TIM2->SMCR==(TIM_TS_ITR0|TIM_SLAVEMODE_RESET) &&
    TIM2->PSC==0U && TIM2->ARR==UINT32_MAX && TIM2->DIER==0U && TIM2->CCER==0U &&
    TIM5->CR1==TIM_CR1_CEN && TIM5->CR2==0U && TIM5->SMCR==(TIM_TS_ITR0|TIM_SLAVEMODE_EXTERNAL1) &&
    TIM5->PSC==0U && TIM5->ARR==UINT32_MAX && TIM5->DIER==0U && TIM5->CCER==0U &&
    (htim1.Instance->CR1&TIM_CR1_CEN)!=0U &&
    htim1.Instance->CR2==((trigger_saved_cr2&~TIM_CR2_MMS)|TIM_TRGO_OC4REF);
}
static bool trigger_update(volatile uint32_t *event,volatile uint32_t *status)
{
  *status=0U;__DSB();*event=TIM_EGR_UG;
  for (unsigned attempt=0U;attempt<64U;++attempt) {
    __DSB();
    if ((*status&TIM_SR_UIF)!=0U) {*status=0U;__DSB();return (*status&TIM_SR_UIF)==0U;}
  }
  return false;
}
#endif
bool foc_epoch_start(void)
{
  if (epoch_owned || (RCC->APB1LENR&RCC_APB1LENR_TIM2EN)!=0U ||
      (htim1.Instance->CR1&(TIM_CR1_CEN|TIM_CR1_UDIS|TIM_CR1_OPM|TIM_CR1_CMS|TIM_CR1_DIR))!=0U ||
      htim1.Instance->SMCR!=0U || htim1.Instance->PSC!=0U || htim1.Instance->ARR!=5999U ||
      htim1.Instance->RCR!=0U || (htim1.Instance->CR2&TIM_CR2_MMS)!=TIM_TRGO_UPDATE ||
      htim1.Instance->CCER!=0U || (htim1.Instance->BDTR&TIM_BDTR_MOE)!=0U ||
      htim8.Instance->CCER!=0U || (htim8.Instance->BDTR&TIM_BDTR_MOE)!=0U) return false;
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM2_FORCE_RESET();
  __HAL_RCC_TIM2_RELEASE_RESET();
  TIM2->CR1=TIM2->CR2=TIM2->SMCR=TIM2->DIER=TIM2->CCER=0U;
  TIM2->PSC=0U;
  TIM2->ARR=UINT32_MAX;
  TIM2->EGR=TIM_EGR_UG;
  TIM2->SR=TIM2->CNT=0U;
  TIM2->SMCR=TIM_TS_ITR0|TIM_SLAVEMODE_EXTERNAL1;
  SET_BIT(TIM2->CR1,TIM_CR1_CEN);
  epoch_owned=true;
  return true;
}
bool foc_epoch_snapshot(uint32_t *period)
{
  if (!period) return false;
  *period=0U;
#if FOC_ENABLE_TRIGGER_PROBE
  if (trigger_owned) {
    if (!trigger_configuration()) return false;
    const uint32_t count=TIM5->CNT;
    if (!count) return false;
    *period=count-1U;
    return true;
  }
#endif
#if FOC_SAME_FRAME_DRY || MESC_CONTROL_ADC_DRY
  if(!epoch_owned || (RCC->APB1LENR&RCC_APB1LENR_TIM2EN)==0U)return false;
  uint32_t changed=TIM2->CR1^TIM_CR1_CEN;
  changed|=TIM2->CR2;changed|=TIM2->SMCR^(TIM_TS_ITR0|TIM_SLAVEMODE_EXTERNAL1);
  changed|=TIM2->PSC;changed|=TIM2->ARR^UINT32_MAX;changed|=TIM2->DIER;changed|=TIM2->CCER;
  changed|=(htim1.Instance->CR1&TIM_CR1_CEN)^TIM_CR1_CEN;
  changed|=(htim1.Instance->CR2&TIM_CR2_MMS)^TIM_TRGO_UPDATE;
  if(changed)return false;
#else
  if (!epoch_owned || (RCC->APB1LENR&RCC_APB1LENR_TIM2EN)==0U ||
      TIM2->CR1!=TIM_CR1_CEN || TIM2->CR2!=0U || TIM2->SMCR!=(TIM_TS_ITR0|TIM_SLAVEMODE_EXTERNAL1) ||
      TIM2->PSC!=0U || TIM2->ARR!=UINT32_MAX || TIM2->DIER!=0U || TIM2->CCER!=0U ||
      (htim1.Instance->CR1&TIM_CR1_CEN)==0U || (htim1.Instance->CR2&TIM_CR2_MMS)!=TIM_TRGO_UPDATE) return false;
#endif
  *period=TIM2->CNT;
  return true;
}
void foc_epoch_stop(void)
{
  if (!epoch_owned) return;
#if FOC_ENABLE_TRIGGER_PROBE
  if (trigger_owned) {
    CLEAR_BIT(htim1.Instance->CR1,TIM_CR1_CEN);
    CLEAR_BIT(TIM5->CR1,TIM_CR1_CEN);
    __HAL_RCC_TIM5_FORCE_RESET();
    __HAL_RCC_TIM5_RELEASE_RESET();
    __HAL_RCC_TIM5_CLK_DISABLE();
    htim1.Instance->CR2=trigger_saved_cr2;
    trigger_owned=false;
  }
#endif
  CLEAR_BIT(TIM2->CR1,TIM_CR1_CEN);
  __HAL_RCC_TIM2_FORCE_RESET();
  __HAL_RCC_TIM2_RELEASE_RESET();
  __HAL_RCC_TIM2_CLK_DISABLE();
  epoch_owned=false;
}
bool foc_epoch_start_trigger(void)
{
#if FOC_ENABLE_TRIGGER_PROBE
  if ((RCC->APB1LENR&RCC_APB1LENR_TIM5EN)!=0U ||
      (htim1.Instance->CR2&0xF00000U)!=0x700000U ||
      (htim1.Instance->CCMR2&0x01007300U)!=0x7000U ||
      !htim1.Instance->CCR4 || htim1.Instance->CCR4>=5999U || !foc_epoch_start()) return false;
  trigger_saved_cr2=htim1.Instance->CR2;
  trigger_owned=true;
  CLEAR_BIT(TIM2->CR1,TIM_CR1_CEN);
  TIM2->SMCR=0U;
  __HAL_RCC_TIM5_CLK_ENABLE();
  __HAL_RCC_TIM5_FORCE_RESET();
  __HAL_RCC_TIM5_RELEASE_RESET();
  TIM5->CR1=TIM5->CR2=TIM5->SMCR=TIM5->DIER=TIM5->CCER=0U;
  TIM5->PSC=0U;TIM5->ARR=UINT32_MAX;
  if (!trigger_update(&TIM2->EGR,&TIM2->SR) || !trigger_update(&TIM5->EGR,&TIM5->SR)) {
    foc_epoch_stop();return false;
  }
  TIM2->CNT=TIM5->CNT=0U;
  TIM2->SMCR=TIM_TS_ITR0|TIM_SLAVEMODE_RESET;
  TIM5->SMCR=TIM_TS_ITR0|TIM_SLAVEMODE_EXTERNAL1;
  htim1.Instance->CR2=(trigger_saved_cr2&~TIM_CR2_MMS)|TIM_TRGO_OC4REF;
  SET_BIT(TIM2->CR1,TIM_CR1_CEN);
  SET_BIT(TIM5->CR1,TIM_CR1_CEN);
  return true;
#else
  return false;
#endif
}
bool foc_epoch_trigger_read(foc_epoch_trigger_t *record)
{
  if (!record) return false;
  *record=(foc_epoch_trigger_t){0};
#if FOC_ENABLE_TRIGGER_PROBE
  if (!trigger_configuration()) return false;
  record->pulse_before=TIM5->CNT;
  record->counter_before=(uint16_t)htim1.Instance->CNT;
  record->elapsed=TIM2->CNT;
  record->counter_after=(uint16_t)htim1.Instance->CNT;
  record->pulse_after=TIM5->CNT;
  const uint32_t target=htim1.Instance->CCR4;
  record->valid=trigger_configuration() && record->pulse_before && record->pulse_before==record->pulse_after &&
    record->counter_after>=record->counter_before && record->counter_after<6000U &&
    record->counter_before>=target && record->elapsed<=record->counter_after &&
    record->counter_after-record->elapsed>=target &&
    record->counter_before<=record->elapsed+target+64U;
#endif
  return record->valid;
}
