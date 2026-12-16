#include "mesc_hold_voltage.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include <stdio.h>

enum {
  CAPACITY=30000, POINTS=64, STABLE_START=10000, DWELL=220, TAIL_GUARD=28
};
typedef struct {
  uint16_t compare, begin, end;
} hold_voltage_interval_t;

static volatile uint16_t hold_voltage_u[CAPACITY] __attribute__((section(".dma_buffer"),aligned(32)));
static volatile uint16_t hold_voltage_v[CAPACITY] __attribute__((section(".dma_buffer"),aligned(32)));
static hold_voltage_interval_t samples[POINTS];
static unsigned points,last_count;
static bool owned,stopped,bad;

static uint16_t compare_at(unsigned point)
{
  return (uint16_t)(point<24U ? 40U+point*1810U/23U :
    3420U+(point-24U)*2530U/39U);
}

static void stop_trigger(void)
{
  TIM4->SMCR=0U;
  CLEAR_BIT(TIM4->CR1,TIM_CR1_CEN);
  stopped=true;
}

bool mesc_hold_voltage_start(void)
{
  if (owned || (htim1.Instance->CR1&TIM_CR1_CEN) ||
      htim1.Instance->CCER || (htim1.Instance->BDTR&TIM_BDTR_MOE)) return false;
  points=last_count=0;
  stopped=bad=false;
  owned=true;
  HAL_NVIC_DisableIRQ(DMA1_Stream0_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Stream1_IRQn);
  __HAL_RCC_TIM4_FORCE_RESET();
  __HAL_RCC_TIM4_RELEASE_RESET();
  TIM4->CR1=TIM_CR1_OPM;
  TIM4->PSC=0U;
  TIM4->ARR=5999U;
  TIM4->CCR4=compare_at(0);
  TIM4->CCMR2=(TIM_OCMODE_PWM2<<8U)|TIM_CCMR2_OC4PE;
  TIM4->CR2=TIM_TRGO_OC4REF;
  TIM4->EGR=TIM_EGR_UG;
  TIM4->SR=0U;
  TIM4->SMCR=TIM_TS_ITR0|TIM_SLAVEMODE_COMBINED_RESETTRIGGER;

  const bool started=HAL_ADC_Start_DMA(&hadc2,(uint32_t *)hold_voltage_v,CAPACITY)==HAL_OK &&
    HAL_ADC_Start_DMA(&hadc1,(uint32_t *)hold_voltage_u,CAPACITY)==HAL_OK;
  __HAL_ADC_DISABLE_IT(&hadc1,ADC_IT_OVR);
  __HAL_ADC_DISABLE_IT(&hadc2,ADC_IT_OVR);
  if (!started) {
    bad=true;
    stop_trigger();
  }
  return started;
}

void mesc_hold_voltage_poll(bool active)
{
  if (!owned) return;
  const unsigned u=CAPACITY-DMA1_Stream0->NDTR,v=CAPACITY-DMA1_Stream1->NDTR;
  last_count=u<v?u:v;
  if (!active) {
    stop_trigger();
    const bool done1=HAL_ADC_Stop_DMA(&hadc1)==HAL_OK;
    const bool done2=HAL_ADC_Stop_DMA(&hadc2)==HAL_OK;
    bad=bad || !done1 || !done2 || u!=v;
    owned=false;
    return;
  }
  if (stopped) return;
  if (last_count>=CAPACITY-64U ||
      ((hadc1.Instance->ISR|hadc2.Instance->ISR)&ADC_FLAG_OVR) ||
      (DMA1->LISR&(DMA_LISR_TEIF0|DMA_LISR_FEIF0|DMA_LISR_DMEIF0|
                  DMA_LISR_TEIF1|DMA_LISR_FEIF1|DMA_LISR_DMEIF1))) {
    bad=true;
    stop_trigger();
    return;
  }
  if (last_count<STABLE_START+points*DWELL) return;
  if (points) samples[points-1].end=(uint16_t)(last_count-TAIL_GUARD);
  if (points==POINTS) {
    stop_trigger();
    return;
  }
  const uint16_t compare=compare_at(points);
  TIM4->CCR4=compare;
  samples[points]=(hold_voltage_interval_t){compare,(uint16_t)(last_count+TAIL_GUARD),0U};
  ++points;
}

void mesc_hold_voltage_dump(unsigned vdda_mv)
{
  char line[140];
  const unsigned complete=points && samples[points-1].end?points:points?points-1U:0U;
  for (unsigned i=0; i<complete; ++i) {
    const hold_voltage_interval_t s=samples[i];
    if (s.end<=s.begin || s.end>last_count) {bad=true;break;}
    unsigned u=0,v=0;
    for (unsigned n=s.begin;n<s.end;++n) {u+=hold_voltage_u[n];v+=hold_voltage_v[n];}
    const int length=snprintf(line,sizeof(line),"HOLDUV ROW %u %u %u %u %u %u\r\n",
      i,s.compare,s.begin,s.end,u,v);
    HAL_UART_Transmit(&huart3,(const uint8_t *)line,(uint16_t)length,100U);
  }
  const int length=snprintf(line,sizeof(line),"HOLDUV DONE points=%u dma_samples=%u bad=%u vdda_mv=%u\r\n",
    complete,last_count,(unsigned)bad,vdda_mv);
  HAL_UART_Transmit(&huart3,(const uint8_t *)line,(uint16_t)length,100U);
}
