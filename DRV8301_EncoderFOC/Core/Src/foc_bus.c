#include "foc_bus.h"
#include "motor_timing.h"
#include "motor_foc_memory.h"
#include <adc.h>
#include <foc_current.h>
#include <usart.h>
#include <stdio.h>
extern volatile uint16_t motor_adc3_dma[2];
extern volatile uint32_t adc3_vdda_mv;
static volatile foc_bus_record_t bus_latest;
static volatile uint32_t bus_version;
static uint32_t bus_window_begin,bus_sequence,bus_reason;
static bool bus_armed;
static volatile bool bus_irq_owned;
static uint32_t bus_irq_period;
#define BUS_DIVISOR (UINT64_C(65535)*18000U)
#define BUS_RECIPROCAL ((UINT64_C(1)<<46)/BUS_DIVISOR)
#define BUS_NUMERATOR_MAX (UINT64_C(65535)*3600U*168000U+BUS_DIVISOR/2U)
_Static_assert(BUS_NUMERATOR_MAX<(UINT64_C(1)<<46),"母线倒数误差须小于1");
_Static_assert(BUS_NUMERATOR_MAX<=UINT64_MAX/BUS_RECIPROCAL,"母线倒数乘积不得溢出");
static uint32_t bus_millivolts(uint16_t raw,uint32_t vdda)
{
  const uint64_t numerator=(uint64_t)raw*vdda*168000U+BUS_DIVISOR/2U;
  uint32_t value=(uint32_t)((numerator*BUS_RECIPROCAL)>>46);
  // 倒数至多低估1；仅在已验证ADC/VDDA范围内使用，保持原整数舍入。
  if(numerator-(uint64_t)value*BUS_DIVISOR>=BUS_DIVISOR)++value;
  return value;
}
static void publish(const foc_bus_record_t *record,uint32_t reason)
{
  ++bus_version;
  __DMB();
  bus_latest=*record;
  bus_reason=reason;
  __DMB();
  ++bus_version;
}
static void invalidate(uint32_t reason)
{
  const foc_bus_record_t empty={0};
  publish(&empty,reason);
}
static bool configuration_valid(void)
{
  const uint32_t mask=BDMA_CCR_EN|BDMA_CCR_CIRC|BDMA_CCR_MINC|BDMA_CCR_PINC|BDMA_CCR_DIR|
    BDMA_CCR_MEM2MEM|BDMA_CCR_DBM|BDMA_CCR_PSIZE|BDMA_CCR_MSIZE;
  const uint32_t expected=BDMA_CCR_EN|BDMA_CCR_CIRC|BDMA_CCR_MINC|BDMA_CCR_PSIZE_0|BDMA_CCR_MSIZE_0;
  const uint32_t sequence_mask=ADC_SQR1_L|ADC_SQR1_SQ1|ADC_SQR1_SQ2;
  const uint32_t adc_mask=ADC_CFGR_RES|ADC_CFGR_DMNGT|ADC_CFGR_CONT|ADC_CFGR_EXTEN|ADC_CFGR_DISCEN;
  return SystemCoreClock==MOTOR_CORE_CLOCK_HZ && (SCB->CCR&SCB_CCR_DC_Msk)==0U &&
    (DMAMUX2_Channel0->CCR&(DMAMUX_CxCR_DMAREQ_ID|DMAMUX_CxCR_SE))==BDMA_REQUEST_ADC3 &&
    (hadc3.Instance->SQR1&sequence_mask)==(1U|(1U<<ADC_SQR1_SQ2_Pos)) &&
    (hadc3.Instance->CFGR&adc_mask)==(ADC_CFGR_CONT|ADC_CONVERSIONDATA_DMA_CIRCULAR) &&
    (hadc3.Instance->CFGR2&(ADC_CFGR2_ROVSE|ADC_CFGR2_LSHIFT))==0U &&
    (BDMA_Channel0->CCR&mask)==expected && BDMA_Channel0->CNDTR<=2U &&
    BDMA_Channel0->CPAR==(uint32_t)(uintptr_t)&hadc3.Instance->DR &&
    BDMA_Channel0->CM0AR==(uint32_t)(uintptr_t)motor_adc3_dma;
}
static void poll_delivery(uint32_t maximum_window)
{
  if (!configuration_valid()) {bus_armed=false;invalidate(FOC_BUS_CONFIG);return;}
  const uint32_t begin=DWT->CYCCNT;
  const uint32_t flags=BDMA->ISR;
  if ((flags&BDMA_ISR_TEIF0)!=0U || (hadc3.Instance->ISR&ADC_ISR_OVR)!=0U) {
    bus_armed=false;invalidate(FOC_BUS_ERROR);return;
  }
  if (!bus_armed) {
    BDMA->IFCR=BDMA_IFCR_CTCIF0;
    __DMB();
    bus_window_begin=begin;bus_armed=true;invalidate(FOC_BUS_WARMUP);return;
  }
  if ((flags&BDMA_ISR_TCIF0)==0U) {invalidate(FOC_BUS_NO_NEW);return;}
  __DMB();
  const uint16_t raw=motor_adc3_dma[1];
  const uint32_t vdda=adc3_vdda_mv;
  __DMB();
  const uint32_t end=DWT->CYCCNT;
  const uint32_t oldest=bus_window_begin;
  const bool error=(BDMA->ISR&BDMA_ISR_TEIF0)!=0U || (hadc3.Instance->ISR&ADC_ISR_OVR)!=0U;
  BDMA->IFCR=BDMA_IFCR_CTCIF0;
  __DMB();
  bus_window_begin=end;
  if (error) {bus_armed=false;invalidate(FOC_BUS_ERROR);return;}
  if (end-oldest>maximum_window) {invalidate(FOC_BUS_WINDOW);return;}
  if (!raw || raw==UINT16_MAX || vdda<2700U || vdda>3600U) {invalidate(FOC_BUS_RANGE);return;}
  const uint32_t mv=bus_millivolts(raw,vdda);
  const foc_bus_record_t record={.sequence=++bus_sequence,.delivery_begin=oldest,.delivery_end=end,
    .vdda_mv=vdda,.bus_mv=mv,.raw=raw,.valid=true};
  publish(&record,0U);
}
void foc_bus_poll(void)
{
  if (!bus_irq_owned) poll_delivery(MOTOR_BUS_WINDOW_CYCLES);
}
static void begin_window(uint32_t period)
{
  bus_window_begin=DWT->CYCCNT;
  BDMA->IFCR=BDMA_IFCR_CTCIF0;
  __DSB();
  bus_irq_period=period;
  bus_armed=true;
  invalidate(FOC_BUS_WARMUP);
}
void foc_bus_acquire(uint32_t period)
{
  const uint32_t saved=__get_PRIMASK();
  __disable_irq();
  bus_irq_owned=true;
  begin_window(period);
  __set_PRIMASK(saved);
}
void foc_bus_period_begin(uint32_t period)
{
  const uint32_t saved=__get_PRIMASK();
  __disable_irq();
  if (bus_irq_owned) {
    if (period-bus_irq_period==1U) begin_window(period);
    else {bus_irq_period=period;bus_armed=false;invalidate(FOC_BUS_PERIOD);}
  }
  __set_PRIMASK(saved);
}
void foc_bus_capture(uint32_t period)
{
  if (!bus_irq_owned) return;
  if (period!=bus_irq_period || !bus_armed) {invalidate(FOC_BUS_PERIOD);return;}
  poll_delivery(MOTOR_FOC_PERIOD_CYCLES);
  bus_armed=false;
}
void foc_bus_release(void)
{
  const uint32_t saved=__get_PRIMASK();
  __disable_irq();
  bus_irq_owned=false;
  bus_armed=false;
  invalidate(FOC_BUS_WARMUP);
  __set_PRIMASK(saved);
}
bool foc_bus_get(uint32_t now,uint32_t age,foc_bus_record_t *out)
{
  if (!out) return false;
  motor_foc_clear(out,sizeof(*out));
  if (!age || age>=0x80000000U) return false;
  const uint32_t version=bus_version;
  if (version&1U) return false;
  __DMB();
  const foc_bus_record_t record=bus_latest;
  __DMB();
  if (version!=bus_version || !record.valid || now-record.delivery_end>=0x80000000U ||
      now-record.delivery_begin>age) return false;
  *out=record;
  return true;
}
bool foc_bus_dump(void)
{
  if (foc_current_active()) return false;
  const uint32_t now=DWT->CYCCNT;
  foc_bus_record_t record;
  const bool valid=foc_bus_get(now,MOTOR_BUS_WINDOW_CYCLES,&record);
  const uint32_t reason=valid?0U:bus_reason?bus_reason:FOC_BUS_READ_REJECTED;
  char text[320];
  const int length=snprintf(text,sizeof(text),"BUS1 valid=%u reason=%lu seq=%lu raw=%u vdda_mv=%lu bus_mv=%lu delivery=%lu,%lu now=%lu source=ADC3_NOMINAL_DIVIDER vdda_static_boot=1 sample_time_confirmed=0 hardware_qualified=0\r\n",
    valid,(unsigned long)reason,(unsigned long)record.sequence,record.raw,(unsigned long)record.vdda_mv,
    (unsigned long)record.bus_mv,(unsigned long)record.delivery_begin,(unsigned long)record.delivery_end,(unsigned long)now);
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  return true;
}
