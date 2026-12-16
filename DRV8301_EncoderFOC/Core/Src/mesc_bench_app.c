#include "main.h"
#include "usart.h"
#if MESC_CONTROL_BENCH_DRY
#include "mesc_bridge_bench.h"
#elif !MESC_CONTROL_ADC_DRY
#include "mesc_bench.h"
#endif
#include "motor_timing.h"
#include "mesc_probe_profile.h"
#include <stdio.h>
#if MESC_ADC_DRY
#include "mesc_adc.h"
#include "foc_run.h"
#if MESC_CONTROL_ADC_DRY
uint32_t mesc_adc_clock(void){return DWT->CYCCNT;}
#endif
bool mesc_adc_dump(void)
{
 const bool dumped=foc_run_dump();if(foc_run_active())return dumped;
 mesc_adc_result_t r;mesc_adc_result(&r);char text[300];
 const int length=snprintf(text,sizeof(text),
#if MESC_BRIDGE_PROBE
  MESC_PROBE_NAME "_ADC input=REAL_UV source=EXECUTION_MODEL records=%lu math=%lu valid=%lu low=%lu stage=%lu fault=%u plans=%lu math_max=%lu saturated=%lu takeover=0 model_dt=%u model_soft_ma=%u"
#if MESC_BRIDGE_ROTATE
  " open=%lu command_mhz=%lu"
#endif
  "\r\n",
#elif MESC_BRIDGE_PWM_DRY
  "MESC_BRIDGE_ADC input=REAL_UV bridge=OFF voltage=NOT_APPLIED records=%lu math=%lu valid=%lu low=%lu stage=%lu fault=%u plans=%lu math_max=%lu saturated=%lu takeover=0\r\n",
#else
  "MESC_ADC_DRY input=REAL_UV voltage=SYNTHETIC_SHADOW records=%lu math=%lu valid=%lu low=%lu stage=%lu fault=%u plans=%lu math_max=%lu saturated=%lu takeover=0\r\n",
#endif
  (unsigned long)r.records,(unsigned long)r.math_frames,(unsigned long)r.valid_frames,
  (unsigned long)r.low_frames,(unsigned long)r.stage,r.fault?1U:0U,(unsigned long)r.plans,(unsigned long)r.math_max,(unsigned long)r.saturated
#if MESC_BRIDGE_PROBE
  ,r.model_deadtime_ticks,r.model_soft_current_ma
#if MESC_BRIDGE_ROTATE
  ,(unsigned long)r.open_frames,(unsigned long)r.command_millihz
#endif
#endif
  );
 if(length>0 && length<(int)sizeof(text))HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
 return dumped;
}
#endif
void foc_run_baseline_app(void);
static bool power_locked(void)
{
 return SystemCoreClock==MOTOR_CORE_CLOCK_HZ && (TIM1->CR1&TIM_CR1_CEN)==0 &&
  TIM1->CCER==0 && (TIM1->BDTR&TIM_BDTR_MOE)==0 && (TIM8->CR1&TIM_CR1_CEN)==0 &&
  TIM8->CCER==0 && (TIM8->BDTR&TIM_BDTR_MOE)==0 &&
  (DRV1_EN_GATE_GPIO_Port->ODR&DRV1_EN_GATE_Pin)==0 && (DRV1_EN_GATE_GPIO_Port->IDR&DRV1_EN_GATE_Pin)==0 &&
  (DRV2_EN_GATE_GPIO_Port->ODR&DRV2_EN_GATE_Pin)==0 && (DRV2_EN_GATE_GPIO_Port->IDR&DRV2_EN_GATE_Pin)==0;
}
#if !MESC_CONTROL_ADC_DRY
static uint32_t clock_read(void){return DWT->CYCCNT;}
#endif
static void disable_outputs(void)
{
 HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port,DRV1_EN_GATE_Pin,GPIO_PIN_RESET);
 HAL_GPIO_WritePin(DRV2_EN_GATE_GPIO_Port,DRV2_EN_GATE_Pin,GPIO_PIN_RESET);
 TIM1->CCER=0;TIM8->CCER=0;TIM1->BDTR&=~TIM_BDTR_MOE;TIM8->BDTR&=~TIM_BDTR_MOE;
 TIM1->CR1&=~TIM_CR1_CEN;TIM8->CR1&=~TIM_CR1_CEN;
}
void foc_run_app(void)
{
 disable_outputs();
#if MESC_BRIDGE_PROBE
 char text[200];
 const int length=snprintf(text,sizeof(text),MESC_PROBE_NAME " input=REAL_UV no_autostart=1 dry_lock=%u locked=%u\r\n",FOC_INDUCTANCE_DRY?1U:0U,power_locked()?1U:0U);
#elif MESC_BRIDGE_PWM_DRY
 char text[200];
 const int length=snprintf(text,sizeof(text),"MESC_BRIDGE_PWM_DRY input=REAL_UV ccr_updates=REAL bridge=OFF no_fake_warmup=1 locked=%u POWER_DISABLED\r\n",power_locked()?1U:0U);
#elif MESC_CONTROL_PWM_DRY
 char text[210];
 const int length=snprintf(text,sizeof(text),"MESC_CONTROL_PWM_DRY input=REAL_UV ccr_updates=REAL source=SYNTHETIC warmup=SIMULATED_NO_INTERVAL raw_archive=0 locked=%u POWER_DISABLED\r\n",power_locked()?1U:0U);
#elif MESC_CONTROL_ADC_DRY
 char text[180];
 const int length=snprintf(text,sizeof(text),"MESC_CONTROL_ADC_DRY input=REAL_UV plans=SHADOW_ONLY ccr_writes=0 simulated_compare=1500 locked=%u POWER_DISABLED\r\n",power_locked()?1U:0U);
#elif MESC_CONTROL_BENCH_DRY
 mesc_bridge_bench_result_t result;
 const bool passed=mesc_bridge_bench_run(clock_read,power_locked,&result);
 disable_outputs();char text[360];
 const int length=snprintf(text,sizeof(text),"MESC_CONTROL_BENCH powered=0 bridge=SIMULATED stimulus=ANALYTIC pass=%u frames=%lu track=%lu changes=%lu max_cycles=%lu fault=%u locked=%u takeover=0\r\n",
  passed?1U:0U,(unsigned long)result.frames,(unsigned long)result.track_frames,(unsigned long)result.source_changes,
  (unsigned long)result.maximum_cycles,result.fault_reason,power_locked()?1U:0U);
#else
 mesc_bench_result_t result;
 const bool passed=mesc_bench_run(clock_read,power_locked,&result);
 disable_outputs();char text[224];
 const int length=snprintf(text,sizeof(text),"MESC_BENCH powered=0 synthetic=1 pass=%u frames=%lu track=%lu max_cycles=%lu budget=6000 core=%lu locked=%u\r\n",
  passed?1U:0U,(unsigned long)result.frames,(unsigned long)result.track_frames,
  (unsigned long)result.maximum_cycles,(unsigned long)SystemCoreClock,power_locked()?1U:0U);
#endif
 if(length>0 && length<(int)sizeof(text))HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
 foc_run_baseline_app();
}
