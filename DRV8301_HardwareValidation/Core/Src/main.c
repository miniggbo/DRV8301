/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "bdma.h"
#include "dma.h"
#include "fdcan.h"
#include "i2c.h"
#include "quadspi.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "ws2812.h"
#include "foc.h"
#include "drv8301.h"
#include "motor_control_logic.h"
#include "motor_coast.h"
#include "foc_current.h"
#include "foc_run.h"
#include "foc_bus.h"
#include "foc_pwm_probe.h"
#include "motor_current_calibration.h"
#include "motor_timing.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
_Static_assert(MOTOR1_FOC_CURRENT_DIAG == 1U, "480MHz FOC配置必须隔离旧功率入口");

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR1_POLE_PAIRS 7U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint32_t uart_debug;
volatile uint32_t key_gpio_debug;
volatile uint16_t motor_adc1_dma[3] __attribute__((section(".dma_buffer"), aligned(32)));
volatile uint16_t motor_adc2_dma[2] __attribute__((section(".dma_buffer"), aligned(32)));
volatile uint16_t motor_adc3_dma[2] __attribute__((section(".bdma_buffer"), aligned(32)));
volatile uint32_t adc3_vrefint_raw;
volatile uint32_t adc3_vdda_mv;
volatile uint16_t motor1_current_u_offset;
volatile uint16_t motor1_current_v_offset;
static volatile uint16_t motor1_current_raw_u;
static volatile uint16_t motor1_current_raw_v;
volatile bool motor1_current_ready;
volatile int32_t motor1_current_u_delta;
volatile int32_t motor1_current_v_delta;
volatile bool motor1_current_sample_valid;
volatile uint32_t motor1_current_sample_sequence;
static volatile bool motor1_current_calibration_active;
static volatile uint32_t motor1_current_calibration_count;
static volatile uint16_t motor1_current_capture_min[2];
static volatile uint16_t motor1_current_capture_max[2];
static volatile uint32_t motor1_current_calibration_sum_u;
static volatile uint32_t motor1_current_calibration_sum_v;
volatile uint16_t motor1_bemf_raw[3];
volatile uint32_t motor1_adc_frame_sequence;
volatile uint32_t motor1_adc_peer_not_ready;
volatile uint16_t motor1_adc_latency_min = UINT16_MAX;
volatile uint16_t motor1_adc_latency_max;
static bool motor1_adc_regular_fault;
static volatile uint32_t motor1_bemf_last_cross_cycle;
static volatile uint32_t motor1_bemf_sector_cycles;
volatile uint16_t motor1_bemf_samples_from_step;
volatile uint16_t motor1_bemf_samples_last_step;
volatile int8_t motor1_bemf_initial_sign_last_step;
volatile uint8_t motor1_bemf_opposite_peak_last_step;
volatile int32_t motor1_bemf_delta_min;
volatile int32_t motor1_bemf_delta_max;
volatile int32_t motor1_bemf_delta_min_last_step;
volatile int32_t motor1_bemf_delta_max_last_step;
volatile uint8_t motor1_bemf_last_step;
volatile uint16_t motor1_bemf_raw_min[3];
volatile uint16_t motor1_bemf_raw_max[3];
volatile uint16_t motor1_bemf_raw_min_last_step[3];
volatile uint16_t motor1_bemf_raw_max_last_step[3];
static motor_bemf_trace_buffer_t motor1_bemf_trace;
static motor_bemf_trace_buffer_t motor1_voltage_trace[2];
static motor_voltage_trace_timing_t motor1_voltage_timing[2][MOTOR_BEMF_TRACE_CAPACITY];
typedef struct {
  uint32_t cycle, sequence, commutation_cycle;
  uint16_t counter, compare, phase[3];
  uint8_t step;
  bool commutation_valid;
} motor_voltage_early_sample_t;
static motor_voltage_early_sample_t motor1_voltage_early_trace[MOTOR_BEMF_TRACE_CAPACITY];
static volatile uint16_t motor1_voltage_early_count;
static volatile bool motor1_voltage_early_armed;
static volatile uint32_t motor1_commutation_cycle;
#define MOTOR_ADC_BOUNDARY_CAPACITY 12U
typedef struct {
  uint32_t cycle, sequence, peer_sequence, counter, timer_cr1, dma_flags;
  uint32_t remaining1, remaining2, adc_cr1, adc_cr2, pending;
} motor_adc_boundary_sample_t;
static motor_adc_boundary_sample_t motor1_adc_boundary[MOTOR_ADC_BOUNDARY_CAPACITY];
static uint32_t motor1_adc_boundary_valid;
#define MOTOR_ADC_START_EVENT_CAPACITY 8U
typedef struct {
  uint32_t cycle, sequence, peer_sequence, counter, dma_flags, remaining1, remaining2, adc;
  uint32_t hal_cycle, hal_counter, hal_flags, hal_remaining1, hal_remaining2, hal_recorded;
} motor_adc_start_event_t;
static motor_adc_start_event_t motor1_adc_start_events[MOTOR_ADC_START_EVENT_CAPACITY];
static volatile uint32_t motor1_adc_start_event_count;
volatile motor_adc_irq_probe_t motor1_adc_irq_probe[MOTOR_ADC_START_IRQ_CAPACITY];
volatile uint32_t motor1_adc_irq_probe_count;
volatile bool motor1_adc_irq_probe_armed;
static volatile uint32_t motor1_voltage_sequence;
static volatile uint32_t motor1_voltage_peer_sequence;
static volatile uint32_t motor1_voltage_peer_cycle;
static volatile uint32_t motor1_voltage_paired;
static volatile uint32_t motor1_voltage_rejected;
static volatile uint16_t motor1_voltage_peer_raw;
static volatile bool motor1_voltage_peer_valid;
static volatile bool motor1_voltage_idle_capture;
static uint32_t motor1_voltage_run_tick;
volatile motor_dma_irq_profile_sample_t motor1_dma_irq_profile[2][MOTOR_DMA_IRQ_PROFILE_CAPACITY];
volatile uint32_t motor1_dma_irq_profile_count[2];
volatile bool motor1_dma_irq_profile_armed;
static volatile bool motor1_fixed_pwm_active;
static volatile bool motor1_fixed_pwm_session;
static volatile bool motor1_fixed_pwm_done;
static bool motor1_voltage_trace_fixed;
static volatile uint16_t motor1_fixed_pwm_periods;
static uint8_t motor1_fixed_pwm_overcurrent_count;
static uint32_t motor1_fixed_pwm_last_current;
static uint32_t motor1_fixed_pwm_stale_periods;
static uint32_t motor1_fixed_pwm_start_cycle;
static volatile uint32_t motor1_fixed_pwm_elapsed_cycles;
static volatile uint16_t motor1_voltage_counter_min[2] = {UINT16_MAX, UINT16_MAX};
static volatile uint16_t motor1_voltage_counter_max[2];
static volatile uint32_t motor1_voltage_reject_reason[4];
static volatile uint32_t motor1_voltage_reject_stage[4][16];
static motor_coast_buffer_t motor1_coast;
static bool motor1_coast_armed;
static volatile bool motor1_epoch_frames_active;
static volatile uint32_t motor1_epoch_frame_count;
static motor_adc_epoch_snapshot_t motor1_epoch_frames[MOTOR_ADC_EPOCH_CAPACITY];
volatile uint16_t motor1_bemf_next_commutate_sample;
volatile uint8_t motor1_bemf_opposite_count;
volatile uint8_t motor1_bemf_expected_count;
volatile int8_t motor1_bemf_initial_sign;
volatile uint8_t motor1_sensorless_lock_count;
volatile bool motor1_bemf_crossed;
volatile bool motor1_bemf_crossed_last_step;
volatile bool motor1_sensorless_active;
volatile bool motor1_drive_active;
typedef enum {
  MOTOR1_OPENLOOP_ALIGN,
  MOTOR1_OPENLOOP_RAMP,
  MOTOR1_OPENLOOP_RUN
} motor1_openloop_state_t;
static volatile motor1_openloop_state_t motor1_openloop_state;
static volatile uint8_t motor1_openloop_step;
static bool motor1_sine_active;
static volatile uint16_t motor1_handoff_phase;
static volatile uint16_t motor1_sixstep_duty_percent;
static volatile motor_fault_t motor1_last_fault;
static motor_bemf_observer_t motor1_bemf_observer;
static volatile bool motor1_sensorless_fault_pending;
static uint8_t motor1_openloop_speed_level = 3U;
static uint32_t motor1_command_frequency_millihz = 1000U;
static const char *motor1_start_failure_reason;
static bool motor1_static_test_active;
static bool motor2_drive_active;
static uint16_t motor2_sine_phase;
static uint32_t motor2_command_frequency_millihz = 1000U;
static uint32_t motor2_sine_frequency_millihz;
static uint32_t motor2_last_tick;
static uint32_t motor2_frequency_tick;
static uint32_t motor2_start_tick;
static char uart_command[32];
static volatile uint8_t uart_command_length;
static volatile bool uart_command_ready;
static uint8_t uart_rx_byte;
static volatile bool uart_tx_dma_busy;
static uint32_t vofa_telemetry_tick;
static uint8_t vofa_tx_buffer[192] __attribute__((section(".dma_buffer"), aligned(32)));
volatile uint16_t motor1_voltage_min[3] __attribute__((section(".noinit")));
volatile uint16_t motor1_voltage_max[3] __attribute__((section(".noinit")));

void motor_voltage_debug_reset(void)
{
  for (uint32_t i = 0U; i < 3U; ++i) {
    motor1_voltage_min[i] = UINT16_MAX;
    motor1_voltage_max[i] = 0U;
  }
}

void motor_voltage_debug_sample(void)
{
  const uint16_t samples[3] = {motor_adc1_dma[0], motor_adc2_dma[0], motor_adc1_dma[2]};
  for (uint32_t i = 0U; i < 3U; ++i) {
    if (samples[i] < motor1_voltage_min[i]) motor1_voltage_min[i] = samples[i];
    if (samples[i] > motor1_voltage_max[i]) motor1_voltage_max[i] = samples[i];
  }
}

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
static void motor_cycle_counter_init(void);
static uint32_t motor_cycles_from_us(uint32_t microseconds);
/* USER CODE BEGIN PFP */
void print_adc_values(void);
static void print_motor_voltage_range(void);
static bool motor1_openloop_start(void);
static void motor1_adc_reject_reset(void);
static bool motor1_coast_arm(void);
static bool motor1_coast_start(bool dry);
static bool motor1_coast_update(uint32_t now);
static bool motor1_coast_dump(void);
static void motor1_openloop_apply_step(uint8_t step, uint16_t duty_percent);
static void motor1_voltage_early_arm(void);
static void motor1_voltage_early_capture(void);
static void motor1_openloop_update(uint32_t now);
static uint16_t motor1_openloop_duty_percent(uint8_t speed_level);
static void motor1_openloop_print_debug(void);
static bool motor1_current_calibrate(void);
static void motor1_adc_boundary_dump(void);
static bool motor1_current_capture(bool update_offset);
static bool motor1_adc_timing_probe(void);
static bool motor1_voltage_probe(void);
static bool motor1_voltage_epoch_probe(bool capture_frames);
static void motor1_voltage_epoch_dump(void);
#if MOTOR1_ADC_OFF_BRIDGE_ONLY
static void motor1_voltage_epoch_snapshot(ADC_HandleTypeDef *hadc);
#endif
static bool motor1_voltage_current_probe(void);
static bool motor1_voltage_driver_probe(void);
static bool motor1_voltage_meter_probe(void);
static uint32_t motor1_bus_mv(void);
static bool motor1_fixed_pwm_start(bool dry);
static void motor1_current_print(void);
static bool motor1_current_over_limit(void);
static void motor1_sine_apply(void);
static void motor1_sine_update(uint32_t now);
static int16_t motor1_sine_q15(uint16_t phase);
static uint32_t motor1_sine_target_frequency_millihz(uint8_t speed_level);
static bool motor1_static_test_start(void);
static void motor1_static_test_advance(void);
static void motor1_pwm_stop(void);
static void uart_command_rx_start(void);
static void uart_command_push(uint8_t ch);
static void vofa_telemetry_update(uint32_t now);
static void motor2_driver_test(void);
static bool motor2_openloop_start(void);
static void motor2_openloop_update(uint32_t now);
static void motor2_pwm_stop(void);
/* USER CODE END PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
#if DRV8301_PHASE_ADC_DRY
#if !FOC_INDUCTANCE_DRY || !FOC_RUNTIME_ONLY
#error "端电压 ADC 校验只能在硬锁关桥构建运行"
#endif
static bool phase_adc_bridges_off(void)
{
  return !(htim1.Instance->CR1 & TIM_CR1_CEN) && !(htim8.Instance->CR1 & TIM_CR1_CEN) &&
    !htim1.Instance->CCER && !htim8.Instance->CCER &&
    !(htim1.Instance->BDTR & TIM_BDTR_MOE) && !(htim8.Instance->BDTR & TIM_BDTR_MOE) &&
    HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) == GPIO_PIN_RESET &&
    HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) == GPIO_PIN_RESET;
}

#if DRV8301_PHASE_ADC_SWEEP_DRY
static bool phase_adc_sweep_select(uint32_t channel)
{
  ADC_ChannelConfTypeDef cfg = {0};
  cfg.Channel = channel;
  cfg.Rank = ADC_REGULAR_RANK_1;
  cfg.SamplingTime = ADC_SAMPLETIME_64CYCLES_5;
  cfg.SingleDiff = ADC_SINGLE_ENDED;
  cfg.OffsetNumber = ADC_OFFSET_NONE;
  return HAL_ADC_ConfigChannel(&hadc1, &cfg) == HAL_OK;
}

static bool phase_adc_sweep_shot(uint16_t compare, uint16_t raw[2], uint32_t eoc[3])
{
  TIM_TypeDef *const tim = htim1.Instance;
  if (!phase_adc_bridges_off() || tim->CCR4 != 2790U || tim->ARR != 5999U ||
      tim->PSC || tim->CR2 != (TIM_TRGO_UPDATE | TIM_TRGO2_OC4REF)) return false;
  tim->DIER = 0U;
  tim->CNT = 0U;
  TIM4->CR1 = TIM_CR1_OPM;
  TIM4->SMCR = 0U;
  TIM4->CNT = 0U;
  TIM4->CCR4 = compare;
  TIM4->EGR = TIM_EGR_UG;
  TIM4->SR = 0U;
  TIM4->SMCR = TIM_TS_ITR0 | TIM_SLAVEMODE_COMBINED_RESETTRIGGER;
  tim->SR = 0U;
  const bool armed = HAL_ADC_Start(&hadc2) == HAL_OK && HAL_ADC_Start(&hadc1) == HAL_OK &&
      HAL_ADCEx_InjectedStart(&hadc2) == HAL_OK && HAL_ADCEx_InjectedStart(&hadc1) == HAL_OK;
  bool clean = true;
  if (armed) {
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t start = DWT->CYCCNT;
    tim->EGR = TIM_EGR_UG;
    tim->CR1 |= TIM_CR1_OPM | TIM_CR1_CEN;
    while ((uint32_t)(DWT->CYCCNT-start) < 35000U) {
      const uint32_t a = hadc1.Instance->ISR, b = hadc2.Instance->ISR;
      if ((a | b) & (ADC_FLAG_OVR | ADC_FLAG_JQOVF)) {clean=false;break;}
      if (!eoc[0] && (a & ADC_FLAG_EOC)) {
        eoc[0]=DWT->CYCCNT-start;
        raw[0]=(uint16_t)hadc1.Instance->DR;
      }
      if (!eoc[1] && (b & ADC_FLAG_EOC)) {
        eoc[1]=DWT->CYCCNT-start;
        raw[1]=(uint16_t)hadc2.Instance->DR;
      }
      if (!eoc[2] && (a & b & ADC_FLAG_JEOS)) eoc[2]=DWT->CYCCNT-start;
      if (eoc[0] && eoc[1] && eoc[2]) break;
    }
    tim->CR1 &= ~(TIM_CR1_CEN | TIM_CR1_OPM);
    TIM4->CR1 &= ~TIM_CR1_CEN;
    __set_PRIMASK(mask);
  }
  const bool stop1=HAL_ADC_Stop(&hadc1)==HAL_OK;
  const bool stop2=HAL_ADC_Stop(&hadc2)==HAL_OK;
  return armed && clean && stop1 && stop2 && eoc[0] && eoc[1] && eoc[2] && phase_adc_bridges_off();
}

static void phase_adc_dry(void)
{
  static const char banner[] = "PHASESWEEP1 POWER_DISABLED EOC_TIME_ONLY\r\n";
  HAL_UART_Transmit(&huart3, (const uint8_t *)banner, sizeof(banner)-1U, 100U);
  unsigned count=0;
  if (phase_adc_bridges_off()) {
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_TIM4_FORCE_RESET();
    __HAL_RCC_TIM4_RELEASE_RESET();
    TIM4->PSC=0U;
    TIM4->ARR=5999U;
    TIM4->CCMR1=0U;
    TIM4->CCER=0U;
    TIM4->DIER=0U;
    TIM4->CCMR2=TIM_OCMODE_PWM2 << 8U;
    TIM4->CR2=TIM_TRGO_OC4REF;
    for (unsigned pair=0; pair<2U; ++pair) {
      if (!phase_adc_sweep_select(pair?ADC_CHANNEL_18:ADC_CHANNEL_16)) break;
      for (unsigned bin=0; bin<64U; ++bin) {
        /* 早侧先完成常规组，晚侧待注入组结束再触发。 */
        const uint16_t compare=(uint16_t)(bin<24U ? 40U+bin*1810U/23U :
          3420U+(bin-24U)*2530U/39U);
        uint16_t raw[2]={0};
        uint32_t eoc[3]={0};
        const bool ok=phase_adc_sweep_shot(compare,raw,eoc);
        char row[128];
        const int n=snprintf(row,sizeof(row),"PHASESWEEP1 ROW %u %u %u %u %u %lu %lu %lu %u\r\n",
          pair,bin,compare,raw[0],raw[1],(unsigned long)eoc[0],(unsigned long)eoc[1],
          (unsigned long)eoc[2],(unsigned)ok);
        HAL_UART_Transmit(&huart3,(const uint8_t *)row,(uint16_t)n,100U);
        if (!ok) break;
        ++count;
      }
      if (count != (pair+1U)*64U) break;
    }
    __HAL_RCC_TIM4_FORCE_RESET();
    __HAL_RCC_TIM4_RELEASE_RESET();
    __HAL_RCC_TIM4_CLK_DISABLE();
  }
  char done[96];
  const int n=snprintf(done,sizeof(done),"PHASESWEEP1 DONE count=%u off=%u core_hz=%lu\r\n",
    count,(unsigned)phase_adc_bridges_off(),(unsigned long)SystemCoreClock);
  HAL_UART_Transmit(&huart3,(const uint8_t *)done,(uint16_t)n,100U);
  for (;;) HAL_Delay(100U);
}
#elif DRV8301_PHASE_ADC_DMA_DRY
#define PHASE_DMA_FRAMES 4096U
static volatile uint16_t phase_dma_adc1[PHASE_DMA_FRAMES][3] __attribute__((section(".dma_buffer"),aligned(32)));
static volatile uint16_t phase_dma_adc2[PHASE_DMA_FRAMES][2] __attribute__((section(".dma_buffer"),aligned(32)));
static volatile uint16_t phase_dma_current[PHASE_DMA_FRAMES][2];

static void phase_adc_dry(void)
{
  static const char banner[] = "PHASEDMA1 POWER_DISABLED EOC_COUNTER_ONLY\r\n";
  HAL_UART_Transmit(&huart3, (const uint8_t *)banner, sizeof(banner)-1U, 100U);
  TIM_TypeDef *const tim = htim1.Instance;
  unsigned count = 0U, current_min = 6000U, current_max = 0U, reason = 0U;
  uint32_t dma_flags = 0U, adc_flags = 0U;
  const bool ready = phase_adc_bridges_off() && tim->CCR4 == 2790U &&
    tim->ARR == 5999U && tim->PSC == 0U &&
    tim->CR2 == (TIM_TRGO_UPDATE | TIM_TRGO2_OC4REF);
  if (ready) {
    tim->DIER = 0U;
    tim->CNT = 0U;
    tim->EGR = TIM_EGR_UG;
    tim->SR = 0U;
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM2_FORCE_RESET();
    __HAL_RCC_TIM2_RELEASE_RESET();
    TIM2->CR1 = TIM2->CR2 = TIM2->SMCR = TIM2->DIER = TIM2->CCER = 0U;
    TIM2->PSC = 0U;
    TIM2->ARR = UINT32_MAX;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = TIM2->CNT = 0U;
    TIM2->SMCR = TIM_TS_ITR0 | TIM_SLAVEMODE_EXTERNAL1;

    /* 本构建只轮询进度和错误，不让旧 DMA 回调接管采集。 */
    HAL_NVIC_DisableIRQ(DMA1_Stream0_IRQn);
    HAL_NVIC_DisableIRQ(DMA1_Stream1_IRQn);
    const bool armed =
      HAL_ADC_Start_DMA(&hadc2, (uint32_t *)phase_dma_adc2, PHASE_DMA_FRAMES*2U) == HAL_OK &&
      HAL_ADC_Start_DMA(&hadc1, (uint32_t *)phase_dma_adc1, PHASE_DMA_FRAMES*3U) == HAL_OK &&
      HAL_ADCEx_InjectedStart(&hadc2) == HAL_OK && HAL_ADCEx_InjectedStart(&hadc1) == HAL_OK;
    if (armed) {
      bool current_seen = false;
      const uint32_t start = DWT->CYCCNT;
      TIM2->CR1 |= TIM_CR1_CEN;
      tim->CR1 |= TIM_CR1_CEN;
      while (count < PHASE_DMA_FRAMES && (uint32_t)(DWT->CYCCNT-start) < (PHASE_DMA_FRAMES+1U)*24000U) {
        const uint32_t epoch = TIM2->CNT;
        const uint32_t counter = tim->CNT;
        if (epoch != TIM2->CNT) continue;
        dma_flags = DMA1->LISR;
        const uint32_t status1 = hadc1.Instance->ISR, status2 = hadc2.Instance->ISR;
        adc_flags = status1 | status2;
        if ((dma_flags & (DMA_LISR_TEIF0 | DMA_LISR_FEIF0 | DMA_LISR_DMEIF0 |
                          DMA_LISR_TEIF1 | DMA_LISR_FEIF1 | DMA_LISR_DMEIF1)) ||
            (adc_flags & (ADC_FLAG_OVR | ADC_FLAG_JQOVF))) {reason=2U;break;}
        if (epoch < count) continue;
        if (epoch != count || tim->CCER || (tim->BDTR & TIM_BDTR_MOE)) {reason=3U;break;}
        if (!current_seen && (status1 & status2 & ADC_FLAG_JEOS)) {
          if (counter < 2790U || counter >= 5820U) {reason=4U;break;}
          phase_dma_current[count][0]=(uint16_t)hadc1.Instance->JDR1;
          phase_dma_current[count][1]=(uint16_t)hadc2.Instance->JDR1;
          __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOS | ADC_FLAG_JEOC);
          __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOS | ADC_FLAG_JEOC);
          if (counter<current_min) current_min=counter;
          if (counter>current_max) current_max=counter;
          current_seen=true;
        }
        if (counter < 5700U) continue;
        const unsigned remaining=PHASE_DMA_FRAMES-count-1U;
        if (!current_seen || DMA1_Stream0->NDTR != remaining*3U ||
            DMA1_Stream1->NDTR != remaining*2U) {reason=5U;break;}
        ++count;
        current_seen=false;
      }
      if (count!=PHASE_DMA_FRAMES && !reason) reason=6U;
    } else reason=1U;
    tim->CR1 &= ~TIM_CR1_CEN;
    TIM2->CR1 &= ~TIM_CR1_CEN;
    const bool stop1 = HAL_ADC_Stop_DMA(&hadc1) == HAL_OK;
    const bool stop2 = HAL_ADC_Stop_DMA(&hadc2) == HAL_OK;
    if ((!stop1 || !stop2) && !reason) reason=7U;
    __HAL_RCC_TIM2_FORCE_RESET();
    __HAL_RCC_TIM2_RELEASE_RESET();
    __HAL_RCC_TIM2_CLK_DISABLE();
  } else reason=8U;

  char done[224];
  const int length = snprintf(done, sizeof(done),
    "PHASEDMA1 DONE count=%u off=%u reason=%u current_min=%u current_max=%u dma_flags=%lu adc_flags=%lu core_hz=%lu\r\n",
    count, (unsigned)phase_adc_bridges_off(), reason, current_min, current_max,
    (unsigned long)dma_flags, (unsigned long)adc_flags, (unsigned long)SystemCoreClock);
  HAL_UART_Transmit(&huart3, (const uint8_t *)done, (uint16_t)length, 100U);
  if (count == PHASE_DMA_FRAMES) {
    const unsigned last=PHASE_DMA_FRAMES-1U;
    const int size=snprintf(done,sizeof(done),"PHASEDMA1 LAST raw=%u,%u,%u current=%u,%u\r\n",
      phase_dma_adc1[last][0],phase_dma_adc2[last][0],phase_dma_adc1[last][2],
      phase_dma_current[last][0],phase_dma_current[last][1]);
    HAL_UART_Transmit(&huart3,(const uint8_t *)done,(uint16_t)size,100U);
  }
  for (;;) HAL_Delay(100U);
}
#elif DRV8301_PHASE_ADC_SYNC_DRY
typedef struct {
  uint16_t raw[2][3], counter[2][3], current[2], current_counter;
  uint32_t status[2];
} phase_adc_sync_sample_t;

static bool phase_adc_sync_shot(bool regular, phase_adc_sync_sample_t *sample)
{
  TIM_TypeDef *const tim = htim1.Instance;
  unsigned count[2] = {0U, 0U};
  const unsigned target[2] = {regular ? 3U : 0U, regular ? 2U : 0U};
  ADC_TypeDef *const adc[2] = {hadc1.Instance, hadc2.Instance};
  bool injected = false;
  if (!phase_adc_bridges_off() || tim->CCR4 != 2790U || tim->ARR != 5999U ||
      tim->CR2 != (TIM_TRGO_UPDATE | TIM_TRGO2_OC4REF) || tim->PSC != 0U) return false;
  tim->DIER = 0U;
  tim->CNT = 0U;
  tim->EGR = TIM_EGR_UG;
  tim->SR = 0U;
  const bool armed = (!regular || (HAL_ADC_Start(&hadc2) == HAL_OK && HAL_ADC_Start(&hadc1) == HAL_OK)) &&
    HAL_ADCEx_InjectedStart(&hadc2) == HAL_OK && HAL_ADCEx_InjectedStart(&hadc1) == HAL_OK;
  if (armed) {
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t start = DWT->CYCCNT;
    tim->CR1 |= TIM_CR1_OPM | TIM_CR1_CEN;
    while ((uint32_t)(DWT->CYCCNT-start) < 25000U && (tim->CR1 & TIM_CR1_CEN)) {
      sample->status[0] = adc[0]->ISR;
      sample->status[1] = adc[1]->ISR;
      if ((sample->status[0] | sample->status[1]) & (ADC_FLAG_OVR | ADC_FLAG_JQOVF)) break;
      if (!injected && (sample->status[0] & sample->status[1] & ADC_FLAG_JEOS)) {
        sample->current_counter = (uint16_t)tim->CNT;
        sample->current[0] = (uint16_t)adc[0]->JDR1;
        sample->current[1] = (uint16_t)adc[1]->JDR1;
        injected = true;
      }
      for (unsigned i = 0; i < 2U; ++i) {
        if (count[i] < target[i] && (sample->status[i] & ADC_FLAG_EOC)) {
          sample->counter[i][count[i]] = (uint16_t)tim->CNT;
          sample->raw[i][count[i]++] = (uint16_t)adc[i]->DR;
        }
      }
      if (injected && count[0] == target[0] && count[1] == target[1]) break;
    }
    tim->CR1 &= ~(TIM_CR1_CEN | TIM_CR1_OPM);
    __set_PRIMASK(mask);
  }
  const bool stopped1 = HAL_ADC_Stop(&hadc1) == HAL_OK;
  const bool stopped2 = HAL_ADC_Stop(&hadc2) == HAL_OK;
  return armed && stopped1 && stopped2 && phase_adc_bridges_off() &&
    injected && count[0] == target[0] && count[1] == target[1];
}

static void phase_adc_dry(void)
{
  static const char banner[] = "PHASESYNC1 POWER_DISABLED EOC_COUNTER_ONLY\r\n";
  HAL_UART_Transmit(&huart3, (const uint8_t *)banner, sizeof(banner)-1U, 100U);
  unsigned shots = 0;
  for (; shots < 128U && phase_adc_bridges_off(); ++shots) {
    const bool regular = (shots & 1U) != 0U;
    phase_adc_sync_sample_t sample = {0};
    const bool complete = phase_adc_sync_shot(regular, &sample);
    char row[224];
    const int size = snprintf(row, sizeof(row),
      "PHASESYNC1 ROW %u %u %u %u %u %u %u %u %u %u %u %u %lu %lu\r\n",
      shots, (unsigned)regular, (unsigned)complete, sample.current_counter,
      sample.current[0], sample.current[1], sample.counter[0][0], sample.counter[1][0],
      sample.counter[0][2], sample.raw[0][0], sample.raw[1][0], sample.raw[0][2],
      (unsigned long)sample.status[0], (unsigned long)sample.status[1]);
    HAL_UART_Transmit(&huart3, (const uint8_t *)row, (uint16_t)size, 100U);
    if (!complete) break;
  }
  char done[96];
  const int length = snprintf(done, sizeof(done), "PHASESYNC1 DONE count=%u off=%u core_hz=%lu\r\n",
    shots, (unsigned)phase_adc_bridges_off(), (unsigned long)SystemCoreClock);
  HAL_UART_Transmit(&huart3, (const uint8_t *)done, (uint16_t)length, 100U);
  for (;;) HAL_Delay(100U);
}
#else
static bool phase_adc_scan(ADC_HandleTypeDef *adc, uint16_t *values, uint32_t *cycles, unsigned count)
{
  bool valid = HAL_ADC_Start(adc) == HAL_OK;
  for (unsigned i = 0; valid && i < count; ++i) {
    valid = HAL_ADC_PollForConversion(adc, 2U) == HAL_OK &&
      !__HAL_ADC_GET_FLAG(adc, ADC_FLAG_OVR);
    if (valid) {
      cycles[i] = DWT->CYCCNT;
      values[i] = (uint16_t)HAL_ADC_GetValue(adc);
    }
  }
  valid = !__HAL_ADC_GET_FLAG(adc, ADC_FLAG_OVR) && valid;
  return HAL_ADC_Stop(adc) == HAL_OK && valid;
}

static void phase_adc_dry(void)
{
  static const char banner[] = "PHASEADC1 POWER_DISABLED EOC_TIME_ONLY\r\n";
  HAL_UART_Transmit(&huart3, (const uint8_t *)banner, sizeof(banner)-1U, 100U);
  unsigned count = 0;
  for (; count < 64U && phase_adc_bridges_off(); ++count) {
    uint16_t adc1[3], adc2[2];
    uint32_t ticks1[3], ticks2[2];
    if (!phase_adc_scan(&hadc1, adc1, ticks1, 3U) ||
        !phase_adc_scan(&hadc2, adc2, ticks2, 2U)) break;
    char row[128];
    const int size = snprintf(row, sizeof(row), "PHASEADC1 ROW %u %u %u %u %lu %lu %lu\r\n",
      count, adc1[0], adc2[0], adc1[2], (unsigned long)ticks1[0],
      (unsigned long)ticks2[0], (unsigned long)ticks1[2]);
    HAL_UART_Transmit(&huart3, (const uint8_t *)row, (uint16_t)size, 100U);
  }
  char done[96];
  const int length = snprintf(done, sizeof(done), "PHASEADC1 DONE count=%u off=%u vdda_mv=%lu core_hz=%lu\r\n",
    count, (unsigned)phase_adc_bridges_off(), (unsigned long)adc3_vdda_mv, (unsigned long)SystemCoreClock);
  HAL_UART_Transmit(&huart3, (const uint8_t *)done, (uint16_t)length, 100U);
  for (;;) HAL_Delay(100U);
}
#endif
#endif

#if DRV8301_SCOPE_MARKER_DRY
#if !FOC_INDUCTANCE_DRY || !FOC_RUNTIME_ONLY
#error "示波器标记必须关桥硬锁"
#endif
static bool marker_bridges_locked(void)
{
  const uint32_t gates=DRV1_EN_GATE_Pin|DRV2_EN_GATE_Pin;
  return !(GPIOE->IDR&gates) && !(GPIOE->ODR&gates) &&
         !(RCC->APB2ENR&(RCC_APB2ENR_TIM1EN|RCC_APB2ENR_TIM8EN));
}

static _Noreturn void scope_marker_dry(void)
{
  const uint32_t pin=MOTOR1_ENC_Z_Pin;
  HAL_NVIC_DisableIRQ(EXTI0_IRQn);
  MOTOR1_ENC_Z_GPIO_Port->BSRR=pin<<16U;
  const GPIO_InitTypeDef connector={.Pin=pin,.Mode=GPIO_MODE_OUTPUT_PP,.Speed=GPIO_SPEED_FREQ_LOW};
  HAL_GPIO_Init(MOTOR1_ENC_Z_GPIO_Port,&connector);
  static const char ready[]="SCOPE_MARKER_DRY PE0 POWER_DISABLED\r\n";
  if (!marker_bridges_locked()) Error_Handler();
  HAL_UART_Transmit(&huart3,(const uint8_t *)ready,sizeof(ready)-1U,100U);
  for (;;) {
    /* 单字节请求只发一个标记脉冲，等待期间保持低电平。 */
    uint8_t request;
    if (HAL_UART_Receive(&huart3,&request,1U,100U)!=HAL_OK || request!='M') continue;
    if (!marker_bridges_locked()) Error_Handler();
    const bool before_low=!(MOTOR1_ENC_Z_GPIO_Port->IDR&pin);
    const uint32_t rise_before=DWT->CYCCNT;
    MOTOR1_ENC_Z_GPIO_Port->BSRR=pin;
    __DSB();
    const uint32_t rise_after=DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT-rise_after)<480000U) {}
    const bool high=(MOTOR1_ENC_Z_GPIO_Port->IDR&pin)!=0;
    const uint32_t fall_before=DWT->CYCCNT;
    MOTOR1_ENC_Z_GPIO_Port->BSRR=pin<<16U;
    __DSB();
    const uint32_t fall_after=DWT->CYCCNT;
    const bool after_low=!(MOTOR1_ENC_Z_GPIO_Port->IDR&pin);
    char text[192];
    const int length=snprintf(text,sizeof(text),
      "SCOPE_MARKER PE0 low=%u high=%u end_low=%u rise_before=%lu rise_after=%lu fall_before=%lu fall_after=%lu locked=%u\r\n",
      before_low,high,after_low,(unsigned long)rise_before,(unsigned long)rise_after,
      (unsigned long)fall_before,(unsigned long)fall_after,marker_bridges_locked());
    if (length>0 && (size_t)length<sizeof(text))
      HAL_UART_Transmit(&huart3,(const uint8_t *)text,(uint16_t)length,100U);
  }
}
#endif

int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();
  // 只启用指令缓存；数据缓存保持关闭，避免改变DMA一致性。
  SCB_EnableICache();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();
  motor_cycle_counter_init();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
#if DRV8301_SCOPE_MARKER_DRY
  MX_USART3_UART_Init();
  scope_marker_dry();
#endif
  MX_DMA_Init();
  MX_BDMA_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_ADC3_Init();
  MX_FDCAN1_Init();
  MX_I2C3_Init();
  MX_QUADSPI_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_SPI3_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART3_UART_Init();
  uart_command_rx_start();
  MX_TIM8_Init();
  /* USER CODE BEGIN 2 */
  ws2812_init();
  HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin, GPIO_PIN_RESET);

  // ADC 校准与 DMA
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK ||
#if MESC_HOLD_CURRENT_CAL
      HAL_ADCEx_Calibration_Start(&hadc2, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) != HAL_OK ||
#elif DRV8301_ADC2_LINEARITY_DRY
#if !FOC_INDUCTANCE_DRY || !DRV8301_INJECTION_WINDOW_DRY
#error "ADC2 线性校准对照必须关桥硬锁"
#endif
      HAL_ADCEx_Calibration_Start(&hadc2, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) != HAL_OK ||
#else
      HAL_ADCEx_Calibration_Start(&hadc2, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK ||
#endif
      HAL_ADCEx_Calibration_Start(&hadc3, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK ||
#if !MOTOR1_FOC_CURRENT_DIAG
      HAL_ADC_Start_DMA(&hadc1, (uint32_t *)motor_adc1_dma, 3U) != HAL_OK ||
      HAL_ADC_Start_DMA(&hadc2, (uint32_t *)motor_adc2_dma, 2U) != HAL_OK ||
#endif
      HAL_ADC_Start_DMA(&hadc3, (uint32_t *)motor_adc3_dma, 2U) != HAL_OK ||
#if !MOTOR1_FOC_CURRENT_DIAG
      HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK ||
      HAL_ADCEx_InjectedStart(&hadc2) != HAL_OK ||
#endif
      HAL_ADCEx_InjectedStart(&hadc3) != HAL_OK ||
      HAL_ADCEx_InjectedPollForConversion(&hadc3, 10U) != HAL_OK) Error_Handler();
  adc3_vrefint_raw = HAL_ADCEx_InjectedGetValue(&hadc3, ADC_INJECTED_RANK_1);
  adc3_vdda_mv = adc3_vrefint_raw == 0U ? 3300U :
                 ((uint32_t)(*VREFINT_CAL_ADDR) * VREFINT_CAL_VREF) / adc3_vrefint_raw;

#if DRV8301_PHASE_ADC_DRY
  phase_adc_dry();
#endif

  // LED 黄色 = 就绪
  ws2812_set_rgb(255, 255, 0);

  char msg[128];
  const bool drv_ok = drv8301_init();
  HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_RESET);
  int len = snprintf(msg, sizeof(msg),
                     "DRV init=%u stage=0x%08lX S1=0x%04X S2=0x%04X RX=0x%04X ERR=0x%08lX SR=0x%08lX\r\n",
                     drv_ok ? 1U : 0U, (unsigned long)drv8301_debug_stage,
                     drv8301_debug_status1, drv8301_debug_status2, drv8301_debug_last_rx,
                     (unsigned long)drv8301_debug_spi_error, (unsigned long)drv8301_debug_spi_sr);
  HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 100);
  ws2812_set_rgb(drv_ok ? 0U : 255U, drv_ok ? 255U : 0U, 0U);
  #if FOC_RUNTIME_ONLY
  foc_run_app();
  #else
  #if MOTOR1_FOC_CURRENT_DIAG
  len = snprintf(msg, sizeof(msg), "FOC POWER_LOCKED | STOP | CUR1 DRY/DUMP | FOC1 SELFTEST (NO PWM WRITE)\r\n");
  HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 100);
  #else
  len = snprintf(msg, sizeof(msg), "KEY1:start KEY2:+ KEY3:- KEY4:stop | M1 6PWM open-loop\r\n");
  HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 100);
  HAL_UART_Transmit(&huart3, (uint8_t *)"UART: ICUR | TRACE1 ARM/DUMP | SPEED <1..180> | STOP | TEST2 | SPEED2 <1..60> | STOP2\r\n",
                    sizeof("UART: ICUR | TRACE1 ARM/DUMP | SPEED <1..180> | STOP | TEST2 | SPEED2 <1..60> | STOP2\r\n") - 1U, 100);
  #endif
  if (!MOTOR1_FOC_CURRENT_DIAG && MOTOR1_ADC_OFF_DIAG) {
    len = snprintf(msg, sizeof(msg), "DIAG=ADC_OFF RECORD_ONLY BRIDGE_ONLY=%u REG1 VTRACE1 ARM/DUMP\r\n",
                   MOTOR1_ADC_OFF_BRIDGE_ONLY);
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
  }
  if (!MOTOR1_FOC_CURRENT_DIAG && MOTOR1_ADC_RUN_CAPTURE_DIAG) {
    const char capture[] = "CAPTURE1 fixed=45eHz limit=10s HANDOFF=OFF M2=OFF ARM_REQUIRED\r\n";
    HAL_UART_Transmit(&huart3, (uint8_t *)capture, sizeof(capture) - 1U, 100U);
  }
  if (MOTOR1_ADC_UW_ORDER_DIAG) {
    const char diagnostic[] = "DIAG=UW_ORDER_SWAP HANDOFF=OFF\r\n";
    HAL_UART_Transmit(&huart3, (uint8_t *)diagnostic, sizeof(diagnostic) - 1U, 100);
  }
  if (MOTOR1_ADC_FAST_DIAG) {
    len = snprintf(msg, sizeof(msg), "DIAG=ADC_FAST BRIDGE_LOCKED nominal_window=%u\r\n",
                   motor_adc_window_fits(500U, 3200U, 200U, 4000U, 200U) ? 1U : 0U);
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  GPIO_PinState key1_last = HAL_GPIO_ReadPin(USER_KEY1_N_GPIO_Port, USER_KEY1_N_Pin);
  GPIO_PinState key2_last = HAL_GPIO_ReadPin(USER_KEY2_N_GPIO_Port, USER_KEY2_N_Pin);
  GPIO_PinState key3_last = HAL_GPIO_ReadPin(USER_KEY3_N_GPIO_Port, USER_KEY3_N_Pin);
  GPIO_PinState key4_last = HAL_GPIO_ReadPin(USER_KEY4_N_GPIO_Port, USER_KEY4_N_Pin);
  uint32_t key_last_tick[4] = {0U};
  bool motor_running = false;
  bool motor2_running = false;
  uint8_t overcurrent_count = 0U;
  uint32_t last_current_sample_sequence = 0U;
  uint32_t last_adc_tick = 0U;
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    const GPIO_PinState key1_now = HAL_GPIO_ReadPin(USER_KEY1_N_GPIO_Port, USER_KEY1_N_Pin);
    const GPIO_PinState key2_now = HAL_GPIO_ReadPin(USER_KEY2_N_GPIO_Port, USER_KEY2_N_Pin);
    const GPIO_PinState key3_now = HAL_GPIO_ReadPin(USER_KEY3_N_GPIO_Port, USER_KEY3_N_Pin);
    const GPIO_PinState key4_now = HAL_GPIO_ReadPin(USER_KEY4_N_GPIO_Port, USER_KEY4_N_Pin);
    const uint32_t now = HAL_GetTick();
#if MOTOR1_FOC_CURRENT_DIAG
    foc_current_poll();
    foc_bus_poll();
#endif
    if (motor1_fixed_pwm_done) {
      motor1_fixed_pwm_done = false;
      motor1_pwm_stop();
      motor_running = false;
      len = snprintf(msg, sizeof(msg), "VPWM1 STOP periods=%u elapsed_us=%lu fault=%u MOE=%u CCER=%lu EN=%u\r\n",
        motor1_fixed_pwm_periods, (unsigned long)(motor1_fixed_pwm_elapsed_cycles / (SystemCoreClock / 1000000U)),
        (unsigned)motor1_last_fault,
        (htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U,
        (unsigned long)htim1.Instance->CCER,
        HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) == GPIO_PIN_SET);
      HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
    }
    if (motor1_coast_armed && motor_running && now - motor1_voltage_run_tick >= 8000U) {
      const bool started = motor1_coast_start(false);
      if (!started) motor1_pwm_stop();
      motor_running = false;
      const char *reply = started ? "VCOAST1 START bridge_off=1\r\n" : "VCOAST1 ABORT bridge_off=1\r\n";
      HAL_UART_Transmit(&huart3, (uint8_t *)reply, (uint16_t)strlen(reply), 100U);
    }
    const bool coast_finished_this_loop = motor1_coast_update(HAL_GetTick());
    if (coast_finished_this_loop) {
      const char *reply = motor1_coast.completed ? "VCOAST1 DONE bridge_off=1\r\n" : "VCOAST1 ABORT bridge_off=1\r\n";
      HAL_UART_Transmit(&huart3, (uint8_t *)reply, (uint16_t)strlen(reply), 100U);
    }
    if (MOTOR1_ADC_OFF_DIAG && motor_running && now - motor1_voltage_run_tick >= 10000U) {
      motor1_pwm_stop();
      motor_running = false;
      const char timed_out[] = "DIAG OFF STOP timeout=10s\r\n";
      HAL_UART_Transmit(&huart3, (uint8_t *)timed_out, sizeof(timed_out) - 1U, 100U);
    }
    const bool key1_pressed = key1_last == GPIO_PIN_SET && key1_now == GPIO_PIN_RESET && now - key_last_tick[0] >= 80U;
    const bool key2_pressed = key2_last == GPIO_PIN_SET && key2_now == GPIO_PIN_RESET && now - key_last_tick[1] >= 80U;
    const bool key3_pressed = key3_last == GPIO_PIN_SET && key3_now == GPIO_PIN_RESET && now - key_last_tick[2] >= 80U;
    const bool key4_pressed = key4_last == GPIO_PIN_SET && key4_now == GPIO_PIN_RESET && now - key_last_tick[3] >= 80U;

    if (key1_pressed) key_last_tick[0] = now;
    if (key2_pressed) key_last_tick[1] = now;
    if (key3_pressed) key_last_tick[2] = now;
    if (key4_pressed) key_last_tick[3] = now;
    bool uart_stop_this_loop = false;
    if (uart_command_ready) {
      uart_command_ready = false;
      uart_stop_this_loop = strcmp(uart_command, "STOP") == 0;
#if MOTOR1_FOC_CURRENT_DIAG
      if (uart_stop_this_loop) {
        foc_current_stop();
      } else if (strcmp(uart_command, "CUR1 DRY") == 0) {
        const char *reply = foc_current_dry_start() ? "CUR1 START POWER_LOCKED\r\n" : "CUR1 REFUSED\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)reply, (uint16_t)strlen(reply), 100U);
      } else if (strcmp(uart_command, "CUR1 DUMP") == 0) {
        if (!foc_current_dump()) {
          const char refused[] = "CUR1 DUMP REFUSED\r\n";
          HAL_UART_Transmit(&huart3, (uint8_t *)refused, sizeof(refused) - 1U, 100U);
        }
      } else if (strcmp(uart_command, "BUS1 DUMP") == 0) {
        if (!foc_bus_dump()) {
          const char refused[] = "BUS1 DUMP REFUSED\r\n";
          HAL_UART_Transmit(&huart3, (uint8_t *)refused, sizeof(refused) - 1U, 100U);
        }
      } else if (strcmp(uart_command, "FOC1 SELFTEST") == 0) {
        const char *reply = foc_current_shadow_start() ? "FOC1 SELFTEST START NO_PWM_WRITE\r\n" : "FOC1 SELFTEST REFUSED\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)reply, (uint16_t)strlen(reply), 100U);
      } else if (strcmp(uart_command, "FOC1 SUBMITTEST") == 0) {
        const char *reply = foc_current_submit_start() ? "FOC1 SUBMITTEST START PRELOAD_ONLY POWER_LOCKED\r\n" : "FOC1 SUBMITTEST REFUSED\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)reply, (uint16_t)strlen(reply), 100U);
#if !FOC_ENABLE_SYNTHETIC_BENCH
      } else if (strcmp(uart_command, "FOC1 OCREFTEST") == 0) {
        foc_pwm_probe_result_t probe;
        const bool passed=foc_pwm_probe_run(&probe);
        char text[240];
        int length=snprintf(text,sizeof(text),"OPMETA1 ok=%u reason=%lu count=%lu restored=%u source=TIM2_GATES_OCREF tolerance_ticks=2 internal_only=1 not_gate_pin=1 not_aperture=1 not_runtime_latch=1\r\n",
          passed,(unsigned long)probe.reason,(unsigned long)probe.count,probe.restored);
        HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
        for (uint32_t i=0U;i<probe.count;++i) {
          const foc_pwm_probe_record_t *record=&probe.records[i];
          length=snprintf(text,sizeof(text),"OP1,%u,%u,%u,%lu,%lu,%u,%lu,%u\r\n",
            record->channel,record->index,record->expected,(unsigned long)record->total,
            (unsigned long)record->measured,record->counter,(unsigned long)record->cycle,record->valid);
          HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
        }
      } else if (strcmp(uart_command, "FOC1 TRIGGERTEST") == 0) {
        const char *reply=foc_current_trigger_start()?
          "FOC1 TRIGGERTEST START 32_FRAMES NO_PI_NO_SUBMIT POWER_LOCKED\r\n":"FOC1 TRIGGERTEST REFUSED\r\n";
        HAL_UART_Transmit(&huart3,(uint8_t *)reply,(uint16_t)strlen(reply),100U);
#endif
      } else if (strcmp(uart_command, "FOC1 BENCH") == 0) {
        if (!foc_current_shadow_benchmark()) {
          const char refused[] = "FOC1 BENCH REFUSED_OR_DISABLED\r\n";
          HAL_UART_Transmit(&huart3, (uint8_t *)refused, sizeof(refused) - 1U, 100U);
        }
      } else {
        const char locked[] = "FOC POWER_LOCKED: CUR1 DRY/DUMP, BUS1 DUMP, FOC1 SELFTEST/SUBMITTEST or STOP only\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)locked, sizeof(locked) - 1U, 100U);
      }
#else
      if ((motor1_coast.active || coast_finished_this_loop) && strcmp(uart_command, "STOP") != 0) {
        const char refused[] = "VCOAST1 busy: only STOP allowed\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)refused, sizeof(refused) - 1U, 100U);
      } else if (strncmp(uart_command, "VCOAST1 ", 8U) == 0) {
        bool success = false;
        if (strcmp(uart_command, "VCOAST1 ARM") == 0 && !motor_running && !motor2_running)
          success = motor1_coast_arm();
        else if (strcmp(uart_command, "VCOAST1 DRY") == 0 && !motor_running && !motor2_running)
          success = motor1_coast_start(true);
        else if (strcmp(uart_command, "VCOAST1 DUMP") == 0 && !motor_running && !motor2_running) {
          success = motor1_coast_dump();
        }
        const char *reply = success ? "VCOAST1 OK\r\n" : "VCOAST1 REFUSED\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)reply, (uint16_t)strlen(reply), 100U);
      } else if (motor1_fixed_pwm_session && strcmp(uart_command, "STOP") != 0) {
        const char refused[] = "VPWM1 busy: only STOP allowed\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)refused, sizeof(refused) - 1U, 100U);
      } else if (strcmp(uart_command, "VPWM1 U") == 0 || strcmp(uart_command, "VPWM1 DRY") == 0) {
        const bool dry = strcmp(uart_command, "VPWM1 DRY") == 0;
        const bool started = !motor_running && !motor2_running && motor1_fixed_pwm_start(dry);
        if (started && !dry) motor_running = true;
        len = snprintf(msg, sizeof(msg), "VPWM1 %s bus_mV=%lu duty=8%% limit_ms=100 input=FIXED_U\r\n",
          started ? (dry ? "DRY_OK bridge_off=1" : "RUN") : "REFUSED",
          (unsigned long)motor1_bus_mv());
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
      } else if (strcmp(uart_command, "EPOCH1") == 0 || strcmp(uart_command, "EFRAME1") == 0) {
        if (!motor1_voltage_epoch_probe(strcmp(uart_command, "EFRAME1") == 0)) {
          const char refused[] = "EPOCH1 REFUSED_OR_ABORTED bridge_off_required=1\r\n";
          HAL_UART_Transmit(&huart3, (uint8_t *)refused, sizeof(refused) - 1U, 100U);
        }
      } else if (strcmp(uart_command, "METER1") == 0) {
        const bool completed = motor1_voltage_meter_probe();
        len = snprintf(msg, sizeof(msg), "METER1 %s MOE=%u CCER=%lu EN=%u\r\n",
          completed ? "DONE" : "REFUSED_OR_ABORTED", (htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U,
          (unsigned long)htim1.Instance->CCER,
          HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) == GPIO_PIN_SET);
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
      } else if (strcmp(uart_command, "ICUR") == 0 || strcmp(uart_command, "ADCTIME") == 0) {
        const bool timing_probe = strcmp(uart_command, "ADCTIME") == 0;
        const bool bridges_disabled = !motor_running && !motor2_running &&
                                      HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) == GPIO_PIN_RESET &&
                                      HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) == GPIO_PIN_RESET &&
                                      (htim1.Instance->BDTR & TIM_BDTR_MOE) == 0U &&
                                      (htim8.Instance->BDTR & TIM_BDTR_MOE) == 0U;
        if (!bridges_disabled) {
          HAL_UART_Transmit(&huart3, (uint8_t *)"ICUR refused: disable both bridges first\r\n",
                            sizeof("ICUR refused: disable both bridges first\r\n") - 1U, 100U);
        } else if (!(timing_probe ? motor1_adc_timing_probe() : motor1_current_capture(!motor1_current_ready))) {
          HAL_UART_Transmit(&huart3, (uint8_t *)"ICUR failed: no fresh ADC samples\r\n",
                            sizeof("ICUR failed: no fresh ADC samples\r\n") - 1U, 100U);
        } else {
          motor1_current_print();
          if (timing_probe) {
            len = snprintf(msg, sizeof(msg), "ADCTIME OK latency_ticks=%u,%u n=%lu pp=%u,%u peer_not_ready=%lu regular_restored=1\r\n",
                           motor1_adc_latency_min, motor1_adc_latency_max,
                           (unsigned long)motor1_current_calibration_count,
                           motor1_current_capture_max[0] - motor1_current_capture_min[0],
                           motor1_current_capture_max[1] - motor1_current_capture_min[1],
                           (unsigned long)motor1_adc_peer_not_ready);
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
          }
        }
      } else if (strcmp(uart_command, "REG1") == 0 || strcmp(uart_command, "REG1I") == 0 ||
                 strcmp(uart_command, "REG1E") == 0 ||
                 strcmp(uart_command, "IRQTIME1") == 0 ||
                 strncmp(uart_command, "VTRACE1 ", 8U) == 0) {
        const bool outputs_disabled = !motor_running && !motor2_running &&
          HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) == GPIO_PIN_RESET &&
          HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) == GPIO_PIN_RESET &&
          (htim1.Instance->BDTR & TIM_BDTR_MOE) == 0U &&
          (htim8.Instance->BDTR & TIM_BDTR_MOE) == 0U;
        if (!MOTOR1_ADC_OFF_DIAG || !outputs_disabled || (htim1.Instance->CR1 & TIM_CR1_CEN) != 0U) {
          const char refused[] = "VTRACE1 refused: diagnostic requires disabled bridges\r\n";
          HAL_UART_Transmit(&huart3, (uint8_t *)refused, sizeof(refused) - 1U, 100U);
        } else if (strcmp(uart_command, "VTRACE1 ARM") == 0) {
          motor1_coast_armed = false;
          const uint32_t saved_primask = __get_PRIMASK();
          __disable_irq();
          motor1_voltage_sequence = motor1_voltage_peer_sequence = 0U;
          motor1_voltage_paired = motor1_voltage_rejected = 0U;
          motor1_voltage_peer_valid = false;
          motor1_voltage_trace_fixed = false;
          motor1_dma_irq_profile_count[0] = motor1_dma_irq_profile_count[1] = 0U;
          motor1_dma_irq_profile_armed = MOTOR1_ADC_IRQ_PROFILE != 0U;
          for (uint8_t i = 0U; i < 2U; ++i) {
            motor1_voltage_counter_min[i] = UINT16_MAX;
            motor1_voltage_counter_max[i] = 0U;
          }
          for (uint8_t i = 0U; i < 4U; ++i) motor1_voltage_reject_reason[i] = 0U;
          motor1_adc_reject_reset();
          motor_bemf_trace_arm(&motor1_voltage_trace[0]);
          motor_bemf_trace_arm(&motor1_voltage_trace[1]);
          motor1_voltage_early_arm();
          __set_PRIMASK(saved_primask);
          const char armed[] = "VTRACE1 armed OFF_ONLY RECORD_ONLY\r\n";
          HAL_UART_Transmit(&huart3, (uint8_t *)armed, sizeof(armed) - 1U, 100U);
        } else if (strcmp(uart_command, "IRQTIME1") == 0) {
          motor1_dma_irq_profile_armed = false;
          len = snprintf(msg, sizeof(msg), "IRQTIME1 core_hz=%lu count=%lu,%lu bridge_off=1\r\n",
            (unsigned long)SystemCoreClock, (unsigned long)motor1_dma_irq_profile_count[0],
            (unsigned long)motor1_dma_irq_profile_count[1]);
          HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
          for (uint8_t adc = 0U; adc < 2U; ++adc) {
            for (uint32_t i = 0U; i < motor1_dma_irq_profile_count[adc]; ++i) {
              const volatile motor_dma_irq_profile_sample_t *sample = &motor1_dma_irq_profile[adc][i];
              len = snprintf(msg, sizeof(msg), "I1,%u,%lu,%lu,%lu,%lu,%u,%u,%lu,%lu\r\n", adc + 1U,
                (unsigned long)i, (unsigned long)sample->entry_cycle,
                (unsigned long)sample->snapshot_cycle, (unsigned long)sample->hal_cycle,
                sample->entry_counter, sample->exit_counter,
                (unsigned long)sample->flags_before, (unsigned long)sample->flags_after);
              HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
            }
          }
          motor1_adc_boundary_dump();
        } else if (strcmp(uart_command, "REG1E") == 0) {
          const bool success = motor1_voltage_driver_probe();
          len = snprintf(msg, sizeof(msg), "REG1E %s bridge_off=1 MOE=%u CCER=%lu EN=%u\r\n",
            success ? "OK" : "FAIL", (htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U,
            (unsigned long)htim1.Instance->CCER,
            HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) == GPIO_PIN_SET);
          HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
        } else if (strcmp(uart_command, "REG1I") == 0) {
          const bool success = motor1_voltage_current_probe();
          len = snprintf(msg, sizeof(msg), "REG1I %s current_seq=%lu bridge_off=1 MOE=%u CCER=%lu EN=%u\r\n",
            success ? "OK" : "FAIL", (unsigned long)motor1_current_sample_sequence,
            (htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U, (unsigned long)htim1.Instance->CCER,
            HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) == GPIO_PIN_SET);
          HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
        } else if (strcmp(uart_command, "REG1") == 0) {
          len = snprintf(msg, sizeof(msg), "REG1 %s bridge_off=1\r\n", motor1_voltage_probe() ? "OK" : "FAIL");
          HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
        } else if (strcmp(uart_command, "VTRACE1 DUMP") == 0) {
          len = snprintf(msg, sizeof(msg), "VTIME1 core_hz=%lu trigger_ticks=%lu kind=DMA_CALLBACK_CCER_SUBMIT\r\n",
            (unsigned long)SystemCoreClock, (unsigned long)htim1.Instance->CCR5);
          HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
          len = snprintf(msg, sizeof(msg), "VTRACE1 count=%u seq=%lu peer=%lu paired=%lu rejected=%lu trigger_ticks=%lu\r\n",
            motor1_voltage_trace[0].count + motor1_voltage_trace[1].count, (unsigned long)motor1_voltage_sequence,
            (unsigned long)motor1_voltage_peer_sequence, (unsigned long)motor1_voltage_paired,
            (unsigned long)motor1_voltage_rejected, (unsigned long)htim1.Instance->CCR5);
          HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
          len = snprintf(msg, sizeof(msg), "VTRACE1 timing=%u,%u;%u,%u reasons=%lu,%lu,%lu,%lu\r\n",
            motor1_voltage_counter_min[0], motor1_voltage_counter_max[0],
            motor1_voltage_counter_min[1], motor1_voltage_counter_max[1],
            (unsigned long)motor1_voltage_reject_reason[0], (unsigned long)motor1_voltage_reject_reason[1],
            (unsigned long)motor1_voltage_reject_reason[2], (unsigned long)motor1_voltage_reject_reason[3]);
          HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
          for (uint8_t stage = 0U; stage < 4U; ++stage) {
            for (uint8_t mask = 1U; mask < 16U; ++mask) {
              if (motor1_voltage_reject_stage[stage][mask] == 0U) continue;
              len = snprintf(msg, sizeof(msg), "RJ1,%u,%u,%lu\r\n", stage, mask,
                (unsigned long)motor1_voltage_reject_stage[stage][mask]);
              HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
            }
          }
          for (uint16_t i = 0U; i < motor1_voltage_trace[0].count + motor1_voltage_trace[1].count; ++i) {
            const volatile motor_bemf_trace_sample_t *sample =
              &motor1_voltage_trace[i / MOTOR_BEMF_TRACE_CAPACITY].samples[i % MOTOR_BEMF_TRACE_CAPACITY];
            len = snprintf(msg, sizeof(msg), "%s,%u,%lu,%u,%u,%u,%ld,%u\r\n",
              motor1_voltage_trace_fixed ? "P1" : "R1", i,
              (unsigned long)sample->cycle, sample->phase[0], sample->phase[1], sample->phase[2],
              (long)sample->delta, sample->step);
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
            const motor_voltage_trace_timing_t *timing = &motor1_voltage_timing[i / MOTOR_BEMF_TRACE_CAPACITY][i % MOTOR_BEMF_TRACE_CAPACITY];
            len = snprintf(msg, sizeof(msg), "S1,%u,%lu,%lu,%u,%u\r\n", i,
              (unsigned long)timing->commutation_cycle, (unsigned long)timing->peer_cycle,
              timing->counter, timing->commutation_valid ? 1U : 0U);
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
          }
          motor1_voltage_early_armed = false;
          len = snprintf(msg, sizeof(msg), "JTIME1 core_hz=%lu count=%u kind=INJECTED_CALLBACK_NOT_APERTURE\r\n",
            (unsigned long)SystemCoreClock, motor1_voltage_early_count);
          HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
          for (uint16_t i = 0U; i < motor1_voltage_early_count; ++i) {
            const motor_voltage_early_sample_t *sample = &motor1_voltage_early_trace[i];
            len = snprintf(msg, sizeof(msg), "J1,%u,%lu,%lu,%lu,%u,%u,%u,%u,%u,%u,%u\r\n", i,
              (unsigned long)sample->cycle, (unsigned long)sample->sequence,
              (unsigned long)sample->commutation_cycle, sample->counter, sample->compare,
              sample->phase[0], sample->phase[1], sample->phase[2], sample->step,
              sample->commutation_valid ? 1U : 0U);
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
          }
        }
      } else if (strcmp(uart_command, "TRACE1 ARM") == 0) {
        const bool outputs_disabled = !motor_running && !motor2_running &&
                                      HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) == GPIO_PIN_RESET &&
                                      HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) == GPIO_PIN_RESET &&
                                      (htim1.Instance->BDTR & TIM_BDTR_MOE) == 0U &&
                                      (htim8.Instance->BDTR & TIM_BDTR_MOE) == 0U;
        const char *reply = outputs_disabled ? "TRACE1 armed; capture starts at steady open-loop target\r\n" :
                                               "TRACE1 refused: stop both motors and disable bridges first\r\n";
        if (outputs_disabled) motor_bemf_trace_arm(&motor1_bemf_trace);
        HAL_UART_Transmit(&huart3, (uint8_t *)reply, (uint16_t)strlen(reply), 100U);
      } else if (strcmp(uart_command, "TRACE1 DUMP") == 0) {
        const bool outputs_disabled = !motor_running && !motor2_running &&
                                      HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) == GPIO_PIN_RESET &&
                                      HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) == GPIO_PIN_RESET &&
                                      (htim1.Instance->BDTR & TIM_BDTR_MOE) == 0U &&
                                      (htim8.Instance->BDTR & TIM_BDTR_MOE) == 0U;
        if (!outputs_disabled) {
          HAL_UART_Transmit(&huart3, (uint8_t *)"TRACE1 refused: stop both motors and disable bridges first\r\n",
                            sizeof("TRACE1 refused: stop both motors and disable bridges first\r\n") - 1U, 100U);
        } else {
          while (uart_tx_dma_busy) HAL_Delay(1U);
          len = snprintf(msg, sizeof(msg), "TRACE1 count=%u armed=%u capacity=%u adc_seq=%lu peer_not_ready=%lu latency_ticks=%u,%u\r\n",
                         motor1_bemf_trace.count, motor1_bemf_trace.armed, MOTOR_BEMF_TRACE_CAPACITY,
                         (unsigned long)motor1_adc_frame_sequence, (unsigned long)motor1_adc_peer_not_ready,
                         motor1_adc_latency_min, motor1_adc_latency_max);
          HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
          for (uint16_t i = 0U; i < motor1_bemf_trace.count; ++i) {
            const volatile motor_bemf_trace_sample_t *sample = &motor1_bemf_trace.samples[i];
            len = snprintf(msg, sizeof(msg), "T1,%u,%lu,%u,%u,%u,%ld,%u\r\n", i,
                           (unsigned long)sample->cycle, sample->phase[0], sample->phase[1], sample->phase[2],
                           (long)sample->delta, sample->step);
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, 100U);
          }
        }
      } else if (strcmp(uart_command, "TEST2") == 0 && !MOTOR1_ADC_RUN_CAPTURE_DIAG && !motor_running && !motor2_running) {
        motor2_driver_test();
      } else if (strcmp(uart_command, "STOP2") == 0 && motor2_running) {
        motor2_pwm_stop();
        motor2_running = false;
        ws2812_set_rgb(0U, 255U, 0U);
        HAL_UART_Transmit(&huart3, (uint8_t *)"M2 stopped\r\n", 12U, 100U);
      } else if (strncmp(uart_command, "SPEED2 ", 7U) == 0 && !motor_running) {
        const uint32_t hz = strtoul(&uart_command[7], NULL, 10);
        if (hz >= 1U && hz <= 60U) {
          motor2_command_frequency_millihz = hz * 1000U;
          if (!motor2_running) {
            motor2_running = motor2_openloop_start();
            if (motor2_running) ws2812_set_rgb(0U, 0U, 255U);
          }
          len = snprintf(msg, sizeof(msg),
                         "M2 %s target=%luHz stage=0x%08lX NF=%u EN=%u MOE=%u CCER=0x%04lX CCR=%lu,%lu,%lu\r\n",
                         motor2_running ? "RUN" : "START_FAIL", (unsigned long)hz,
                         (unsigned long)drv8301_debug_stage,
                         HAL_GPIO_ReadPin(DRV2_NFAULT_GPIO_Port, DRV2_NFAULT_Pin) == GPIO_PIN_SET ? 1U : 0U,
                         HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) == GPIO_PIN_SET ? 1U : 0U,
                         (htim8.Instance->BDTR & TIM_BDTR_MOE) != 0U ? 1U : 0U,
                         (unsigned long)htim8.Instance->CCER,
                         (unsigned long)htim8.Instance->CCR1, (unsigned long)htim8.Instance->CCR2,
                         (unsigned long)htim8.Instance->CCR3);
          HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 100U);
        }
      } else if (strcmp(uart_command, "STOP") == 0 && (motor_running || motor1_coast.active || motor1_coast_armed)) {
        motor1_pwm_stop();
        motor_running = false;
        ws2812_set_rgb(0U, 255U, 0U);
      } else if (strncmp(uart_command, "SPEED ", 6U) == 0) {
        const uint32_t hz = strtoul(&uart_command[6], NULL, 10);
        if (motor_openloop_frequency_valid(hz) &&
            (!MOTOR1_ADC_RUN_CAPTURE_DIAG || hz == MOTOR1_ADC_CAPTURE_FREQUENCY_HZ)) {
          motor1_command_frequency_millihz = hz * 1000U;
          motor1_start_failure_reason = NULL;
          if (drv_ok && !motor_running) {
            motor_running = motor1_openloop_start();
            if (motor_running) {
              motor_voltage_debug_reset();
              ws2812_set_rgb(0U, 0U, 255U);
            }
          } else if (!drv_ok) {
            motor1_start_failure_reason = "BOOT_DRV_INIT";
          }
        }
      }
#endif
      len = snprintf(msg, sizeof(msg), "M1 %s target=%lu.%03luHz%s%s\r\n", motor_running ? "RUN" : "STOP",
                     (unsigned long)(motor1_command_frequency_millihz / 1000U),
                     (unsigned long)(motor1_command_frequency_millihz % 1000U),
                     !motor_running && motor1_start_failure_reason != NULL ? " start_fail=" : "",
                     !motor_running && motor1_start_failure_reason != NULL ? motor1_start_failure_reason : "");
      if (!motor_running && strncmp(uart_command, "SPEED2 ", 7U) != 0 &&
          strcmp(uart_command, "STOP2") != 0 && strcmp(uart_command, "TEST2") != 0 &&
          strcmp(uart_command, "ICUR") != 0 && strcmp(uart_command, "ADCTIME") != 0 &&
          strcmp(uart_command, "REG1") != 0 && strcmp(uart_command, "REG1I") != 0 &&
          strcmp(uart_command, "REG1E") != 0 &&
          strcmp(uart_command, "METER1") != 0 &&
          strcmp(uart_command, "EPOCH1") != 0 &&
          strcmp(uart_command, "EFRAME1") != 0 &&
          strcmp(uart_command, "IRQTIME1") != 0 &&
          strncmp(uart_command, "VTRACE1 ", 8U) != 0 &&
          strncmp(uart_command, "VPWM1 ", 6U) != 0 &&
          strncmp(uart_command, "VCOAST1 ", 8U) != 0 &&
          strncmp(uart_command, "CUR1 ", 5U) != 0 &&
          strncmp(uart_command, "FOC1 ", 5U) != 0 &&
          strncmp(uart_command, "TRACE1 ", 7U) != 0)
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 100);
    }
    if (!motor1_fixed_pwm_session && !MOTOR1_ADC_RUN_CAPTURE_DIAG && key2_pressed && motor_running && motor1_static_test_active) {
      motor1_static_test_advance();
    } else if (!motor1_fixed_pwm_session && !MOTOR1_ADC_RUN_CAPTURE_DIAG && key2_pressed && motor1_command_frequency_millihz < 180000U) {
      motor1_command_frequency_millihz += 1000U;
      len = snprintf(msg, sizeof(msg), "M1 target=%lu.%03luHz\r\n",
                     (unsigned long)(motor1_command_frequency_millihz / 1000U),
                     (unsigned long)(motor1_command_frequency_millihz % 1000U));
      if (!motor_running) HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 100);
    }
    if (drv_ok && !motor_running && !MOTOR1_ADC_RUN_CAPTURE_DIAG && key3_pressed) {
      motor_running = motor1_static_test_start();
      if (motor_running) {
        motor_voltage_debug_reset();
        ws2812_set_rgb(0U, 0U, 255U);
      }
      len = snprintf(msg, sizeof(msg), "M1 static test %s: KEY2=+60deg KEY4=stop\r\n", motor_running ? "started" : "failed");
      HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 100);
    } else if (!motor1_fixed_pwm_session && !MOTOR1_ADC_RUN_CAPTURE_DIAG && key3_pressed && motor1_command_frequency_millihz > 300U) {
      motor1_command_frequency_millihz = motor1_command_frequency_millihz <= 1300U ? 300U :
                                        motor1_command_frequency_millihz - 1000U;
      len = snprintf(msg, sizeof(msg), "M1 target=%lu.%03luHz\r\n",
                     (unsigned long)(motor1_command_frequency_millihz / 1000U),
                     (unsigned long)(motor1_command_frequency_millihz % 1000U));
      HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 100);
    }
    if (drv_ok && !motor_running && !motor1_coast.active && !coast_finished_this_loop && !uart_stop_this_loop && !key4_pressed && key1_pressed) {
      motor_running = motor1_openloop_start();
      if (motor_running) {
        motor_voltage_debug_reset();
        ws2812_set_rgb(0U, 0U, 255U);
      }
      len = snprintf(msg, sizeof(msg), "M1 %s target=%lu.%03luHz\r\n", motor_running ? "started" : "start failed",
                     (unsigned long)(motor1_command_frequency_millihz / 1000U),
                     (unsigned long)(motor1_command_frequency_millihz % 1000U));
      HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 100);
    }
    if ((motor_running || motor1_coast.active || motor1_coast_armed) && key4_pressed) {
      motor1_pwm_stop();
      motor_running = false;
      ws2812_set_rgb(0U, 255U, 0U);
      HAL_UART_Transmit(&huart3, (uint8_t *)"M1 stopped\r\n", 12U, 100);
    }
    if (motor_running && HAL_GPIO_ReadPin(DRV1_NFAULT_GPIO_Port, DRV1_NFAULT_Pin) == GPIO_PIN_RESET) {
      motor1_last_fault = MOTOR_FAULT_DRIVER;
      motor1_pwm_stop();
      motor_running = false;
      ws2812_set_rgb(255U, 0U, 0U);
      HAL_UART_Transmit(&huart3, (uint8_t *)"M1 fault\r\n", 10U, 100);
    }
    if (motor_running && motor1_sensorless_fault_pending) {
      motor1_pwm_stop();
      motor_running = false;
      ws2812_set_rgb(255U, 0U, 0U);
      HAL_UART_Transmit(&huart3, (uint8_t *)"M1 sensorless lost\r\n", 20U, 100);
    }
    if (motor2_running && HAL_GPIO_ReadPin(DRV2_NFAULT_GPIO_Port, DRV2_NFAULT_Pin) == GPIO_PIN_RESET) {
      motor2_pwm_stop();
      motor2_running = false;
      ws2812_set_rgb(255U, 0U, 0U);
      HAL_UART_Transmit(&huart3, (uint8_t *)"M2 fault\r\n", 10U, 100U);
    }
    if (motor_running && motor1_current_sample_sequence != last_current_sample_sequence) {
      last_current_sample_sequence = motor1_current_sample_sequence;
      if (motor1_current_over_limit()) {
        if (++overcurrent_count >= 3U) {
          const int32_t current_u = motor1_current_u_delta;
          const int32_t current_v = motor1_current_v_delta;
          char fault_buf[144];
          const int fault_len = snprintf(fault_buf, sizeof(fault_buf),
                                         "M1 software overcurrent d=%ld,%ld,%ld step=%u mode=%u cc4=%lu raw=%u,%u\r\n",
                                         (long)current_u, (long)current_v, (long)-current_u - current_v,
                                         motor1_openloop_step,
                                         motor_sensorless_mode(motor1_sine_active, motor1_sensorless_active),
                                         (unsigned long)__HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_4),
                                         (unsigned)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1),
                                         (unsigned)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1));
          motor1_pwm_stop();
          motor1_last_fault = MOTOR_FAULT_OVERCURRENT;
          motor_running = false;
          ws2812_set_rgb(255U, 0U, 0U);
          HAL_UART_Transmit(&huart3, (uint8_t *)fault_buf, fault_len, 100);
        }
      } else {
        overcurrent_count = 0U;
      }
    }
    if (motor_running) motor1_openloop_update(now);
    if (motor2_running) motor2_openloop_update(now);
    if (motor_running) motor_voltage_debug_sample();
    if (!motor1_fixed_pwm_session && (motor_running || motor1_last_fault != MOTOR_FAULT_NONE)) vofa_telemetry_update(now);
    if (!motor_running && motor1_last_fault == MOTOR_FAULT_NONE && HAL_GetTick() - last_adc_tick >= 500U) {
      print_adc_values();
      last_adc_tick = HAL_GetTick();
    }
    key1_last = key1_now;
    key2_last = key2_now;
    key3_last = key3_now;
    key4_last = key4_now;
    if (motor_control_should_idle(motor_running, motor2_running)) HAL_Delay(1U);
  }
  /* USER CODE END 3 */
  #endif
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
static void motor_cycle_counter_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t motor_cycles_from_us(uint32_t microseconds)
{
  return (uint32_t)(((uint64_t)SystemCoreClock * microseconds + 999999U) / 1000000U);
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  if (HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY) != HAL_OK) Error_Handler();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  /** Configure the main internal regulator output voltage
  */

  const uint32_t voltage_start = HAL_GetTick();
  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {
    if (HAL_GetTick() - voltage_start >= 100U) Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 10;
  RCC_OscInitStruct.PLL.PLLR = 10;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
  // AXI保持120MHz；保留4等待周期，编程延时按RM0433表17明确设为01。
  MODIFY_REG(FLASH->ACR, FLASH_ACR_WRHIGHFREQ, FLASH_ACR_WRHIGHFREQ_0);
  if (SystemCoreClock != MOTOR_CORE_CLOCK_HZ || HAL_RCC_GetHCLKFreq() != MOTOR_TIMER_CLOCK_HZ ||
      HAL_RCC_GetPCLK1Freq() != MOTOR_TIMER_CLOCK_HZ || HAL_RCC_GetPCLK2Freq() != MOTOR_TIMER_CLOCK_HZ) Error_Handler();
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInitStruct.PLL2.PLL2M = 4;
  PeriphClkInitStruct.PLL2.PLL2N = 60;
  PeriphClkInitStruct.PLL2.PLL2P = 8;
  PeriphClkInitStruct.PLL2.PLL2Q = 2;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_2;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOWIDE;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.AdcClockSelection = RCC_ADCCLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
static void uart_command_rx_start(void)
{
  if (HAL_UART_Receive_IT(&huart3, &uart_rx_byte, 1U) != HAL_OK) Error_Handler();
}

static void uart_command_push(uint8_t ch)
{
  if (ch == '\r' || ch == '\n') {
    if (uart_command_length != 0U) {
      uart_command[uart_command_length] = '\0';
      uart_command_length = 0U;
      uart_command_ready = true;
    }
    return;
  }
  if (ch >= 'a' && ch <= 'z') ch -= 'a' - 'A';
  if (uart_command_length < sizeof(uart_command) - 1U) uart_command[uart_command_length++] = (char)ch;
}

static void motor2_driver_test(void)
{
  CLEAR_BIT(htim8.Instance->BDTR, TIM_BDTR_MOE);
  htim8.Instance->CCER = 0U;
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, 0U);
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, 0U);
  HAL_GPIO_WritePin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin, GPIO_PIN_RESET);

  const bool init_ok = drv8301_init_device(DRV8301_DEVICE_MOTOR2);
  uint16_t status1 = 0xFFFFU;
  uint16_t status2 = 0xFFFFU;
  uint16_t control1 = 0xFFFFU;
  uint16_t control2 = 0xFFFFU;
  const bool read_ok = init_ok &&
                       drv8301_read_device(DRV8301_DEVICE_MOTOR2, DRV8301_REG_STATUS1, &status1) &&
                       drv8301_read_device(DRV8301_DEVICE_MOTOR2, DRV8301_REG_STATUS2, &status2) &&
                       drv8301_read_device(DRV8301_DEVICE_MOTOR2, DRV8301_REG_CONTROL1, &control1) &&
                       drv8301_read_device(DRV8301_DEVICE_MOTOR2, DRV8301_REG_CONTROL2, &control2);
  HAL_GPIO_WritePin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin, GPIO_PIN_RESET);

  char msg[192];
  const int length = snprintf(msg, sizeof(msg),
                              "DRV2 test=%u S1=0x%04X S2=0x%04X C1=0x%04X C2=0x%04X NF=%u NO=%u EN=%u MOE=%u CCER=0x%04lX\r\n",
                              read_ok ? 1U : 0U, status1, status2, control1, control2,
                              HAL_GPIO_ReadPin(DRV2_NFAULT_GPIO_Port, DRV2_NFAULT_Pin) == GPIO_PIN_SET ? 1U : 0U,
                              HAL_GPIO_ReadPin(DRV2_NOCTW_GPIO_Port, DRV2_NOCTW_Pin) == GPIO_PIN_SET ? 1U : 0U,
                              HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) == GPIO_PIN_SET ? 1U : 0U,
                              (htim8.Instance->BDTR & TIM_BDTR_MOE) != 0U ? 1U : 0U,
                              (unsigned long)htim8.Instance->CCER);
  HAL_UART_Transmit(&huart3, (uint8_t *)msg, length, 100U);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART3) return;
  #if FOC_RUNTIME_ONLY
  foc_run_receive(uart_rx_byte);
  #else
  uart_command_push(uart_rx_byte);
  #endif
  (void)HAL_UART_Receive_IT(&huart3, &uart_rx_byte, 1U);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3) uart_tx_dma_busy = false;
}

static int32_t motor1_current_milliamps(int32_t delta)
{
  const float current = motor_current_from_adc_delta_calibrated(delta, (float)adc3_vdda_mv / 1000.0f,
                                                                65535U, MOTOR1_CURRENT_CSA_GAIN,
                                                                MOTOR1_CURRENT_SHUNT_OHMS,
                                                                MOTOR1_CURRENT_CALIBRATION_CORRECTION);
  return current >= 0.0f ? (int32_t)(current * 1000.0f + 0.5f) : (int32_t)(current * 1000.0f - 0.5f);
}

static void motor_format_milliamps(char *text, size_t text_size, int32_t milliamps)
{
  const uint32_t magnitude = milliamps < 0 ? (uint32_t)(-milliamps) : (uint32_t)milliamps;
  snprintf(text, text_size, "%s%lu.%03lu", milliamps < 0 ? "-" : "",
           (unsigned long)(magnitude / 1000U), (unsigned long)(magnitude % 1000U));
}

static void vofa_telemetry_update(uint32_t now)
{
  if (MOTOR1_ADC_RUN_CAPTURE_DIAG && motor1_drive_active) return;
  if (now - vofa_telemetry_tick < 20U || uart_tx_dma_busy) return;
  vofa_telemetry_tick = now;
  const float vdda = (float)adc3_vdda_mv / 1000.0f;
  const uint32_t bus_mv = (uint32_t)(motor_voltage_from_adc(motor_adc3_dma[1], vdda, 65535U, 150000.0f, 18000.0f) * 1000.0f);
  const uint32_t target_millihz = motor1_command_frequency_millihz;
  const uint32_t sector_cycles = motor1_bemf_sector_cycles;
  const uint32_t measured_rpm_x10 =
    motor_rpm_x10_from_bemf_sector_cycles(sector_cycles, SystemCoreClock, MOTOR1_POLE_PAIRS,
                                          motor1_sensorless_active);
  const uint32_t measured_sector_interval_us = motor1_sensorless_active && SystemCoreClock != 0U ?
    (uint32_t)(((uint64_t)sector_cycles * 1000000U) / SystemCoreClock) : 0U;
  const uint32_t moe = (htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U ? 1U : 0U;
  const uint32_t gate = HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) == GPIO_PIN_SET ? 1U : 0U;
  static const uint8_t floating_phase[6] = {2U, 1U, 0U, 2U, 1U, 0U};
  const uint8_t floating = floating_phase[motor1_openloop_step % 6U];
  const int32_t bemf_midpoint = ((int32_t)motor1_bemf_raw[0] + motor1_bemf_raw[1] + motor1_bemf_raw[2]) / 3;
  const int32_t bemf_delta = (int32_t)motor1_bemf_raw[floating] - bemf_midpoint;
  const uint8_t sensorless_mode = motor_sensorless_mode(motor1_sine_active, motor1_sensorless_active);
  const int32_t current_u_ma = motor1_current_milliamps(motor1_current_u_delta);
  const int32_t current_v_ma = motor1_current_milliamps(motor1_current_v_delta);
  const int32_t current_w_ma = -current_u_ma - current_v_ma;
  char current_u_text[16];
  char current_v_text[16];
  char current_w_text[16];
  motor_format_milliamps(current_u_text, sizeof(current_u_text), current_u_ma);
  motor_format_milliamps(current_v_text, sizeof(current_v_text), current_v_ma);
  motor_format_milliamps(current_w_text, sizeof(current_w_text), current_w_ma);
  const int length = snprintf((char *)vofa_tx_buffer, sizeof(vofa_tx_buffer),
                              "m1:%lu.%03lu,%s,%s,%s,%lu.%03lu,%lu.%01lu,%lu,%lu,%u,%u,%u,%ld,%u,%u,%u,%u,%d,%u,%ld,%ld,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%lu\n",
                              (unsigned long)(bus_mv / 1000U), (unsigned long)(bus_mv % 1000U),
                              current_u_text, current_v_text, current_w_text,
                              (unsigned long)(target_millihz / 1000U), (unsigned long)(target_millihz % 1000U),
                              (unsigned long)(measured_rpm_x10 / 10U), (unsigned long)(measured_rpm_x10 % 10U),
                              (unsigned long)moe, (unsigned long)gate, sensorless_mode,
                              motor1_openloop_step, motor1_sensorless_lock_count, (long)bemf_delta,
                              motor1_bemf_samples_from_step, motor1_handoff_phase, motor1_last_fault,
                              motor1_bemf_samples_last_step, motor1_bemf_initial_sign_last_step,
                              motor1_bemf_opposite_peak_last_step, (long)motor1_bemf_delta_min_last_step,
                              (long)motor1_bemf_delta_max_last_step, motor1_bemf_last_step,
                              motor1_bemf_raw_min_last_step[0], motor1_bemf_raw_max_last_step[0],
                              motor1_bemf_raw_min_last_step[1], motor1_bemf_raw_max_last_step[1],
                              motor1_bemf_raw_min_last_step[2], motor1_bemf_raw_max_last_step[2],
                              motor1_openloop_state, motor1_bemf_crossed ? 1U : 0U,
                              motor1_bemf_crossed_last_step ? 1U : 0U,
                              (unsigned long)measured_sector_interval_us);
  if (length <= 0 || (size_t)length >= sizeof(vofa_tx_buffer)) return;
  if (HAL_UART_Transmit_IT(&huart3, vofa_tx_buffer, (uint16_t)length) == HAL_OK) uart_tx_dma_busy = true;
}

void print_adc_values(void)
{
  const float vdda = (float)adc3_vdda_mv / 1000.0f;
  const float phase_top_resistor = 75000.0f;
  const float bus_top_resistor = 150000.0f;
  const float bottom_resistor = 18000.0f;
  char buf[208];
  int len;
  const uint16_t raw_u = motor_adc1_dma[0];
  const uint16_t raw_v = motor_adc2_dma[0];
  const uint16_t raw_w = motor_adc1_dma[2];
  const uint16_t raw_bus = motor_adc3_dma[1];
  const uint32_t mv_u = (uint32_t)(motor_voltage_from_adc(raw_u, vdda, 65535U, phase_top_resistor, bottom_resistor) * 1000.0f);
  const uint32_t mv_v = (uint32_t)(motor_voltage_from_adc(raw_v, vdda, 65535U, phase_top_resistor, bottom_resistor) * 1000.0f);
  const uint32_t mv_w = (uint32_t)(motor_voltage_from_adc(raw_w, vdda, 65535U, phase_top_resistor, bottom_resistor) * 1000.0f);
  const uint32_t mv_bus = (uint32_t)(motor_voltage_from_adc(raw_bus, vdda, 65535U, bus_top_resistor, bottom_resistor) * 1000.0f);

  len = snprintf(buf, sizeof(buf),
                 "VREF=%lu VDDA=%lumV | RAW U=%u V=%u W=%u BUS=%u | V U=%lu.%03lu V=%lu.%03lu W=%lu.%03lu BUS=%lu.%03lu\r\n",
                 (unsigned long)adc3_vrefint_raw, (unsigned long)adc3_vdda_mv,
                 raw_u, raw_v, raw_w, raw_bus,
                 (unsigned long)(mv_u / 1000U), (unsigned long)(mv_u % 1000U),
                 (unsigned long)(mv_v / 1000U), (unsigned long)(mv_v % 1000U),
                 (unsigned long)(mv_w / 1000U), (unsigned long)(mv_w % 1000U),
                 (unsigned long)(mv_bus / 1000U), (unsigned long)(mv_bus % 1000U));
  HAL_UART_Transmit(&huart3, (uint8_t *)buf, len, 100);
}

static void print_motor_voltage_range(void)
{
  const float vdda = (float)adc3_vdda_mv / 1000.0f;
  const float top_resistor = 75000.0f;
  const float bottom_resistor = 18000.0f;
  char buf[176];
  uint32_t min_mv[3];
  uint32_t max_mv[3];
  for (uint32_t i = 0U; i < 3U; ++i) {
    min_mv[i] = (uint32_t)(motor_voltage_from_adc(motor1_voltage_min[i], vdda, 65535U, top_resistor, bottom_resistor) * 1000.0f);
    max_mv[i] = (uint32_t)(motor_voltage_from_adc(motor1_voltage_max[i], vdda, 65535U, top_resistor, bottom_resistor) * 1000.0f);
  }
  const int len = snprintf(buf, sizeof(buf),
                           "RANGE U=%lu.%03lu..%lu.%03lu V=%lu.%03lu..%lu.%03lu W=%lu.%03lu..%lu.%03lu\r\n",
                           (unsigned long)(min_mv[0] / 1000U), (unsigned long)(min_mv[0] % 1000U),
                           (unsigned long)(max_mv[0] / 1000U), (unsigned long)(max_mv[0] % 1000U),
                           (unsigned long)(min_mv[1] / 1000U), (unsigned long)(min_mv[1] % 1000U),
                           (unsigned long)(max_mv[1] / 1000U), (unsigned long)(max_mv[1] % 1000U),
                           (unsigned long)(min_mv[2] / 1000U), (unsigned long)(min_mv[2] % 1000U),
                           (unsigned long)(max_mv[2] / 1000U), (unsigned long)(max_mv[2] % 1000U));
  HAL_UART_Transmit(&huart3, (uint8_t *)buf, len, 100);
}

static uint32_t motor1_openloop_state_tick;
static uint32_t motor1_openloop_step_cycle;
static uint32_t motor1_openloop_interval_ms;
static uint32_t motor1_openloop_interval_us;
static uint32_t motor1_openloop_interval_tick;
static uint16_t motor1_sine_phase;
static uint32_t motor1_sine_frequency_millihz;
static uint16_t motor1_sine_modulation_percent;
static volatile uint32_t motor1_sine_phase_q16;
static uint32_t motor1_sine_last_tick;
static uint32_t motor1_sine_frequency_tick;
static uint32_t motor1_sine_modulation_tick;

#define MOTOR1_ALIGN_TIME_MS 300U
#define MOTOR1_START_INTERVAL_MS 24U
#define MOTOR1_INTERVAL_SLEW_MS 30U
#define MOTOR1_ALIGN_DUTY_PERCENT 20U
#define MOTOR1_CURRENT_LIMIT_RAW 3500
#define MOTOR1_BEMF_THRESHOLD_RAW 700
#define MOTOR1_BEMF_BLANK_SAMPLES 2U
#define MOTOR1_BEMF_CONFIRM_SAMPLES 3U
#define MOTOR1_SENSORLESS_START_INTERVAL_US 2500U
#define MOTOR1_SINE_ALIGN_MODULATION 8U
#define MOTOR1_SIXSTEP_ALIGN_DUTY_PERCENT 8U
#define MOTOR1_SINE_FREQUENCY_RAMP_PERIOD_MS 10U
#define MOTOR1_SINE_MODULATION_RAMP_MS 20U
#define MOTOR1_SINE_RAMP_FAST_ERROR_MILLIHZ 20000U
#define MOTOR1_SINE_RAMP_MEDIUM_ERROR_MILLIHZ 5000U
#define MOTOR1_SINE_RAMP_FAST_MILLIHZ 400U
#define MOTOR1_SINE_RAMP_MEDIUM_MILLIHZ 120U
#define MOTOR1_SINE_RAMP_SLOW_MILLIHZ 30U

static void motor1_openloop_print_debug(void)
{
  if (motor1_sine_active) {
    char sine_buf[112];
    const int sine_len = snprintf(sine_buf, sizeof(sine_buf), "M1 sine state=%u f=%lu.%03luHz modulation=%u%% phase=%u CCER=0x%04lX\r\n",
                                  (unsigned)motor1_openloop_state,
                                  (unsigned long)(motor1_sine_frequency_millihz / 1000U),
                                  (unsigned long)(motor1_sine_frequency_millihz % 1000U),
                                  motor1_sine_modulation_percent, motor1_sine_phase,
                                  (unsigned long)htim1.Instance->CCER);
    HAL_UART_Transmit(&huart3, (uint8_t *)sine_buf, sine_len, 100);
    return;
  }
  char buf[192];
  const uint16_t phase_raw[3] = {motor1_bemf_raw[0], motor1_bemf_raw[1], motor1_bemf_raw[2]};
  const uint8_t floating_phase[6] = {2U, 1U, 0U, 2U, 1U, 0U};
  const uint8_t phase = floating_phase[motor1_openloop_step % 6U];
  const uint32_t bemf_mid_raw = ((uint32_t)phase_raw[0] + phase_raw[1] + phase_raw[2]) / 3U;
  const int32_t bemf_delta = (int32_t)phase_raw[phase] - (int32_t)bemf_mid_raw;
  const int len = snprintf(buf, sizeof(buf),
                           "M1 state=%u step=%u interval=%lums float=%c raw=%u mid=%lu d=%ld zc=%u sign=%d SL=%u lock=%u CCER=0x%04lX MOE=%u CCR=%lu,%lu,%lu EN=%u NF=%u\r\n",
                           (unsigned)motor1_openloop_state, (unsigned)motor1_openloop_step,
                           (unsigned long)motor1_openloop_interval_ms,
                           "UVW"[phase], phase_raw[phase], (unsigned long)bemf_mid_raw, (long)bemf_delta,
                           motor1_bemf_crossed ? 1U : 0U, motor1_bemf_initial_sign,
                           motor1_sensorless_active ? 1U : 0U, motor1_sensorless_lock_count,
                           (unsigned long)htim1.Instance->CCER,
                           (htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U ? 1U : 0U,
                           (unsigned long)htim1.Instance->CCR1,
                           (unsigned long)htim1.Instance->CCR2,
                           (unsigned long)htim1.Instance->CCR3,
                           HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) == GPIO_PIN_SET ? 1U : 0U,
                           HAL_GPIO_ReadPin(DRV1_NFAULT_GPIO_Port, DRV1_NFAULT_Pin) == GPIO_PIN_SET ? 1U : 0U);
  HAL_UART_Transmit(&huart3, (uint8_t *)buf, len, 100);
}

static bool motor1_coast_outputs_disabled(void)
{
  return !motor1_drive_active && !motor2_drive_active &&
    HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) == GPIO_PIN_RESET &&
    HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) == GPIO_PIN_RESET &&
    (htim1.Instance->BDTR & TIM_BDTR_MOE) == 0U && htim1.Instance->CCER == 0U &&
    (htim8.Instance->BDTR & TIM_BDTR_MOE) == 0U && htim8.Instance->CCER == 0U;
}

static bool motor1_coast_arm(void)
{
  const uint32_t bus = motor1_bus_mv();
  if (!MOTOR1_ADC_RUN_CAPTURE_DIAG || !MOTOR1_ADC_OFF_DIAG || MOTOR1_ADC_OFF_BRIDGE_ONLY ||
      !motor1_coast_outputs_disabled() || motor1_coast.active ||
      (htim1.Instance->CR1 & TIM_CR1_CEN) != 0U || motor1_last_fault != MOTOR_FAULT_NONE ||
      bus < 10000U || bus > 13000U || !motor1_voltage_trace[0].armed || !motor1_voltage_trace[1].armed) return false;
  motor1_coast_armed = true;
  return true;
}

static bool motor1_coast_start(bool dry)
{
  if (!MOTOR1_ADC_RUN_CAPTURE_DIAG || !MOTOR1_ADC_OFF_DIAG || MOTOR1_ADC_OFF_BRIDGE_ONLY ||
      motor1_coast.active || motor2_drive_active || motor1_last_fault != MOTOR_FAULT_NONE ||
      HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) != GPIO_PIN_RESET ||
      (htim8.Instance->BDTR & TIM_BDTR_MOE) != 0U || htim8.Instance->CCER != 0U) return false;
  if (dry) {
    if (!motor1_coast_outputs_disabled() || (htim1.Instance->CR1 & TIM_CR1_CEN) != 0U) return false;
  } else if (!motor1_coast_armed || !motor1_drive_active || motor1_sensorless_active ||
             motor1_openloop_state != MOTOR1_OPENLOOP_RUN || motor1_command_frequency_millihz != 45000U) return false;
  uint16_t status1 = UINT16_MAX, status2 = UINT16_MAX;
  uint32_t off_cycle = 0U, read_end_cycle = 0U;
  bool status_valid = false, nfault = false;
  if (!dry) {
    CLEAR_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
    htim1.Instance->CCER = 0U;
    off_cycle = DWT->CYCCNT;
    nfault = HAL_GPIO_ReadPin(DRV1_NFAULT_GPIO_Port, DRV1_NFAULT_Pin) == GPIO_PIN_SET;
    status_valid = drv8301_read_status(&status1, &status2);
    read_end_cycle = DWT->CYCCNT;
  }
  motor1_pwm_stop();
  if (!motor1_coast_outputs_disabled()) return false;
  if (dry) __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 239U);
  motor_coast_begin(&motor1_coast, DWT->CYCCNT, HAL_GetTick(), SystemCoreClock, dry);
  motor1_coast.pre_off_cycle = off_cycle;
  motor1_coast.pre_read_end_cycle = read_end_cycle;
  motor1_coast.pre_status1 = status1;
  motor1_coast.pre_status2 = status2;
  motor1_coast.pre_valid = status_valid;
  motor1_coast.pre_nfault = nfault;
  // 只开内部计数触发；不能调用会隐式打开MOE的HAL_TIM_OC_Start。
  __HAL_TIM_ENABLE(&htim1);
  return true;
}

static bool motor1_coast_update(uint32_t now)
{
  (void)now;
  if (!motor1_coast.active) return false;
  uint32_t mask = 0U;
  const uint32_t fault = motor1_last_fault;
  if (!motor1_coast_outputs_disabled()) mask |= MOTOR_COAST_EXIT_OUTPUT;
  if ((htim1.Instance->CR1 & TIM_CR1_CEN) == 0U) mask |= MOTOR_COAST_EXIT_COUNTER;
  if (fault != MOTOR_FAULT_NONE) mask |= MOTOR_COAST_EXIT_FAULT;
  if (HAL_GPIO_ReadPin(DRV1_NFAULT_GPIO_Port, DRV1_NFAULT_Pin) != GPIO_PIN_SET) mask |= MOTOR_COAST_EXIT_NFAULT;
  if (HAL_GPIO_ReadPin(USER_KEY4_N_GPIO_Port, USER_KEY4_N_Pin) == GPIO_PIN_RESET) mask |= MOTOR_COAST_EXIT_KEY4;
  const bool safe = mask == 0U;
  if (safe && !motor_coast_finished(&motor1_coast, DWT->CYCCNT)) return false;
  const bool completed = safe && motor1_coast.count != 0U;
  if (safe) {
    mask |= motor1_coast.count >= MOTOR_COAST_CAPACITY ? MOTOR_COAST_EXIT_CAPACITY : MOTOR_COAST_EXIT_DEADLINE;
    if (!completed) mask |= MOTOR_COAST_EXIT_EMPTY;
  }
  motor1_coast.exit_mask = mask;
  motor1_coast.exit_cycle = DWT->CYCCNT;
  motor1_coast.exit_fault = fault;
  motor1_pwm_stop();
  motor_coast_end(&motor1_coast, DWT->CYCCNT, completed);
  return true;
}

__attribute__((optimize("O2"))) static void motor1_coast_capture(uint32_t cycle, uint16_t counter)
{
  if (!motor1_coast.active || !motor1_coast_outputs_disabled()) return;
  const uint16_t raw[3] = {motor_adc1_dma[0], motor1_voltage_peer_raw, motor_adc1_dma[2]};
  motor_coast_capture(&motor1_coast, cycle, motor1_voltage_peer_cycle, counter, raw);
}

static bool motor1_coast_dump(void)
{
  if (!motor1_coast_outputs_disabled() || motor1_coast.active || (htim1.Instance->CR1 & TIM_CR1_CEN) != 0U) return false;
  char message[224];
  int length = snprintf(message, sizeof(message),
    "COAST1 count=%u completed=%u dry=%u start=%lu end=%lu core_hz=%lu blank_us=500 decim=4 kind=DMA_CALLBACK_POWER_OFF\r\n",
    motor1_coast.count, motor1_coast.completed, motor1_coast.dry, (unsigned long)motor1_coast.start_cycle,
    (unsigned long)motor1_coast.end_cycle, (unsigned long)motor1_coast.core_hz);
  HAL_UART_Transmit(&huart3, (uint8_t *)message, (uint16_t)length, 100U);
  length = snprintf(message, sizeof(message), "COASTEXIT1 mask=%lu cycle=%lu fault=%lu kind=SOFTWARE_OBSERVATION_NOT_ATOMIC\r\n",
    (unsigned long)motor1_coast.exit_mask, (unsigned long)motor1_coast.exit_cycle, (unsigned long)motor1_coast.exit_fault);
  HAL_UART_Transmit(&huart3, (uint8_t *)message, (uint16_t)length, 100U);
  length = snprintf(message, sizeof(message), "COASTPRE1 valid=%u off=%lu read_end=%lu s1=%u s2=%u nfault=%u kind=PWM_OFF_EN_ON_NOT_ATOMIC\r\n",
    motor1_coast.pre_valid, (unsigned long)motor1_coast.pre_off_cycle, (unsigned long)motor1_coast.pre_read_end_cycle,
    motor1_coast.pre_status1, motor1_coast.pre_status2, motor1_coast.pre_nfault);
  HAL_UART_Transmit(&huart3, (uint8_t *)message, (uint16_t)length, 100U);
  for (uint16_t i = 0U; i < motor1_coast.count; ++i) {
    const motor_coast_sample_t *s = &motor1_coast.samples[i];
    length = snprintf(message, sizeof(message), "C1,%u,%lu,%lu,%u,%u,%u,%u\r\n", i,
      (unsigned long)s->cycle, (unsigned long)s->peer_cycle, s->counter, s->raw[0], s->raw[1], s->raw[2]);
    HAL_UART_Transmit(&huart3, (uint8_t *)message, (uint16_t)length, 100U);
  }
  return true;
}

static void motor1_adc_reject_reset(void)
{
  for (uint8_t stage = 0U; stage < 4U; ++stage)
    for (uint8_t mask = 0U; mask < 16U; ++mask) motor1_voltage_reject_stage[stage][mask] = 0U;
}

__attribute__((optimize("O2"))) static void motor1_adc_reject_record(uint8_t mask)
{
  if (!MOTOR1_ADC_OFF_DIAG || mask == 0U || mask >= 16U) return;
  const uint8_t stage = !motor1_drive_active ? 0U :
    motor1_openloop_state <= MOTOR1_OPENLOOP_RUN ? (uint8_t)motor1_openloop_state + 1U : 0U;
  ++motor1_voltage_reject_stage[stage][mask];
}

__attribute__((optimize("O2"))) static void motor1_adc_start_event_record(uint8_t adc, uint32_t cycle, uint16_t counter)
{
  const uint32_t index = motor1_adc_start_event_count;
  if (!MOTOR1_ADC_OFF_DIAG || (!MOTOR1_ADC_OFF_BRIDGE_ONLY && !MOTOR1_ADC_RUN_CAPTURE_DIAG) ||
      adc < 1U || adc > 2U || index >= MOTOR_ADC_START_EVENT_CAPACITY) return;
  motor1_adc_start_events[index] = (motor_adc_start_event_t){
    cycle, motor1_voltage_sequence, motor1_voltage_peer_sequence, counter, DMA1->LISR,
    DMA1_Stream0->NDTR, DMA1_Stream1->NDTR, adc, 0U, 0U, 0U, 0U, 0U, 0U
  };
  __DMB();
  motor1_adc_start_event_count = index + 1U;
}

__attribute__((optimize("O2"))) void motor1_adc_start_event_finish(uint8_t adc)
{
  const uint32_t count = motor1_adc_start_event_count;
  if (!MOTOR1_ADC_OFF_DIAG || (!MOTOR1_ADC_OFF_BRIDGE_ONLY && !MOTOR1_ADC_RUN_CAPTURE_DIAG) ||
      count == 0U || count > MOTOR_ADC_START_EVENT_CAPACITY) return;
  motor_adc_start_event_t *s = &motor1_adc_start_events[count - 1U];
  if (s->adc != adc || s->hal_recorded) return;
  s->hal_cycle = DWT->CYCCNT;
  s->hal_counter = TIM1->CNT;
  s->hal_flags = DMA1->LISR;
  s->hal_remaining1 = DMA1_Stream0->NDTR;
  s->hal_remaining2 = DMA1_Stream1->NDTR;
  __DMB();
  s->hal_recorded = 1U;
}

static void motor1_adc_boundary_record(uint8_t stage)
{
  if (!MOTOR1_ADC_OFF_DIAG || (!MOTOR1_ADC_OFF_BRIDGE_ONLY && !MOTOR1_ADC_RUN_CAPTURE_DIAG) ||
      stage >= MOTOR_ADC_BOUNDARY_CAPACITY) return;
  motor1_adc_boundary[stage] = (motor_adc_boundary_sample_t){
    DWT->CYCCNT, motor1_voltage_sequence, motor1_voltage_peer_sequence,
    htim1.Instance->CNT, htim1.Instance->CR1, DMA1->LISR,
    DMA1_Stream0->NDTR, DMA1_Stream1->NDTR, hadc1.Instance->CR, hadc2.Instance->CR,
    ((NVIC->ISPR[DMA1_Stream0_IRQn / 32U] >> (DMA1_Stream0_IRQn % 32U)) & 1U) |
    (((NVIC->ISPR[DMA1_Stream1_IRQn / 32U] >> (DMA1_Stream1_IRQn % 32U)) & 1U) << 1U)
  };
  __DMB();
  motor1_adc_boundary_valid |= 1UL << stage;
}

static void motor1_adc_boundary_dump(void)
{
  char message[224];
  int length = snprintf(message, sizeof(message), "BBOUND1 mask=%lu MAIN_SNAPSHOT_NOT_ATOMIC_NOT_APERTURE\r\n",
    (unsigned long)motor1_adc_boundary_valid);
  HAL_UART_Transmit(&huart3, (uint8_t *)message, length, 100U);
  for (uint8_t i = 0U; i < MOTOR_ADC_BOUNDARY_CAPACITY; ++i) {
    if ((motor1_adc_boundary_valid & (1UL << i)) == 0U) continue;
    const motor_adc_boundary_sample_t *s = &motor1_adc_boundary[i];
    length = snprintf(message, sizeof(message), "B1,%u,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\r\n", i,
      (unsigned long)s->cycle, (unsigned long)s->sequence, (unsigned long)s->peer_sequence,
      (unsigned long)s->counter, (unsigned long)s->timer_cr1, (unsigned long)s->dma_flags,
      (unsigned long)s->remaining1, (unsigned long)s->remaining2, (unsigned long)s->adc_cr1,
      (unsigned long)s->adc_cr2, (unsigned long)s->pending);
    HAL_UART_Transmit(&huart3, (uint8_t *)message, length, 100U);
  }
  length = snprintf(message, sizeof(message), "AQSTART1 count=%lu kind=ADC_IRQ_SOFTWARE_BOUNDARY\r\n",
    (unsigned long)motor1_adc_irq_probe_count);
  HAL_UART_Transmit(&huart3, (uint8_t *)message, length, 100U);
  for (uint32_t i = 0U; i < motor1_adc_irq_probe_count && i < MOTOR_ADC_START_IRQ_CAPACITY; ++i) {
    const volatile motor_adc_irq_probe_t *s = &motor1_adc_irq_probe[i];
    length = snprintf(message, sizeof(message), "AQ1,%lu,%lu,%lu,%u,%u,%lu,%lu\r\n", (unsigned long)i,
      (unsigned long)s->entry_cycle, (unsigned long)s->exit_cycle, s->entry_counter, s->exit_counter,
      (unsigned long)s->entry_flags, (unsigned long)s->exit_flags);
    HAL_UART_Transmit(&huart3, (uint8_t *)message, length, 100U);
  }
  length = snprintf(message, sizeof(message), "ASTART1 count=%lu FIRST_DMA_CALLBACKS_NOT_CONVERSION_IDS\r\n",
    (unsigned long)motor1_adc_start_event_count);
  HAL_UART_Transmit(&huart3, (uint8_t *)message, length, 100U);
  for (uint32_t i = 0U; i < motor1_adc_start_event_count && i < MOTOR_ADC_START_EVENT_CAPACITY; ++i) {
    const motor_adc_start_event_t *s = &motor1_adc_start_events[i];
    length = snprintf(message, sizeof(message), "A1,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\r\n",
      (unsigned long)i, (unsigned long)s->adc, (unsigned long)s->cycle, (unsigned long)s->sequence,
      (unsigned long)s->peer_sequence, (unsigned long)s->counter, (unsigned long)s->dma_flags,
      (unsigned long)s->remaining1, (unsigned long)s->remaining2);
    HAL_UART_Transmit(&huart3, (uint8_t *)message, length, 100U);
    length = snprintf(message, sizeof(message), "AEND1,%lu,%lu,%lu,%lu,%lu,%lu,%lu\r\n",
      (unsigned long)i, (unsigned long)s->hal_recorded, (unsigned long)s->hal_cycle,
      (unsigned long)s->hal_counter, (unsigned long)s->hal_flags,
      (unsigned long)s->hal_remaining1, (unsigned long)s->hal_remaining2);
    HAL_UART_Transmit(&huart3, (uint8_t *)message, length, 100U);
  }
}

static bool motor1_current_calibrate(void)
{
  if (!MOTOR1_ADC_OFF_DIAG) return motor1_current_capture(true);
  if ((htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U ||
      (htim1.Instance->CCER & ~TIM_CCER_CC4E) != 0U) return false;
  motor1_adc_boundary_valid = 0U;
  motor1_adc_boundary_record(0U);
  CLEAR_BIT(htim1.Instance->CR1, TIM_CR1_CEN);
  const bool stopped1 = HAL_ADCEx_RegularStop_DMA(&hadc1) == HAL_OK;
  motor1_adc_boundary_record(1U);
  const bool stopped2 = HAL_ADCEx_RegularStop_DMA(&hadc2) == HAL_OK;
  motor1_adc_boundary_record(2U);
  if (!stopped1 || !stopped2) {
    motor1_adc_regular_fault = true;
    return false;
  }
  const bool captured = motor1_current_capture(true);
  motor1_adc_boundary_record(3U);
  CLEAR_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  CLEAR_BIT(htim1.Instance->CR1, TIM_CR1_CEN);
  htim1.Instance->CCER = 0U;
  motor1_adc_boundary_record(4U);
  const bool restored1 = HAL_ADC_Start_DMA(&hadc1, (uint32_t *)motor_adc1_dma, 3U) == HAL_OK;
  motor1_adc_boundary_record(5U);
  const bool restored2 = HAL_ADC_Start_DMA(&hadc2, (uint32_t *)motor_adc2_dma, 2U) == HAL_OK;
  motor1_adc_boundary_record(6U);
  motor1_adc_regular_fault = motor1_adc_regular_fault || !restored1 || !restored2;
  if (motor1_adc_regular_fault) return false;
  const uint32_t saved_primask = __get_PRIMASK();
  __disable_irq();
  motor1_voltage_sequence = motor1_voltage_peer_sequence = 0U;
  motor1_adc_start_event_count = 0U;
  motor1_adc_irq_probe_count = 0U;
  motor1_adc_irq_probe_armed = MOTOR1_ADC_RUN_CAPTURE_DIAG != 0U;
  motor1_voltage_paired = motor1_voltage_rejected = motor1_voltage_peer_cycle = 0U;
  motor1_voltage_peer_valid = false;
  for (uint8_t i = 0U; i < 2U; ++i) {
    motor1_voltage_counter_min[i] = UINT16_MAX;
    motor1_voltage_counter_max[i] = 0U;
  }
  for (uint8_t i = 0U; i < 4U; ++i) motor1_voltage_reject_reason[i] = 0U;
  motor1_adc_reject_reset();
  motor1_adc_boundary_record(7U);
  __set_PRIMASK(saved_primask);
  motor1_adc_boundary_record(8U);
  return captured;
}

static bool motor1_adc_timing_probe(void)
{
  const bool stopped1 = HAL_ADCEx_RegularStop_DMA(&hadc1) == HAL_OK;
  const bool stopped2 = HAL_ADCEx_RegularStop_DMA(&hadc2) == HAL_OK;
  const bool captured = stopped1 && stopped2 && motor1_current_capture(!motor1_current_ready);
  const bool restored1 = HAL_ADC_Start_DMA(&hadc1, (uint32_t *)motor_adc1_dma, 3U) == HAL_OK;
  const bool restored2 = HAL_ADC_Start_DMA(&hadc2, (uint32_t *)motor_adc2_dma, 2U) == HAL_OK;
  motor1_adc_regular_fault = motor1_adc_regular_fault || !restored1 || !restored2;
  return captured && restored1 && restored2;
}

static void motor1_voltage_epoch_dump(void)
{
  char message[256];
  int length = snprintf(message, sizeof(message),
    "EFRAME1 count=%lu SNAPSHOT_EPOCH_NOT_CONVERSION_ID\r\n", (unsigned long)motor1_epoch_frame_count);
  HAL_UART_Transmit(&huart3, (uint8_t *)message, length, 100U);
  for (uint32_t i = 0U; i < motor1_epoch_frame_count; ++i) {
    const motor_adc_epoch_snapshot_t *sample = &motor1_epoch_frames[i];
    length = snprintf(message, sizeof(message),
      "E1,%lu,%u,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%lu,%lu,%lu,%u,%u,%u\r\n",
      (unsigned long)i, sample->adc, (unsigned long)sample->period_before, (unsigned long)sample->period_after,
      (unsigned long)sample->cycle_before, (unsigned long)sample->cycle_after,
      sample->counter_before, sample->counter_after, sample->remaining_before, sample->remaining_after,
      (unsigned long)sample->flags_before, (unsigned long)sample->flags_after, (unsigned long)sample->adc_status,
      sample->raw[0], sample->raw[1], sample->raw[2]);
    HAL_UART_Transmit(&huart3, (uint8_t *)message, length, 100U);
  }
}

static bool motor1_voltage_epoch_probe(bool capture_frames)
{
  if (!MOTOR1_ADC_OFF_DIAG || !MOTOR1_ADC_OFF_BRIDGE_ONLY ||
      motor1_drive_active || motor2_drive_active ||
      (RCC->APB1LENR & RCC_APB1LENR_TIM2EN) != 0U ||
      HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) != GPIO_PIN_RESET ||
      HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) != GPIO_PIN_RESET ||
      (htim1.Instance->CR1 & (TIM_CR1_CEN | TIM_CR1_UDIS | TIM_CR1_OPM | TIM_CR1_CMS | TIM_CR1_DIR)) != 0U ||
      (htim1.Instance->SMCR & (TIM_SMCR_SMS | TIM_SMCR_ECE)) != 0U || htim1.Instance->CCER != 0U ||
      (htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U || htim8.Instance->CCER != 0U ||
      (htim8.Instance->BDTR & TIM_BDTR_MOE) != 0U || htim1.Instance->PSC != 0U ||
      htim1.Instance->ARR != 5999U || htim1.Instance->RCR != 0U ||
      (htim1.Instance->CR2 & TIM_CR2_MMS) != TIM_TRGO_UPDATE) return false;
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM2_FORCE_RESET();
  __HAL_RCC_TIM2_RELEASE_RESET();
  TIM2->CR1 = TIM2->CR2 = TIM2->SMCR = TIM2->DIER = TIM2->CCER = 0U;
  TIM2->PSC = 0U;
  TIM2->ARR = UINT32_MAX;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->SR = TIM2->CNT = 0U;
  TIM2->SMCR = TIM_TS_ITR0 | TIM_SLAVEMODE_EXTERNAL1;
  SET_BIT(TIM2->CR1, TIM_CR1_CEN);
  motor1_epoch_frame_count = 0U;
  motor1_epoch_frames_active = capture_frames;
  const uint32_t start_counter = htim1.Instance->CNT;
  const uint32_t start_cycle = DWT->CYCCNT;
  const uint32_t start_tick = HAL_GetTick();
  bool completed = false;
  SET_BIT(htim1.Instance->CR1, TIM_CR1_CEN);
  for (;;) {
    if (uart_command_ready) { uart_command_ready = false; break; }
    if (HAL_GPIO_ReadPin(USER_KEY4_N_GPIO_Port, USER_KEY4_N_Pin) == GPIO_PIN_RESET ||
        HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) != GPIO_PIN_RESET ||
        HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) != GPIO_PIN_RESET ||
        htim1.Instance->CCER != 0U || (htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U ||
        htim8.Instance->CCER != 0U || (htim8.Instance->BDTR & TIM_BDTR_MOE) != 0U) break;
    if (HAL_GetTick() - start_tick >= 50U) { completed = true; break; }
    HAL_Delay(1U);
  }
  CLEAR_BIT(htim1.Instance->CR1, TIM_CR1_CEN);
  motor1_epoch_frames_active = false;
  const uint32_t elapsed = DWT->CYCCNT - start_cycle;
  const uint32_t end_counter = htim1.Instance->CNT;
  const uint32_t epochs = TIM2->CNT;
  CLEAR_BIT(TIM2->CR1, TIM_CR1_CEN);
  motor1_pwm_stop();
  motor2_pwm_stop();
  __HAL_RCC_TIM2_FORCE_RESET();
  __HAL_RCC_TIM2_RELEASE_RESET();
  __HAL_RCC_TIM2_CLK_DISABLE();
  char message[192];
  const int length = snprintf(message, sizeof(message),
    "EPOCH1 %s epochs=%lu elapsed_cycles=%lu cnt=%lu,%lu core_hz=%lu POWER_PWM_OFF NOT_PAIRING_PROOF\r\n",
    completed ? "DONE" : "ABORT", (unsigned long)epochs, (unsigned long)elapsed,
    (unsigned long)start_counter, (unsigned long)end_counter, (unsigned long)SystemCoreClock);
  HAL_UART_Transmit(&huart3, (uint8_t *)message, length, 100U);
  if (capture_frames) motor1_voltage_epoch_dump();
  return completed;
}

static bool motor1_voltage_probe(void)
{
  if (!MOTOR1_ADC_OFF_DIAG || (htim1.Instance->CR1 & TIM_CR1_CEN) != 0U ||
      (htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U || htim1.Instance->CCER != 0U) return false;
  const uint32_t saved_compare = htim1.Instance->CCR4;
  const uint32_t paired_before = motor1_voltage_paired;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 240U);
  motor1_voltage_idle_capture = true;
  __HAL_TIM_ENABLE(&htim1);
  HAL_Delay(50U);
  __HAL_TIM_DISABLE(&htim1);
  motor1_voltage_idle_capture = false;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, saved_compare);
  return motor1_voltage_paired - paired_before >= 16U;
}

static bool motor1_voltage_driver_probe(void)
{
  if (!MOTOR1_ADC_OFF_DIAG || !MOTOR1_ADC_OFF_BRIDGE_ONLY) return false;
  bool success = drv8301_init();
  if (success) success = motor1_voltage_probe();
  const uint32_t input_levels = GPIOE->IDR & 0x3F00U;
  const uint32_t timer_outputs = htim1.Instance->CCER;
  const uint32_t timer_enable = htim1.Instance->BDTR & TIM_BDTR_MOE;
  motor1_pwm_stop();
  char message[128];
  const int length = snprintf(message, sizeof(message), "REG1E SAMPLE PWM_IDR=0x%04lX CCER=0x%04lX MOE=%u\r\n",
                              (unsigned long)input_levels, (unsigned long)timer_outputs,
                              timer_enable != 0U ? 1U : 0U);
  HAL_UART_Transmit(&huart3, (uint8_t *)message, length, 100U);
  return success;
}

static bool motor1_voltage_meter_probe(void)
{
  const uint32_t bus = motor1_bus_mv();
  if (!MOTOR1_ADC_OFF_DIAG || !MOTOR1_ADC_OFF_BRIDGE_ONLY || motor1_drive_active || motor2_drive_active ||
      motor1_last_fault != MOTOR_FAULT_NONE || bus < 10000U || bus > 13000U ||
      (GPIOE->IDR & 0x3F00U) != 0U ||
      HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) != GPIO_PIN_RESET ||
      HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) != GPIO_PIN_RESET ||
      (htim1.Instance->CR1 & TIM_CR1_CEN) != 0U || htim1.Instance->CCER != 0U ||
      (htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U ||
      (htim8.Instance->BDTR & TIM_BDTR_MOE) != 0U) return false;
  bool completed = false;
  const uint32_t paired_before = motor1_voltage_paired;
  if (drv8301_init()) {
    const uint32_t start = HAL_GetTick();
    motor1_voltage_idle_capture = true;
    __HAL_TIM_ENABLE(&htim1);
    const char active[] = "METER1 ACTIVE limit_ms=10000 POWER_PWM_OFF\r\n";
    HAL_UART_Transmit(&huart3, (uint8_t *)active, sizeof(active) - 1U, 100U);
    for (;;) {
      const uint32_t current_bus = motor1_bus_mv();
      if (uart_command_ready) { uart_command_ready = false; break; }
      if ((GPIOE->IDR & 0x3F00U) != 0U || htim1.Instance->CCER != 0U ||
          (htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U ||
          (htim8.Instance->BDTR & TIM_BDTR_MOE) != 0U ||
          HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) != GPIO_PIN_RESET ||
          HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) != GPIO_PIN_SET ||
          HAL_GPIO_ReadPin(DRV1_NFAULT_GPIO_Port, DRV1_NFAULT_Pin) != GPIO_PIN_SET ||
          HAL_GPIO_ReadPin(USER_KEY4_N_GPIO_Port, USER_KEY4_N_Pin) == GPIO_PIN_RESET ||
          motor1_last_fault != MOTOR_FAULT_NONE || current_bus < 10000U || current_bus > 13000U) break;
      if (HAL_GetTick() - start >= 10000U) { completed = true; break; }
      HAL_Delay(1U);
    }
  }
  motor1_voltage_idle_capture = false;
  const uint16_t phase[3] = {motor_adc1_dma[0], motor_adc2_dma[0], motor_adc1_dma[2]};
  const uint32_t input_levels = GPIOE->IDR & 0x3F00U;
  motor1_pwm_stop();
  char message[128];
  const int length = snprintf(message, sizeof(message), "METER1 SAMPLE raw=%u,%u,%u PWM_IDR=0x%04lX paired=%lu\r\n",
    phase[0], phase[1], phase[2], (unsigned long)input_levels,
    (unsigned long)(motor1_voltage_paired - paired_before));
  HAL_UART_Transmit(&huart3, (uint8_t *)message, length, 100U);
  return completed && motor1_voltage_paired - paired_before >= 16U;
}

static bool motor1_voltage_current_probe(void)
{
  if (!MOTOR1_ADC_OFF_DIAG || !MOTOR1_ADC_OFF_BRIDGE_ONLY ||
      (htim1.Instance->CR1 & TIM_CR1_CEN) != 0U ||
      (htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U || htim1.Instance->CCER != 0U) return false;
  const uint32_t saved_compare = htim1.Instance->CCR4;
  bool started = motor1_current_calibrate() && drv8301_init();
  const uint32_t paired_before = motor1_voltage_paired;
  const uint32_t current_before = motor1_current_sample_sequence;
  if (started) {
    htim1.Instance->CCR4 = 239U;
    htim1.Instance->CCER = TIM_CCER_CC4E;
    motor1_voltage_idle_capture = true;
    started = HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_4) == HAL_OK;
    if (started) HAL_Delay(50U);
  }
  motor1_voltage_idle_capture = false;
  motor1_pwm_stop();
  htim1.Instance->CCR4 = saved_compare;
  return started && motor1_voltage_paired - paired_before >= 16U &&
    motor1_current_sample_sequence - current_before >= 100U;
}

static uint32_t motor1_bus_mv(void)
{
  return (uint32_t)(motor_voltage_from_adc(motor_adc3_dma[1], (float)adc3_vdda_mv / 1000.0f,
    65535U, 150000.0f, 18000.0f) * 1000.0f);
}

static void motor1_fixed_pwm_stop_irq(void)
{
  CLEAR_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  htim1.Instance->CCER = 0U;
  DRV1_EN_GATE_GPIO_Port->BSRR = (uint32_t)DRV1_EN_GATE_Pin << 16U;
  CLEAR_BIT(htim1.Instance->CR1, TIM_CR1_CEN);
  CLEAR_BIT(htim1.Instance->DIER, TIM_DIER_UIE);
  motor1_fixed_pwm_elapsed_cycles = DWT->CYCCNT - motor1_fixed_pwm_start_cycle;
  motor1_drive_active = false;
  motor1_fixed_pwm_active = false;
  motor1_fixed_pwm_done = true;
}

static bool motor1_fixed_pwm_start(bool dry)
{
  const uint32_t bus = motor1_bus_mv();
  if (!MOTOR1_ADC_OFF_DIAG || MOTOR1_ADC_OFF_BRIDGE_ONLY || MOTOR1_ADC_RUN_CAPTURE_DIAG || motor1_fixed_pwm_session ||
      motor1_drive_active || motor2_drive_active || motor1_adc_regular_fault ||
      motor1_last_fault != MOTOR_FAULT_NONE || bus < 10000U || bus > 13000U ||
      (htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U || htim1.Instance->CCER != 0U ||
      (htim8.Instance->BDTR & TIM_BDTR_MOE) != 0U || htim8.Instance->CCER != 0U ||
      HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) != GPIO_PIN_RESET ||
      HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) != GPIO_PIN_RESET ||
      htim1.Instance->ARR != 5999U || htim1.Instance->PSC != 0U || htim1.Instance->RCR != 0U)
    return false;
  if (!motor1_current_capture(true) || !motor1_current_ready) {
    motor1_start_failure_reason = "CURRENT_CAL";
    motor1_pwm_stop();
    return false;
  }
  if (dry) {
    motor1_pwm_stop();
    return true;
  }
  if (!drv8301_init()) {
    motor1_start_failure_reason = "DRV_REINIT";
    motor1_pwm_stop();
    return false;
  }
  const uint32_t saved_primask = __get_PRIMASK();
  __disable_irq();
  const uint32_t enable_bus = motor1_bus_mv();
  if (enable_bus < 10000U || enable_bus > 13000U ||
      HAL_GPIO_ReadPin(DRV1_NFAULT_GPIO_Port, DRV1_NFAULT_Pin) != GPIO_PIN_SET) {
    motor1_pwm_stop();
    __set_PRIMASK(saved_primask);
    return false;
  }
  CLEAR_BIT(htim1.Instance->CR1, TIM_CR1_CEN);
  CLEAR_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  htim1.Instance->CCER = 0U;
  htim1.Instance->CCR1 = 480U;
  htim1.Instance->CCR2 = htim1.Instance->CCR3 = 0U;
  htim1.Instance->CCR4 = 239U;
  htim1.Instance->CNT = 0U;
  htim1.Instance->EGR = TIM_EGR_UG;
  htim1.Instance->SR = ~TIM_SR_UIF;
  motor1_fixed_pwm_periods = 0U;
  motor1_fixed_pwm_stale_periods = 0U;
  motor1_fixed_pwm_overcurrent_count = 0U;
  motor1_fixed_pwm_last_current = motor1_current_sample_sequence;
  motor1_fixed_pwm_done = false;
  motor1_fixed_pwm_elapsed_cycles = 0U;
  motor1_fixed_pwm_session = motor1_fixed_pwm_active = true;
  motor1_voltage_trace_fixed = true;
  motor_bemf_trace_arm(&motor1_voltage_trace[0]);
  motor_bemf_trace_arm(&motor1_voltage_trace[1]);
  motor1_sensorless_active = motor1_sine_active = motor1_sensorless_fault_pending = false;
  motor1_openloop_state = MOTOR1_OPENLOOP_RUN;
  motor1_openloop_step = 0U;
  motor1_openloop_step_cycle = DWT->CYCCNT;
  motor1_voltage_run_tick = HAL_GetTick();
  motor1_drive_active = true;
  HAL_NVIC_SetPriority(TIM1_UP_IRQn, 0U, 0U);
  HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
  HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
  htim1.Instance->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC4E;
  SET_BIT(htim1.Instance->DIER, TIM_DIER_UIE);
  motor1_fixed_pwm_start_cycle = DWT->CYCCNT;
  SET_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  SET_BIT(htim1.Instance->CR1, TIM_CR1_CEN);
  __DSB();
  __set_PRIMASK(saved_primask);
  return true;
}

void motor1_fixed_pwm_update_irq(void)
{
  if (!motor1_fixed_pwm_active) return;
  ++motor1_fixed_pwm_periods;
  if (HAL_GPIO_ReadPin(DRV1_NFAULT_GPIO_Port, DRV1_NFAULT_Pin) != GPIO_PIN_SET)
    motor1_last_fault = MOTOR_FAULT_DRIVER;
  if (motor1_current_sample_sequence != motor1_fixed_pwm_last_current) {
    motor1_fixed_pwm_last_current = motor1_current_sample_sequence;
    motor1_fixed_pwm_stale_periods = 0U;
    if (motor1_current_over_limit()) {
      if (++motor1_fixed_pwm_overcurrent_count >= 3U) motor1_last_fault = MOTOR_FAULT_OVERCURRENT;
    } else motor1_fixed_pwm_overcurrent_count = 0U;
  } else if (++motor1_fixed_pwm_stale_periods >= 20U) motor1_last_fault = MOTOR_FAULT_ADC;
  // 99.5ms截止，预留0.5ms中断响应余量，不依赖主循环或UART。
  if (motor1_fixed_pwm_periods >= 1990U ||
      DWT->CYCCNT - motor1_fixed_pwm_start_cycle >= motor_cycles_from_us(99500U) ||
      motor1_last_fault != MOTOR_FAULT_NONE)
    motor1_fixed_pwm_stop_irq();
}

static bool motor1_current_capture(bool update_offset)
{
  if ((htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U) return false;
#if MOTOR1_ADC_FAST_DIAG
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, MOTOR1_ADC_DIAG_COMPARE);
#elif MOTOR1_ADC_OFF_DIAG
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 240U);
#endif
  const bool driver_was_enabled = HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) == GPIO_PIN_SET;
  if (!driver_was_enabled && !drv8301_init()) return false;
  const bool timer_was_running = (htim1.Instance->CR1 & TIM_CR1_CEN) != 0U;
  CLEAR_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  htim1.Instance->CCER = 0U;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
  motor1_current_calibration_sum_u = 0U;
  motor1_current_calibration_sum_v = 0U;
  motor1_current_calibration_count = 0U;
  motor1_current_capture_min[0] = UINT16_MAX;
  motor1_current_capture_min[1] = UINT16_MAX;
  motor1_current_capture_max[0] = 0U;
  motor1_current_capture_max[1] = 0U;
  motor1_adc_latency_min = UINT16_MAX;
  motor1_adc_latency_max = 0U;
  motor1_current_calibration_active = true;
  if (HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_4) != HAL_OK) {
    motor1_current_calibration_active = false;
    if (!driver_was_enabled) HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_RESET);
    return false;
  }
  const uint32_t start_tick = HAL_GetTick();
  while (motor1_current_calibration_count < 16U && HAL_GetTick() - start_tick < 100U) HAL_Delay(1U);
  motor1_current_calibration_active = false;
  HAL_TIM_OC_Stop(&htim1, TIM_CHANNEL_4);
  htim1.Instance->CCER = 0U;
  if (!timer_was_running) __HAL_TIM_DISABLE(&htim1);
  if (!driver_was_enabled) HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_RESET);
  if (motor1_current_calibration_count < 16U) return false;
  motor1_current_raw_u = (uint16_t)(motor1_current_calibration_sum_u / motor1_current_calibration_count);
  motor1_current_raw_v = (uint16_t)(motor1_current_calibration_sum_v / motor1_current_calibration_count);
  if (update_offset) {
    motor1_current_u_offset = motor1_current_raw_u;
    motor1_current_v_offset = motor1_current_raw_v;
    motor1_current_sample_valid = false;
    motor1_current_sample_sequence = 0U;
    motor1_current_ready = true;
  }
  return true;
}

static void motor1_current_print(void)
{
  if (!motor1_current_ready) {
    HAL_UART_Transmit(&huart3, (uint8_t *)"ICUR unavailable: offset not ready\r\n",
                      sizeof("ICUR unavailable: offset not ready\r\n") - 1U, 100U);
    return;
  }
  const uint16_t raw_u = motor1_current_raw_u;
  const uint16_t raw_v = motor1_current_raw_v;
  const int32_t delta_u = (int32_t)raw_u - (int32_t)motor1_current_u_offset;
  const int32_t delta_v = (int32_t)raw_v - (int32_t)motor1_current_v_offset;
  const int32_t current_u_ma = motor1_current_milliamps(delta_u);
  const int32_t current_v_ma = motor1_current_milliamps(delta_v);
  const int32_t current_w_ma = -current_u_ma - current_v_ma;
  char current_u_text[16], current_v_text[16], current_w_text[16], buf[176];
  motor_format_milliamps(current_u_text, sizeof(current_u_text), current_u_ma);
  motor_format_milliamps(current_v_text, sizeof(current_v_text), current_v_ma);
  motor_format_milliamps(current_w_text, sizeof(current_w_text), current_w_ma);
  const int len = snprintf(buf, sizeof(buf),
                           "ICUR seq=%lu raw=%u,%u offset=%u,%u delta=%ld,%ld mA=%s,%s,%s VDDA=%lumV\r\n",
                           (unsigned long)motor1_current_sample_sequence,
                           raw_u, raw_v, motor1_current_u_offset, motor1_current_v_offset,
                           (long)delta_u, (long)delta_v,
                           current_u_text, current_v_text, current_w_text,
                           (unsigned long)adc3_vdda_mv);
  HAL_UART_Transmit(&huart3, (uint8_t *)buf, len, 100);
}

static bool motor1_current_over_limit(void)
{
  if (!motor1_current_ready) return false;
  if (!motor1_current_sample_valid) return false;
  return motor_phase_raw_over_limit(motor1_current_u_delta, motor1_current_v_delta,
                                    MOTOR1_CURRENT_LIMIT_RAW);
}

#if MOTOR1_ADC_OFF_BRIDGE_ONLY
__attribute__((optimize("O2"))) static void motor1_voltage_epoch_snapshot(ADC_HandleTypeDef *hadc)
{
  const uint32_t index = motor1_epoch_frame_count;
  if (!motor1_epoch_frames_active || (hadc != &hadc1 && hadc != &hadc2) ||
      index >= MOTOR_ADC_EPOCH_CAPACITY) return;
  motor_adc_epoch_snapshot_t *sample = &motor1_epoch_frames[index];
  sample->period_before = TIM2->CNT;
  sample->cycle_before = DWT->CYCCNT;
  sample->counter_before = (uint16_t)htim1.Instance->CNT;
  sample->remaining_before = (uint16_t)__HAL_DMA_GET_COUNTER(hadc->DMA_Handle);
  sample->flags_before = DMA1->LISR;
  sample->adc_status = hadc->Instance->ISR;
  __DMB();
  sample->raw[0] = hadc == &hadc1 ? motor_adc1_dma[0] : motor_adc2_dma[0];
  sample->raw[1] = hadc == &hadc1 ? motor_adc1_dma[1] : motor_adc2_dma[1];
  sample->raw[2] = hadc == &hadc1 ? motor_adc1_dma[2] : 0U;
  __DMB();
  sample->remaining_after = (uint16_t)__HAL_DMA_GET_COUNTER(hadc->DMA_Handle);
  sample->counter_after = (uint16_t)htim1.Instance->CNT;
  sample->cycle_after = DWT->CYCCNT;
  sample->period_after = TIM2->CNT;
  sample->flags_after = DMA1->LISR;
  sample->adc = hadc == &hadc1 ? 1U : 2U;
  __DMB();
  motor1_epoch_frame_count = index + 1U;
}
#endif

__attribute__((optimize("O2"))) void motor1_voltage_dma_complete(ADC_HandleTypeDef *hadc)
{
  if (!MOTOR1_ADC_OFF_DIAG) return;
#if MOTOR1_ADC_OFF_BRIDGE_ONLY
  if (motor1_epoch_frames_active) {
    motor1_voltage_epoch_snapshot(hadc);
    return;
  }
#endif
  const uint32_t cycle = DWT->CYCCNT;
  const uint16_t counter = (uint16_t)htim1.Instance->CNT;
  const uint16_t trigger_compare = (uint16_t)htim1.Instance->CCR5;
  if (hadc == &hadc1 || hadc == &hadc2) {
    const uint8_t index = hadc == &hadc1 ? 0U : 1U;
    if (counter < motor1_voltage_counter_min[index]) motor1_voltage_counter_min[index] = counter;
    if (counter > motor1_voltage_counter_max[index]) motor1_voltage_counter_max[index] = counter;
  }
  const bool in_window = (htim1.Instance->CR1 & TIM_CR1_CEN) != 0U &&
    trigger_compare == MOTOR1_ADC_OFF_TRIGGER_COMPARE && counter >= trigger_compare && counter < 5900U;
  if (hadc == &hadc2) {
    ++motor1_voltage_peer_sequence;
    motor1_voltage_peer_cycle = cycle;
    motor1_voltage_peer_raw = motor_adc2_dma[0];
    motor1_voltage_peer_valid = in_window && motor_adc_regular_peer_window(counter, trigger_compare);
    motor1_adc_start_event_record(2U, cycle, counter);
    return;
  }
  if (hadc != &hadc1) return;
  ++motor1_voltage_sequence;
  motor1_adc_start_event_record(1U, cycle, counter);
  if (!in_window || !motor_adc_regular_frame_valid_at(motor1_voltage_sequence,
      motor1_voltage_peer_sequence, motor1_voltage_peer_valid,
      cycle - motor1_voltage_peer_cycle, counter, trigger_compare)) {
    ++motor1_voltage_rejected;
    uint8_t mask = 0U;
    if (!motor1_voltage_peer_valid) { ++motor1_voltage_reject_reason[0]; mask |= 1U; }
    if (motor1_voltage_sequence != motor1_voltage_peer_sequence) { ++motor1_voltage_reject_reason[1]; mask |= 2U; }
    if (cycle - motor1_voltage_peer_cycle > 4800U) { ++motor1_voltage_reject_reason[2]; mask |= 4U; }
    if (!in_window || counter < (uint32_t)trigger_compare + 1600U) { ++motor1_voltage_reject_reason[3]; mask |= 8U; }
    motor1_adc_reject_record(mask);
    return;
  }
  ++motor1_voltage_paired;
  motor1_coast_capture(cycle, counter);
  if ((!motor1_voltage_trace[0].armed && !motor1_voltage_trace[1].armed) ||
      (!motor1_drive_active && !motor1_voltage_idle_capture) ||
      (motor1_drive_active && (motor1_openloop_state != MOTOR1_OPENLOOP_RUN ||
                              cycle - motor1_commutation_cycle < 14400U))) return;
  const uint16_t phase[3] = {motor_adc1_dma[0], motor1_voltage_peer_raw, motor_adc1_dma[2]};
  const uint8_t step = motor1_openloop_step % 6U;
  const uint8_t floating[6] = {2U, 1U, 0U, 2U, 1U, 0U};
  const int32_t midpoint = ((int32_t)phase[0] + phase[1] + phase[2]) / 3;
  const motor_bemf_trace_sample_t sample = {
    cycle, {phase[0], phase[1], phase[2]}, (int32_t)phase[floating[step]] - midpoint, step
  };
  const uint8_t page = motor1_voltage_trace[0].armed ? 0U : 1U;
  const uint16_t index = motor1_voltage_trace[page].count;
  if (motor_bemf_trace_capture(&motor1_voltage_trace[page], &sample)) {
    const bool commutation_valid = motor1_drive_active && !motor1_fixed_pwm_session;
    motor1_voltage_timing[page][index] = (motor_voltage_trace_timing_t){
      commutation_valid ? motor1_commutation_cycle : 0U, motor1_voltage_peer_cycle, counter, commutation_valid
    };
  }
}

static void motor1_voltage_early_arm(void)
{
  motor1_voltage_early_count = 0U;
  motor1_voltage_early_armed = MOTOR1_ADC_OFF_DIAG != 0U;
}

__attribute__((optimize("O2"))) static void motor1_voltage_early_capture(void)
{
  const uint16_t index = motor1_voltage_early_count;
  if (!MOTOR1_ADC_OFF_DIAG || !motor1_voltage_early_armed || index >= MOTOR_BEMF_TRACE_CAPACITY ||
      motor1_current_calibration_active || !motor1_current_ready || !motor1_current_sample_valid ||
      motor1_fixed_pwm_session || (!motor1_drive_active && !motor1_voltage_idle_capture)) return;
  const uint32_t cycle = DWT->CYCCNT;
  if (motor1_drive_active && (motor1_openloop_state != MOTOR1_OPENLOOP_RUN ||
      cycle - motor1_commutation_cycle < 14400U)) return;
  motor1_voltage_early_trace[index] = (motor_voltage_early_sample_t){
    cycle, motor1_current_sample_sequence, motor1_drive_active ? motor1_commutation_cycle : 0U,
    (uint16_t)htim1.Instance->CNT, (uint16_t)htim1.Instance->CCR4,
    {motor1_bemf_raw[0], motor1_bemf_raw[1], motor1_bemf_raw[2]},
    motor1_openloop_step % 6U, motor1_drive_active
  };
  __DMB();
  motor1_voltage_early_count = index + 1U;
  if (index + 1U == MOTOR_BEMF_TRACE_CAPACITY) motor1_voltage_early_armed = false;
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
#if FOC_RUNTIME_ONLY
  if (hadc == &hadc1) (void)foc_run_adc_irq();
  return;
#elif MOTOR1_FOC_CURRENT_DIAG
  if (hadc == &hadc1) foc_current_adc_irq();
  return;
#endif
  static const uint8_t floating_phase[6] = {2U, 1U, 0U, 2U, 1U, 0U};
  if (hadc != &hadc1) return;
  const uint16_t latency_ticks = motor_timer_elapsed_ticks((uint16_t)htim1.Instance->CNT,
    (uint16_t)htim1.Instance->CCR4, (uint16_t)htim1.Instance->ARR);
  const bool adc1_complete = __HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_JEOS) != 0U;
  const bool adc2_complete = __HAL_ADC_GET_FLAG(&hadc2, ADC_FLAG_JEOS) != 0U;
  if (adc1_complete) {
    ++motor1_adc_frame_sequence;
    if ((htim1.Instance->CR1 & TIM_CR1_CEN) != 0U &&
        (htim1.Instance->CCER & TIM_CCER_CC4E) != 0U) {
      if (latency_ticks < motor1_adc_latency_min) motor1_adc_latency_min = latency_ticks;
      if (latency_ticks > motor1_adc_latency_max) motor1_adc_latency_max = latency_ticks;
    }
    if (!adc2_complete) ++motor1_adc_peer_not_ready;
  }
  if (!motor_adc_injected_frame_ready(adc1_complete, adc2_complete)) return;
  // 消费 ADC2 的完成标记，记录未就绪次数供时序验证。
  __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOC | ADC_FLAG_JEOS);

  if (motor1_current_calibration_active) {
    for (uint8_t phase = 0U; phase < 2U; ++phase) {
      const uint16_t raw = HAL_ADCEx_InjectedGetValue(phase == 0U ? &hadc1 : &hadc2, ADC_INJECTED_RANK_1);
      if (raw < motor1_current_capture_min[phase]) motor1_current_capture_min[phase] = raw;
      if (raw > motor1_current_capture_max[phase]) motor1_current_capture_max[phase] = raw;
    }
    motor1_current_calibration_sum_u += HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
    motor1_current_calibration_sum_v += HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
    ++motor1_current_calibration_count;
  }

  if (motor1_current_ready) {
    motor1_current_u_delta = (int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1) - (int32_t)motor1_current_u_offset;
    motor1_current_v_delta = (int32_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1) - (int32_t)motor1_current_v_offset;
    motor1_current_sample_valid = true;
    ++motor1_current_sample_sequence;
  }

  motor1_bemf_raw[0] = HAL_ADCEx_InjectedGetValue(&hadc1, MOTOR1_VOLTAGE_U_RANK);
  motor1_bemf_raw[1] = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_2);
  motor1_bemf_raw[2] = HAL_ADCEx_InjectedGetValue(&hadc1, MOTOR1_VOLTAGE_W_RANK);
  if (MOTOR1_ADC_OFF_DIAG) motor1_voltage_early_capture();
  if (MOTOR1_ADC_RUN_CAPTURE_DIAG) return;
  if (!motor1_drive_active || motor1_fixed_pwm_session || motor1_openloop_state == MOTOR1_OPENLOOP_ALIGN) return;

  const uint8_t step = motor1_openloop_step % 6U;
  const uint8_t phase = floating_phase[step];
  const int32_t midpoint = ((int32_t)motor1_bemf_raw[0] + motor1_bemf_raw[1] + motor1_bemf_raw[2]) / 3;
  const int32_t delta = (int32_t)motor1_bemf_raw[phase] - midpoint;
  ++motor1_bemf_samples_from_step;

  if (motor1_bemf_next_commutate_sample != 0U &&
      motor1_bemf_samples_from_step >= motor1_bemf_next_commutate_sample) {
    motor1_openloop_apply_step((motor1_openloop_step + 1U) % 6U, motor1_sixstep_duty_percent);
    motor1_openloop_step_cycle = DWT->CYCCNT;
    return;
  }

  if (motor1_sensorless_active && motor1_bemf_next_commutate_sample == 0U &&
      motor1_bemf_samples_from_step >= motor1_openloop_interval_ms * 30U) {
    motor1_sensorless_fault_pending = true;
    return;
  }

  if (!motor_bemf_sample_is_valid(motor1_bemf_samples_from_step, MOTOR1_BEMF_BLANK_SAMPLES)) return;
  if (motor1_bemf_samples_from_step == MOTOR1_BEMF_BLANK_SAMPLES + 1U) {
    motor1_bemf_delta_min = delta;
    motor1_bemf_delta_max = delta;
    for (uint8_t i = 0U; i < 3U; ++i) motor1_bemf_raw_min[i] = motor1_bemf_raw_max[i] = motor1_bemf_raw[i];
  } else {
    if (delta < motor1_bemf_delta_min) motor1_bemf_delta_min = delta;
    if (delta > motor1_bemf_delta_max) motor1_bemf_delta_max = delta;
    for (uint8_t i = 0U; i < 3U; ++i) {
      if (motor1_bemf_raw[i] < motor1_bemf_raw_min[i]) motor1_bemf_raw_min[i] = motor1_bemf_raw[i];
      if (motor1_bemf_raw[i] > motor1_bemf_raw_max[i]) motor1_bemf_raw_max[i] = motor1_bemf_raw[i];
    }
  }
  if (motor1_bemf_trace.armed && !motor1_sensorless_active &&
      motor1_openloop_state == MOTOR1_OPENLOOP_RUN) {
    const motor_bemf_trace_sample_t trace_sample = {
      DWT->CYCCNT,
      {motor1_bemf_raw[0], motor1_bemf_raw[1], motor1_bemf_raw[2]},
      delta,
      step
    };
    (void)motor_bemf_trace_capture(&motor1_bemf_trace, &trace_sample);
  }
  if (motor_bemf_observer_sample(&motor1_bemf_observer, delta, MOTOR1_BEMF_THRESHOLD_RAW,
                                 MOTOR1_BEMF_CONFIRM_SAMPLES)) {
    motor1_bemf_crossed = true;
    const uint32_t crossing_cycle = DWT->CYCCNT;
    const uint32_t previous_crossing_cycle = motor1_bemf_last_cross_cycle;
    motor1_bemf_last_cross_cycle = crossing_cycle;
    if (motor1_sensorless_active && previous_crossing_cycle != 0U) {
      motor1_bemf_sector_cycles = crossing_cycle - previous_crossing_cycle;
    }
    if (motor1_sensorless_active) {
      motor1_bemf_next_commutate_sample = motor1_bemf_samples_from_step * 2U;
    }
  }
}

static bool motor1_capture_start_allowed(bool after_calibration)
{
  if (!MOTOR1_ADC_RUN_CAPTURE_DIAG) return true;
  if (HAL_GPIO_ReadPin(USER_KEY4_N_GPIO_Port, USER_KEY4_N_Pin) == GPIO_PIN_RESET) return false;
  const uint32_t bus = motor1_bus_mv();
  return motor1_command_frequency_millihz == MOTOR1_ADC_CAPTURE_FREQUENCY_HZ * 1000U &&
    bus >= 10000U && bus <= 13000U && motor1_last_fault == MOTOR_FAULT_NONE &&
    !motor1_adc_regular_fault && !motor2_drive_active && motor1_voltage_trace[0].armed && motor1_voltage_trace[1].armed &&
    HAL_GPIO_ReadPin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin) == GPIO_PIN_RESET &&
    (htim8.Instance->BDTR & TIM_BDTR_MOE) == 0U &&
    (!after_calibration ||
     (HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) == GPIO_PIN_SET &&
      HAL_GPIO_ReadPin(DRV1_NFAULT_GPIO_Port, DRV1_NFAULT_Pin) == GPIO_PIN_SET));
}

static bool motor1_openloop_start(void)
{
#if MOTOR1_FOC_CURRENT_DIAG
  motor1_start_failure_reason = "FOC_CURRENT_NOT_ACCEPTED";
  return false;
#endif
  motor1_start_failure_reason = NULL;
  if (MOTOR1_ADC_FAST_DIAG) {
    motor1_start_failure_reason = "ADC_DIAG_ONLY";
    return false;
  }
  if (MOTOR1_ADC_OFF_DIAG && MOTOR1_ADC_OFF_BRIDGE_ONLY) {
    motor1_start_failure_reason = "ADC_OFF_BRIDGE_ONLY";
    return false;
  }
  if (!motor1_capture_start_allowed(false)) {
    motor1_start_failure_reason = "CAPTURE_GUARD";
    return false;
  }
  if (motor1_adc_regular_fault) {
    motor1_start_failure_reason = "ADC_REGULAR_RESTORE";
    return false;
  }
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
  HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_RESET);
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) motor1_start_failure_reason = "PWM_U";
  else if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK) motor1_start_failure_reason = "PWM_V";
  else if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK) motor1_start_failure_reason = "PWM_W";
  else if (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) motor1_start_failure_reason = "PWMN_U";
  else if (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2) != HAL_OK) motor1_start_failure_reason = "PWMN_V";
  else if (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3) != HAL_OK) motor1_start_failure_reason = "PWMN_W";
  if (motor1_start_failure_reason != NULL) {
    motor1_pwm_stop();
    return false;
  }

  CLEAR_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  htim1.Instance->CCER = TIM_CCER_CC4E;
  if (!drv8301_init()) {
    motor1_start_failure_reason = "DRV_REINIT";
    motor1_pwm_stop();
    return false;
  }
  if (!motor1_current_calibrate()) {
    motor1_start_failure_reason = "CURRENT_CAL";
    motor1_pwm_stop();
    return false;
  }
  if (!motor1_capture_start_allowed(true)) {
    motor1_start_failure_reason = "CAPTURE_GUARD_AFTER_CAL";
    motor1_pwm_stop();
    return false;
  }
  CLEAR_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  CLEAR_BIT(htim1.Instance->CR1, TIM_CR1_CEN);
  // 首步和运行状态准备完成后再开触发，避免启动临界区跨越首批DMA完成。
  motor1_openloop_step = 0U;
  motor1_handoff_phase = 0U;
  motor1_sixstep_duty_percent = MOTOR1_SIXSTEP_ALIGN_DUTY_PERCENT;
  motor1_last_fault = MOTOR_FAULT_NONE;
  motor1_drive_active = false;
  motor1_sensorless_active = false;
  motor1_bemf_last_cross_cycle = 0U;
  motor1_bemf_sector_cycles = 0U;
  motor1_sensorless_lock_count = 0U;
  motor1_sensorless_fault_pending = false;
  motor_bemf_observer_reset(&motor1_bemf_observer);
  motor1_openloop_state = MOTOR1_OPENLOOP_ALIGN;
  motor1_openloop_state_tick = HAL_GetTick();
  motor1_openloop_step_cycle = DWT->CYCCNT;
  motor1_openloop_interval_ms = MOTOR1_START_INTERVAL_MS;
  motor1_openloop_interval_us = MOTOR1_START_INTERVAL_MS * 1000U;
  motor1_openloop_interval_tick = motor1_openloop_state_tick;
  motor1_sine_active = motor1_command_frequency_millihz < 45000U;
  motor1_sine_phase = 0U;
  motor1_sine_phase_q16 = 0U;
  motor1_sine_frequency_millihz = 0U;
  motor1_sine_modulation_percent = MOTOR1_SINE_ALIGN_MODULATION;
  motor1_sine_last_tick = motor1_openloop_state_tick;
  motor1_sine_frequency_tick = motor1_openloop_state_tick;
  motor1_sine_modulation_tick = motor1_openloop_state_tick;
  if (motor1_sine_active) motor1_sine_apply();
  else motor1_openloop_apply_step(motor1_openloop_step, motor1_sixstep_duty_percent);
  motor1_adc_boundary_record(11U);
  motor1_adc_boundary_record(9U);
  if (HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_4) != HAL_OK) {
    motor1_start_failure_reason = "ADC_TRIGGER";
    motor1_pwm_stop();
    return false;
  }
  motor1_adc_boundary_record(10U);
  SET_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  motor1_drive_active = true;
  motor1_voltage_run_tick = HAL_GetTick();
  return true;
}

static bool motor1_static_test_start(void)
{
  if (MOTOR1_ADC_RUN_CAPTURE_DIAG) return false;
  if (!motor1_openloop_start()) return false;
  motor1_static_test_active = true;
  motor1_sine_active = true;
  motor1_sine_phase = 0U;
  motor1_sine_frequency_millihz = 0U;
  motor1_sine_modulation_percent = MOTOR1_SINE_ALIGN_MODULATION;
  motor1_sine_apply();
  return true;
}

static void motor1_static_test_advance(void)
{
  motor1_sine_phase += 10923U;
  motor1_sine_apply();
  char static_buf[72];
  const int len = snprintf(static_buf, sizeof(static_buf), "M1 static angle=%u deg modulation=%u%%\r\n",
                           (unsigned)(((uint32_t)motor1_sine_phase * 360U) / 65536U),
                           motor1_sine_modulation_percent);
  HAL_UART_Transmit(&huart3, (uint8_t *)static_buf, len, 100);
}

static uint16_t motor1_openloop_duty_percent(uint8_t speed_level)
{
  (void)speed_level;
  return motor_openloop_modulation_percent(motor1_command_frequency_millihz);
}

static uint32_t motor1_sine_target_frequency_millihz(uint8_t speed_level)
{
  (void)speed_level;
  return motor1_command_frequency_millihz;
}

static int16_t motor1_sine_q15(uint16_t phase)
{
  static const int16_t sine_quarter[65] = {0, 804, 1608, 2410, 3212, 4011, 4808, 5602,
    6393, 7179, 7962, 8739, 9512, 10278, 11039, 11793, 12539, 13279, 14010, 14732,
    15446, 16151, 16846, 17530, 18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
    23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790, 27245, 27683, 28105, 28510,
    28898, 29268, 29621, 29956, 30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971,
    32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757, 32767};
  const uint16_t index = (phase & 0x3FFFU) >> 8;
  const uint16_t fraction = phase & 0xFFU;
  const int32_t rise = sine_quarter[index] + (((int32_t)sine_quarter[index + 1U] - sine_quarter[index]) * fraction + 128) / 256;
  const int32_t fall = sine_quarter[64U - index] - (((int32_t)sine_quarter[64U - index] - sine_quarter[63U - index]) * fraction + 128) / 256;
  switch (phase >> 14) {
    case 0U: return (int16_t)rise;
    case 1U: return (int16_t)fall;
    case 2U: return (int16_t)-rise;
    default: return (int16_t)-fall;
  }
}

static void motor1_sine_apply(void)
{
  const int32_t amplitude = ((int32_t)PWM_PERIOD * motor1_sine_modulation_percent) / 200;
  const int32_t center = PWM_PERIOD / 2;
  const int32_t duty_u = center + ((int32_t)motor1_sine_q15(motor1_sine_phase) * amplitude) / 32767;
  const int32_t duty_v = center + ((int32_t)motor1_sine_q15((uint16_t)(motor1_sine_phase + 21845U)) * amplitude) / 32767;
  const int32_t duty_w = center + ((int32_t)motor1_sine_q15((uint16_t)(motor1_sine_phase + 43690U)) * amplitude) / 32767;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, duty_u);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, duty_v);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, duty_w);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, PWM_PERIOD - 200U);
  htim1.Instance->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E |
                        TIM_CCER_CC2NE | TIM_CCER_CC3E | TIM_CCER_CC3NE | TIM_CCER_CC4E;
}

static void motor1_sine_update(uint32_t now)
{
  if (motor1_static_test_active) return;
  const uint32_t target_frequency = motor1_sine_target_frequency_millihz(motor1_openloop_speed_level);
  const uint16_t target_modulation = motor1_openloop_duty_percent(motor1_openloop_speed_level);
  if (motor1_openloop_state == MOTOR1_OPENLOOP_ALIGN) {
    if (now - motor1_openloop_state_tick < MOTOR1_ALIGN_TIME_MS) return;
    motor1_openloop_state = MOTOR1_OPENLOOP_RAMP;
    motor1_sine_last_tick = now;
    motor1_sine_frequency_tick = now;
    motor1_sine_modulation_tick = now;
  }
  if (now - motor1_sine_modulation_tick >= MOTOR1_SINE_MODULATION_RAMP_MS) {
    if (motor1_sine_modulation_percent < target_modulation) ++motor1_sine_modulation_percent;
    if (motor1_sine_modulation_percent > target_modulation) --motor1_sine_modulation_percent;
    motor1_sine_modulation_tick = now;
  }
  if (now - motor1_sine_frequency_tick >= MOTOR1_SINE_FREQUENCY_RAMP_PERIOD_MS) {
    const uint32_t steps = (now - motor1_sine_frequency_tick) / MOTOR1_SINE_FREQUENCY_RAMP_PERIOD_MS;
    const uint32_t frequency_error = motor1_sine_frequency_millihz > target_frequency ?
                                     motor1_sine_frequency_millihz - target_frequency :
                                     target_frequency - motor1_sine_frequency_millihz;
    const uint32_t ramp_millihz = frequency_error > MOTOR1_SINE_RAMP_FAST_ERROR_MILLIHZ ?
                                  MOTOR1_SINE_RAMP_FAST_MILLIHZ :
                                  frequency_error > MOTOR1_SINE_RAMP_MEDIUM_ERROR_MILLIHZ ?
                                  MOTOR1_SINE_RAMP_MEDIUM_MILLIHZ : MOTOR1_SINE_RAMP_SLOW_MILLIHZ;
    if (motor1_sine_frequency_millihz < target_frequency) {
      const uint32_t increment = steps * ramp_millihz;
      motor1_sine_frequency_millihz += increment > target_frequency - motor1_sine_frequency_millihz ?
                                        target_frequency - motor1_sine_frequency_millihz : increment;
    }
    if (motor1_sine_frequency_millihz > target_frequency) {
      const uint32_t decrement = steps * ramp_millihz;
      motor1_sine_frequency_millihz -= decrement > motor1_sine_frequency_millihz - target_frequency ?
                                        motor1_sine_frequency_millihz - target_frequency : decrement;
    }
    motor1_sine_frequency_tick += steps * MOTOR1_SINE_FREQUENCY_RAMP_PERIOD_MS;
  }
  while (now != motor1_sine_last_tick) {
    motor1_sine_phase += (uint16_t)((motor1_sine_frequency_millihz * 65536U) / 1000000U);
    ++motor1_sine_last_tick;
  }
  motor1_sine_apply();
  if (motor1_sine_frequency_millihz == target_frequency && motor1_sine_modulation_percent == target_modulation) {
    motor1_openloop_state = MOTOR1_OPENLOOP_RUN;
  }
}

static void motor1_openloop_apply_step(uint8_t step, uint16_t duty_percent)
{
  uint32_t high_enable;
  uint32_t low_enable;
  uint32_t high_channel;
  uint32_t low_channel;
  const uint32_t duty = ((uint32_t)PWM_PERIOD * duty_percent) / 100U;

  switch (step % 6U) {
    case 0U: high_enable = TIM_CCER_CC1E; low_enable = TIM_CCER_CC2NE; high_channel = TIM_CHANNEL_1; low_channel = TIM_CHANNEL_2; break;
    case 1U: high_enable = TIM_CCER_CC1E; low_enable = TIM_CCER_CC3NE; high_channel = TIM_CHANNEL_1; low_channel = TIM_CHANNEL_3; break;
    case 2U: high_enable = TIM_CCER_CC2E; low_enable = TIM_CCER_CC3NE; high_channel = TIM_CHANNEL_2; low_channel = TIM_CHANNEL_3; break;
    case 3U: high_enable = TIM_CCER_CC2E; low_enable = TIM_CCER_CC1NE; high_channel = TIM_CHANNEL_2; low_channel = TIM_CHANNEL_1; break;
    case 4U: high_enable = TIM_CCER_CC3E; low_enable = TIM_CCER_CC1NE; high_channel = TIM_CHANNEL_3; low_channel = TIM_CHANNEL_1; break;
    default: high_enable = TIM_CCER_CC3E; low_enable = TIM_CCER_CC2NE; high_channel = TIM_CHANNEL_3; low_channel = TIM_CHANNEL_2; break;
  }
  const uint32_t saved_primask = __get_PRIMASK();
  __disable_irq();
  // 桥臂和观察器状态完成更新后，再发布新扇区。
  htim1.Instance->CCER = TIM_CCER_CC4E;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, motor_sixstep_sample_compare((uint16_t)duty));
  __HAL_TIM_SET_COMPARE(&htim1, high_channel, duty);
  __HAL_TIM_SET_COMPARE(&htim1, low_channel, PWM_PERIOD);
  htim1.Instance->CCER = high_enable | low_enable | TIM_CCER_CC4E;
  motor1_commutation_cycle = DWT->CYCCNT;
  motor1_bemf_samples_last_step = motor1_bemf_samples_from_step;
  motor1_bemf_initial_sign_last_step = motor1_bemf_observer.initial_sign;
  motor1_bemf_opposite_peak_last_step = motor1_bemf_observer.opposite_peak_count;
  motor1_bemf_crossed_last_step = motor1_bemf_crossed;
  motor1_bemf_delta_min_last_step = motor1_bemf_delta_min;
  motor1_bemf_delta_max_last_step = motor1_bemf_delta_max;
  motor1_bemf_last_step = motor1_openloop_step % 6U;
  for (uint8_t i = 0U; i < 3U; ++i) {
    motor1_bemf_raw_min_last_step[i] = motor1_bemf_raw_min[i];
    motor1_bemf_raw_max_last_step[i] = motor1_bemf_raw_max[i];
  }
  motor1_bemf_samples_from_step = 0U;
  motor1_bemf_next_commutate_sample = 0U;
  motor1_bemf_opposite_count = 0U;
  motor1_bemf_expected_count = 0U;
  motor1_bemf_initial_sign = 0;
  motor1_bemf_crossed = false;
  motor_bemf_observer_reset(&motor1_bemf_observer);
  motor1_openloop_step = step % 6U;
  __DSB();
  __set_PRIMASK(saved_primask);
}

static void motor1_openloop_update(uint32_t now)
{
  if (motor1_fixed_pwm_session) return;
  if (motor1_sine_active) {
    motor1_sine_update(now);
    return;
  }
  if (motor1_sensorless_active) return;
  const uint32_t target_interval_us = motor_sixstep_interval_us(motor1_command_frequency_millihz);
  if (motor1_openloop_state == MOTOR1_OPENLOOP_ALIGN) {
    if (now - motor1_openloop_state_tick < MOTOR1_ALIGN_TIME_MS) return;
    motor1_openloop_state = MOTOR1_OPENLOOP_RAMP;
    motor1_openloop_state_tick = now;
    motor1_openloop_step_cycle = DWT->CYCCNT;
    return;
  }

  if (now - motor1_openloop_interval_tick >= MOTOR1_INTERVAL_SLEW_MS) {
    motor1_openloop_interval_us = motor_sixstep_ramp_interval_ms(motor1_openloop_interval_us,
                                                                   target_interval_us,
                                                                   motor_sixstep_ramp_step_us(motor1_openloop_interval_us));
    motor1_openloop_interval_ms = (motor1_openloop_interval_us + 999U) / 1000U;
    motor1_openloop_interval_tick = now;
    if (motor1_openloop_interval_us == target_interval_us) motor1_openloop_state = MOTOR1_OPENLOOP_RUN;
  }
  if (DWT->CYCCNT - motor1_openloop_step_cycle < motor_cycles_from_us(motor1_openloop_interval_us)) return;
  const bool sensorless_candidate = !MOTOR1_ADC_UW_ORDER_DIAG && !MOTOR1_ADC_OFF_DIAG &&
                                    motor1_openloop_interval_us <= MOTOR1_SENSORLESS_START_INTERVAL_US &&
                                    motor1_bemf_crossed;
  motor1_sensorless_lock_count = motor_sensorless_lock_count_update(motor1_sensorless_lock_count,
                                                                     sensorless_candidate, 6U);
  if (motor1_sensorless_lock_count >= 6U) {
    motor1_sensorless_active = true;
    motor1_openloop_state = MOTOR1_OPENLOOP_RUN;
  }
  motor1_openloop_apply_step((motor1_openloop_step + 1U) % 6U, motor1_sixstep_duty_percent);
  motor1_openloop_step_cycle = DWT->CYCCNT;
}

static void motor1_pwm_stop(void)
{
  motor1_adc_irq_probe_armed = false;
  motor1_coast_armed = false;
  if (motor1_coast.active) {
    if (motor1_coast.exit_mask == 0U) {
      motor1_coast.exit_mask = MOTOR_COAST_EXIT_STOP;
      motor1_coast.exit_cycle = DWT->CYCCNT;
      motor1_coast.exit_fault = motor1_last_fault;
    }
    motor_coast_end(&motor1_coast, DWT->CYCCNT, false);
  }
  motor1_fixed_pwm_active = false;
  motor1_fixed_pwm_session = false;
  CLEAR_BIT(htim1.Instance->DIER, TIM_DIER_UIE);
  motor1_sine_active = false;
  motor1_static_test_active = false;
  motor1_drive_active = false;
  motor1_sensorless_active = false;
  motor1_bemf_last_cross_cycle = 0U;
  motor1_bemf_sector_cycles = 0U;
  CLEAR_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  htim1.Instance->CCER = 0U;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
  HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_RESET);
  HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_3);
  HAL_TIM_OC_Stop(&htim1, TIM_CHANNEL_4);
}

static void motor2_sine_apply(void)
{
  const int32_t period = htim8.Init.Period;
  const int32_t amplitude = period / 8;
  const int32_t center = period / 2;
  const int32_t duty_u = center + ((int32_t)motor1_sine_q15(motor2_sine_phase) * amplitude) / 32767;
  const int32_t duty_v = center + ((int32_t)motor1_sine_q15((uint16_t)(motor2_sine_phase + 21845U)) * amplitude) / 32767;
  const int32_t duty_w = center + ((int32_t)motor1_sine_q15((uint16_t)(motor2_sine_phase + 43690U)) * amplitude) / 32767;
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, duty_u);
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, duty_v);
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, duty_w);
  htim8.Instance->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E |
                        TIM_CCER_CC2NE | TIM_CCER_CC3E | TIM_CCER_CC3NE;
}

static bool motor2_openloop_start(void)
{
  motor2_pwm_stop();
  if (MOTOR1_ADC_OFF_DIAG) return false;
  if (MOTOR1_ADC_FAST_DIAG) return false;
  if (HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3) != HAL_OK ||
      HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_1) != HAL_OK ||
      HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_2) != HAL_OK ||
      HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_3) != HAL_OK ||
      !drv8301_init_device(DRV8301_DEVICE_MOTOR2)) {
    motor2_pwm_stop();
    return false;
  }
  const uint32_t now = HAL_GetTick();
  motor2_sine_phase = 0U;
  motor2_sine_frequency_millihz = 0U;
  motor2_start_tick = now;
  motor2_last_tick = now;
  motor2_frequency_tick = now;
  motor2_drive_active = true;
  SET_BIT(htim8.Instance->BDTR, TIM_BDTR_MOE);
  motor2_sine_apply();
  return true;
}

static void motor2_openloop_update(uint32_t now)
{
  if (!motor2_drive_active) return;
  if (now - motor2_start_tick >= 500U && now - motor2_frequency_tick >= 10U) {
    const uint32_t steps = (now - motor2_frequency_tick) / 10U;
    for (uint32_t i = 0U; i < steps; ++i) {
      motor2_sine_frequency_millihz = motor_ramp_toward(motor2_sine_frequency_millihz,
                                                         motor2_command_frequency_millihz, 400U);
    }
    motor2_frequency_tick += steps * 10U;
  }
  while (now != motor2_last_tick) {
    motor2_sine_phase += (uint16_t)((motor2_sine_frequency_millihz * 65536U) / 1000000U);
    ++motor2_last_tick;
  }
  motor2_sine_apply();
}

static void motor2_pwm_stop(void)
{
  motor2_drive_active = false;
  CLEAR_BIT(htim8.Instance->BDTR, TIM_BDTR_MOE);
  htim8.Instance->CCER = 0U;
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, 0U);
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, 0U);
  HAL_GPIO_WritePin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin, GPIO_PIN_RESET);
  HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_1);
  HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_2);
  HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Stop(&htim8, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Stop(&htim8, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Stop(&htim8, TIM_CHANNEL_3);
}
/* USER CODE END 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
#if FOC_RUNTIME_ONLY
  foc_run_emergency_off();
#endif
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
