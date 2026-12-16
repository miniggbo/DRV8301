/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.h
  * @brief   This file contains all the function prototypes for
  *          the adc.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __ADC_H__
#define __ADC_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdbool.h>

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern ADC_HandleTypeDef hadc1;

extern ADC_HandleTypeDef hadc2;

extern ADC_HandleTypeDef hadc3;

/* USER CODE BEGIN Private defines */
#define MOTOR1_FOC_CURRENT_DIAG 1U
#define MOTOR1_ADC_UW_ORDER_DIAG 0U
#define MOTOR1_ADC_FAST_DIAG 0U
#define MOTOR1_ADC_OFF_DIAG 1U
#define MOTOR1_ADC_OFF_BRIDGE_ONLY 0U
#define MOTOR1_ADC_RUN_CAPTURE_DIAG 1U
#define MOTOR1_ADC_CAPTURE_FREQUENCY_HZ 45U
#if MOTOR1_ADC_RUN_CAPTURE_DIAG && (!MOTOR1_ADC_OFF_DIAG || MOTOR1_ADC_OFF_BRIDGE_ONLY || MOTOR1_ADC_CAPTURE_FREQUENCY_HZ != 45U)
#error "Run capture requires the restricted 45Hz OFF diagnostic"
#endif
#define MOTOR1_ADC_IRQ_PROFILE 0U
#if MOTOR1_ADC_IRQ_PROFILE && !MOTOR1_ADC_OFF_BRIDGE_ONLY
#error "IRQ profile requires disabled power bridges"
#endif
#define MOTOR_DMA_IRQ_PROFILE_CAPACITY 64U
#define MOTOR_ADC_EPOCH_CAPACITY 64U
#define MOTOR_ADC_START_IRQ_CAPACITY 8U
typedef struct {
  uint32_t entry_cycle, exit_cycle, entry_flags, exit_flags;
  uint16_t entry_counter, exit_counter;
} motor_adc_irq_probe_t;
extern volatile motor_adc_irq_probe_t motor1_adc_irq_probe[MOTOR_ADC_START_IRQ_CAPACITY];
extern volatile uint32_t motor1_adc_irq_probe_count;
extern volatile bool motor1_adc_irq_probe_armed;
typedef struct {
  uint32_t period_before, period_after, cycle_before, cycle_after;
  uint32_t flags_before, flags_after, adc_status;
  uint16_t counter_before, counter_after, remaining_before, remaining_after, raw[3];
  uint8_t adc;
} motor_adc_epoch_snapshot_t;
typedef struct {
  uint32_t entry_cycle, snapshot_cycle, hal_cycle, flags_before, flags_after;
  uint16_t entry_counter, exit_counter;
} motor_dma_irq_profile_sample_t;
extern volatile motor_dma_irq_profile_sample_t motor1_dma_irq_profile[2][MOTOR_DMA_IRQ_PROFILE_CAPACITY];
extern volatile uint32_t motor1_dma_irq_profile_count[2];
extern volatile bool motor1_dma_irq_profile_armed;
#define MOTOR1_ADC_OFF_TRIGGER_COMPARE 3600U
#if MOTOR1_ADC_OFF_TRIGGER_COMPARE != 3360U && MOTOR1_ADC_OFF_TRIGGER_COMPARE != 3600U
#error "Unsupported OFF diagnostic trigger"
#endif
#if MOTOR1_ADC_OFF_DIAG
#define MOTOR1_ADC_REGULAR_CONTINUOUS DISABLE
#define MOTOR1_ADC_REGULAR_TRIGGER ADC_EXTERNALTRIG_T1_TRGO2
#define MOTOR1_ADC_REGULAR_EDGE ADC_EXTERNALTRIGCONVEDGE_RISING
#else
#define MOTOR1_ADC_REGULAR_CONTINUOUS ENABLE
#define MOTOR1_ADC_REGULAR_TRIGGER ADC_SOFTWARE_START
#define MOTOR1_ADC_REGULAR_EDGE ADC_EXTERNALTRIGCONVEDGE_NONE
#endif
#if MOTOR1_ADC_OFF_DIAG && (MOTOR1_ADC_FAST_DIAG || MOTOR1_ADC_UW_ORDER_DIAG)
#error "ADC diagnostics are mutually exclusive"
#endif
#if MOTOR1_ADC_FAST_DIAG
#define MOTOR1_ADC_CLOCK_PRESCALER ADC_CLOCK_ASYNC_DIV1
#define MOTOR1_ADC_VOLTAGE_SAMPLE_TIME ADC_SAMPLETIME_8CYCLES_5
#define MOTOR1_ADC_DIAG_COMPARE 60U
#else
#define MOTOR1_ADC_CLOCK_PRESCALER ADC_CLOCK_ASYNC_DIV2
#define MOTOR1_ADC_VOLTAGE_SAMPLE_TIME ADC_SAMPLETIME_32CYCLES_5
#endif
#if MOTOR1_ADC_UW_ORDER_DIAG
#define MOTOR1_VOLTAGE_U_RANK ADC_INJECTED_RANK_3
#define MOTOR1_VOLTAGE_W_RANK ADC_INJECTED_RANK_2
#else
#define MOTOR1_VOLTAGE_U_RANK ADC_INJECTED_RANK_2
#define MOTOR1_VOLTAGE_W_RANK ADC_INJECTED_RANK_3
#endif
/* USER CODE END Private defines */

void MX_ADC1_Init(void);
void MX_ADC2_Init(void);
void MX_ADC3_Init(void);

/* USER CODE BEGIN Prototypes */
void motor1_voltage_dma_complete(ADC_HandleTypeDef *hadc);
void motor1_fixed_pwm_update_irq(void);
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H__ */

