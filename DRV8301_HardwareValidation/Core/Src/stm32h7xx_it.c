/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32h7xx_it.c
  * @brief   Interrupt Service Routines.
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
#include "stm32h7xx_it.h"
#include "adc.h"
#include "foc_current.h"
#include "foc_run.h"
extern DMA_HandleTypeDef hdma_adc1;
extern DMA_HandleTypeDef hdma_adc2;
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern ADC_HandleTypeDef hadc3;
extern TIM_HandleTypeDef htim1;
extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart3_tx;
/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
#if FOC_RUNTIME_ONLY
  foc_run_emergency_off();
#endif
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
   while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
#if FOC_RUNTIME_ONLY
  foc_run_emergency_off();
#endif
  /* USER CODE BEGIN HardFault_IRQn 0 */

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
#if FOC_RUNTIME_ONLY
  foc_run_emergency_off();
#endif
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
#if FOC_RUNTIME_ONLY
  foc_run_emergency_off();
#endif
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
#if FOC_RUNTIME_ONLY
  foc_run_emergency_off();
#endif
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
#if FOC_RUNTIME_ONLY
  foc_run_observer_irq();
#endif
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32H7xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32h7xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles EXTI line0 interrupt.
  */
void EXTI0_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI0_IRQn 0 */

  /* USER CODE END EXTI0_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(MOTOR1_ENC_Z_Pin);
  /* USER CODE BEGIN EXTI0_IRQn 1 */

  /* USER CODE END EXTI0_IRQn 1 */
}

/**
  * @brief This function handles EXTI line1 interrupt.
  */
void EXTI1_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI1_IRQn 0 */

  /* USER CODE END EXTI1_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(MOTOR2_ENC_Z_Pin);
  /* USER CODE BEGIN EXTI1_IRQn 1 */

  /* USER CODE END EXTI1_IRQn 1 */
}

/**
  * @brief This function handles ADC1 and ADC2 global interrupts.
  */
void ADC_IRQHandler(void)
{
  /* USER CODE BEGIN ADC_IRQn 0 */
#if FOC_RUNTIME_ONLY
  if (foc_run_adc_irq()) return;
#elif MOTOR1_FOC_CURRENT_DIAG
  foc_current_adc_vector_enter();
  if (foc_current_adc_fast_irq()) return;
#endif
#if MOTOR1_ADC_RUN_CAPTURE_DIAG
  const uint32_t index = motor1_adc_irq_probe_count;
  volatile motor_adc_irq_probe_t *probe = motor1_adc_irq_probe_armed && index < MOTOR_ADC_START_IRQ_CAPACITY ? &motor1_adc_irq_probe[index] : NULL;
  if (probe != NULL) {
    probe->entry_cycle = DWT->CYCCNT;
    probe->entry_counter = (uint16_t)TIM1->CNT;
    probe->entry_flags = DMA1->LISR;
  }
#endif
  /* USER CODE END ADC_IRQn 0 */
  HAL_ADC_IRQHandler(&hadc1);
  HAL_ADC_IRQHandler(&hadc2);
  /* USER CODE BEGIN ADC_IRQn 1 */
#if MOTOR1_ADC_RUN_CAPTURE_DIAG
  if (probe != NULL) {
    probe->exit_cycle = DWT->CYCCNT;
    probe->exit_counter = (uint16_t)TIM1->CNT;
    probe->exit_flags = DMA1->LISR;
    motor1_adc_irq_probe_count = index + 1U;
    if (index + 1U == MOTOR_ADC_START_IRQ_CAPACITY) motor1_adc_irq_probe_armed = false;
  }
#endif
  /* USER CODE END ADC_IRQn 1 */
}

/**
  * @brief This function handles EXTI line[9:5] interrupts.
  */
void EXTI9_5_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI9_5_IRQn 0 */

  /* USER CODE END EXTI9_5_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(DRV1_NFAULT_Pin);
  HAL_GPIO_EXTI_IRQHandler(DRV1_NOCTW_Pin);
  /* USER CODE BEGIN EXTI9_5_IRQn 1 */

  /* USER CODE END EXTI9_5_IRQn 1 */
}

/**
  * @brief This function handles EXTI line[15:10] interrupts.
  */
void EXTI15_10_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI15_10_IRQn 0 */

  /* USER CODE END EXTI15_10_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(DRV2_NOCTW_Pin);
  HAL_GPIO_EXTI_IRQHandler(DRV2_NFAULT_Pin);
  /* USER CODE BEGIN EXTI15_10_IRQn 1 */

  /* USER CODE END EXTI15_10_IRQn 1 */
}

/**
  * @brief This function handles ADC3 global interrupt.
  */
void ADC3_IRQHandler(void)
{
  /* USER CODE BEGIN ADC3_IRQn 0 */

  /* USER CODE END ADC3_IRQn 0 */
  HAL_ADC_IRQHandler(&hadc3);
  /* USER CODE BEGIN ADC3_IRQn 1 */

  /* USER CODE END ADC3_IRQn 1 */
}

void USART3_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart3);
}

void DMA1_Stream0_IRQHandler(void)
{
#if MOTOR1_ADC_IRQ_PROFILE
  const uint32_t index = motor1_dma_irq_profile_count[0];
  volatile motor_dma_irq_profile_sample_t *profile = motor1_dma_irq_profile_armed &&
    index < MOTOR_DMA_IRQ_PROFILE_CAPACITY ? &motor1_dma_irq_profile[0][index] : NULL;
  if (profile != NULL) {
    profile->entry_cycle = DWT->CYCCNT;
    profile->entry_counter = (uint16_t)TIM1->CNT;
    profile->flags_before = DMA1->LISR;
  }
#endif
#if MOTOR1_ADC_OFF_DIAG
  CLEAR_BIT(DMA1_Stream0->CR, DMA_SxCR_HTIE);
  if ((DMA1->LISR & (DMA_LISR_TCIF0 | DMA_LISR_TEIF0)) == DMA_LISR_TCIF0)
    motor1_voltage_dma_complete(&hadc1);
#endif
#if MOTOR1_ADC_IRQ_PROFILE
  if (profile != NULL) profile->snapshot_cycle = DWT->CYCCNT;
#endif
  HAL_DMA_IRQHandler(&hdma_adc1);
#if MOTOR1_ADC_OFF_DIAG
  motor1_adc_start_event_finish(1U);
#endif
#if MOTOR1_ADC_IRQ_PROFILE
  if (profile != NULL) {
    profile->hal_cycle = DWT->CYCCNT;
    profile->exit_counter = (uint16_t)TIM1->CNT;
    profile->flags_after = DMA1->LISR;
    motor1_dma_irq_profile_count[0] = index + 1U;
  }
#endif
}

void DMA1_Stream1_IRQHandler(void)
{
#if MOTOR1_ADC_IRQ_PROFILE
  const uint32_t index = motor1_dma_irq_profile_count[1];
  volatile motor_dma_irq_profile_sample_t *profile = motor1_dma_irq_profile_armed &&
    index < MOTOR_DMA_IRQ_PROFILE_CAPACITY ? &motor1_dma_irq_profile[1][index] : NULL;
  if (profile != NULL) {
    profile->entry_cycle = DWT->CYCCNT;
    profile->entry_counter = (uint16_t)TIM1->CNT;
    profile->flags_before = DMA1->LISR;
  }
#endif
#if MOTOR1_ADC_OFF_DIAG
  CLEAR_BIT(DMA1_Stream1->CR, DMA_SxCR_HTIE);
  if ((DMA1->LISR & (DMA_LISR_TCIF1 | DMA_LISR_TEIF1)) == DMA_LISR_TCIF1)
    motor1_voltage_dma_complete(&hadc2);
#endif
#if MOTOR1_ADC_IRQ_PROFILE
  if (profile != NULL) profile->snapshot_cycle = DWT->CYCCNT;
#endif
  HAL_DMA_IRQHandler(&hdma_adc2);
#if MOTOR1_ADC_OFF_DIAG
  motor1_adc_start_event_finish(2U);
#endif
#if MOTOR1_ADC_IRQ_PROFILE
  if (profile != NULL) {
    profile->hal_cycle = DWT->CYCCNT;
    profile->exit_counter = (uint16_t)TIM1->CNT;
    profile->flags_after = DMA1->LISR;
    motor1_dma_irq_profile_count[1] = index + 1U;
  }
#endif
}

void DMA1_Stream2_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_usart3_tx);
}

void TIM1_UP_IRQHandler(void)
{
  if ((TIM1->SR & TIM_SR_UIF) != 0U && (TIM1->DIER & TIM_DIER_UIE) != 0U) {
    TIM1->SR = ~TIM_SR_UIF;
#if FOC_RUNTIME_ONLY
    foc_run_period_irq();
    return;
#elif MOTOR1_FOC_CURRENT_DIAG
    foc_current_period_irq();
#else
    motor1_fixed_pwm_update_irq();
#endif
  }
  HAL_TIM_IRQHandler(&htim1);
}

/* USER CODE BEGIN 1 */
#if FOC_RUNTIME_ONLY
void TIM5_IRQHandler(void)
{
  foc_run_watchdog_irq();
}
#endif

/* USER CODE END 1 */
