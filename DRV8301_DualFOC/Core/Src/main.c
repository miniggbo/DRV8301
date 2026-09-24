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
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR1_CURRENT_SHUNT_OHMS 0.005f
#define MOTOR1_CURRENT_CSA_GAIN 20.0f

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
volatile bool motor1_current_ready;
volatile int32_t motor1_current_u_delta;
volatile int32_t motor1_current_v_delta;
volatile bool motor1_current_sample_valid;
volatile uint32_t motor1_current_sample_sequence;
volatile uint16_t motor1_bemf_raw[3];
volatile uint16_t motor1_bemf_samples_from_step;
volatile uint16_t motor1_bemf_samples_last_step;
volatile int8_t motor1_bemf_initial_sign_last_step;
volatile uint8_t motor1_bemf_opposite_count_last_step;
volatile int32_t motor1_bemf_delta_min;
volatile int32_t motor1_bemf_delta_max;
volatile int32_t motor1_bemf_delta_min_last_step;
volatile int32_t motor1_bemf_delta_max_last_step;
volatile uint8_t motor1_bemf_last_step;
volatile uint16_t motor1_bemf_raw_min[3];
volatile uint16_t motor1_bemf_raw_max[3];
volatile uint16_t motor1_bemf_raw_min_last_step[3];
volatile uint16_t motor1_bemf_raw_max_last_step[3];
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
static void motor1_openloop_apply_step(uint8_t step, uint16_t duty_percent);
static void motor1_openloop_update(uint32_t now);
static uint16_t motor1_openloop_duty_percent(uint8_t speed_level);
static void motor1_openloop_print_debug(void);
static bool motor1_current_calibrate(void);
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
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
      HAL_ADCEx_Calibration_Start(&hadc2, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK ||
      HAL_ADCEx_Calibration_Start(&hadc3, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK ||
      HAL_ADC_Start_DMA(&hadc1, (uint32_t *)motor_adc1_dma, 3U) != HAL_OK ||
      HAL_ADC_Start_DMA(&hadc2, (uint32_t *)motor_adc2_dma, 2U) != HAL_OK ||
      HAL_ADC_Start_DMA(&hadc3, (uint32_t *)motor_adc3_dma, 2U) != HAL_OK ||
      HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK ||
      HAL_ADCEx_InjectedStart(&hadc2) != HAL_OK ||
      HAL_ADCEx_InjectedStart(&hadc3) != HAL_OK ||
      HAL_ADCEx_InjectedPollForConversion(&hadc3, 10U) != HAL_OK) Error_Handler();
  adc3_vrefint_raw = HAL_ADCEx_InjectedGetValue(&hadc3, ADC_INJECTED_RANK_1);
  adc3_vdda_mv = adc3_vrefint_raw == 0U ? 3300U :
                 ((uint32_t)(*VREFINT_CAL_ADDR) * VREFINT_CAL_VREF) / adc3_vrefint_raw;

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
  len = snprintf(msg, sizeof(msg), "KEY1:start KEY2:+ KEY3:- KEY4:stop | M1 6PWM open-loop\r\n");
  HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 100);
  HAL_UART_Transmit(&huart3, (uint8_t *)"UART: SPEED <1..180> | STOP | TEST2 | SPEED2 <1..60> | STOP2\r\n",
                    sizeof("UART: SPEED <1..180> | STOP | TEST2 | SPEED2 <1..60> | STOP2\r\n") - 1U, 100);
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
    const bool key1_pressed = key1_last == GPIO_PIN_SET && key1_now == GPIO_PIN_RESET && now - key_last_tick[0] >= 80U;
    const bool key2_pressed = key2_last == GPIO_PIN_SET && key2_now == GPIO_PIN_RESET && now - key_last_tick[1] >= 80U;
    const bool key3_pressed = key3_last == GPIO_PIN_SET && key3_now == GPIO_PIN_RESET && now - key_last_tick[2] >= 80U;
    const bool key4_pressed = key4_last == GPIO_PIN_SET && key4_now == GPIO_PIN_RESET && now - key_last_tick[3] >= 80U;

    if (key1_pressed) key_last_tick[0] = now;
    if (key2_pressed) key_last_tick[1] = now;
    if (key3_pressed) key_last_tick[2] = now;
    if (key4_pressed) key_last_tick[3] = now;
    if (uart_command_ready) {
      uart_command_ready = false;
      if (strcmp(uart_command, "TEST2") == 0 && !motor_running && !motor2_running) {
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
      } else if (strcmp(uart_command, "STOP") == 0 && motor_running) {
        motor1_pwm_stop();
        motor_running = false;
        ws2812_set_rgb(0U, 255U, 0U);
      } else if (strncmp(uart_command, "SPEED ", 6U) == 0) {
        const uint32_t hz = strtoul(&uart_command[6], NULL, 10);
        if (motor_openloop_frequency_valid(hz)) {
          motor1_command_frequency_millihz = hz * 1000U;
          if (drv_ok && !motor_running) {
            motor_running = motor1_openloop_start();
            if (motor_running) {
              motor_voltage_debug_reset();
              ws2812_set_rgb(0U, 0U, 255U);
            }
          }
        }
      }
      len = snprintf(msg, sizeof(msg), "M1 %s target=%lu.%03luHz\r\n", motor_running ? "RUN" : "STOP",
                     (unsigned long)(motor1_command_frequency_millihz / 1000U),
                     (unsigned long)(motor1_command_frequency_millihz % 1000U));
      if (!motor_running && strncmp(uart_command, "SPEED2 ", 7U) != 0 &&
          strcmp(uart_command, "STOP2") != 0 && strcmp(uart_command, "TEST2") != 0)
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 100);
    }
    if (key2_pressed && motor_running && motor1_static_test_active) {
      motor1_static_test_advance();
    } else if (key2_pressed && motor1_command_frequency_millihz < 180000U) {
      motor1_command_frequency_millihz += 1000U;
      len = snprintf(msg, sizeof(msg), "M1 target=%lu.%03luHz\r\n",
                     (unsigned long)(motor1_command_frequency_millihz / 1000U),
                     (unsigned long)(motor1_command_frequency_millihz % 1000U));
      if (!motor_running) HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 100);
    }
    if (drv_ok && !motor_running && key3_pressed) {
      motor_running = motor1_static_test_start();
      if (motor_running) {
        motor_voltage_debug_reset();
        ws2812_set_rgb(0U, 0U, 255U);
      }
      len = snprintf(msg, sizeof(msg), "M1 static test %s: KEY2=+60deg KEY4=stop\r\n", motor_running ? "started" : "failed");
      HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 100);
    } else if (key3_pressed && motor1_command_frequency_millihz > 300U) {
      motor1_command_frequency_millihz = motor1_command_frequency_millihz <= 1300U ? 300U :
                                        motor1_command_frequency_millihz - 1000U;
      len = snprintf(msg, sizeof(msg), "M1 target=%lu.%03luHz\r\n",
                     (unsigned long)(motor1_command_frequency_millihz / 1000U),
                     (unsigned long)(motor1_command_frequency_millihz % 1000U));
      HAL_UART_Transmit(&huart3, (uint8_t *)msg, len, 100);
    }
    if (drv_ok && !motor_running && key1_pressed) {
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
    if (motor_running && key4_pressed) {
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
    if (motor_running || motor1_last_fault != MOTOR_FAULT_NONE) vofa_telemetry_update(now);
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
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Configure the main internal regulator output voltage
  */

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 5;
  RCC_OscInitStruct.PLL.PLLR = 5;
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
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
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
  uart_command_push(uart_rx_byte);
  (void)HAL_UART_Receive_IT(&huart3, &uart_rx_byte, 1U);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3) uart_tx_dma_busy = false;
}

static int32_t motor1_current_milliamps(int32_t delta)
{
  const float current = motor_current_from_adc_delta(delta, (float)adc3_vdda_mv / 1000.0f,
                                                     65535U, MOTOR1_CURRENT_CSA_GAIN,
                                                     MOTOR1_CURRENT_SHUNT_OHMS);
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
  if (now - vofa_telemetry_tick < 20U || uart_tx_dma_busy) return;
  vofa_telemetry_tick = now;
  const float vdda = (float)adc3_vdda_mv / 1000.0f;
  const uint32_t bus_mv = (uint32_t)(motor_voltage_from_adc(motor_adc3_dma[1], vdda, 65535U, 150000.0f, 18000.0f) * 1000.0f);
  const uint32_t target_millihz = motor1_command_frequency_millihz;
  const uint32_t rpm_x10 = (target_millihz * 600U) / 7000U;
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
                              "m1:%lu.%03lu,%s,%s,%s,%lu.%03lu,%lu.%01lu,%lu,%lu,%u,%u,%u,%ld,%u,%u,%u,%u,%d,%u,%ld,%ld,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
                              (unsigned long)(bus_mv / 1000U), (unsigned long)(bus_mv % 1000U),
                              current_u_text, current_v_text, current_w_text,
                              (unsigned long)(target_millihz / 1000U), (unsigned long)(target_millihz % 1000U),
                              (unsigned long)(rpm_x10 / 10U), (unsigned long)(rpm_x10 % 10U),
                              (unsigned long)moe, (unsigned long)gate, sensorless_mode,
                              motor1_openloop_step, motor1_sensorless_lock_count, (long)bemf_delta,
                              motor1_bemf_samples_from_step, motor1_handoff_phase, motor1_last_fault,
                              motor1_bemf_samples_last_step, motor1_bemf_initial_sign_last_step,
                              motor1_bemf_opposite_count_last_step, (long)motor1_bemf_delta_min_last_step,
                              (long)motor1_bemf_delta_max_last_step, motor1_bemf_last_step,
                              motor1_bemf_raw_min_last_step[0], motor1_bemf_raw_max_last_step[0],
                              motor1_bemf_raw_min_last_step[1], motor1_bemf_raw_max_last_step[1],
                              motor1_bemf_raw_min_last_step[2], motor1_bemf_raw_max_last_step[2],
                              motor1_openloop_state, motor1_bemf_crossed ? 1U : 0U,
                              motor1_bemf_crossed_last_step ? 1U : 0U);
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
#define MOTOR1_CURRENT_LIMIT_RAW 2500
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

static bool motor1_current_calibrate(void)
{
  uint32_t sum_u = 0U;
  uint32_t sum_v = 0U;
  HAL_Delay(20U);
  for (uint32_t i = 0U; i < 16U; ++i) {
    HAL_Delay(1U);
    sum_u += HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
    sum_v += HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
  }
  motor1_current_u_offset = (uint16_t)(sum_u / 16U);
  motor1_current_v_offset = (uint16_t)(sum_v / 16U);
  motor1_current_sample_valid = false;
  motor1_current_sample_sequence = 0U;
  motor1_current_ready = true;
  return true;
}

static void motor1_current_print(void)
{
  if (!motor1_current_ready) return;
  const uint16_t raw_u = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
  const uint16_t raw_v = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
  const int32_t delta_u = (int32_t)raw_u - (int32_t)motor1_current_u_offset;
  const int32_t delta_v = (int32_t)raw_v - (int32_t)motor1_current_v_offset;
  char buf[112];
  const int len = snprintf(buf, sizeof(buf), "I raw U=%u V=%u offset U=%u V=%u delta U=%ld V=%ld\r\n",
                           raw_u, raw_v, motor1_current_u_offset, motor1_current_v_offset,
                           (long)delta_u, (long)delta_v);
  HAL_UART_Transmit(&huart3, (uint8_t *)buf, len, 100);
}

static bool motor1_current_over_limit(void)
{
  if (!motor1_current_ready) return false;
  if (!motor1_current_sample_valid) return false;
  const int32_t current_u = motor1_current_u_delta;
  const int32_t current_v = motor1_current_v_delta;
  const int32_t current_w = -current_u - current_v;
  return current_u > MOTOR1_CURRENT_LIMIT_RAW || current_u < -MOTOR1_CURRENT_LIMIT_RAW ||
         current_v > MOTOR1_CURRENT_LIMIT_RAW || current_v < -MOTOR1_CURRENT_LIMIT_RAW ||
         current_w > MOTOR1_CURRENT_LIMIT_RAW || current_w < -MOTOR1_CURRENT_LIMIT_RAW;
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  static const uint8_t floating_phase[6] = {2U, 1U, 0U, 2U, 1U, 0U};
  if (hadc != &hadc1) return;

  if (motor1_current_ready) {
    motor1_current_u_delta = (int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1) - (int32_t)motor1_current_u_offset;
    motor1_current_v_delta = (int32_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1) - (int32_t)motor1_current_v_offset;
    motor1_current_sample_valid = true;
    ++motor1_current_sample_sequence;
  }

  motor1_bemf_raw[0] = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
  motor1_bemf_raw[1] = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_2);
  motor1_bemf_raw[2] = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_3);
  if (!motor1_drive_active || motor1_openloop_state == MOTOR1_OPENLOOP_ALIGN) return;

  const uint8_t step = motor1_openloop_step % 6U;
  const uint8_t phase = floating_phase[step];
  const int32_t midpoint = ((int32_t)motor1_bemf_raw[0] + motor1_bemf_raw[1] + motor1_bemf_raw[2]) / 3;
  const int32_t delta = (int32_t)motor1_bemf_raw[phase] - midpoint;
  ++motor1_bemf_samples_from_step;
  if (motor1_bemf_samples_from_step == 1U) {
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

  if (motor1_bemf_next_commutate_sample != 0U &&
      motor1_bemf_samples_from_step >= motor1_bemf_next_commutate_sample) {
    motor1_openloop_step = (motor1_openloop_step + 1U) % 6U;
    motor1_openloop_apply_step(motor1_openloop_step, motor1_sixstep_duty_percent);
    motor1_openloop_step_cycle = DWT->CYCCNT;
    return;
  }

  if (motor1_sensorless_active && motor1_bemf_next_commutate_sample == 0U &&
      motor1_bemf_samples_from_step >= motor1_openloop_interval_ms * 30U) {
    motor1_sensorless_fault_pending = true;
    return;
  }

  if (motor1_bemf_samples_from_step <= MOTOR1_BEMF_BLANK_SAMPLES) return;
  if (motor_bemf_observer_sample(&motor1_bemf_observer, delta, MOTOR1_BEMF_THRESHOLD_RAW,
                                 MOTOR1_BEMF_CONFIRM_SAMPLES)) {
    motor1_bemf_crossed = true;
    if (motor1_sensorless_active) {
      motor1_bemf_next_commutate_sample = motor1_bemf_samples_from_step * 2U;
    }
  }
}

static bool motor1_openloop_start(void)
{
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
  HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_RESET);
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK ||
      HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1) != HAL_OK ||
      HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2) != HAL_OK ||
      HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3) != HAL_OK ||
      HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_4) != HAL_OK) {
    motor1_pwm_stop();
    return false;
  }

  CLEAR_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  htim1.Instance->CCER = TIM_CCER_CC4E;
  if (!drv8301_init()) {
    motor1_pwm_stop();
    return false;
  }
  SET_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  if (!motor1_current_calibrate()) {
    motor1_pwm_stop();
    return false;
  }

  motor1_openloop_step = 0U;
  motor1_handoff_phase = 0U;
  motor1_sixstep_duty_percent = MOTOR1_SIXSTEP_ALIGN_DUTY_PERCENT;
  motor1_last_fault = MOTOR_FAULT_NONE;
  motor1_drive_active = true;
  motor1_sensorless_active = false;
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
  return true;
}

static bool motor1_static_test_start(void)
{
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
  htim1.Instance->CCER = TIM_CCER_CC4E;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, motor_sixstep_sample_compare((uint16_t)duty));
  __HAL_TIM_SET_COMPARE(&htim1, high_channel, duty);
  __HAL_TIM_SET_COMPARE(&htim1, low_channel, PWM_PERIOD);
  htim1.Instance->CCER = high_enable | low_enable | TIM_CCER_CC4E;
  motor1_bemf_samples_last_step = motor1_bemf_samples_from_step;
  motor1_bemf_initial_sign_last_step = motor1_bemf_observer.initial_sign;
  motor1_bemf_opposite_count_last_step = motor1_bemf_observer.opposite_count;
  motor1_bemf_crossed_last_step = motor1_bemf_crossed;
  motor1_bemf_delta_min_last_step = motor1_bemf_delta_min;
  motor1_bemf_delta_max_last_step = motor1_bemf_delta_max;
  motor1_bemf_last_step = step % 6U;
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
}

static void motor1_openloop_update(uint32_t now)
{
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
  if (motor1_openloop_interval_us <= MOTOR1_SENSORLESS_START_INTERVAL_US) {
    if (motor1_bemf_crossed) {
      if (motor1_sensorless_lock_count < UINT8_MAX) ++motor1_sensorless_lock_count;
    } else {
      motor1_sensorless_lock_count = 0U;
    }
    if (motor1_sensorless_lock_count >= 6U) {
      motor1_sensorless_active = true;
      motor1_openloop_state = MOTOR1_OPENLOOP_RUN;
    }
  }
  motor1_openloop_step = (motor1_openloop_step + 1U) % 6U;
  motor1_openloop_apply_step(motor1_openloop_step, motor1_sixstep_duty_percent);
  motor1_openloop_step_cycle = DWT->CYCCNT;
}

static void motor1_pwm_stop(void)
{
  motor1_sine_active = false;
  motor1_static_test_active = false;
  motor1_drive_active = false;
  motor1_sensorless_active = false;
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
