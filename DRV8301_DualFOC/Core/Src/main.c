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
#include <stdio.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint32_t uart_debug;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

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
  MX_TIM8_Init();
  /* USER CODE BEGIN 2 */
  // 初始化 WS2812
  ws2812_init();
  ws2812_set_rgb(0, 0, 0);  // 初始熄灭

  ADC_ChannelConfTypeDef bus_channel = {0};
  hadc3.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc3.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc3.Init.ContinuousConvMode = DISABLE;
  hadc3.Init.NbrOfConversion = 1;
  hadc3.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
  if (HAL_ADC_Init(&hadc3) != HAL_OK)
    Error_Handler();
  bus_channel.Channel = ADC_CHANNEL_1;
  bus_channel.Rank = ADC_REGULAR_RANK_1;
  bus_channel.SamplingTime = ADC_SAMPLETIME_810CYCLES_5;
  bus_channel.SingleDiff = ADC_SINGLE_ENDED;
  bus_channel.OffsetNumber = ADC_OFFSET_NONE;
  bus_channel.Offset = 0;
  bus_channel.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc3, &bus_channel) != HAL_OK)
    Error_Handler();
  if (HAL_ADCEx_Calibration_Start(&hadc3, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) != HAL_OK)
    Error_Handler();

  // 初始化 FOC 控制器
  foc_init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // 紧急停止
    foc_set_pwm(0, 0, 0);
    foc_disable_driver();
    ws2812_set_rgb(255, 0, 0);  // 红色停止

    // 按 KEY4 启动测试
    uint8_t key4 = HAL_GPIO_ReadPin(USER_KEY4_N_GPIO_Port, USER_KEY4_N_Pin);
    if (!key4) {
      ws2812_set_rgb(0, 255, 0);  // 绿色测试中
      foc_enable_driver();

      const uint16_t duty = 2000;
      const uint32_t step_delay_cyc = 3 * 360000UL;  // 3ms

      /*
       * 六步换相 - 直接操作 CCER 独立控制高侧/低侧
       *
       * TIM1_CCER 寄存器:
       *   CC1E  (bit 0):  CH1 高侧输出使能
       *   CC1NE (bit 2):  CH1N 低侧输出使能
       *   CC2E  (bit 4):  CH2 高侧输出使能
       *   CC2NE (bit 6):  CH2N 低侧输出使能
       *   CC3E  (bit 8):  CH3 高侧输出使能
       *   CC3NE (bit 10): CH3N 低侧输出使能
       *
       * 六步换相序列:
       * 步骤1: U+ V-  → UH=ON, VL=ON, 其他OFF
       * 步骤2: U+ W-  → UH=ON, WL=ON, 其他OFF
       * 步骤3: V+ W-  → VH=ON, WL=ON, 其他OFF
       * 步骤4: V+ U-  → VH=ON, UL=ON, 其他OFF
       * 步骤5: W+ U-  → WH=ON, UL=ON, 其他OFF
       * 步骤6: W+ V-  → WH=ON, VL=ON, 其他OFF
       */

      // 先使能 MOE（主输出使能）
      htim1.Instance->BDTR |= TIM_BDTR_MOE;

      // 设置所有通道为 PWM 模式
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, duty);
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, duty);
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, duty);

      __disable_irq();
      for (int cycle = 0; cycle < 500; cycle++) {
        uint32_t start;

        // 步骤1: U+ V-  → UH=ON, VL=ON
        htim1.Instance->CCER = TIM_CCER_CC1E | TIM_CCER_CC2NE;  // CH1E + CH2NE
        start = DWT->CYCCNT;
        while ((DWT->CYCCNT - start) < step_delay_cyc);

        // 步骤2: U+ W-  → UH=ON, WL=ON
        htim1.Instance->CCER = TIM_CCER_CC1E | TIM_CCER_CC3NE;  // CH1E + CH3NE
        start = DWT->CYCCNT;
        while ((DWT->CYCCNT - start) < step_delay_cyc);

        // 步骤3: V+ W-  → VH=ON, WL=ON
        htim1.Instance->CCER = TIM_CCER_CC2E | TIM_CCER_CC3NE;  // CH2E + CH3NE
        start = DWT->CYCCNT;
        while ((DWT->CYCCNT - start) < step_delay_cyc);

        // 步骤4: V+ U-  → VH=ON, UL=ON
        htim1.Instance->CCER = TIM_CCER_CC2E | TIM_CCER_CC1NE;  // CH2E + CH1NE
        start = DWT->CYCCNT;
        while ((DWT->CYCCNT - start) < step_delay_cyc);

        // 步骤5: W+ U-  → WH=ON, UL=ON
        htim1.Instance->CCER = TIM_CCER_CC3E | TIM_CCER_CC1NE;  // CH3E + CH1NE
        start = DWT->CYCCNT;
        while ((DWT->CYCCNT - start) < step_delay_cyc);

        // 步骤6: W+ V-  → WH=ON, VL=ON
        htim1.Instance->CCER = TIM_CCER_CC3E | TIM_CCER_CC2NE;  // CH3E + CH2NE
        start = DWT->CYCCNT;
        while ((DWT->CYCCNT - start) < step_delay_cyc);
      }
      __enable_irq();

      foc_set_pwm(0, 0, 0);
      foc_disable_driver();
      ws2812_set_rgb(255, 0, 0);  // 红色停止
      HAL_Delay(1000);
    }

    HAL_Delay(100);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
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
