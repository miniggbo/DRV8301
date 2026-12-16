/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define MCU_QSPI_IO2_Pin GPIO_PIN_2
#define MCU_QSPI_IO2_GPIO_Port GPIOE
#define DRV1_EN_GATE_Pin GPIO_PIN_3
#define DRV1_EN_GATE_GPIO_Port GPIOE
#define DRV1_DC_CAL_Pin GPIO_PIN_4
#define DRV1_DC_CAL_GPIO_Port GPIOE
#define DRV1_NFAULT_Pin GPIO_PIN_5
#define DRV1_NFAULT_GPIO_Port GPIOE
#define DRV1_NFAULT_EXTI_IRQn EXTI9_5_IRQn
#define DRV1_NOCTW_Pin GPIO_PIN_6
#define DRV1_NOCTW_GPIO_Port GPIOE
#define DRV1_NOCTW_EXTI_IRQn EXTI9_5_IRQn
#define MOTOR1_CURRENT_U_Pin GPIO_PIN_0
#define MOTOR1_CURRENT_U_GPIO_Port GPIOC
#define MOTOR2_CURRENT_U_Pin GPIO_PIN_1
#define MOTOR2_CURRENT_U_GPIO_Port GPIOC
#define MOTOR2_VOLTAGE_W_Pin GPIO_PIN_2
#define MOTOR2_VOLTAGE_W_GPIO_Port GPIOC
#define BUS_VOLTAGE_Pin GPIO_PIN_3
#define BUS_VOLTAGE_GPIO_Port GPIOC
#define MOTOR1_VOLTAGE_U_Pin GPIO_PIN_0
#define MOTOR1_VOLTAGE_U_GPIO_Port GPIOA
#define MOTOR2_VOLTAGE_U_Pin GPIO_PIN_1
#define MOTOR2_VOLTAGE_U_GPIO_Port GPIOA
#define MOTOR1_VOLTAGE_V_Pin GPIO_PIN_2
#define MOTOR1_VOLTAGE_V_GPIO_Port GPIOA
#define MOTOR2_VOLTAGE_V_Pin GPIO_PIN_3
#define MOTOR2_VOLTAGE_V_GPIO_Port GPIOA
#define MOTOR1_VOLTAGE_W_Pin GPIO_PIN_4
#define MOTOR1_VOLTAGE_W_GPIO_Port GPIOA
#define DRV2_PWM_UL_Pin GPIO_PIN_5
#define DRV2_PWM_UL_GPIO_Port GPIOA
#define MOTOR1_ENC_A_Pin GPIO_PIN_6
#define MOTOR1_ENC_A_GPIO_Port GPIOA
#define MOTOR1_ENC_B_Pin GPIO_PIN_7
#define MOTOR1_ENC_B_GPIO_Port GPIOA
#define MOTOR1_CURRENT_V_Pin GPIO_PIN_4
#define MOTOR1_CURRENT_V_GPIO_Port GPIOC
#define MOTOR2_CURRENT_V_Pin GPIO_PIN_5
#define MOTOR2_CURRENT_V_GPIO_Port GPIOC
#define DRV2_PWM_VL_Pin GPIO_PIN_0
#define DRV2_PWM_VL_GPIO_Port GPIOB
#define DRV2_PWM_WL_Pin GPIO_PIN_1
#define DRV2_PWM_WL_GPIO_Port GPIOB
#define MCU_QSPI_CLK_Pin GPIO_PIN_2
#define MCU_QSPI_CLK_GPIO_Port GPIOB
#define DRV2_EN_GATE_Pin GPIO_PIN_7
#define DRV2_EN_GATE_GPIO_Port GPIOE
#define DRV1_PWM_UL_Pin GPIO_PIN_8
#define DRV1_PWM_UL_GPIO_Port GPIOE
#define DRV1_PWM_UH_Pin GPIO_PIN_9
#define DRV1_PWM_UH_GPIO_Port GPIOE
#define DRV1_PWM_VL_Pin GPIO_PIN_10
#define DRV1_PWM_VL_GPIO_Port GPIOE
#define DRV1_PWM_VH_Pin GPIO_PIN_11
#define DRV1_PWM_VH_GPIO_Port GPIOE
#define DRV1_PWM_WL_Pin GPIO_PIN_12
#define DRV1_PWM_WL_GPIO_Port GPIOE
#define DRV1_PWM_WH_Pin GPIO_PIN_13
#define DRV1_PWM_WH_GPIO_Port GPIOE
#define DRV2_DC_CAL_Pin GPIO_PIN_14
#define DRV2_DC_CAL_GPIO_Port GPIOE
#define DRV2_NFAULT_Pin GPIO_PIN_15
#define DRV2_NFAULT_GPIO_Port GPIOE
#define DRV2_NFAULT_EXTI_IRQn EXTI15_10_IRQn
#define MCU_QSPI_NCS_Pin GPIO_PIN_10
#define MCU_QSPI_NCS_GPIO_Port GPIOB
#define WS2812_DATA_Pin GPIO_PIN_11
#define WS2812_DATA_GPIO_Port GPIOB
#define ENC_SPI_SCLK_Pin GPIO_PIN_13
#define ENC_SPI_SCLK_GPIO_Port GPIOB
#define ENC_SPI_MISO_Pin GPIO_PIN_14
#define ENC_SPI_MISO_GPIO_Port GPIOB
#define ENC_SPI_MOSI_Pin GPIO_PIN_15
#define ENC_SPI_MOSI_GPIO_Port GPIOB
#define USB_UART_TX_Pin GPIO_PIN_8
#define USB_UART_TX_GPIO_Port GPIOD
#define USB_UART_RX_Pin GPIO_PIN_9
#define USB_UART_RX_GPIO_Port GPIOD
#define DRV2_NOCTW_Pin GPIO_PIN_10
#define DRV2_NOCTW_GPIO_Port GPIOD
#define DRV2_NOCTW_EXTI_IRQn EXTI15_10_IRQn
#define MCU_QSPI_IO0_Pin GPIO_PIN_11
#define MCU_QSPI_IO0_GPIO_Port GPIOD
#define MCU_QSPI_IO1_Pin GPIO_PIN_12
#define MCU_QSPI_IO1_GPIO_Port GPIOD
#define MCU_QSPI_IO3_Pin GPIO_PIN_13
#define MCU_QSPI_IO3_GPIO_Port GPIOD
#define DRV1_NCS_Pin GPIO_PIN_14
#define DRV1_NCS_GPIO_Port GPIOD
#define DRV2_NCS_Pin GPIO_PIN_15
#define DRV2_NCS_GPIO_Port GPIOD
#define DRV2_PWM_UH_Pin GPIO_PIN_6
#define DRV2_PWM_UH_GPIO_Port GPIOC
#define DRV2_PWM_VH_Pin GPIO_PIN_7
#define DRV2_PWM_VH_GPIO_Port GPIOC
#define DRV2_PWM_WH_Pin GPIO_PIN_8
#define DRV2_PWM_WH_GPIO_Port GPIOC
#define ENC_I2C_SDA_Pin GPIO_PIN_9
#define ENC_I2C_SDA_GPIO_Port GPIOC
#define ENC_I2C_SCL_Pin GPIO_PIN_8
#define ENC_I2C_SCL_GPIO_Port GPIOA
#define LCD_RST_Pin GPIO_PIN_15
#define LCD_RST_GPIO_Port GPIOA
#define DRV_SPI_SCLK_Pin GPIO_PIN_10
#define DRV_SPI_SCLK_GPIO_Port GPIOC
#define DRV_SPI_MISO_Pin GPIO_PIN_11
#define DRV_SPI_MISO_GPIO_Port GPIOC
#define DRV_SPI_MOSI_Pin GPIO_PIN_12
#define DRV_SPI_MOSI_GPIO_Port GPIOC
#define USER_KEY1_N_Pin GPIO_PIN_0
#define USER_KEY1_N_GPIO_Port GPIOD
#define USER_KEY2_N_Pin GPIO_PIN_1
#define USER_KEY2_N_GPIO_Port GPIOD
#define USER_KEY3_N_Pin GPIO_PIN_2
#define USER_KEY3_N_GPIO_Port GPIOD
#define USER_KEY4_N_Pin GPIO_PIN_3
#define USER_KEY4_N_GPIO_Port GPIOD
#define MOTOR1_ENC_NCS_Pin GPIO_PIN_4
#define MOTOR1_ENC_NCS_GPIO_Port GPIOD
#define MOTOR2_ENC_NCS_Pin GPIO_PIN_5
#define MOTOR2_ENC_NCS_GPIO_Port GPIOD
#define LCD_NCS_Pin GPIO_PIN_6
#define LCD_NCS_GPIO_Port GPIOD
#define LCD_DC_Pin GPIO_PIN_7
#define LCD_DC_GPIO_Port GPIOD
#define LCD_SPI_SCK_Pin GPIO_PIN_3
#define LCD_SPI_SCK_GPIO_Port GPIOB
#define LCD_SPI_MISO_Pin GPIO_PIN_4
#define LCD_SPI_MISO_GPIO_Port GPIOB
#define LCD_SPI_MOSI_Pin GPIO_PIN_5
#define LCD_SPI_MOSI_GPIO_Port GPIOB
#define MOTOR2_ENC_A_Pin GPIO_PIN_6
#define MOTOR2_ENC_A_GPIO_Port GPIOB
#define MOTOR2_ENC_B_Pin GPIO_PIN_7
#define MOTOR2_ENC_B_GPIO_Port GPIOB
#define CAN_RXD_Pin GPIO_PIN_8
#define CAN_RXD_GPIO_Port GPIOB
#define CAN_TXD_Pin GPIO_PIN_9
#define CAN_TXD_GPIO_Port GPIOB
#define MOTOR1_ENC_Z_Pin GPIO_PIN_0
#define MOTOR1_ENC_Z_GPIO_Port GPIOE
#define MOTOR1_ENC_Z_EXTI_IRQn EXTI0_IRQn
#define MOTOR2_ENC_Z_Pin GPIO_PIN_1
#define MOTOR2_ENC_Z_GPIO_Port GPIOE
#define MOTOR2_ENC_Z_EXTI_IRQn EXTI1_IRQn

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
