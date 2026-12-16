#include "stm32h7xx_hal.h"
#include <stdio.h>
static UART_HandleTypeDef uart;
static TIM_HandleTypeDef encoder;
static char message[180];
static uint32_t last_report;
static void fail(void){GPIOE->BSRR=(GPIO_PIN_3|GPIO_PIN_7)<<16U;__disable_irq();for(;;){}}
void SysTick_Handler(void){HAL_IncTick();}
void USART3_IRQHandler(void){HAL_UART_IRQHandler(&uart);}
void HAL_MspInit(void){__HAL_RCC_SYSCFG_CLK_ENABLE();}
static void clock_init(void)
{
 RCC_OscInitTypeDef osc={0};RCC_ClkInitTypeDef clk={0};
 HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);
 while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)){}
 osc.OscillatorType=RCC_OSCILLATORTYPE_HSI;osc.HSIState=RCC_HSI_ON;osc.HSICalibrationValue=RCC_HSICALIBRATION_DEFAULT;osc.PLL.PLLState=RCC_PLL_NONE;
 if(HAL_RCC_OscConfig(&osc)!=HAL_OK)fail();
 clk.ClockType=RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_D1PCLK1|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2|RCC_CLOCKTYPE_D3PCLK1;
 clk.SYSCLKSource=RCC_SYSCLKSOURCE_HSI;clk.SYSCLKDivider=RCC_SYSCLK_DIV1;clk.AHBCLKDivider=RCC_HCLK_DIV1;
 clk.APB1CLKDivider=RCC_APB1_DIV1;clk.APB2CLKDivider=RCC_APB2_DIV1;clk.APB3CLKDivider=RCC_APB3_DIV1;clk.APB4CLKDivider=RCC_APB4_DIV1;
 if(HAL_RCC_ClockConfig(&clk,FLASH_LATENCY_2)!=HAL_OK)fail();
}
static void gpio_init(void)
{
 __HAL_RCC_GPIOE_CLK_ENABLE();__HAL_RCC_GPIOA_CLK_ENABLE();__HAL_RCC_GPIOD_CLK_ENABLE();
 GPIO_InitTypeDef pin={0};
 /* 门驱始终低；TIM1/TIM8保持复位，不配置任何PWM引脚。 */
 GPIOE->BSRR=(GPIO_PIN_3|GPIO_PIN_7)<<16U;
 pin.Pin=GPIO_PIN_3|GPIO_PIN_7;pin.Mode=GPIO_MODE_OUTPUT_PP;pin.Pull=GPIO_NOPULL;pin.Speed=GPIO_SPEED_FREQ_LOW;HAL_GPIO_Init(GPIOE,&pin);
 pin.Pin=GPIO_PIN_6|GPIO_PIN_7;pin.Mode=GPIO_MODE_AF_PP;pin.Alternate=GPIO_AF2_TIM3;HAL_GPIO_Init(GPIOA,&pin);
 pin.Pin=GPIO_PIN_0;pin.Mode=GPIO_MODE_INPUT;pin.Alternate=0;HAL_GPIO_Init(GPIOE,&pin);
 pin.Pin=GPIO_PIN_8;pin.Mode=GPIO_MODE_AF_PP;pin.Alternate=GPIO_AF7_USART3;HAL_GPIO_Init(GPIOD,&pin);
}
static void uart_init(void)
{
 RCC_PeriphCLKInitTypeDef clock={0};clock.PeriphClockSelection=RCC_PERIPHCLK_USART3;clock.Usart234578ClockSelection=RCC_USART234578CLKSOURCE_D2PCLK1;
 if(HAL_RCCEx_PeriphCLKConfig(&clock)!=HAL_OK)fail();
 __HAL_RCC_USART3_CLK_ENABLE();uart.Instance=USART3;uart.Init.BaudRate=115200;uart.Init.WordLength=UART_WORDLENGTH_8B;uart.Init.StopBits=UART_STOPBITS_1;
 uart.Init.Parity=UART_PARITY_NONE;uart.Init.Mode=UART_MODE_TX;uart.Init.HwFlowCtl=UART_HWCONTROL_NONE;uart.Init.OverSampling=UART_OVERSAMPLING_16;uart.Init.ClockPrescaler=UART_PRESCALER_DIV1;
 if(HAL_UART_Init(&uart)!=HAL_OK)fail();
 HAL_NVIC_SetPriority(USART3_IRQn,5,0);HAL_NVIC_EnableIRQ(USART3_IRQn);
}
static void encoder_init(void)
{
 __HAL_RCC_TIM3_CLK_ENABLE();encoder.Instance=TIM3;encoder.Init.Prescaler=0;encoder.Init.CounterMode=TIM_COUNTERMODE_UP;encoder.Init.Period=65535;encoder.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;
 TIM_Encoder_InitTypeDef mode={0};mode.EncoderMode=TIM_ENCODERMODE_TI12;mode.IC1Polarity=TIM_ICPOLARITY_RISING;mode.IC2Polarity=TIM_ICPOLARITY_RISING;
 mode.IC1Selection=TIM_ICSELECTION_DIRECTTI;mode.IC2Selection=TIM_ICSELECTION_DIRECTTI;
 if(HAL_TIM_Encoder_Init(&encoder,&mode)!=HAL_OK || HAL_TIM_Encoder_Start(&encoder,TIM_CHANNEL_ALL)!=HAL_OK)fail();
}
int main(void)
{
 HAL_Init();gpio_init();clock_init();uart_init();encoder_init();
 for(;;){
  const uint32_t now=HAL_GetTick();
  if(now-last_report>=100U && uart.gState==HAL_UART_STATE_READY){
   last_report=now;const uint32_t levels=GPIOA->IDR;
   int size=snprintf(message,sizeof(message),"ABZ_MIN CNT=%u A=%u B=%u Z=%u T_MS=%lu CPU_HZ=%lu MOTOR_OFF=1\r\n",(unsigned)(uint16_t)TIM3->CNT,(unsigned)((levels>>6)&1U),(unsigned)((levels>>7)&1U),(unsigned)(GPIOE->IDR&1U),(unsigned long)now,(unsigned long)SystemCoreClock);
   if(size>0 && size<(int)sizeof(message))(void)HAL_UART_Transmit_IT(&uart,(uint8_t*)message,(uint16_t)size);
  }
  __NOP();
 }
}
