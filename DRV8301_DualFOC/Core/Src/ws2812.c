#include "ws2812.h"

#define WS2812_BITS 24U

void ws2812_encode_grb(uint8_t red, uint8_t green, uint8_t blue, uint8_t bits[24])
{
  const uint8_t color[3] = {green, red, blue};
  for (uint32_t byte = 0; byte < 3U; ++byte)
    for (uint32_t bit = 0; bit < 8U; ++bit)
      bits[byte * 8U + bit] = (color[byte] >> (7U - bit)) & 1U;
}

#ifndef WS2812_HOST_TEST
#include "main.h"

volatile uint32_t ws2812_debug;

void ws2812_init(void)
{
  GPIO_InitTypeDef gpio = {0};

  /* 启用 DWT 周期计数器 */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  /* 配置 PB11 为 GPIO 输出 */
  gpio.Pin = WS2812_DATA_Pin;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(WS2812_DATA_GPIO_Port, &gpio);
  HAL_GPIO_WritePin(WS2812_DATA_GPIO_Port, WS2812_DATA_Pin, GPIO_PIN_RESET);
}

void ws2812_set_rgb(uint8_t red, uint8_t green, uint8_t blue)
{
  uint8_t bits[WS2812_BITS];
  uint32_t pin_set = (uint32_t)WS2812_DATA_Pin;
  uint32_t pin_rst = (uint32_t)WS2812_DATA_Pin << 16U;
  uint32_t t0h, t0l, t1h, t1l, start;

  ws2812_encode_grb(red, green, blue, bits);

  /*
   * WS2812C 时序 (DWT @ ~360MHz, 1 cycle ≈ 2.78ns)
   * 0码: 高 ≤380ns(137cyc) 低 ≥580ns(209cyc)
   * 1码: 高 ≥580ns(209cyc) 低 ≤380ns(137cyc)
   */
  t0h = 30;
  t0l = 400;
  t1h = 400;
  t1l = 30;

  __disable_irq();

  for (uint32_t i = 0; i < WS2812_BITS; ++i) {
    GPIOB->BSRR = pin_set;
    start = DWT->CYCCNT;
    if (bits[i]) {
      while ((DWT->CYCCNT - start) < t1h);
      GPIOB->BSRR = pin_rst;
      start = DWT->CYCCNT;
      while ((DWT->CYCCNT - start) < t1l);
    } else {
      while ((DWT->CYCCNT - start) < t0h);
      GPIOB->BSRR = pin_rst;
      start = DWT->CYCCNT;
      while ((DWT->CYCCNT - start) < t0l);
    }
  }

  __enable_irq();

  /* 复位：低电平至少 50us */
  HAL_Delay(2U);
}
#endif
