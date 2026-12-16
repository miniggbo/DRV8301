#include "ws2812.h"

#define WS2812_BITS 24U

// GRB 顺序编码 (WS2812C 标准)
static void ws2812_encode_grb(uint8_t red, uint8_t green, uint8_t blue, uint8_t bits[24])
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

  ws2812_encode_grb(red, green, blue, bits);

  /*
   * 沿用原NOP序列，480MHz时每段执行两次以补偿CPU倍频。
   * 实际引脚时序未经本轮示波器验证，不能作为硬件定时依据。
   *
   * WS2812C 有效时序窗口:
   *   0码: 高 220-380ns, 低 580-1000ns
   *   1码: 高 580-1000ns, 低 220-380ns
   *
   * NOP 计数:
   *   t0h: 278ns / 4.17ns ≈ 67 NOP
   *   t0l: 778ns / 4.17ns ≈ 187 NOP
   *   t1h: 778ns / 4.17ns ≈ 187 NOP
   *   t1l: 278ns / 4.17ns ≈ 67 NOP
   */
  #define NOP24() __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); \
                  __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); \
                  __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); \
                  __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP()
  #define NOP67() NOP24(); NOP24(); __NOP(); __NOP(); __NOP(); __NOP(); \
                  __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); \
                  __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); \
                  __NOP(); __NOP()
  #define NOP187() NOP67(); NOP67(); NOP67(); __NOP(); __NOP(); __NOP(); \
                   __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); \
                   __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); \
                   __NOP(); __NOP(); __NOP()

  __disable_irq();

  for (uint32_t i = 0; i < WS2812_BITS; ++i) {
    if (bits[i]) {
      // 1码：长高电平、短低电平。
      GPIOB->BSRR = pin_set;
      NOP187();
      NOP187();
      GPIOB->BSRR = pin_rst;
      NOP67();
      NOP67();
    } else {
      // 0码：短高电平、长低电平。
      GPIOB->BSRR = pin_set;
      NOP67();
      NOP67();
      GPIOB->BSRR = pin_rst;
      NOP187();
      NOP187();
    }
  }

  __enable_irq();

  /* 复位：低电平至少 50us */
  for (volatile uint32_t i = 0; i < 24000U; ++i);
}
#endif
