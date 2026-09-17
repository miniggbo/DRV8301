#include <assert.h>
#include <stdint.h>
#include "ws2812.h"

int main(void)
{
  uint8_t bits[24];
  uint32_t pwm[264];

  ws2812_encode_grb(0x12, 0x34, 0x56, bits);
  assert(bits[0] == 0U);
  assert(bits[2] == 1U);
  assert(bits[8] == 0U);
  assert(bits[11] == 1U);
  assert(bits[16] == 0U);
  assert(bits[17] == 1U);
  ws2812_encode_pwm_grb(0x12, 0x34, 0x56, pwm, 264U);
  assert(pwm[0] == 30U);
  assert(pwm[2] == 101U);
  assert(pwm[8] == 30U);
  assert(pwm[11] == 101U);
  assert(pwm[24] == 0U);
  return 0;
}
