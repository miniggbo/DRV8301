#ifndef WS2812_H
#define WS2812_H

#include <stdint.h>

void ws2812_init(void);
void ws2812_encode_grb(uint8_t red, uint8_t green, uint8_t blue, uint8_t bits[24]);
void ws2812_encode_pwm_grb(uint8_t red, uint8_t green, uint8_t blue, uint32_t pwm[], uint32_t length);
void ws2812_set_rgb(uint8_t red, uint8_t green, uint8_t blue);

#endif
