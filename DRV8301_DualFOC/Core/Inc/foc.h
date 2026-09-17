#ifndef FOC_H
#define FOC_H

#include "main.h"
#include <stdint.h>

// DRV8301 控制引脚
#define DRV1_EN_GATE_PIN    DRV1_EN_GATE_Pin
#define DRV1_EN_GATE_PORT   DRV1_EN_GATE_GPIO_Port
#define DRV1_DC_CAL_PIN     DRV1_DC_CAL_Pin
#define DRV1_DC_CAL_PORT    DRV1_DC_CAL_GPIO_Port

// PWM 参数
#define PWM_PERIOD          5999    // TIM1 周期 (边沿对齐模式)
#define PWM_DEADTIME        60      // 死区时间

// 函数声明
void foc_init(void);
void foc_enable_driver(void);
void foc_disable_driver(void);
void foc_set_pwm(uint16_t pwm_uh, uint16_t pwm_vh, uint16_t pwm_wh);
void foc_set_voltage(float vu, float vv, float vw);
void foc_test_six_step(void);

#endif /* FOC_H */
