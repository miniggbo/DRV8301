#include "foc.h"
#include "drv8301.h"
#include "tim.h"
#include <math.h>

// 外部 TIM 句柄
extern TIM_HandleTypeDef htim1;

// PWM 比较值
static uint16_t pwm_uh = 0;
static uint16_t pwm_vh = 0;
static uint16_t pwm_wh = 0;

/**
 * @brief 初始化 FOC 控制器
 */
void foc_init(void)
{
    // 初始化 PWM 值为 0
    pwm_uh = 0;
    pwm_vh = 0;
    pwm_wh = 0;

    // 设置初始 PWM
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm_uh);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, pwm_vh);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, pwm_wh);

    // 启动 TIM1 PWM 输出（高侧和低侧）
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
}

/**
 * @brief 使能 DRV8301 驱动器
 */
void foc_enable_driver(void)
{
    // DRV8301 EN_GATE 高电平有效
    HAL_GPIO_WritePin(DRV1_EN_GATE_PORT, DRV1_EN_GATE_PIN, GPIO_PIN_SET);

    // 等待驱动器启动
    HAL_Delay(10);
}

/**
 * @brief 禁用 DRV8301 驱动器
 */
void foc_disable_driver(void)
{
    // DRV8301 EN_GATE 低电平禁用
    HAL_GPIO_WritePin(DRV1_EN_GATE_PORT, DRV1_EN_GATE_PIN, GPIO_PIN_RESET);
}

/**
 * @brief 设置三相 PWM 占空比
 * @param pwm_uh U相高侧 PWM (0-2999)
 * @param pwm_vh V相高侧 PWM (0-2999)
 * @param pwm_wh W相高侧 PWM (0-2999)
 */
void foc_set_pwm(uint16_t pwm_uh_val, uint16_t pwm_vh_val, uint16_t pwm_wh_val)
{
    // 限制范围
    if (pwm_uh_val > PWM_PERIOD) pwm_uh_val = PWM_PERIOD;
    if (pwm_vh_val > PWM_PERIOD) pwm_vh_val = PWM_PERIOD;
    if (pwm_wh_val > PWM_PERIOD) pwm_wh_val = PWM_PERIOD;

    pwm_uh = pwm_uh_val;
    pwm_vh = pwm_vh_val;
    pwm_wh = pwm_wh_val;

    // 设置 PWM 比较值
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm_uh);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, pwm_vh);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, pwm_wh);
}

/**
 * @brief 设置三相电压 (归一化值 0-1)
 * @param vu U相电压 (0-1)
 * @param vv V相电压 (0-1)
 * @param vw W相电压 (0-1)
 */
void foc_set_voltage(float vu, float vv, float vw)
{
    // 限制范围
    if (vu < 0.0f) vu = 0.0f;
    if (vu > 1.0f) vu = 1.0f;
    if (vv < 0.0f) vv = 0.0f;
    if (vv > 1.0f) vv = 1.0f;
    if (vw < 0.0f) vw = 0.0f;
    if (vw > 1.0f) vw = 1.0f;

    // 转换为 PWM 值
    uint16_t pwm_u = (uint16_t)(vu * PWM_PERIOD);
    uint16_t pwm_v = (uint16_t)(vv * PWM_PERIOD);
    uint16_t pwm_w = (uint16_t)(vw * PWM_PERIOD);

    foc_set_pwm(pwm_u, pwm_v, pwm_w);
}

/**
 * @brief 六步换相测试
 * 依次激活6个状态，让电机转动
 *
 * 安全版本：使用低占空比限制电流
 */
void foc_test_six_step(void)
{
    // 使用较低的 PWM 占空比限制电流
    const uint16_t duty = PWM_PERIOD / 4;  // 25% 占空比

    // 使能驱动器
    foc_enable_driver();

    // 六步换相序列
    for (int cycle = 0; cycle < 50; cycle++) {
        // 步骤1: U+ V-
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, duty);  // UH
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);     // VH
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);     // WH
        HAL_Delay(20);

        // 步骤2: U+ W-
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, duty);  // UH
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);     // VH
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);     // WH
        HAL_Delay(20);

        // 步骤3: V+ W-
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);     // UH
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, duty);  // VH
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);     // WH
        HAL_Delay(20);

        // 步骤4: V+ U-
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);     // UH
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, duty);  // VH
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);     // WH
        HAL_Delay(20);

        // 步骤5: W+ U-
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);     // UH
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);     // VH
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, duty);  // WH
        HAL_Delay(20);

        // 步骤6: W+ V-
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);     // UH
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);     // VH
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, duty);  // WH
        HAL_Delay(20);
    }

    // 停止
    foc_set_pwm(0, 0, 0);
    foc_disable_driver();
}
