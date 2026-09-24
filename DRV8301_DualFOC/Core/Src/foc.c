#include "foc.h"
#include "tim.h"
#include <math.h>

// 外部 TIM 句柄
extern TIM_HandleTypeDef htim1;

// PWM 比较值
static uint16_t pwm_a = 0;
static uint16_t pwm_b = 0;
static uint16_t pwm_c = 0;

// 电角度
static float electrical_angle = 0.0f;

// 故障锁存
static motor_fault_latch_t foc_fault_latch;

/**
 * @brief 初始化 FOC 控制器
 */
void foc_init(void)
{
    // 初始化 PWM 值为 0
    pwm_a = 0;
    pwm_b = 0;
    pwm_c = 0;

    // 设置初始 PWM
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm_a);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, pwm_b);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, pwm_c);

    // 启动 TIM1 PWM 输出
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);

    // 初始化故障锁存
    motor_fault_latch_init(&foc_fault_latch);
}

uint32_t foc_fault_flags(void)
{
    return motor_fault_flags(&foc_fault_latch);
}

bool foc_clear_faults(void)
{
    return motor_fault_latch_clear(&foc_fault_latch, true,
           HAL_GPIO_ReadPin(DRV1_NFAULT_GPIO_Port, DRV1_NFAULT_Pin) == GPIO_PIN_SET);
}

void foc_emergency_stop(motor_fault_t fault)
{
    foc_set_phase_voltage(0, 0, 0);
    foc_disable_driver();
    motor_fault_latch_set(&foc_fault_latch, fault);
}

/**
 * @brief 使能 DRV8301 驱动器
 */
void foc_enable_driver(void)
{
    HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_SET);
    HAL_Delay(10);
}

/**
 * @brief 禁用 DRV8301 驱动器
 */
void foc_disable_driver(void)
{
    HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_RESET);
}

/**
 * @brief 设置三相电压
 */
void foc_set_phase_voltage(float va, float vb, float vc)
{
    // 限制范围
    if (va < 0.0f) va = 0.0f;
    if (va > 1.0f) va = 1.0f;
    if (vb < 0.0f) vb = 0.0f;
    if (vb > 1.0f) vb = 1.0f;
    if (vc < 0.0f) vc = 0.0f;
    if (vc > 1.0f) vc = 1.0f;

    // 转换为 PWM 值
    pwm_a = (uint16_t)(va * PWM_MAX);
    pwm_b = (uint16_t)(vb * PWM_MAX);
    pwm_c = (uint16_t)(vc * PWM_MAX);

    // 设置 PWM 比较值
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm_a);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, pwm_b);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, pwm_c);
}

/**
 * @brief Clarke 变换 (abc -> alpha-beta)
 */
void foc_clarke_transform(float a, float b, float c, AlphaBeta *out)
{
    out->alpha = a;
    out->beta = (a + 2.0f * b) / sqrtf(3.0f);
}

/**
 * @brief Park 变换 (alpha-beta -> dq)
 */
void foc_park_transform(float alpha, float beta, float angle, DQ *out)
{
    float sin_angle = sinf(angle);
    float cos_angle = cosf(angle);

    out->d = alpha * cos_angle + beta * sin_angle;
    out->q = -alpha * sin_angle + beta * cos_angle;
}

/**
 * @brief 逆 Park 变换 (dq -> alpha-beta)
 */
void foc_inv_park_transform(float d, float q, float angle, AlphaBeta *out)
{
    float sin_angle = sinf(angle);
    float cos_angle = cosf(angle);

    out->alpha = d * cos_angle - q * sin_angle;
    out->beta = d * sin_angle + q * cos_angle;
}

/**
 * @brief 逆 Clarke 变换 (alpha-beta -> abc)
 */
void foc_inv_clarke_transform(float alpha, float beta, ThreePhase *out)
{
    out->a = alpha;
    out->b = (-alpha + sqrtf(3.0f) * beta) / 2.0f;
    out->c = (-alpha - sqrtf(3.0f) * beta) / 2.0f;
}

/**
 * @brief SVPWM 空间矢量调制
 */
void foc_svpwm(float alpha, float beta, float angle_el, ThreePhase *out)
{
    // 归一化
    float norm = sqrtf(alpha * alpha + beta * beta);
    if (norm > 1.0f) {
        alpha = alpha / norm;
        beta = beta / norm;
    }

    // 逆 Clarke 变换
    foc_inv_clarke_transform(alpha, beta, out);

    // 归一化到 0-1
    float max_val = fmaxf(fmaxf(out->a, out->b), out->c);
    float min_val = fminf(fminf(out->a, out->b), out->c);

    if (max_val > 1.0f) {
        out->a = out->a / max_val;
        out->b = out->b / max_val;
        out->c = out->c / max_val;
    }

    if (min_val < 0.0f) {
        float offset = -min_val;
        out->a = (out->a + offset) / (1.0f + offset);
        out->b = (out->b + offset) / (1.0f + offset);
        out->c = (out->c + offset) / (1.0f + offset);
    }
}

/**
 * @brief 开环速度控制
 * @param speed 速度 (rad/s)
 * @param voltage 电压 (0-1)
 * @param out 三相输出
 */
void foc_openloop_speed(float speed, float voltage, ThreePhase *out)
{
    // 更新电角度
    electrical_angle += speed * 0.001f;  // 假设 1ms 调用周期

    // 归一化到 0-2π
    if (electrical_angle > 2.0f * M_PI) {
        electrical_angle -= 2.0f * M_PI;
    }
    if (electrical_angle < 0.0f) {
        electrical_angle += 2.0f * M_PI;
    }

    // 生成三相正弦波
    float sin_a = sinf(electrical_angle);
    float sin_b = sinf(electrical_angle + 2.0f * M_PI / 3.0f);
    float sin_c = sinf(electrical_angle + 4.0f * M_PI / 3.0f);

    // 归一化到 0-1
    out->a = (sin_a + 1.0f) / 2.0f * voltage;
    out->b = (sin_b + 1.0f) / 2.0f * voltage;
    out->c = (sin_c + 1.0f) / 2.0f * voltage;
}

/**
 * @brief 开环 FOC 启动 - 六步换相版本
 *
 * 中心对齐互补模式:
 *   CHx > 0 → 高侧 PWM + 低侧互补 (有死区)
 *   CHx = 0 → 高侧关闭 + 低侧全开
 *
 * 六步换相:
 * 步骤1: U+ V-  → CH1=duty, CH2=0(VL全开), CH3=0(WL全开)
 * 步骤2: U+ W-  → CH1=duty, CH2=0(VL全开), CH3=0(WL全开)
 *   (中心对齐模式下步骤1和2相同 - 无法独立控制低侧)
 *
 * 这是三相轮转的极限，不是真正的六步换相
 */
void foc_startup_run(void)
{
    extern void print_adc_values(void);

    foc_enable_driver();

    const uint16_t duty = 2000;
    const uint32_t step_delay_cyc = 2 * 360000UL;  // 2ms (更快)

    uint32_t last_print = HAL_GetTick();

    // 运行 5 秒
    uint32_t run_start = HAL_GetTick();
    while ((HAL_GetTick() - run_start) < 5000) {

        uint32_t start;

        // U相导通 (CH1=duty → UH PWM, UL 互补; CH2=0 → VL全开; CH3=0 → WL全开)
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, duty);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
        start = DWT->CYCCNT;
        while ((DWT->CYCCNT - start) < step_delay_cyc);

        // V相导通 (CH2=duty → VH PWM, VL 互补; CH1=0 → UL全开; CH3=0 → WL全开)
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, duty);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
        start = DWT->CYCCNT;
        while ((DWT->CYCCNT - start) < step_delay_cyc);

        // W相导通 (CH3=duty → WH PWM, WL 互补; CH1=0 → UL全开; CH2=0 → VL全开)
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, duty);
        start = DWT->CYCCNT;
        while ((DWT->CYCCNT - start) < step_delay_cyc);

        // 打印 ADC
        if ((HAL_GetTick() - last_print) >= 100) {
            last_print = HAL_GetTick();
            print_adc_values();
        }

        // 检查故障
        if (foc_fault_flags() != MOTOR_FAULT_NONE) {
            foc_emergency_stop(MOTOR_FAULT_DRIVER);
            return;
        }
    }

    // 停止
    foc_set_phase_voltage(0, 0, 0);
    foc_disable_driver();
}
