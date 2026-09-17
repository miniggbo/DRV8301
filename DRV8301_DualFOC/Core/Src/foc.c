#include "foc.h"
#include "tim.h"

extern TIM_HandleTypeDef htim1;

static volatile uint32_t fault_flags;

static uint32_t high_enable_bit(motor_phase_t phase)
{
  static const uint32_t bits[3] = {TIM_CCER_CC1E, TIM_CCER_CC2E, TIM_CCER_CC3E};
  return bits[phase];
}

static uint32_t low_enable_bit(motor_phase_t phase)
{
  static const uint32_t bits[3] = {TIM_CCER_CC1NE, TIM_CCER_CC2NE, TIM_CCER_CC3NE};
  return bits[phase];
}

static void set_phase_compare(motor_phase_t phase, uint16_t compare)
{
  static const uint32_t channels[3] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3};
  __HAL_TIM_SET_COMPARE(&htim1, channels[phase], compare);
}

static bool fault_inputs_healthy(void)
{
  return HAL_GPIO_ReadPin(DRV1_NFAULT_GPIO_Port, DRV1_NFAULT_Pin) == GPIO_PIN_SET &&
         HAL_GPIO_ReadPin(DRV1_NOCTW_GPIO_Port, DRV1_NOCTW_Pin) == GPIO_PIN_SET;
}

static void delay_us(uint32_t microseconds)
{
  const uint32_t cycles_per_us = SystemCoreClock / 1000000U;
  const uint32_t start = DWT->CYCCNT;
  const uint32_t cycles = microseconds * cycles_per_us;
  while ((DWT->CYCCNT - start) < cycles) {
    if (fault_flags != MOTOR_FAULT_NONE) break;
  }
}

static bool delay_while_pressed(uint32_t milliseconds)
{
  while (milliseconds-- > 0U) {
    if (fault_flags != MOTOR_FAULT_NONE ||
        HAL_GPIO_ReadPin(USER_KEY4_N_GPIO_Port, USER_KEY4_N_Pin) != GPIO_PIN_RESET) return false;
    HAL_Delay(1U);
  }
  return true;
}

void foc_init(void)
{
  fault_flags = MOTOR_FAULT_NONE;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
  foc_disable_driver();
}

bool foc_enable_driver(void)
{
  if (fault_flags != MOTOR_FAULT_NONE || !fault_inputs_healthy()) return false;
  HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_SET);
  HAL_Delay(10U);
  if (!fault_inputs_healthy()) {
    foc_emergency_stop(MOTOR_FAULT_DRIVER);
    return false;
  }
  return true;
}

void foc_disable_driver(void)
{
  CLEAR_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  htim1.Instance->CCER = 0U;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
  HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_RESET);
}

bool foc_apply_six_step(uint8_t step_index, uint16_t duty)
{
  const motor_six_step_t *step = motor_six_step_get(step_index);
  if (step == NULL || fault_flags != MOTOR_FAULT_NONE) return false;
  duty = motor_clamp_duty(duty, PWM_PERIOD);
  CLEAR_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  htim1.Instance->CCER = 0U;
  set_phase_compare(MOTOR_PHASE_U, 0U);
  set_phase_compare(MOTOR_PHASE_V, 0U);
  set_phase_compare(MOTOR_PHASE_W, 0U);
  set_phase_compare(step->pwm_high, duty);
  htim1.Instance->CCER = high_enable_bit(step->pwm_high) | low_enable_bit(step->low_on);
  SET_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  return true;
}

bool foc_startup_run(void)
{
  if (fault_flags != MOTOR_FAULT_NONE || !fault_inputs_healthy()) return false;
  if (!foc_apply_six_step(0U, MOTOR_START_DUTY) || !foc_enable_driver()) return false;
  if (!delay_while_pressed(MOTOR_ALIGN_TIME_MS)) return fault_flags == MOTOR_FAULT_NONE;
  for (uint32_t i = 0U; i < MOTOR_RAMP_STEPS; ++i) {
    if (HAL_GPIO_ReadPin(USER_KEY4_N_GPIO_Port, USER_KEY4_N_Pin) != GPIO_PIN_RESET) return true;
    if (!foc_apply_six_step((uint8_t)(i % 6U), MOTOR_START_DUTY)) return false;
    delay_us(motor_ramp_period_us(i, MOTOR_RAMP_STEPS, MOTOR_RAMP_START_US, MOTOR_RAMP_END_US));
  }
  uint8_t step = (uint8_t)(MOTOR_RAMP_STEPS % 6U);
  while (HAL_GPIO_ReadPin(USER_KEY4_N_GPIO_Port, USER_KEY4_N_Pin) == GPIO_PIN_RESET) {
    if (!foc_apply_six_step(step, MOTOR_START_DUTY)) return false;
    delay_us(MOTOR_RAMP_END_US);
    step = (uint8_t)((step + 1U) % 6U);
  }
  return true;
}

void foc_emergency_stop(motor_fault_t fault)
{
  fault_flags |= (uint32_t)fault;
  CLEAR_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  htim1.Instance->CCER = 0U;
  DRV1_EN_GATE_GPIO_Port->BSRR = (uint32_t)DRV1_EN_GATE_Pin << 16U;
}

bool foc_clear_faults(void)
{
  foc_disable_driver();
  if ((fault_flags & MOTOR_FAULT_SPI) != 0U) return false;
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const bool healthy = fault_inputs_healthy();
  if (healthy) fault_flags = MOTOR_FAULT_NONE;
  if (primask == 0U) __enable_irq();
  __DSB();
  __ISB();
  return healthy && fault_inputs_healthy() && fault_flags == MOTOR_FAULT_NONE;
}

uint32_t foc_fault_flags(void)
{
  return fault_flags;
}

void HAL_GPIO_EXTI_Callback(uint16_t gpio_pin)
{
  if (gpio_pin == DRV1_NFAULT_Pin) foc_emergency_stop(MOTOR_FAULT_DRIVER);
  if (gpio_pin == DRV1_NOCTW_Pin) foc_emergency_stop(MOTOR_FAULT_OCTW);
}
