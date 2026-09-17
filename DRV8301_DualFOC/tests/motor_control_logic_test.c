#include <assert.h>
#include <math.h>
#include <stdint.h>
#include "motor_control_logic.h"

static void test_spi_frames(void)
{
  assert(DRV8301_REG_STATUS1 == 0U);
  assert(DRV8301_REG_STATUS2 == 1U);
  assert(DRV8301_REG_CONTROL1 == 2U);
  assert(DRV8301_REG_CONTROL2 == 3U);
  assert(drv8301_make_read_frame(DRV8301_REG_CONTROL1) == 0x9000U);
  assert(drv8301_make_write_frame(DRV8301_REG_CONTROL1, 0x0155U) == 0x1155U);
  assert(drv8301_response_valid(DRV8301_REG_CONTROL1, 0x1000U));
  assert(!drv8301_response_valid(DRV8301_REG_CONTROL1, 0x9000U));
  assert(!drv8301_response_valid(DRV8301_REG_CONTROL1, 0x0800U));
}

static void test_six_step_table(void)
{
  const motor_six_step_t expected[6] = {
    {MOTOR_PHASE_U, MOTOR_PHASE_V, MOTOR_PHASE_W},
    {MOTOR_PHASE_U, MOTOR_PHASE_W, MOTOR_PHASE_V},
    {MOTOR_PHASE_V, MOTOR_PHASE_W, MOTOR_PHASE_U},
    {MOTOR_PHASE_V, MOTOR_PHASE_U, MOTOR_PHASE_W},
    {MOTOR_PHASE_W, MOTOR_PHASE_U, MOTOR_PHASE_V},
    {MOTOR_PHASE_W, MOTOR_PHASE_V, MOTOR_PHASE_U}
  };
  for (uint8_t i = 0; i < 6U; ++i) {
    const motor_six_step_t *step = motor_six_step_get(i);
    assert(step != 0);
    assert(step->pwm_high == expected[i].pwm_high);
    assert(step->low_on == expected[i].low_on);
    assert(step->floating == expected[i].floating);
    assert(step->pwm_high != step->low_on);
    assert(step->pwm_high != step->floating);
    assert(step->low_on != step->floating);
  }
  assert(motor_six_step_get(6U) == 0);
}

static void test_limits_and_ramp(void)
{
  assert(motor_clamp_duty(700U, 5999U) == 599U);
  assert(motor_clamp_duty(300U, 5999U) == 300U);
  assert(motor_ramp_period_us(0U, 100U, 20000U, 5000U) == 20000U);
  assert(motor_ramp_period_us(50U, 100U, 20000U, 5000U) == 12500U);
  assert(motor_ramp_period_us(100U, 100U, 20000U, 5000U) == 5000U);
  assert(motor_ramp_period_us(150U, 100U, 20000U, 5000U) == 5000U);
}

static void test_fault_latch(void)
{
  motor_fault_latch_t latch;
  motor_fault_latch_init(&latch);
  assert(motor_fault_latched(&latch) == false);
  motor_fault_latch_set(&latch, MOTOR_FAULT_DRIVER);
  motor_fault_latch_set(&latch, MOTOR_FAULT_OVERCURRENT);
  assert(motor_fault_latched(&latch) == true);
  assert((motor_fault_flags(&latch) & MOTOR_FAULT_DRIVER) != 0U);
  assert((motor_fault_flags(&latch) & MOTOR_FAULT_OVERCURRENT) != 0U);
  assert(motor_fault_latch_clear(&latch, false, true) == false);
  assert(motor_fault_latch_clear(&latch, true, false) == false);
  assert(motor_fault_latch_clear(&latch, true, true) == true);
  assert(motor_fault_latched(&latch) == false);
}

static void test_current_conversion(void)
{
  const float positive = motor_current_from_adc(33768U, 32768U, 3.3f, 65535U, 10.0f, 0.005f);
  const float negative = motor_current_from_adc(31768U, 32768U, 3.3f, 65535U, 10.0f, 0.005f);
  assert(fabsf(positive - 1.007f) < 0.01f);
  assert(fabsf(negative + 1.007f) < 0.01f);
  assert(motor_current_over_limit(positive, 1.0f) == true);
  assert(motor_current_over_limit(negative, 1.0f) == true);
  assert(motor_current_over_limit(0.5f, 1.0f) == false);
}

static void test_button_edge(void)
{
  bool previous = false;
  assert(motor_button_pressed_edge(true, &previous));
  assert(!motor_button_pressed_edge(true, &previous));
  assert(!motor_button_pressed_edge(false, &previous));
  assert(motor_button_pressed_edge(true, &previous));
  assert(!motor_button_pressed_edge(true, NULL));
}

int main(void)
{
  test_spi_frames();
  test_six_step_table();
  test_limits_and_ramp();
  test_fault_latch();
  test_current_conversion();
  test_button_edge();
  return 0;
}
