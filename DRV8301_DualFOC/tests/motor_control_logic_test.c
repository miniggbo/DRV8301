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
  assert(drv8301_registers_valid(0x0001U, 0x0000U, 0x0100U));
  assert(!drv8301_registers_valid(0x0000U, 0x0000U, 0x0100U));
  assert(!drv8301_registers_valid(0x0001U, 0x0008U, 0x0100U));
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
  assert(motor_ramp_toward(1000U, 5000U, 400U) == 1400U);
  assert(motor_ramp_toward(4800U, 5000U, 400U) == 5000U);
  assert(motor_ramp_toward(5000U, 1000U, 400U) == 4600U);
}

static void test_openloop_modulation_profile(void)
{
  assert(motor_openloop_modulation_percent(0U) == 8U);
  assert(motor_openloop_modulation_percent(1000U) == 8U);
  assert(motor_openloop_modulation_percent(10000U) == 9U);
  assert(motor_openloop_modulation_percent(20000U) == 10U);
  assert(motor_openloop_modulation_percent(50000U) == 13U);
  assert(motor_openloop_modulation_percent(200000U) == 17U);
}

static void test_openloop_frequency_limit(void)
{
  assert(motor_openloop_frequency_valid(1U));
  assert(motor_openloop_frequency_valid(180U));
  assert(!motor_openloop_frequency_valid(0U));
  assert(!motor_openloop_frequency_valid(181U));
}

static void test_bemf_zero_cross(void)
{
  motor_bemf_observer_t observer;
  motor_bemf_observer_reset(&observer);
  assert(!motor_bemf_observer_sample(&observer, 900, 700, 3U));
  assert(!motor_bemf_observer_sample(&observer, -900, 700, 3U));
  assert(!motor_bemf_observer_sample(&observer, -1000, 700, 3U));
  assert(motor_bemf_observer_sample(&observer, -800, 700, 3U));
  assert(!motor_bemf_observer_sample(&observer, 900, 700, 3U));
  motor_bemf_observer_reset(&observer);
  assert(!motor_bemf_observer_sample(&observer, 200, 700, 3U));
  assert(!motor_bemf_observer_sample(&observer, 900, 700, 3U));
  assert(!motor_bemf_observer_sample(&observer, 200, 700, 3U));
  assert(!motor_bemf_observer_sample(&observer, 150, 700, 3U));
  assert(motor_bemf_observer_sample(&observer, 100, 700, 3U));
}

static void test_sensorless_mode(void)
{
  assert(motor_sensorless_mode(true, false) == 1U);
  assert(motor_sensorless_mode(false, false) == 2U);
  assert(motor_sensorless_mode(false, true) == 3U);
}

static void test_sine_phase_to_sixstep(void)
{
  assert(motor_sine_phase_to_sixstep(0U) == 2U);
  assert(motor_sine_phase_to_sixstep(10923U) == 3U);
  assert(motor_sine_phase_to_sixstep(21845U) == 4U);
  assert(motor_sine_phase_to_sixstep(32768U) == 5U);
  assert(motor_sine_phase_to_sixstep(43690U) == 0U);
  assert(motor_sine_phase_to_sixstep(54613U) == 1U);
}

static void test_sine_to_sixstep_modulation(void)
{
  assert(motor_sine_to_sixstep_modulation_percent(8U) == 7U);
  assert(motor_sine_to_sixstep_modulation_percent(12U) == 10U);
  assert(motor_sine_to_sixstep_modulation_percent(17U) == 15U);
}

static void test_sixstep_interval_from_electrical_frequency(void)
{
  assert(motor_sixstep_interval_ms(45000U) == 4U);
  assert(motor_sixstep_interval_ms(60000U) == 3U);
  assert(motor_sixstep_interval_ms(180000U) == 1U);
}

static void test_sixstep_interval_microseconds_preserves_high_speed_resolution(void)
{
  assert(motor_sixstep_interval_us(80000U) == 2084U);
  assert(motor_sixstep_interval_us(85000U) == 1961U);
  assert(motor_sixstep_interval_us(100000U) == 1667U);
}

static void test_sixstep_sample_point_stays_inside_pwm_on_time(void)
{
  assert(motor_sixstep_sample_compare(480U) == 240U);
  assert(motor_sixstep_sample_compare(1U) == 1U);
}

static void test_sixstep_ramp_moves_toward_target_by_limit(void)
{
  assert(motor_sixstep_ramp_interval_ms(24U, 4U, 2U) == 22U);
  assert(motor_sixstep_ramp_interval_ms(5U, 4U, 2U) == 4U);
  assert(motor_sixstep_ramp_interval_ms(2U, 4U, 2U) == 4U);
}

static void test_sixstep_ramp_step_limits_high_speed_frequency_jump(void)
{
  assert(motor_sixstep_ramp_step_us(24000U) == 3000U);
  assert(motor_sixstep_ramp_step_us(4000U) == 500U);
  assert(motor_sixstep_ramp_step_us(2000U) == 250U);
  assert(motor_sixstep_ramp_step_us(200U) == 50U);
}

static void test_motor_control_idles_only_when_both_motors_stopped(void)
{
  assert(motor_control_should_idle(false, false));
  assert(!motor_control_should_idle(true, false));
  assert(!motor_control_should_idle(false, true));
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

  const float phase_current = motor_current_from_adc_delta(2000, 3.292f, 65535U, 20.0f, 0.005f);
  assert(fabsf(phase_current - 1.0048f) < 0.002f);
}

static void test_voltage_conversion(void)
{
  assert(fabsf(motor_voltage_from_adc(0U, 3.3f, 65535U, 150000.0f, 18000.0f)) < 0.001f);
  assert(fabsf(motor_voltage_from_adc(25520U, 3.3f, 65535U, 150000.0f, 18000.0f) - 12.0f) < 0.02f);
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
  test_openloop_modulation_profile();
  test_openloop_frequency_limit();
  test_bemf_zero_cross();
  test_sensorless_mode();
  test_sine_phase_to_sixstep();
  test_sine_to_sixstep_modulation();
  test_sixstep_interval_from_electrical_frequency();
  test_sixstep_interval_microseconds_preserves_high_speed_resolution();
  test_sixstep_sample_point_stays_inside_pwm_on_time();
  test_sixstep_ramp_moves_toward_target_by_limit();
  test_sixstep_ramp_step_limits_high_speed_frequency_jump();
  test_motor_control_idles_only_when_both_motors_stopped();
  test_fault_latch();
  test_current_conversion();
  test_voltage_conversion();
  test_button_edge();
  return 0;
}
