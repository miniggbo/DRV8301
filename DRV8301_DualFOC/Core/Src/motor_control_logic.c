#include "motor_control_logic.h"

static const motor_six_step_t six_steps[6] = {
  {MOTOR_PHASE_U, MOTOR_PHASE_V, MOTOR_PHASE_W},
  {MOTOR_PHASE_U, MOTOR_PHASE_W, MOTOR_PHASE_V},
  {MOTOR_PHASE_V, MOTOR_PHASE_W, MOTOR_PHASE_U},
  {MOTOR_PHASE_V, MOTOR_PHASE_U, MOTOR_PHASE_W},
  {MOTOR_PHASE_W, MOTOR_PHASE_U, MOTOR_PHASE_V},
  {MOTOR_PHASE_W, MOTOR_PHASE_V, MOTOR_PHASE_U}
};

uint16_t drv8301_make_read_frame(uint8_t address)
{
  return (uint16_t)(0x8000U | ((uint16_t)(address & 0x0FU) << 11));
}

uint16_t drv8301_make_write_frame(uint8_t address, uint16_t data)
{
  return (uint16_t)(((uint16_t)(address & 0x0FU) << 11) | (data & 0x07FFU));
}

bool drv8301_response_valid(uint8_t address, uint16_t response)
{
  return (response & 0x8000U) == 0U &&
         ((response >> 11) & 0x0FU) == (uint16_t)(address & 0x0FU);
}

const motor_six_step_t *motor_six_step_get(uint8_t index)
{
  return index < 6U ? &six_steps[index] : 0;
}

uint16_t motor_clamp_duty(uint16_t duty, uint16_t period)
{
  const uint16_t maximum = period / 10U;
  return duty > maximum ? maximum : duty;
}

uint32_t motor_ramp_period_us(uint32_t index, uint32_t steps, uint32_t start_us, uint32_t end_us)
{
  if (steps == 0U || index >= steps) return end_us;
  if (start_us <= end_us) return end_us;
  return start_us - ((start_us - end_us) * index / steps);
}

void motor_fault_latch_init(motor_fault_latch_t *latch)
{
  if (latch != 0) latch->flags = MOTOR_FAULT_NONE;
}

void motor_fault_latch_set(motor_fault_latch_t *latch, motor_fault_t fault)
{
  if (latch != 0) latch->flags |= (uint32_t)fault;
}

bool motor_fault_latched(const motor_fault_latch_t *latch)
{
  return latch != 0 && latch->flags != MOTOR_FAULT_NONE;
}

uint32_t motor_fault_flags(const motor_fault_latch_t *latch)
{
  return latch != 0 ? latch->flags : MOTOR_FAULT_DRIVER;
}

bool motor_fault_latch_clear(motor_fault_latch_t *latch, bool outputs_disabled, bool fault_inputs_healthy)
{
  if (latch == 0 || !outputs_disabled || !fault_inputs_healthy) return false;
  latch->flags = MOTOR_FAULT_NONE;
  return true;
}

float motor_current_from_adc(uint32_t sample, uint32_t offset, float reference_voltage,
                             uint32_t full_scale, float amplifier_gain, float shunt_ohms)
{
  if (full_scale == 0U || amplifier_gain <= 0.0f || shunt_ohms <= 0.0f) return 0.0f;
  const int32_t delta = (int32_t)sample - (int32_t)offset;
  return ((float)delta * reference_voltage / (float)full_scale) / (amplifier_gain * shunt_ohms);
}

bool motor_current_over_limit(float current, float limit)
{
  if (limit <= 0.0f) return true;
  return current > limit || current < -limit;
}

bool motor_button_pressed_edge(bool pressed, bool *previous_pressed)
{
  if (previous_pressed == 0) return false;
  const bool edge = pressed && !*previous_pressed;
  *previous_pressed = pressed;
  return edge;
}
