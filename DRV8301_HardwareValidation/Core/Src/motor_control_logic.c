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

bool drv8301_registers_valid(uint16_t status2, uint16_t control1, uint16_t control2)
{
  return (status2 & 0x000FU) == 0x0001U && control1 == 0x0000U && control2 == DRV8301_CONTROL2_EXPECTED;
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
  return motor_current_from_adc_delta((int32_t)sample - (int32_t)offset, reference_voltage,
                                      full_scale, amplifier_gain, shunt_ohms);
}

uint32_t motor_ramp_toward(uint32_t current, uint32_t target, uint32_t step)
{
  if (current < target) return step >= target - current ? target : current + step;
  if (current > target) return step >= current - target ? target : current - step;
  return current;
}

uint16_t motor_openloop_modulation_percent(uint32_t frequency_millihz)
{
  const uint32_t boost = frequency_millihz / 10000U;
  return (uint16_t)(8U + (boost > 9U ? 9U : boost));
}

bool motor_openloop_frequency_valid(uint32_t frequency_hz)
{
  return frequency_hz >= 1U && frequency_hz <= 180U;
}

uint8_t motor_sensorless_mode(bool sine_active, bool sensorless_active)
{
  return sine_active ? 1U : sensorless_active ? 3U : 2U;
}

uint8_t motor_sensorless_lock_count_update(uint8_t lock_count, bool crossing_valid,
                                           uint8_t required_crossings)
{
  if (required_crossings == 0U || !crossing_valid) return 0U;
  return lock_count < required_crossings ? (uint8_t)(lock_count + 1U) : required_crossings;
}

uint8_t motor_sine_phase_to_sixstep(uint16_t sine_phase)
{
  return (uint8_t)((((uint32_t)sine_phase + 5461U) / 10923U + 2U) % 6U);
}

uint16_t motor_sine_to_sixstep_modulation_percent(uint16_t sine_modulation_percent)
{
  return (uint16_t)(((uint32_t)sine_modulation_percent * 866U + 500U) / 1000U);
}

uint32_t motor_sixstep_interval_ms(uint32_t frequency_millihz)
{
  if (frequency_millihz == 0U) return UINT32_MAX;
  return (1000000U + frequency_millihz * 6U - 1U) / (frequency_millihz * 6U);
}

uint32_t motor_sixstep_interval_us(uint32_t frequency_millihz)
{
  if (frequency_millihz == 0U) return UINT32_MAX;
  return (1000000000U + frequency_millihz * 6U - 1U) / (frequency_millihz * 6U);
}

uint16_t motor_sixstep_sample_compare(uint16_t duty)
{
  return duty > 1U ? duty / 2U : duty;
}

bool motor_adc_window_fits(uint32_t trigger_ns, uint32_t sequence_ns, uint32_t uncertainty_ns,
                           uint32_t on_time_ns, uint32_t edge_margin_ns)
{
  return sequence_ns != 0U &&
         (uint64_t)trigger_ns + sequence_ns + uncertainty_ns + edge_margin_ns <= on_time_ns;
}

bool motor_adc_regular_frame_valid(uint32_t sequence, uint32_t peer_sequence, bool peer_valid,
                                    uint32_t peer_age_cycles, uint16_t timer_counter)
{
  return motor_adc_regular_frame_valid_at(sequence, peer_sequence, peer_valid,
    peer_age_cycles, timer_counter, 3600U);
}

__attribute__((optimize("O2"))) bool motor_adc_regular_peer_window(uint16_t timer_counter, uint16_t trigger_compare)
{
  return (trigger_compare == 3360U || trigger_compare == 3600U) &&
         timer_counter >= (uint32_t)trigger_compare + 1200U && timer_counter < 5900U;
}

bool motor_adc_regular_frame_valid_at(uint32_t sequence, uint32_t peer_sequence, bool peer_valid,
                                     uint32_t peer_age_cycles, uint16_t timer_counter, uint16_t trigger_compare)
{
  return (trigger_compare == 3360U || trigger_compare == 3600U) &&
         peer_valid && sequence == peer_sequence && peer_age_cycles <= 4800U &&
         timer_counter >= (uint32_t)trigger_compare + 1600U && timer_counter < 5900U;
}

uint32_t motor_sixstep_ramp_interval_ms(uint32_t current_ms, uint32_t target_ms, uint32_t max_delta_ms)
{
  if (max_delta_ms == 0U || current_ms == target_ms) return current_ms;
  if (current_ms > target_ms) return current_ms - target_ms > max_delta_ms ? current_ms - max_delta_ms : target_ms;
  return target_ms - current_ms > max_delta_ms ? current_ms + max_delta_ms : target_ms;
}

uint32_t motor_sixstep_ramp_step_us(uint32_t current_us)
{
  const uint32_t step = current_us / 8U;
  return step < 50U ? 50U : step;
}

uint32_t motor_rpm_x10_from_bemf_sector_cycles(uint32_t sector_cycles, uint32_t core_clock_hz,
                                               uint8_t pole_pairs, bool sensorless_locked)
{
  if (!sensorless_locked || sector_cycles == 0U || core_clock_hz == 0U || pole_pairs == 0U) return 0U;
  return (uint32_t)(((uint64_t)core_clock_hz * 100U) /
                    ((uint64_t)sector_cycles * pole_pairs));
}

bool motor_control_should_idle(bool motor1_running, bool motor2_running)
{
  return !motor1_running && !motor2_running;
}

void motor_bemf_observer_reset(motor_bemf_observer_t *observer)
{
  if (observer == 0) return;
  observer->initial_sign = 0;
  observer->opposite_count = 0U;
  observer->opposite_peak_count = 0U;
  observer->crossed = false;
}

bool motor_bemf_sample_is_valid(uint16_t samples_from_step, uint16_t blank_samples)
{
  return samples_from_step > blank_samples;
}

bool motor_adc_injected_frame_ready(bool adc1_sequence_complete, bool adc2_sequence_complete)
{
  return adc1_sequence_complete && adc2_sequence_complete;
}

uint16_t motor_timer_elapsed_ticks(uint16_t counter, uint16_t compare, uint16_t period)
{
  const uint32_t length = (uint32_t)period + 1U;
  return (uint16_t)(((uint32_t)counter + length - compare) % length);
}

bool motor_bemf_observer_sample(motor_bemf_observer_t *observer, int32_t voltage_delta,
                                int32_t threshold, uint8_t confirm_samples)
{
  if (observer == 0 || observer->crossed || threshold <= 0 || confirm_samples == 0U) return false;
  const int8_t sign = voltage_delta > threshold ? 1 : voltage_delta < -threshold ? -1 : 0;
  if (observer->initial_sign == 0) {
    if (sign == 0) return false;
    observer->initial_sign = sign;
    return false;
  }
  const int32_t opposite_delta = voltage_delta * observer->initial_sign;
  if (opposite_delta >= -(threshold / 3)) {
    observer->opposite_count = 0U;
    return false;
  }
  if (observer->opposite_count < UINT8_MAX) ++observer->opposite_count;
  if (observer->opposite_count > observer->opposite_peak_count) {
    observer->opposite_peak_count = observer->opposite_count;
  }
  if (observer->opposite_count < confirm_samples) return false;
  observer->crossed = true;
  return true;
}

void motor_bemf_trace_arm(motor_bemf_trace_buffer_t *trace)
{
  if (trace == 0) return;
  trace->count = 0U;
  trace->armed = true;
}

bool motor_bemf_trace_capture(motor_bemf_trace_buffer_t *trace,
                              const motor_bemf_trace_sample_t *sample)
{
  if (trace == 0 || sample == 0 || !trace->armed || trace->count >= MOTOR_BEMF_TRACE_CAPACITY) return false;
  const uint16_t index = trace->count;
  trace->samples[index].cycle = sample->cycle;
  trace->samples[index].phase[0] = sample->phase[0];
  trace->samples[index].phase[1] = sample->phase[1];
  trace->samples[index].phase[2] = sample->phase[2];
  trace->samples[index].delta = sample->delta;
  trace->samples[index].step = sample->step;
  trace->count = index + 1U;
  if (trace->count == MOTOR_BEMF_TRACE_CAPACITY) trace->armed = false;
  return true;
}

float motor_current_from_adc_delta(int32_t delta, float reference_voltage, uint32_t full_scale,
                                   float amplifier_gain, float shunt_ohms)
{
  if (full_scale == 0U || amplifier_gain <= 0.0f || shunt_ohms <= 0.0f) return 0.0f;
  return ((float)delta * reference_voltage / (float)full_scale) / (amplifier_gain * shunt_ohms);
}

float motor_current_from_adc_delta_calibrated(int32_t delta, float reference_voltage, uint32_t full_scale,
                                              float amplifier_gain, float shunt_ohms,
                                              float calibration_correction)
{
  if (calibration_correction <= 0.0f) return 0.0f;
  return motor_current_from_adc_delta(delta, reference_voltage, full_scale, amplifier_gain, shunt_ohms) *
         calibration_correction;
}

float motor_voltage_from_adc(uint32_t sample, float reference_voltage, uint32_t full_scale,
                             float top_resistor_ohms, float bottom_resistor_ohms)
{
  if (full_scale == 0U || reference_voltage <= 0.0f || top_resistor_ohms < 0.0f || bottom_resistor_ohms <= 0.0f) return 0.0f;
  return (float)sample * reference_voltage * (top_resistor_ohms + bottom_resistor_ohms) /
         ((float)full_scale * bottom_resistor_ohms);
}

bool motor_current_over_limit(float current, float limit)
{
  if (limit <= 0.0f) return true;
  return current > limit || current < -limit;
}

bool motor_phase_raw_over_limit(int32_t delta_u, int32_t delta_v, int32_t raw_limit)
{
  if (raw_limit <= 0) return true;
  const int32_t delta_w = -delta_u - delta_v;
  return delta_u > raw_limit || delta_u < -raw_limit ||
         delta_v > raw_limit || delta_v < -raw_limit ||
         delta_w > raw_limit || delta_w < -raw_limit;
}

bool motor_button_pressed_edge(bool pressed, bool *previous_pressed)
{
  if (previous_pressed == 0) return false;
  const bool edge = pressed && !*previous_pressed;
  *previous_pressed = pressed;
  return edge;
}
