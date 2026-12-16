#include "motor_foc_shadow.h"
#include "motor_foc_memory.h"
#include <math.h>
#include <stddef.h>
bool motor_foc_shadow_init(motor_foc_shadow_t *state, const motor_foc_shadow_config_t *config)
{
  if (state == NULL) return false;
  const motor_foc_shadow_config_t snapshot = config != NULL ? *config : (motor_foc_shadow_config_t){0};
  *state = (motor_foc_shadow_t){0};
  float budget;
  if (config == NULL || snapshot.frame_max_age_cycles == 0U || snapshot.frame_max_age_cycles >= 0x80000000U ||
      !motor_current_pi_init(&state->pi, &snapshot.pi) || !motor_pwm_voltage_budget(&snapshot.pwm, snapshot.pi.bus_min_v, &budget)) {
    state->fault = MOTOR_FOC_SHADOW_CONFIG;
    return false;
  }
  state->config = snapshot;
  state->initialized = true;
  return true;
}
void motor_foc_shadow_reset(motor_foc_shadow_t *state)
{
  if (state == NULL) return;
  if (!state->initialized) {
    motor_current_pi_reset(&state->pi);
    state->fault = MOTOR_FOC_SHADOW_CONFIG;
    return;
  }
  const motor_foc_shadow_config_t config = state->config;
  motor_foc_shadow_init(state, &config);
}
static bool motor_foc_shadow_fail(motor_foc_shadow_t *state, motor_foc_shadow_fault_t fault)
{
  if (state != NULL) {
    state->pi.integral_d = state->pi.integral_q = 0;
    state->pi.have_frame = false;
    if (state->fault == MOTOR_FOC_SHADOW_OK) state->fault = fault;
  }
  return false;
}
static inline __attribute__((always_inline)) void motor_foc_shadow_mark(motor_foc_shadow_clock_t clock, motor_foc_shadow_profile_t *profile)
{
  if (clock != NULL && profile != NULL && profile->count < 6U) profile->cycle[profile->count++] = clock();
}
static bool motor_foc_shadow_compute(motor_foc_shadow_t *state, const motor_current_frame_t *frame, uint32_t vdda_mv,
  const motor_foc_angle_t *angle, const motor_current_pi_bus_t *bus, float reference_d, float reference_q,
  uint32_t now_cycle, motor_pwm_plan_t *out, motor_foc_shadow_output_t *diagnostic,
  motor_foc_shadow_clock_t clock, motor_foc_shadow_profile_t *profile, bool prepared)
{
  if (profile != NULL) *profile = (motor_foc_shadow_profile_t){0};
  motor_foc_shadow_mark(clock, profile);
  if (out == NULL) return motor_foc_shadow_fail(state, MOTOR_FOC_SHADOW_FRAME);
  if (state == NULL) return false;
  if (!state->initialized) return motor_foc_shadow_fail(state, MOTOR_FOC_SHADOW_CONFIG);
  if (state->fault != MOTOR_FOC_SHADOW_OK) return false;
  if (frame == NULL || !frame->valid || now_cycle - frame->cycle > state->config.frame_max_age_cycles)
    return motor_foc_shadow_fail(state, MOTOR_FOC_SHADOW_FRAME);
  motor_foc_shadow_mark(clock, profile);
  motor_foc_observation_t observation;
  motor_current_pi_output_t voltage;
  motor_foc_rotation_t rotation;
  if (!motor_foc_observe_rotation(frame, vdda_mv, angle, &observation, &rotation)) return motor_foc_shadow_fail(state, MOTOR_FOC_SHADOW_FRAME);
  if (!observation.dq_valid) return motor_foc_shadow_fail(state, MOTOR_FOC_SHADOW_ANGLE);
  motor_foc_shadow_mark(clock, profile);
  if (bus == NULL || !bus->valid || !isfinite(bus->volts) || bus->volts < state->config.pi.bus_min_v ||
      bus->volts > state->config.pi.bus_max_v || frame->cycle - bus->cycle > state->config.pi.bus_max_age_cycles)
    return motor_foc_shadow_fail(state, MOTOR_FOC_SHADOW_BUS);
  float budget;
  if (!motor_pwm_voltage_budget(&state->config.pwm, bus->volts, &budget)) return motor_foc_shadow_fail(state, MOTOR_FOC_SHADOW_CONFIG);
  // 将采样窗口电压预算前移至PI，额外留微小数值裕量。
  const float voltage_cap = fminf(state->config.pi.voltage_limit_v, budget * 0.99999f);
  motor_foc_shadow_mark(clock, profile);
  const bool pi_valid = prepared ?
    motor_current_pi_shadow_step_prepared(&state->pi, &observation, reference_d, reference_q, bus, voltage_cap, &voltage) :
    motor_current_pi_shadow_step_limited(&state->pi, &observation, reference_d, reference_q, bus, voltage_cap, &voltage);
  if (!pi_valid)
    return motor_foc_shadow_fail(state, MOTOR_FOC_SHADOW_PI);
  motor_foc_shadow_mark(clock, profile);
  if (!motor_pwm_plan_shadow_rotation(&state->config.pwm, &voltage, angle, bus, &rotation, out) || out->limited)
    return motor_foc_shadow_fail(state, MOTOR_FOC_SHADOW_PWM);
  if (diagnostic != NULL) {
    diagnostic->observation = observation;
    diagnostic->pi = voltage;
    diagnostic->valid = true;
  }
  motor_foc_shadow_mark(clock, profile);
  return true;
}
bool motor_foc_shadow_step_profiled(motor_foc_shadow_t *state, const motor_current_frame_t *frame, uint32_t vdda_mv,
  const motor_foc_angle_t *angle, const motor_current_pi_bus_t *bus, float reference_d, float reference_q,
  uint32_t now_cycle, motor_foc_shadow_output_t *out, motor_foc_shadow_clock_t clock, motor_foc_shadow_profile_t *profile)
{
  if (out != NULL) { motor_foc_clear(out, sizeof(*out)); out->shadow_only = true; }
  const bool valid = motor_foc_shadow_compute(state, frame, vdda_mv, angle, bus, reference_d, reference_q,
    now_cycle, out != NULL ? &out->pwm : NULL, out, clock, profile, false);
  if (!valid && out != NULL) { motor_foc_clear(out, sizeof(*out)); out->shadow_only = true; }
  return valid;
}
bool motor_foc_shadow_step_realtime(motor_foc_shadow_t *state, const motor_current_frame_t *frame, uint32_t vdda_mv,
  const motor_foc_angle_t *angle, const motor_current_pi_bus_t *bus, float reference_d, float reference_q,
  uint32_t now_cycle, motor_pwm_plan_t *out)
{
  const bool valid = motor_foc_shadow_compute(state, frame, vdda_mv, angle, bus, reference_d, reference_q,
    now_cycle, out, NULL, NULL, NULL, false);
  if (!valid && out != NULL) { motor_foc_clear(out, sizeof(*out)); out->shadow_only = true; }
  return valid;
}
bool motor_foc_shadow_step(motor_foc_shadow_t *state, const motor_current_frame_t *frame, uint32_t vdda_mv,
  const motor_foc_angle_t *angle, const motor_current_pi_bus_t *bus, float reference_d, float reference_q,
  uint32_t now_cycle, motor_foc_shadow_output_t *out)
{
  return motor_foc_shadow_step_profiled(state, frame, vdda_mv, angle, bus, reference_d, reference_q, now_cycle, out, NULL, NULL);
}
bool motor_foc_shadow_step_prepared(motor_foc_shadow_t *state, const motor_current_frame_t *frame, uint32_t vdda_mv,
  const motor_foc_angle_t *angle, const motor_current_pi_bus_t *bus, float reference_d, float reference_q,
  uint32_t now_cycle, motor_foc_shadow_output_t *out)
{
  if (out != NULL) { motor_foc_clear(out, sizeof(*out)); out->shadow_only = true; }
  const bool valid = motor_foc_shadow_compute(state, frame, vdda_mv, angle, bus, reference_d, reference_q,
    now_cycle, out != NULL ? &out->pwm : NULL, out, NULL, NULL, true);
  if (!valid && out != NULL) { motor_foc_clear(out, sizeof(*out)); out->shadow_only = true; }
  return valid;
}
