#ifndef MOTOR_CONTROL_LOGIC_H
#define MOTOR_CONTROL_LOGIC_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  DRV8301_REG_STATUS1 = 0,
  DRV8301_REG_STATUS2 = 1,
  DRV8301_REG_CONTROL1 = 2,
  DRV8301_REG_CONTROL2 = 3
} drv8301_register_t;

typedef enum {
  MOTOR_PHASE_U = 0,
  MOTOR_PHASE_V = 1,
  MOTOR_PHASE_W = 2
} motor_phase_t;

typedef struct {
  motor_phase_t pwm_high;
  motor_phase_t low_on;
  motor_phase_t floating;
} motor_six_step_t;

typedef enum {
  MOTOR_FAULT_NONE = 0,
  MOTOR_FAULT_DRIVER = 1U << 0,
  MOTOR_FAULT_OCTW = 1U << 1,
  MOTOR_FAULT_OVERCURRENT = 1U << 2,
  MOTOR_FAULT_SPI = 1U << 3
} motor_fault_t;

typedef struct {
  uint32_t flags;
} motor_fault_latch_t;

typedef struct {
  int8_t initial_sign;
  uint8_t opposite_count;
  bool crossed;
} motor_bemf_observer_t;

uint16_t drv8301_make_read_frame(uint8_t address);
uint16_t drv8301_make_write_frame(uint8_t address, uint16_t data);
bool drv8301_response_valid(uint8_t address, uint16_t response);
bool drv8301_registers_valid(uint16_t status2, uint16_t control1, uint16_t control2);
const motor_six_step_t *motor_six_step_get(uint8_t index);
uint16_t motor_clamp_duty(uint16_t duty, uint16_t period);
uint32_t motor_ramp_period_us(uint32_t index, uint32_t steps, uint32_t start_us, uint32_t end_us);
uint32_t motor_ramp_toward(uint32_t current, uint32_t target, uint32_t step);
uint16_t motor_openloop_modulation_percent(uint32_t frequency_millihz);
bool motor_openloop_frequency_valid(uint32_t frequency_hz);
uint8_t motor_sensorless_mode(bool sine_active, bool sensorless_active);
uint8_t motor_sine_phase_to_sixstep(uint16_t sine_phase);
uint16_t motor_sine_to_sixstep_modulation_percent(uint16_t sine_modulation_percent);
uint32_t motor_sixstep_interval_ms(uint32_t frequency_millihz);
uint32_t motor_sixstep_interval_us(uint32_t frequency_millihz);
uint16_t motor_sixstep_sample_compare(uint16_t duty);
uint32_t motor_sixstep_ramp_interval_ms(uint32_t current_ms, uint32_t target_ms, uint32_t max_delta_ms);
uint32_t motor_sixstep_ramp_step_us(uint32_t current_us);
bool motor_control_should_idle(bool motor1_running, bool motor2_running);
void motor_bemf_observer_reset(motor_bemf_observer_t *observer);
bool motor_bemf_observer_sample(motor_bemf_observer_t *observer, int32_t voltage_delta,
                                int32_t threshold, uint8_t confirm_samples);
void motor_fault_latch_init(motor_fault_latch_t *latch);
void motor_fault_latch_set(motor_fault_latch_t *latch, motor_fault_t fault);
bool motor_fault_latched(const motor_fault_latch_t *latch);
uint32_t motor_fault_flags(const motor_fault_latch_t *latch);
bool motor_fault_latch_clear(motor_fault_latch_t *latch, bool outputs_disabled, bool fault_inputs_healthy);
float motor_current_from_adc(uint32_t sample, uint32_t offset, float reference_voltage,
                             uint32_t full_scale, float amplifier_gain, float shunt_ohms);
float motor_current_from_adc_delta(int32_t delta, float reference_voltage, uint32_t full_scale,
                                   float amplifier_gain, float shunt_ohms);
float motor_voltage_from_adc(uint32_t sample, float reference_voltage, uint32_t full_scale,
                             float top_resistor_ohms, float bottom_resistor_ohms);
bool motor_current_over_limit(float current, float limit);
bool motor_button_pressed_edge(bool pressed, bool *previous_pressed);

#endif
