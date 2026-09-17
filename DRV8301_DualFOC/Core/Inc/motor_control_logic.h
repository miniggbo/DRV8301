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

uint16_t drv8301_make_read_frame(uint8_t address);
uint16_t drv8301_make_write_frame(uint8_t address, uint16_t data);
bool drv8301_response_valid(uint8_t address, uint16_t response);
const motor_six_step_t *motor_six_step_get(uint8_t index);
uint16_t motor_clamp_duty(uint16_t duty, uint16_t period);
uint32_t motor_ramp_period_us(uint32_t index, uint32_t steps, uint32_t start_us, uint32_t end_us);
void motor_fault_latch_init(motor_fault_latch_t *latch);
void motor_fault_latch_set(motor_fault_latch_t *latch, motor_fault_t fault);
bool motor_fault_latched(const motor_fault_latch_t *latch);
uint32_t motor_fault_flags(const motor_fault_latch_t *latch);
bool motor_fault_latch_clear(motor_fault_latch_t *latch, bool outputs_disabled, bool fault_inputs_healthy);
float motor_current_from_adc(uint32_t sample, uint32_t offset, float reference_voltage,
                             uint32_t full_scale, float amplifier_gain, float shunt_ohms);
bool motor_current_over_limit(float current, float limit);
bool motor_button_pressed_edge(bool pressed, bool *previous_pressed);

#endif
