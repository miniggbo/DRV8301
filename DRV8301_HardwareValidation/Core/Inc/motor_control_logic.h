#ifndef MOTOR_CONTROL_LOGIC_H
#define MOTOR_CONTROL_LOGIC_H

#include <stdbool.h>
#include <stdint.h>

#if MESC_HOLD_CURRENT_CAL
#if !MESC_BRIDGE_HOLD && !(MESC_BRIDGE_ROTATE && MESC_HOLD_R101)
#error "电流校准仅允许定角或 R101 旋转构建"
#endif
#define DRV8301_CONTROL2_EXPECTED 0x0004U
#elif DRV8301_GAIN_VERIFY_DRY
#if !FOC_INDUCTANCE_DRY
#error "DRV8301 增益试验必须关桥硬锁"
#endif
#define DRV8301_CONTROL2_EXPECTED 0x0004U
#else
/* 保留既有镜像的寄存器值，实桥切换前单独核对电流保护尺度。 */
#define DRV8301_CONTROL2_EXPECTED 0x0100U
#endif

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
  MOTOR_FAULT_SPI = 1U << 3,
  MOTOR_FAULT_ADC = 1U << 4
} motor_fault_t;

typedef struct {
  uint32_t flags;
} motor_fault_latch_t;

typedef struct {
  int8_t initial_sign;
  uint8_t opposite_count;
  uint8_t opposite_peak_count;
  bool crossed;
} motor_bemf_observer_t;

#define MOTOR_BEMF_TRACE_CAPACITY 256U
typedef struct {
  uint32_t cycle;
  uint16_t phase[3];
  int32_t delta;
  uint8_t step;
} motor_bemf_trace_sample_t;
typedef struct {
  uint32_t commutation_cycle;
  uint32_t peer_cycle;
  uint16_t counter;
  bool commutation_valid;
} motor_voltage_trace_timing_t;
typedef struct {
  volatile motor_bemf_trace_sample_t samples[MOTOR_BEMF_TRACE_CAPACITY];
  volatile uint16_t count;
  volatile bool armed;
} motor_bemf_trace_buffer_t;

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
uint8_t motor_sensorless_lock_count_update(uint8_t lock_count, bool crossing_valid,
                                           uint8_t required_crossings);
uint8_t motor_sine_phase_to_sixstep(uint16_t sine_phase);
uint16_t motor_sine_to_sixstep_modulation_percent(uint16_t sine_modulation_percent);
uint32_t motor_sixstep_interval_ms(uint32_t frequency_millihz);
uint32_t motor_sixstep_interval_us(uint32_t frequency_millihz);
uint16_t motor_sixstep_sample_compare(uint16_t duty);
uint32_t motor_sixstep_ramp_interval_ms(uint32_t current_ms, uint32_t target_ms, uint32_t max_delta_ms);
uint32_t motor_sixstep_ramp_step_us(uint32_t current_us);
uint32_t motor_rpm_x10_from_bemf_sector_cycles(uint32_t sector_cycles, uint32_t core_clock_hz,
                                               uint8_t pole_pairs, bool sensorless_locked);
bool motor_control_should_idle(bool motor1_running, bool motor2_running);
void motor_bemf_observer_reset(motor_bemf_observer_t *observer);
bool motor_bemf_sample_is_valid(uint16_t samples_from_step, uint16_t blank_samples);
bool motor_adc_injected_frame_ready(bool adc1_sequence_complete, bool adc2_sequence_complete);
uint16_t motor_timer_elapsed_ticks(uint16_t counter, uint16_t compare, uint16_t period);
bool motor_adc_window_fits(uint32_t trigger_ns, uint32_t sequence_ns, uint32_t uncertainty_ns,
                           uint32_t on_time_ns, uint32_t edge_margin_ns);
bool motor_adc_regular_frame_valid(uint32_t sequence, uint32_t peer_sequence, bool peer_valid,
                                    uint32_t peer_age_cycles, uint16_t timer_counter);
bool motor_adc_regular_frame_valid_at(uint32_t sequence, uint32_t peer_sequence, bool peer_valid,
                                     uint32_t peer_age_cycles, uint16_t timer_counter, uint16_t trigger_compare);
bool motor_adc_regular_peer_window(uint16_t timer_counter, uint16_t trigger_compare);
bool motor_bemf_observer_sample(motor_bemf_observer_t *observer, int32_t voltage_delta,
                                int32_t threshold, uint8_t confirm_samples);
void motor_bemf_trace_arm(motor_bemf_trace_buffer_t *trace);
bool motor_bemf_trace_capture(motor_bemf_trace_buffer_t *trace,
                              const motor_bemf_trace_sample_t *sample);
void motor_fault_latch_init(motor_fault_latch_t *latch);
void motor_fault_latch_set(motor_fault_latch_t *latch, motor_fault_t fault);
bool motor_fault_latched(const motor_fault_latch_t *latch);
uint32_t motor_fault_flags(const motor_fault_latch_t *latch);
bool motor_fault_latch_clear(motor_fault_latch_t *latch, bool outputs_disabled, bool fault_inputs_healthy);
float motor_current_from_adc(uint32_t sample, uint32_t offset, float reference_voltage,
                             uint32_t full_scale, float amplifier_gain, float shunt_ohms);
float motor_current_from_adc_delta(int32_t delta, float reference_voltage, uint32_t full_scale,
                                   float amplifier_gain, float shunt_ohms);
float motor_current_from_adc_delta_calibrated(int32_t delta, float reference_voltage, uint32_t full_scale,
                                              float amplifier_gain, float shunt_ohms,
                                              float calibration_correction);
float motor_voltage_from_adc(uint32_t sample, float reference_voltage, uint32_t full_scale,
                             float top_resistor_ohms, float bottom_resistor_ohms);
bool motor_current_over_limit(float current, float limit);
bool motor_phase_raw_over_limit(int32_t delta_u, int32_t delta_v, int32_t raw_limit);
bool motor_button_pressed_edge(bool pressed, bool *previous_pressed);

#endif
