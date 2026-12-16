#ifndef MOTOR_COAST_H
#define MOTOR_COAST_H
#include <stdbool.h>
#include <stdint.h>
#define MOTOR_COAST_CAPACITY 512U
#define MOTOR_COAST_LIMIT_MS 120U
enum {
  MOTOR_COAST_EXIT_OUTPUT = 1U, MOTOR_COAST_EXIT_COUNTER = 2U,
  MOTOR_COAST_EXIT_FAULT = 4U, MOTOR_COAST_EXIT_NFAULT = 8U,
  MOTOR_COAST_EXIT_KEY4 = 16U, MOTOR_COAST_EXIT_STOP = 32U,
  MOTOR_COAST_EXIT_EMPTY = 64U, MOTOR_COAST_EXIT_CAPACITY = 128U,
  MOTOR_COAST_EXIT_DEADLINE = 256U
};
typedef struct {
  uint32_t cycle, peer_cycle;
  uint16_t counter, raw[3];
} motor_coast_sample_t;
typedef struct {
  motor_coast_sample_t samples[MOTOR_COAST_CAPACITY];
  uint32_t start_cycle, end_cycle, start_tick, core_hz;
  uint32_t exit_mask, exit_cycle, exit_fault;
  uint32_t pre_off_cycle, pre_read_end_cycle;
  uint16_t pre_status1, pre_status2;
  bool pre_valid, pre_nfault;
  volatile uint16_t count;
  uint8_t divider;
  volatile bool active;
  bool completed, dry;
} motor_coast_buffer_t;
void motor_coast_begin(motor_coast_buffer_t *buffer, uint32_t cycle, uint32_t tick, uint32_t core_hz, bool dry);
bool motor_coast_capture(motor_coast_buffer_t *buffer, uint32_t cycle, uint32_t peer_cycle, uint16_t counter, const uint16_t raw[3]);
bool motor_coast_finished(const motor_coast_buffer_t *buffer, uint32_t cycle);
void motor_coast_end(motor_coast_buffer_t *buffer, uint32_t cycle, bool completed);
#endif
