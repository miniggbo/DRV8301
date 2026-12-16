#include "motor_coast.h"
void motor_coast_begin(motor_coast_buffer_t *buffer, uint32_t cycle, uint32_t tick, uint32_t core_hz, bool dry)
{
  buffer->active = false;
  buffer->count = buffer->divider = 0U;
  buffer->start_cycle = cycle;
  buffer->end_cycle = 0U;
  buffer->exit_mask = buffer->exit_cycle = buffer->exit_fault = 0U;
  buffer->pre_off_cycle = buffer->pre_read_end_cycle = 0U;
  buffer->pre_status1 = buffer->pre_status2 = UINT16_MAX;
  buffer->pre_valid = buffer->pre_nfault = false;
  buffer->start_tick = tick;
  buffer->core_hz = core_hz;
  buffer->completed = false;
  buffer->dry = dry;
  buffer->active = core_hz >= 2000U;
}
__attribute__((optimize("O2"))) bool motor_coast_capture(motor_coast_buffer_t *buffer, uint32_t cycle, uint32_t peer_cycle, uint16_t counter, const uint16_t raw[3])
{
  if (!buffer->active || buffer->count >= MOTOR_COAST_CAPACITY ||
      cycle - buffer->start_cycle < buffer->core_hz / 2000U ||
      cycle - buffer->start_cycle >= (buffer->core_hz / 1000U) * MOTOR_COAST_LIMIT_MS) return false;
  if (++buffer->divider < 4U) return false;
  buffer->divider = 0U;
  const uint16_t index = buffer->count;
  buffer->samples[index] = (motor_coast_sample_t){cycle, peer_cycle, counter, {raw[0], raw[1], raw[2]}};
  buffer->count = index + 1U;
  return true;
}
bool motor_coast_finished(const motor_coast_buffer_t *buffer, uint32_t cycle)
{
  return buffer->active && (buffer->count >= MOTOR_COAST_CAPACITY ||
    cycle - buffer->start_cycle >= (buffer->core_hz / 1000U) * MOTOR_COAST_LIMIT_MS);
}
void motor_coast_end(motor_coast_buffer_t *buffer, uint32_t cycle, bool completed)
{
  buffer->active = false;
  buffer->end_cycle = cycle;
  buffer->completed = completed;
}
