#include "motor_current_frame.h"
#include "motor_current_calibration.h"
#include <stddef.h>
#define CURRENT_DIVISOR (UINT64_C(65535) * MOTOR1_CURRENT_GAIN * MOTOR1_CURRENT_SHUNT_MILLIOHMS * MOTOR1_CURRENT_CORRECTION_DENOMINATOR / 1000U)
#define CURRENT_RECIPROCAL ((UINT64_C(1) << 47) / CURRENT_DIVISOR)
#define CURRENT_NUMERATOR_MAX (UINT64_C(65535) * 3600U * MOTOR1_CURRENT_CORRECTION_NUMERATOR + CURRENT_DIVISOR / 2U)
_Static_assert((UINT64_C(65535) * MOTOR1_CURRENT_GAIN * MOTOR1_CURRENT_SHUNT_MILLIOHMS * MOTOR1_CURRENT_CORRECTION_DENOMINATOR) % 1000U == 0U, "标定分母必须可约去1000");
_Static_assert(CURRENT_DIVISOR > 0U && CURRENT_RECIPROCAL > 0U, "标定分母超出倒数范围");
_Static_assert(CURRENT_NUMERATOR_MAX < (UINT64_C(1) << 47), "倒数误差必须小于1");
_Static_assert(CURRENT_NUMERATOR_MAX <= UINT64_MAX / CURRENT_RECIPROCAL, "倒数乘积不得溢出");
static int32_t motor_current_delta_milliamps(int32_t delta, uint32_t vdda_mv)
{
  const uint32_t magnitude = (uint32_t)(delta < 0 ? -delta : delta);
  const uint64_t numerator = (uint64_t)magnitude * vdda_mv * MOTOR1_CURRENT_CORRECTION_NUMERATOR + CURRENT_DIVISOR / 2U;
  /* 向下取整倒数最多低估1，一次余数修正保持原有对称舍入。 */
  uint32_t quotient = (uint32_t)((numerator * CURRENT_RECIPROCAL) >> 47);
  if (numerator - (uint64_t)quotient * CURRENT_DIVISOR >= CURRENT_DIVISOR) ++quotient;
  return delta < 0 ? -(int32_t)quotient : (int32_t)quotient;
}
bool motor_current_frame_to_milliamps(const motor_current_frame_t *frame, uint32_t vdda_mv, motor_current_milliamps_t *current)
{
  if (current == NULL) return false;
  *current = (motor_current_milliamps_t){0};
  if (frame == NULL || !frame->valid || vdda_mv < 2700U || vdda_mv > 3600U ||
      frame->delta_u < -65535 || frame->delta_u > 65535 || frame->delta_v < -65535 || frame->delta_v > 65535 ||
      (int64_t)frame->delta_w != -(int64_t)frame->delta_u - frame->delta_v) return false;
  current->u_ma = motor_current_delta_milliamps(frame->delta_u, vdda_mv);
  current->v_ma = motor_current_delta_milliamps(frame->delta_v, vdda_mv);
  current->w_ma = -current->u_ma - current->v_ma;
  current->valid = true;
  return true;
}
bool motor_current_window_plan(motor_current_window_t *window, uint16_t period, const uint16_t duty[3], uint16_t conversion_ticks, uint16_t margin_ticks)
{
  return motor_current_window_plan_reserved(window, period, duty, conversion_ticks, margin_ticks, 0U);
}
bool motor_current_window_plan_reserved(motor_current_window_t *window, uint16_t period, const uint16_t duty[3], uint16_t conversion_ticks, uint16_t margin_ticks, uint16_t post_sample_ticks)
{
  if (window == NULL) return false;
  *window = (motor_current_window_t){0};
  if (duty == NULL || period == 0U || conversion_ticks == 0U || margin_ticks == 0U) return false;
  uint32_t maximum = 0U;
  for (unsigned i = 0U; i < 3U; ++i) {
    if (duty[i] >= period) return false;
    if (duty[i] > maximum) maximum = duty[i];
  }
  const uint32_t open = maximum + margin_ticks;
  const uint32_t tail = post_sample_ticks > margin_ticks ? post_sample_ticks : margin_ticks;
  if ((uint32_t)conversion_ticks + tail >= period) return false;
  const uint32_t latest = period - tail - conversion_ticks;
  if (open >= latest) return false;
  const uint16_t trigger = (uint16_t)((open + latest) / 2U);
  *window = (motor_current_window_t){period, trigger, (uint16_t)(trigger + conversion_ticks), (uint16_t)(period - tail)};
  return true;
}
bool motor_current_stream_begin(motor_current_stream_t *stream, const motor_current_window_t *window, uint32_t cycle, uint32_t timeout_cycles, uint16_t calibration_target)
{
  if (stream == NULL) return false;
  *stream = (motor_current_stream_t){0};
  if (window == NULL || window->trigger == 0U || window->ready <= window->trigger || window->close <= window->ready ||
      window->close >= window->period || timeout_cycles == 0U || timeout_cycles >= 0x80000000U ||
      calibration_target == 0U || calibration_target > 1024U) return false;
  stream->window = *window;
  stream->last_cycle = cycle;
  stream->timeout_cycles = timeout_cycles;
  stream->calibration_target = calibration_target;
  stream->active = true;
  return true;
}
bool motor_current_stream_timed_out(const motor_current_stream_t *stream, uint32_t cycle)
{
  return stream->active && cycle - stream->last_cycle >= stream->timeout_cycles;
}
bool motor_current_stream_push(motor_current_stream_t *stream, uint32_t period_id, uint32_t cycle, uint16_t counter, uint16_t raw_u, uint16_t raw_v, bool simultaneous_complete)
{
  stream->frame.valid = false;
  const uint32_t advance = period_id - stream->last_period;
  if (!stream->active || !simultaneous_complete || counter < stream->window.ready || counter >= stream->window.close ||
      raw_u == 0U || raw_v == 0U || raw_u == UINT16_MAX || raw_v == UINT16_MAX ||
      motor_current_stream_timed_out(stream, cycle) || (stream->have_period && (advance == 0U || advance >= 0x80000000U))) {
    ++stream->rejected;
    return false;
  }
  stream->have_period = true;
  stream->last_period = period_id;
  stream->last_cycle = cycle;
  ++stream->count;
  stream->frame = (motor_current_frame_t){period_id, cycle, raw_u, raw_v, 0, 0, 0, false};
  if (!stream->calibrated) {
    stream->sum_u += raw_u;
    stream->sum_v += raw_v;
    if (++stream->calibration_count == stream->calibration_target) {
      stream->offset_u = (uint16_t)(stream->sum_u / stream->calibration_count);
      stream->offset_v = (uint16_t)(stream->sum_v / stream->calibration_count);
      stream->calibrated = true;
    }
  } else {
    stream->frame.delta_u = (int32_t)raw_u - stream->offset_u;
    stream->frame.delta_v = (int32_t)raw_v - stream->offset_v;
    stream->frame.delta_w = -stream->frame.delta_u - stream->frame.delta_v;
    stream->frame.valid = true;
  }
  return true;
}
void motor_current_stream_end(motor_current_stream_t *stream)
{
  stream->active = false;
  stream->frame.valid = false;
}
