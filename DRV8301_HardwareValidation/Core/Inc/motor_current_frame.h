#ifndef MOTOR_CURRENT_FRAME_H
#define MOTOR_CURRENT_FRAME_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
  /* close为有效完成截止，可早于物理低侧窗口末端以预留后续计算。 */
  uint16_t period, trigger, ready, close;
} motor_current_window_t;
typedef struct {
  uint32_t period_id, cycle;
  uint16_t raw_u, raw_v;
  int32_t delta_u, delta_v, delta_w;
  bool valid;
} motor_current_frame_t;
typedef struct {
  int32_t u_ma, v_ma, w_ma;
  bool valid;
} motor_current_milliamps_t;
bool motor_current_frame_to_milliamps(const motor_current_frame_t *frame, uint32_t vdda_mv, motor_current_milliamps_t *current);
typedef struct {
  motor_current_window_t window;
  motor_current_frame_t frame;
  uint32_t last_cycle, timeout_cycles, last_period, count, rejected, sum_u, sum_v;
  uint16_t offset_u, offset_v, calibration_count, calibration_target;
  bool active, calibrated, have_period;
} motor_current_stream_t;
bool motor_current_window_plan(motor_current_window_t *window, uint16_t period, const uint16_t duty[3], uint16_t conversion_ticks, uint16_t margin_ticks);
bool motor_current_window_plan_reserved(motor_current_window_t *window, uint16_t period, const uint16_t duty[3], uint16_t conversion_ticks, uint16_t margin_ticks, uint16_t post_sample_ticks);
bool motor_current_stream_begin(motor_current_stream_t *stream, const motor_current_window_t *window, uint32_t cycle, uint32_t timeout_cycles, uint16_t calibration_target);
bool motor_current_stream_push(motor_current_stream_t *stream, uint32_t period_id, uint32_t cycle, uint16_t counter, uint16_t raw_u, uint16_t raw_v, bool simultaneous_complete);
bool motor_current_stream_timed_out(const motor_current_stream_t *stream, uint32_t cycle);
void motor_current_stream_end(motor_current_stream_t *stream);
#endif
