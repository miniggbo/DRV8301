#ifndef MOTOR_FOC_OBSERVATION_H
#define MOTOR_FOC_OBSERVATION_H
#include "motor_current_frame.h"
#include "foc_math.h"
typedef enum {
  MOTOR_FOC_ANGLE_UNAVAILABLE = 0,
  MOTOR_FOC_ANGLE_COMMAND = 1,
  MOTOR_FOC_ANGLE_ESTIMATE = 2
} motor_foc_angle_source_t;
typedef struct {
  uint32_t period_id, cycle;
  float radians;
  motor_foc_angle_source_t source;
  bool valid;
} motor_foc_angle_t;
/* 仅由本帧观测产生并在本次影子链内复用，不作转子估计或跨周期角度预测。 */
typedef struct {
  motor_foc_angle_t angle;
  float sine, cosine;
  bool valid;
} motor_foc_rotation_t;
typedef struct {
  uint32_t period_id, cycle;
  float phase_a, phase_b, phase_c, alpha, beta, d, q;
  motor_foc_angle_source_t angle_source;
  bool current_valid, dq_valid;
} motor_foc_observation_t;
/* 电流单位A，电角度为同帧0..2π弧度；指令角不等于转子估计角。 */
bool motor_foc_observe(const motor_current_frame_t *frame, uint32_t vdda_mv, const motor_foc_angle_t *angle, motor_foc_observation_t *out);
bool motor_foc_observe_rotation(const motor_current_frame_t *frame, uint32_t vdda_mv, const motor_foc_angle_t *angle,
  motor_foc_observation_t *out, motor_foc_rotation_t *rotation);
/* 仅复用本次已校验的电流观测，重新计算同帧Park；不授予采样或角度资格。 */
bool motor_foc_observation_reframe(const motor_foc_observation_t *current,const motor_foc_angle_t *angle,
  motor_foc_observation_t *out,motor_foc_rotation_t *rotation);
#endif
