#include "motor_foc_observation.h"
#include "motor_foc_memory.h"
#include <math.h>
#include "motor_float_finite.h"
#include <stddef.h>
extern void sincosf(float radians, float *sine, float *cosine);
bool motor_foc_observation_reframe(const motor_foc_observation_t *current,const motor_foc_angle_t *angle,
  motor_foc_observation_t *out,motor_foc_rotation_t *rotation)
{
  if(!out || !current || !current->current_valid || !motor_float_finite(current->phase_a) || !motor_float_finite(current->phase_b) ||
     !motor_float_finite(current->phase_c) || !motor_float_finite(current->alpha) || !motor_float_finite(current->beta)){
    if(out)motor_foc_clear(out,sizeof(*out));
    if(rotation)motor_foc_clear(rotation,sizeof(*rotation));
    return false;
  }
  const motor_foc_observation_t copy=*current;
  *out=copy;out->d=out->q=0;out->dq_valid=false;out->angle_source=MOTOR_FOC_ANGLE_UNAVAILABLE;
  if(!angle || !angle->valid || !motor_float_finite(angle->radians) || angle->radians<0 || angle->radians>=6.283185307179586f ||
     angle->period_id!=copy.period_id || angle->cycle!=copy.cycle ||
     (angle->source!=MOTOR_FOC_ANGLE_COMMAND && angle->source!=MOTOR_FOC_ANGLE_ESTIMATE)){
    if(rotation)motor_foc_clear(rotation,sizeof(*rotation));
    return true;
  }
  float sine,cosine;sincosf(angle->radians,&sine,&cosine);
  DQ dq;foc_park_transform_sincos(copy.alpha,copy.beta,sine,cosine,&dq);
  out->d=dq.d;out->q=dq.q;out->dq_valid=true;out->angle_source=angle->source;
  if(rotation)*rotation=(motor_foc_rotation_t){.angle=*angle,.sine=sine,.cosine=cosine,.valid=true};
  return true;
}
bool motor_foc_observe(const motor_current_frame_t *frame, uint32_t vdda_mv, const motor_foc_angle_t *angle, motor_foc_observation_t *out)
{
  return motor_foc_observe_rotation(frame, vdda_mv, angle, out, NULL);
}
bool motor_foc_observe_rotation(const motor_current_frame_t *frame, uint32_t vdda_mv, const motor_foc_angle_t *angle,
  motor_foc_observation_t *out, motor_foc_rotation_t *rotation)
{
  if (rotation != NULL) motor_foc_clear(rotation, sizeof(*rotation));
  if (out == NULL) return false;
  motor_foc_clear(out, sizeof(*out));
  motor_current_milliamps_t current;
  if (!motor_current_frame_to_milliamps(frame, vdda_mv, &current)) return false;
  out->period_id = frame->period_id;
  out->cycle = frame->cycle;
  out->phase_a = current.u_ma / 1000.0f;
  out->phase_b = current.v_ma / 1000.0f;
  out->phase_c = current.w_ma / 1000.0f;
  AlphaBeta ab;
  foc_clarke_transform(out->phase_a, out->phase_b, out->phase_c, &ab);
  out->alpha = ab.alpha;
  out->beta = ab.beta;
  out->current_valid = true;
  if (angle == NULL || !angle->valid || !motor_float_finite(angle->radians) || angle->radians < 0.0f ||
      angle->radians >= 6.28318530717958647692f || angle->period_id != frame->period_id || angle->cycle != frame->cycle ||
      (angle->source != MOTOR_FOC_ANGLE_COMMAND && angle->source != MOTOR_FOC_ANGLE_ESTIMATE)) return true;
  DQ dq;
  float sine, cosine;
  sincosf(angle->radians, &sine, &cosine);
  foc_park_transform_sincos(ab.alpha, ab.beta, sine, cosine, &dq);
  out->d = dq.d;
  out->q = dq.q;
  out->dq_valid = true;
  out->angle_source = angle->source;
  if (rotation != NULL) *rotation = (motor_foc_rotation_t){.angle = *angle, .sine = sine, .cosine = cosine, .valid = true};
  return true;
}
