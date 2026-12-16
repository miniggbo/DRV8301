#include "motor_pwm_plan.h"
#include "motor_foc_memory.h"
#include <math.h>
#include "motor_float_finite.h"
#include <stddef.h>
#if MESC_CONTROL_ADC_DRY
static inline __attribute__((always_inline)) bool motor_pwm_voltage_inner_certificate(float d,float q,float limit)
{
  if(limit<1e-6f || limit>1e6f)return false;
  // 正常数域内，即使计入单精度舍入，证书半径仍小于原双精度4ppm内界。
  const float radius=limit*1.000002f;
  return d*d+q*q<=radius*radius;
}
#endif
static inline __attribute__((always_inline)) bool motor_pwm_voltage_within_limit(const motor_current_pi_output_t *v)
{
#if MESC_CONTROL_ADC_DRY
  if(motor_pwm_voltage_inner_certificate(v->vd,v->vq,v->limit_v))return true;
#endif
  // 原门容差为10ppm；仅正常范围内用4ppm内界证明可接受，其余保留原开方判定。
  if (v->limit_v >= 1e-6f && v->limit_v <= 1e6f) {
    const double radius = (double)v->limit_v * 1.000004;
    if ((double)v->vd * v->vd + (double)v->vq * v->vq <= radius * radius) return true;
  }
  const float magnitude = hypotf(v->vd, v->vq);
  return motor_float_finite(magnitude) && !(magnitude - v->limit_v > v->limit_v * 0.00001f);
}
static bool motor_pwm_bounds(const motor_pwm_config_t *c, uint32_t *maximum)
{
  if (c == NULL || c->period == 0U || c->conversion_ticks == 0U || c->margin_ticks == 0U ||
      c->minimum_on_ticks == 0U || c->post_sample_ticks == 0U) return false;
  const uint32_t tail = c->post_sample_ticks > c->margin_ticks ? c->post_sample_ticks : c->margin_ticks;
  const uint32_t reserve = c->margin_ticks + tail + c->conversion_ticks + 2U;
  if (reserve + c->minimum_on_ticks >= c->period) return false;
  *maximum = c->period - reserve;
  return true;
}
bool motor_pwm_voltage_budget(const motor_pwm_config_t *c, float bus_v, float *limit_v)
{
  if (limit_v == NULL) return false;
  *limit_v = 0;
  uint32_t maximum;
  if (!motor_pwm_bounds(c, &maximum) || !motor_float_finite(bus_v) || bus_v <= 0) return false;
  *limit_v = ((float)(maximum - c->minimum_on_ticks) / c->period / 1.7320508075688772f) * bus_v;
  return motor_float_finite(*limit_v) && *limit_v > 0;
}
bool motor_pwm_plan_shadow(const motor_pwm_config_t *c, const motor_current_pi_output_t *v,
  const motor_foc_angle_t *angle, const motor_current_pi_bus_t *bus, motor_pwm_plan_t *out)
{
  return motor_pwm_plan_shadow_rotation(c, v, angle, bus, NULL, out);
}
bool motor_pwm_plan_shadow_rotation(const motor_pwm_config_t *c, const motor_current_pi_output_t *v,
  const motor_foc_angle_t *angle, const motor_current_pi_bus_t *bus, const motor_foc_rotation_t *rotation, motor_pwm_plan_t *out)
{
  if (out == NULL) return false;
  motor_foc_clear(out, sizeof(*out));
  out->shadow_only = true;
  uint32_t maximum;
  if (!motor_pwm_bounds(c, &maximum) || v == NULL || !v->valid || !v->shadow_only ||
      !motor_float_finite(v->vd) || !motor_float_finite(v->vq) || !motor_float_finite(v->limit_v) || v->limit_v <= 0 ||
      angle == NULL || !angle->valid || !motor_float_finite(angle->radians) || angle->radians < 0 || angle->radians >= 6.283185307179586f ||
      (angle->source != MOTOR_FOC_ANGLE_COMMAND && angle->source != MOTOR_FOC_ANGLE_ESTIMATE) ||
      angle->source != v->angle_source || angle->period_id != v->period_id || angle->cycle != v->cycle ||
      bus == NULL || !bus->valid || !motor_float_finite(bus->volts) || bus->volts <= 0 || v->cycle - bus->cycle >= 0x80000000U) return false;
  if (!motor_pwm_voltage_within_limit(v)) return false;
  AlphaBeta ab;
  ThreePhase phase;
  if (rotation != NULL) {
    if (!rotation->valid || !rotation->angle.valid || rotation->angle.period_id != angle->period_id ||
        rotation->angle.cycle != angle->cycle || rotation->angle.source != angle->source || rotation->angle.radians != angle->radians ||
        !motor_float_finite(rotation->sine) || !motor_float_finite(rotation->cosine) ||
        fabsf(rotation->sine * rotation->sine + rotation->cosine * rotation->cosine - 1.0f) > 0.00001f) return false;
    foc_inv_park_transform_sincos(v->vd, v->vq, rotation->sine, rotation->cosine, &ab);
  } else foc_inv_park_transform(v->vd, v->vq, angle->radians, &ab);
  foc_inv_clarke_transform(ab.alpha, ab.beta, &phase);
  if (!motor_float_finite(phase.a) || !motor_float_finite(phase.b) || !motor_float_finite(phase.c)) return false;
  const float low = fminf(phase.a, fminf(phase.b, phase.c));
  const float high = fmaxf(phase.a, fmaxf(phase.b, phase.c));
  const float span = high - low;
  const float available = ((float)(maximum - c->minimum_on_ticks) / c->period) * bus->volts;
  if (!motor_float_finite(span) || !motor_float_finite(available) || available <= 0) return false;
  const float scale = span > available ? available / span : 1.0f;
  const float center_v = (high + low) * 0.5f;
  const float center_ticks = (maximum + c->minimum_on_ticks) * 0.5f;
  const float values[3] = {phase.a, phase.b, phase.c};
  uint16_t duty[3];
  motor_current_window_t sample;
  for (unsigned i = 0U; i < 3U; ++i) {
    const float ticks = center_ticks + ((values[i] - center_v) / bus->volts) * scale * c->period;
    if (!motor_float_finite(ticks) || ticks < c->minimum_on_ticks - 0.01f || ticks > maximum + 0.01f) return false;
    const uint32_t rounded = (uint32_t)(ticks + 0.5f);
    if (rounded < c->minimum_on_ticks || rounded > maximum) return false;
    duty[i] = (uint16_t)rounded;
  }
  if (!motor_current_window_plan_reserved(&sample, c->period, duty, c->conversion_ticks, c->margin_ticks, c->post_sample_ticks) ||
      (uint32_t)sample.ready + c->post_sample_ticks >= c->period) return false;
  // 所有整数占空比及窗口验证后才提交，失败始终保留入口清零的结果。
  for (unsigned i = 0U; i < 3U; ++i) out->duty[i] = duty[i];
  out->sample = sample;
  out->applied_vd = v->vd * scale;
  out->applied_vq = v->vq * scale;
  out->source_period = v->period_id;
  out->target_period = v->period_id + 1U;
  out->cycle = v->cycle;
  out->limited = scale < 1.0f;
  out->valid = true;
  return true;
}
