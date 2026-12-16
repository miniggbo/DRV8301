#include "motor_current_pi.h"
#include "motor_foc_memory.h"
#include <math.h>
#include "motor_float_finite.h"
#include <float.h>
#include <stddef.h>
#include <string.h>
#ifdef MOTOR_CURRENT_PI_IEEE_HYPOT
// 固定STM32工具链已有的IEEE内核；仅在幅值保证有限时绕过外层errno处理。
extern float __ieee754_hypotf(float d, float q);
#endif
static inline __attribute__((always_inline)) float motor_current_pi_config_dt(const motor_current_pi_config_t *c)
{
  if (c == NULL || !motor_float_finite(c->kp_d) || !motor_float_finite(c->kp_q) || !motor_float_finite(c->ki_d) || !motor_float_finite(c->ki_q) ||
      c->kp_d < 0 || c->kp_q < 0 || c->ki_d < 0 || c->ki_q < 0 ||
      !motor_float_finite(c->current_limit_a) || c->current_limit_a <= 0 || !motor_float_finite(c->voltage_limit_v) || c->voltage_limit_v <= 0 ||
      !motor_float_finite(c->bus_min_v) || !motor_float_finite(c->bus_max_v) || c->bus_min_v <= 0 || c->bus_min_v >= c->bus_max_v ||
      c->core_hz == 0U || c->period_cycles == 0U || c->jitter_cycles >= c->period_cycles ||
      (uint64_t)c->period_cycles + c->jitter_cycles >= 0x80000000ULL || c->bus_max_age_cycles >= 0x80000000U) return 0;
  const float dt = (float)c->period_cycles / c->core_hz;
  return dt >= 0.000001f && dt <= 0.01f ? dt : 0;
}
static inline bool motor_current_pi_config_equal(const motor_current_pi_config_t *current,
  const motor_current_pi_config_t *snapshot)
{
  _Static_assert(sizeof(*current) % (4U * sizeof(motor_foc_alias_word_t)) == 0U, "配置布局须支持完整四字比较");
  _Static_assert(_Alignof(motor_current_pi_config_t) >= _Alignof(motor_foc_alias_word_t), "配置须按字对齐");
  const motor_foc_alias_word_t *a = (const void *)current, *b = (const void *)snapshot;
  uint32_t different = 0U;
  // 比较全部对象字节，不跳过参数或依赖浮点相等，保留符号零与NaN位差异。
  for (size_t i = 0U; i < sizeof(*current) / sizeof(*a); i += 4U) {
    different |= (a[i] ^ b[i]) | (a[i + 1U] ^ b[i + 1U]) |
      (a[i + 2U] ^ b[i + 2U]) | (a[i + 3U] ^ b[i + 3U]);
  }
  return different == 0U;
}
void motor_current_pi_reset(motor_current_pi_t *pi)
{
  if (pi == NULL) return;
  pi->integral_d = pi->integral_q = 0;
  pi->last_period = pi->last_cycle = 0U;
  pi->last_source = MOTOR_FOC_ANGLE_UNAVAILABLE;
  pi->have_frame = false;
  pi->fault = pi->initialized ? MOTOR_CURRENT_PI_OK : MOTOR_CURRENT_PI_CONFIG;
}
bool motor_current_pi_init(motor_current_pi_t *pi, const motor_current_pi_config_t *config)
{
  if (pi == NULL) return false;
  const motor_current_pi_config_t snapshot = config != NULL ? *config : (motor_current_pi_config_t){0};
  *pi = (motor_current_pi_t){0};
  const float dt = config != NULL ? motor_current_pi_config_dt(&snapshot) : 0;
  if (dt == 0) { pi->fault = MOTOR_CURRENT_PI_CONFIG; return false; }
  pi->config = snapshot;
  memcpy(&pi->prepared_config, &pi->config, sizeof(pi->config));
  pi->nominal_dt = dt;
  pi->initialized = true;
  return true;
}
static bool motor_current_pi_fail(motor_current_pi_t *pi, motor_current_pi_fault_t fault)
{
  if (pi != NULL) {
    pi->integral_d = pi->integral_q = 0;
    pi->have_frame = false;
    if (pi->fault == MOTOR_CURRENT_PI_OK) pi->fault = fault;
  }
  return false;
}
static inline __attribute__((always_inline)) float motor_current_pi_clamp(float value, float limit)
{
  return fminf(limit, fmaxf(-limit, value));
}
static __attribute__((noinline,noclone)) bool motor_current_pi_step(motor_current_pi_t *pi,const motor_foc_observation_t *s,
  float reference_d,float reference_q,const motor_current_pi_bus_t *bus,float voltage_cap_v,
  motor_current_pi_output_t *out,bool prepared,bool transfer);
bool motor_current_pi_shadow_handover(motor_current_pi_t *pi,const motor_foc_observation_t *observation,
  float reference_d,float reference_q,const motor_current_pi_bus_t *bus,float voltage_cap_v,
  const motor_foc_handover_output_t *event,motor_current_pi_output_t *out)
{
  if (!pi || !out || !pi->initialized || pi->fault!=MOTOR_CURRENT_PI_OK || !pi->have_frame ||
      pi->last_source!=MOTOR_FOC_ANGLE_COMMAND || !observation || !event || !event->valid ||
      !event->shadow_only || event->hardware_qualified || event->stop_requested || !event->source_changed ||
      event->stage!=MOTOR_FOC_HANDOVER_ESTIMATE || !event->angle.valid ||
      event->angle.source!=MOTOR_FOC_ANGLE_ESTIMATE || observation->angle_source!=MOTOR_FOC_ANGLE_ESTIMATE ||
      event->angle.period_id!=observation->period_id || event->angle.cycle!=observation->cycle ||
      !motor_float_finite(event->angle.radians) || event->angle.radians<0 || event->angle.radians>=6.28318530717958647692f){
    if(out)*out=(motor_current_pi_output_t){.shadow_only=true};
    return motor_current_pi_fail(pi,MOTOR_CURRENT_PI_ANGLE_SOURCE);
  }
  // 所有计算通过后才写入积分和来源，失败出口与原事务副本保持一致。
  return motor_current_pi_step(pi,observation,reference_d,reference_q,bus,voltage_cap_v,out,true,true);
}
static inline __attribute__((always_inline)) float motor_current_pi_limit_magnitude(float d, float q, float limit)
{
  // 仅用于限幅判定：确定在圆内时返回0；极小限值及其余区域保留真实幅值。
  if (limit >= 2.0f * FLT_MIN) {
    const float inner = limit * 0.5f;
    if (fabsf(d) <= inner && fabsf(q) <= inner) return 0;
    if (fabsf(d) < limit && fabsf(q) < limit) {
      // 常用限值保留1%内圆裕量，平方不溢出；极值仍用原double判定。
      if (limit >= 1e-6f && limit <= 1e6f) {
        const float radius = limit * 0.99f;
        if (d * d + q * q < radius * radius) return 0;
      } else {
        const double radius = (double)limit * 0.99;
        if ((double)d * d + (double)q * q < radius * radius) return 0;
      }
    }
  }
#ifdef MOTOR_CURRENT_PI_IEEE_HYPOT
  if (fabsf(d) <= FLT_MAX * 0.5f && fabsf(q) <= FLT_MAX * 0.5f) return __ieee754_hypotf(d, q);
#endif
  return hypotf(d, q);
}
bool motor_current_pi_shadow_step(motor_current_pi_t *pi, const motor_foc_observation_t *s,
  float reference_d, float reference_q, const motor_current_pi_bus_t *bus, motor_current_pi_output_t *out)
{
  return motor_current_pi_shadow_step_limited(pi, s, reference_d, reference_q, bus,
    pi != NULL ? pi->config.voltage_limit_v : 0, out);
}
bool motor_current_pi_shadow_step_limited(motor_current_pi_t *pi, const motor_foc_observation_t *s,
  float reference_d, float reference_q, const motor_current_pi_bus_t *bus, float voltage_cap_v, motor_current_pi_output_t *out)
{
  return motor_current_pi_step(pi, s, reference_d, reference_q, bus, voltage_cap_v, out, false, false);
}
bool motor_current_pi_shadow_step_prepared(motor_current_pi_t *pi, const motor_foc_observation_t *s,
  float reference_d, float reference_q, const motor_current_pi_bus_t *bus, float voltage_cap_v, motor_current_pi_output_t *out)
{
  return motor_current_pi_step(pi, s, reference_d, reference_q, bus, voltage_cap_v, out, true, false);
}
static __attribute__((noinline,noclone)) bool motor_current_pi_step(motor_current_pi_t *pi, const motor_foc_observation_t *s,
  float reference_d, float reference_q, const motor_current_pi_bus_t *bus, float voltage_cap_v,
  motor_current_pi_output_t *out, bool prepared,bool transfer)
{
  if (out == NULL) return motor_current_pi_fail(pi, MOTOR_CURRENT_PI_INPUT);
  *out=(motor_current_pi_output_t){.shadow_only=true};
  if (pi == NULL) return false;
  if (!pi->initialized) return motor_current_pi_fail(pi, MOTOR_CURRENT_PI_CONFIG);
  float validated_dt;
  if (prepared) {
    if (!motor_current_pi_config_equal(&pi->config, &pi->prepared_config) ||
        !motor_float_finite(pi->nominal_dt) || pi->nominal_dt < 0.000001f || pi->nominal_dt > 0.01f)
      return motor_current_pi_fail(pi, MOTOR_CURRENT_PI_CONFIG);
    validated_dt = pi->nominal_dt;
  } else {
    validated_dt = motor_current_pi_config_dt(&pi->config);
    if (validated_dt == 0) return motor_current_pi_fail(pi, MOTOR_CURRENT_PI_CONFIG);
  }
  if (pi->fault != MOTOR_CURRENT_PI_OK) return false;
  if (!motor_float_finite(voltage_cap_v) || voltage_cap_v <= 0) return motor_current_pi_fail(pi, MOTOR_CURRENT_PI_INPUT);
  if (!motor_float_finite(pi->integral_d) || !motor_float_finite(pi->integral_q)) return motor_current_pi_fail(pi, MOTOR_CURRENT_PI_NUMERIC);
  const motor_current_pi_config_t *c = &pi->config;
  if (s == NULL || !s->current_valid || !s->dq_valid || !motor_float_finite(s->d) || !motor_float_finite(s->q) ||
      !motor_float_finite(reference_d) || !motor_float_finite(reference_q) ||
      (s->angle_source != MOTOR_FOC_ANGLE_COMMAND && s->angle_source != MOTOR_FOC_ANGLE_ESTIMATE) ||
      motor_current_pi_limit_magnitude(reference_d, reference_q, c->current_limit_a) > c->current_limit_a ||
      motor_current_pi_limit_magnitude(s->d, s->q, c->current_limit_a) > c->current_limit_a)
    return motor_current_pi_fail(pi, MOTOR_CURRENT_PI_INPUT);
  if (bus == NULL || !bus->valid || !motor_float_finite(bus->volts) || bus->volts < c->bus_min_v || bus->volts > c->bus_max_v ||
      s->cycle - bus->cycle > c->bus_max_age_cycles) return motor_current_pi_fail(pi, MOTOR_CURRENT_PI_BUS);
  uint32_t elapsed = c->period_cycles;
  if (pi->have_frame) {
    elapsed = s->cycle - pi->last_cycle;
    if (s->period_id - pi->last_period != 1U || elapsed < c->period_cycles - c->jitter_cycles ||
        elapsed > c->period_cycles + c->jitter_cycles) return motor_current_pi_fail(pi, MOTOR_CURRENT_PI_SEQUENCE);
    if (s->angle_source != pi->last_source && !(transfer && pi->last_source==MOTOR_FOC_ANGLE_COMMAND &&
        s->angle_source==MOTOR_FOC_ANGLE_ESTIMATE)) return motor_current_pi_fail(pi, MOTOR_CURRENT_PI_ANGLE_SOURCE);
  }
  const float dt = elapsed == c->period_cycles ? validated_dt : (float)elapsed / c->core_hz;
  const float limit = fminf(voltage_cap_v, fminf(c->voltage_limit_v, bus->volts * (0.9f / 1.7320508075688772f)));
  const float error_d = reference_d - s->d, error_q = reference_q - s->q;
  const float pd = c->kp_d * error_d, pq = c->kp_q * error_q;
  const float old_d = motor_current_pi_clamp(pi->integral_d, limit), old_q = motor_current_pi_clamp(pi->integral_q, limit);
  const float candidate_d = old_d + c->ki_d * error_d * dt, candidate_q = old_q + c->ki_q * error_q * dt;
  const float raw_d = pd + candidate_d, raw_q = pq + candidate_q;
  if (!motor_float_finite(error_d) || !motor_float_finite(error_q) || !motor_float_finite(pd) || !motor_float_finite(pq) ||
      !motor_float_finite(candidate_d) || !motor_float_finite(candidate_q)) return motor_current_pi_fail(pi, MOTOR_CURRENT_PI_NUMERIC);
  bool certified = false;
#ifdef MOTOR_CURRENT_PI_SATURATION_CERTIFICATE
  // 有界同向；单轴超限1%或L1下界证明原幅值超限、向外量有限且严格为正。
  certified = limit >= 1e-6f && limit <= 1e6f &&
    signbit(error_d) == signbit(raw_d) && signbit(error_q) == signbit(raw_q) &&
    // error已有限，raw来自有限数相加（至多溢出Inf，不可能NaN），可合并上界。
    fmaxf(fmaxf(fabsf(error_d), fabsf(error_q)), fmaxf(fabsf(raw_d), fabsf(raw_q))) <= 1e6f &&
    ((fabsf(raw_d) >= 1.01f * limit && fabsf(error_d) >= 1e-6f) ||
     (fabsf(raw_q) >= 1.01f * limit && fabsf(error_q) >= 1e-6f) ||
     (fabsf(raw_d) + fabsf(raw_q) >= 1.5f * limit &&
      ((fabsf(raw_d) >= 0.75f * limit && fabsf(error_d) >= 1e-6f) ||
       (fabsf(raw_q) >= 0.75f * limit && fabsf(error_q) >= 1e-6f))));
#endif
  float magnitude = 0, raw_scale = 1.0f;
  bool saturated = certified, freeze = certified;
  if (!certified) {
    magnitude = motor_current_pi_limit_magnitude(raw_d, raw_q, limit);
    if (!motor_float_finite(magnitude)) return motor_current_pi_fail(pi, MOTOR_CURRENT_PI_NUMERIC);
    saturated = magnitude > limit;
    raw_scale = saturated ? limit / magnitude : 1.0f;
    const float outward = error_d * (raw_d - raw_d * raw_scale) + error_q * (raw_q - raw_q * raw_scale);
    if (!motor_float_finite(outward)) return motor_current_pi_fail(pi, MOTOR_CURRENT_PI_NUMERIC);
    freeze = saturated && outward > 0;
  }
  // 饱和时只阻止继续向外积分，反向误差仍能消退既有积分。
  const float integral_d = freeze ? old_d : motor_current_pi_clamp(candidate_d, limit);
  const float integral_q = freeze ? old_q : motor_current_pi_clamp(candidate_q, limit);
  const float vd = pd + integral_d, vq = pq + integral_q;
  // 仅在两轴逐值相同时复用幅值和缩放；矢量变化或证书跳过首算时仍重算。
  const bool reuse_raw = !certified && vd == raw_d && vq == raw_q;
  const float final_magnitude = reuse_raw ? magnitude : motor_current_pi_limit_magnitude(vd, vq, limit);
  if (!motor_float_finite(final_magnitude)) return motor_current_pi_fail(pi, MOTOR_CURRENT_PI_NUMERIC);
  const float final_scale = reuse_raw ? raw_scale : (final_magnitude > limit ? limit / final_magnitude : 1.0f);
  pi->integral_d = integral_d;
  pi->integral_q = integral_q;
  pi->last_period = s->period_id;
  pi->last_cycle = s->cycle;
  pi->last_source = s->angle_source;
  pi->have_frame = true;
  *out = (motor_current_pi_output_t){.vd = vd * final_scale, .vq = vq * final_scale, .limit_v = limit,
    .period_id = s->period_id, .cycle = s->cycle, .angle_source = s->angle_source,
    .saturated = saturated || final_magnitude > limit, .valid = true, .shadow_only = true};
  return true;
}
