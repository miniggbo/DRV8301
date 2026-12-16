#include "foc_current.h"
#include <adc.h>
#include <tim.h>
#include <drv8301.h>
#include <usart.h>
#include <stdio.h>
#include "motor_current_calibration.h"
#include "motor_foc_shadow.h"
#include "motor_foc_memory.h"
#include "motor_timing.h"
#include "foc_epoch.h"
#include "foc_bus.h"
#include "motor_timer_bounds.h"
#include <string.h>
#include <math.h>
extern void sincosf(float radians, float *sine, float *cosine);
extern volatile uint32_t adc3_vdda_mv;
#define FOC_CURRENT_CAPACITY 256U
#define FOC_CURRENT_POLL_CAPACITY 64U
#define FOC_CURRENT_PERIOD_TICKS 6000U
#define FOC_CURRENT_CONVERSION_TICKS 420U
#define FOC_CURRENT_MARGIN_TICKS 180U
#define FOC_CURRENT_LIMIT_RAW 3500
typedef struct {
  uint32_t index, entry, begin, plan_end, end_marker;
  uint16_t entry_counter, begin_counter, plan_counter, end_counter;
  bool valid, stopped;
} foc_current_timing_t;
typedef struct {
  uint32_t entry_cycle, safe_cycle;
  uint16_t entry_counter, sample_counter;
} foc_current_stamp_t;
typedef struct {
  uint32_t begin, end, saved_mask;
} foc_current_poll_stamp_t;
typedef struct {
  uint32_t cycle, period, flags1, flags2;
  uint32_t cycle_end, timer_before, timer_after;
  uint32_t hardware_before, hardware_after;
  uint16_t counter;
  bool matched, bracket_valid, hardware_valid;
} foc_current_vector_t;
typedef struct {
  uint32_t stage, reason, period, cycle, timer_flags, observed_trigger, vector_period, vector_cycle;
  uint16_t counter;
  bool valid, vector_seen;
} foc_current_deadline_t;
typedef struct {
  uint32_t begin, end, period;
  uint16_t begin_counter, end_counter;
  bool prepared, update_seen, failed;
} foc_current_submit_t;
typedef struct {
  motor_current_stream_t stream;
  motor_current_frame_t samples[FOC_CURRENT_CAPACITY];
  foc_bus_record_t bus[FOC_CURRENT_CAPACITY];
  motor_timer_bounds_t bounds[FOC_CURRENT_CAPACITY];
  foc_current_stamp_t stamps[FOC_CURRENT_CAPACITY];
  foc_current_vector_t vectors[FOC_CURRENT_CAPACITY], vector_pending;
  bool vector_pending_valid;
  foc_current_deadline_t deadline;
  foc_current_poll_stamp_t polls[FOC_CURRENT_POLL_CAPACITY];
  uint32_t poll_count, poll_dropped;
  uint32_t fast_count, hal_fallback_count;
  motor_foc_shadow_t shadow_state;
  motor_pwm_plan_t shadow[FOC_CURRENT_CAPACITY];
  uint32_t shadow_cycles[FOC_CURRENT_CAPACITY], shadow_count, shadow_max_cycles;
  bool shadow_enabled;
  bool submit_enabled, submit_pending;
  uint32_t pending_index, submit_count, update_count;
  foc_current_submit_t submit[FOC_CURRENT_CAPACITY];
  foc_current_timing_t timing;
  uint32_t period, start_tick, start_cycle, vdda_mv;
  volatile uint32_t count, reason;
  volatile bool active;
#if FOC_ENABLE_TRIGGER_PROBE
  bool trigger_probe,trigger_pending;
  foc_epoch_trigger_t trigger[32];
#endif
} foc_current_session_t;
static foc_current_session_t current_session;
static inline bool foc_current_trigger_probe(void)
{
#if FOC_ENABLE_TRIGGER_PROBE
  return current_session.trigger_probe;
#else
  return false;
#endif
}
static const motor_foc_shadow_config_t shadow_test_config = {
  .pi = {.core_hz = MOTOR_CORE_CLOCK_HZ, .period_cycles = MOTOR_FOC_PERIOD_CYCLES,
    .jitter_cycles = MOTOR_FOC_JITTER_CYCLES, .bus_max_age_cycles = MOTOR_FOC_PERIOD_CYCLES,
    .current_limit_a = 2.0f, .voltage_limit_v = 3.0f, .bus_min_v = 4.0f, .bus_max_v = 14.0f},
  .pwm = {.period = FOC_CURRENT_PERIOD_TICKS, .conversion_ticks = FOC_CURRENT_CONVERSION_TICKS,
    .margin_ticks = FOC_CURRENT_MARGIN_TICKS, .minimum_on_ticks = FOC_CURRENT_MARGIN_TICKS,
    .post_sample_ticks = 2400U}, // 仅影子测试预留20us，未经端到端实测验收。
  .frame_max_age_cycles = MOTOR_FOC_PERIOD_CYCLES};
#if FOC_ENABLE_SYNTHETIC_BENCH
static uint32_t foc_current_clock(void)
{
  return DWT->CYCCNT;
}
#endif
static inline __attribute__((always_inline)) bool foc_current_pin_set(const GPIO_TypeDef *port, uint16_t pin)
{
  return (port->IDR & pin) != 0U;
}
static bool foc_current_outputs_off(void)
{
  return (htim1.Instance->BDTR & TIM_BDTR_MOE) == 0U && htim1.Instance->CCER == 0U &&
    (htim8.Instance->BDTR & TIM_BDTR_MOE) == 0U && htim8.Instance->CCER == 0U &&
    !foc_current_pin_set(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin);
}
static void foc_current_finish(uint32_t reason)
{
  const uint32_t saved = __get_PRIMASK();
  __disable_irq();
  current_session.active = false;
  if (current_session.reason == 0U) current_session.reason = reason;
  CLEAR_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
  htim1.Instance->CCER = 0U;
  CLEAR_BIT(htim1.Instance->DIER, TIM_DIER_UIE);
  CLEAR_BIT(htim1.Instance->CR1, TIM_CR1_CEN);
  foc_bus_release();
  if (current_session.submit_enabled) {
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
    current_session.submit_pending = false;
  }
  foc_epoch_stop();
  HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_RESET);
  motor_current_stream_end(&current_session.stream);
  current_session.shadow_state.pi.integral_d = current_session.shadow_state.pi.integral_q = 0;
  __set_PRIMASK(saved);
}
static void foc_current_deadline_fail(uint32_t stage, uint32_t reason, uint32_t cycle,
  uint16_t counter, uint32_t timer_flags, uint32_t trigger, bool vector_seen)
{
  foc_current_finish(FOC_CURRENT_TIMING);
  if (!current_session.deadline.valid) {
    current_session.deadline = (foc_current_deadline_t){.stage = stage, .reason = reason,
      .period = current_session.period, .cycle = cycle, .counter = counter, .timer_flags = timer_flags,
      .observed_trigger = trigger, .vector_period = current_session.vector_pending.period,
      .vector_cycle = current_session.vector_pending.cycle, .vector_seen = vector_seen, .valid = true};
  }
}
bool foc_current_active(void)
{
  return current_session.active;
}
void foc_current_stop(void)
{
  const uint32_t saved = __get_PRIMASK();
  __disable_irq();
  foc_current_finish(current_session.active ? FOC_CURRENT_CANCEL : 0U);
  __set_PRIMASK(saved);
}
static bool foc_current_safe(void)
{
  if (!foc_current_outputs_off()) { foc_current_finish(FOC_CURRENT_OUTPUT); return false; }
  if (!foc_current_pin_set(USER_KEY4_N_GPIO_Port, USER_KEY4_N_Pin)) {
    foc_current_finish(FOC_CURRENT_CANCEL); return false;
  }
  if (!foc_current_pin_set(DRV1_NFAULT_GPIO_Port, DRV1_NFAULT_Pin) ||
      !foc_current_pin_set(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin)) {
    foc_current_finish(FOC_CURRENT_DRIVER); return false;
  }
  return true;
}
static bool foc_current_initial_update(void)
{
  CLEAR_BIT(htim1.Instance->DIER, TIM_DIER_UIE);
  htim1.Instance->SR = 0U;
  __DSB();
  htim1.Instance->EGR = TIM_EGR_UG;
  // EGR写入与UIF出现跨总线；先确认事件完成，不能紧接着盲清标志。
  for (unsigned attempt = 0U; attempt < 64U; ++attempt) {
    __DSB();
    if ((htim1.Instance->SR & TIM_SR_UIF) != 0U) {
      htim1.Instance->SR = 0U;
      __DSB();
      return (htim1.Instance->SR & TIM_SR_UIF) == 0U;
    }
  }
  return false;
}
static bool foc_current_start(bool shadow_enabled, bool submit_enabled, bool trigger_probe)
{
#if FOC_ENABLE_TRIGGER_PROBE
  if (trigger_probe && ((RCC->APB1LENR&RCC_APB1LENR_TIM5EN)!=0U ||
      (hadc1.Instance->JSQR&ADC_JSQR_JEXTSEL)!=(ADC_EXTERNALTRIGINJEC_T1_TRGO2&ADC_JSQR_JEXTSEL) ||
      (hadc2.Instance->JSQR&ADC_JSQR_JEXTSEL)!=(ADC_EXTERNALTRIGINJEC_T1_TRGO2&ADC_JSQR_JEXTSEL))) return false;
#else
  if (trigger_probe) return false;
#endif
  if (!MOTOR1_FOC_CURRENT_DIAG || current_session.active || current_session.reason != 0U ||
      (RCC->APB1LENR & RCC_APB1LENR_TIM2EN) != 0U ||
      !foc_current_outputs_off() || HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) != GPIO_PIN_RESET ||
      (htim1.Instance->CR1 & (TIM_CR1_CEN | TIM_CR1_CMS | TIM_CR1_DIR | TIM_CR1_UDIS | TIM_CR1_OPM)) != 0U ||
      htim1.Instance->RCR != 0U || htim1.Instance->SMCR != 0U ||
      (htim1.Instance->CCMR2 & (TIM_CCMR2_OC4M | TIM_CCMR2_CC4S)) != (TIM_OCMODE_PWM2 << 8U) ||
      htim1.Instance->PSC != 0U || htim1.Instance->ARR != FOC_CURRENT_PERIOD_TICKS - 1U ||
      (htim1.Instance->CR2 & TIM_CR2_MMS2) != TIM_TRGO2_OC4REF || SystemCoreClock != MOTOR_CORE_CLOCK_HZ ||
      (ADC12_COMMON->CCR & ADC_CCR_DUAL) != ADC_DUALMODE_INJECSIMULT ||
      (ADC12_COMMON->CCR & ADC_CCR_PRESC) != ADC_CLOCK_ASYNC_DIV2 ||
      (hadc1.Instance->JSQR & ADC_JSQR_JL) != 0U || (hadc2.Instance->JSQR & ADC_JSQR_JL) != 0U ||
      HAL_GPIO_ReadPin(USER_KEY4_N_GPIO_Port, USER_KEY4_N_Pin) == GPIO_PIN_RESET) return false;
  const uint16_t duty[3] = {0U, 0U, 0U};
  motor_current_window_t window;
  if (!motor_current_window_plan(&window, FOC_CURRENT_PERIOD_TICKS, duty,
      FOC_CURRENT_CONVERSION_TICKS, FOC_CURRENT_MARGIN_TICKS)) return false;
  // 先停止主机再停止从机，清除上一会话；硬件触发保持关闭。
  const bool stopped1 = HAL_ADCEx_InjectedStop_IT(&hadc1) == HAL_OK;
  const bool stopped2 = HAL_ADCEx_InjectedStop(&hadc2) == HAL_OK;
  if (!stopped1 || !stopped2 || !drv8301_init()) { foc_current_finish(FOC_CURRENT_DRIVER); return false; }
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, window.trigger);
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  // 两路注入已停止、TIM2尚未启动，先把初始0装入active。
  if (!foc_current_initial_update()) { foc_current_finish(FOC_CURRENT_TIMING); return false; }
  htim1.Instance->SR = 0U;
  __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JEOS | ADC_FLAG_JQOVF);
  __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOC | ADC_FLAG_JEOS | ADC_FLAG_JQOVF);
  if (HAL_ADCEx_InjectedStart(&hadc2) != HAL_OK || HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK) {
    foc_current_finish(FOC_CURRENT_ADC); return false;
  }
  memset(&current_session, 0, sizeof(current_session));
  current_session.shadow_enabled = shadow_enabled;
  current_session.submit_enabled = submit_enabled;
#if FOC_ENABLE_TRIGGER_PROBE
  current_session.trigger_probe = trigger_probe;
#endif
  if (shadow_enabled) {
    // 合成输入、零角/零增益/零参考；SELFTEST不提交，SUBMITTEST仅写关闭输出的预装载。
    if (!motor_foc_shadow_init(&current_session.shadow_state, &shadow_test_config)) { foc_current_finish(FOC_CURRENT_SHADOW); return false; }
  }
  // 停桥诊断独占母线发布；初始窗在采集超时计时与CEN之前建立。
  foc_bus_acquire(0U);
  current_session.start_tick = HAL_GetTick();
  current_session.vdda_mv = adc3_vdda_mv;
  current_session.start_cycle = DWT->CYCCNT;
  const bool epoch_ready = trigger_probe ? foc_epoch_start_trigger() : foc_epoch_start();
  if (!epoch_ready) { foc_current_finish(FOC_CURRENT_TIMING); return false; }
  if (!motor_current_stream_begin(&current_session.stream, &window, current_session.start_cycle,
      SystemCoreClock / 1000000U * 150U, 64U)) { foc_current_finish(FOC_CURRENT_ADC); return false; }
  current_session.active = true;
  if (!foc_current_safe()) return false;
  HAL_NVIC_SetPriority(TIM1_UP_IRQn, 1U, 0U);
  HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
  HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
  SET_BIT(htim1.Instance->DIER, TIM_DIER_UIE);
  // 内部触发无需开启任何CCER通道；禁止HAL_TIM_OC_Start隐式使能MOE。
  SET_BIT(htim1.Instance->CR1, TIM_CR1_CEN);
  return true;
}
bool foc_current_dry_start(void)
{
  return foc_current_start(false, false, false);
}
bool foc_current_shadow_start(void)
{
  return foc_current_start(true, false, false);
}
bool foc_current_submit_start(void)
{
  return foc_current_start(true, true, false);
}
bool foc_current_trigger_start(void)
{
  return foc_current_start(false, false, true);
}

static bool foc_current_preload_configuration(void)
{
  // 仅接受三相PWM1+OCxPE，禁止捕获、快速模式和扩展OC模式。
  return foc_current_outputs_off() &&
    (htim1.Instance->CCMR1 & 0x0101FFFFU) == 0x6868U &&
    (htim1.Instance->CCMR2 & 0x000100FFU) == 0x68U &&
    (htim1.Instance->CCMR2 & (TIM_CCMR2_OC4M | TIM_CCMR2_CC4S)) == (TIM_OCMODE_PWM2 << 8U) &&
    (htim1.Instance->CR1 & (TIM_CR1_CEN | TIM_CR1_CMS | TIM_CR1_DIR | TIM_CR1_UDIS | TIM_CR1_OPM)) == TIM_CR1_CEN &&
    htim1.Instance->PSC == 0U && htim1.Instance->ARR == FOC_CURRENT_PERIOD_TICKS - 1U &&
    htim1.Instance->RCR == 0U && htim1.Instance->SMCR == 0U &&
    (htim1.Instance->CR2 & TIM_CR2_MMS2) == TIM_TRGO2_OC4REF &&
    htim1.Instance->CCR4 == current_session.stream.window.trigger;
}
static bool foc_current_submit_fail(uint32_t index)
{
  if (index < FOC_CURRENT_CAPACITY) {
    current_session.submit[index].failed = true;
    motor_foc_clear(&current_session.shadow[index], sizeof(current_session.shadow[index]));
    current_session.shadow[index].shadow_only = true;
  }
  foc_current_finish(FOC_CURRENT_TIMING);
  return false;
}
static bool foc_current_submit(uint32_t index, const motor_current_frame_t *frame)
{
  const uint32_t saved = __get_PRIMASK();
  __disable_irq();
  if (index >= FOC_CURRENT_CAPACITY || !frame || !frame->valid || !current_session.active ||
      !current_session.submit_enabled || current_session.submit_pending) {
    foc_current_submit_fail(index); __set_PRIMASK(saved); return false;
  }
  const motor_pwm_plan_t *plan = &current_session.shadow[index];
  const motor_current_window_t *window = &current_session.stream.window;
  foc_current_submit_t *record = &current_session.submit[index];
  uint32_t before = 0U, after = 0U;
  record->begin = DWT->CYCCNT;
  record->begin_counter = (uint16_t)htim1.Instance->CNT;
  record->period = frame->period_id;
  bool valid = foc_current_preload_configuration() && foc_epoch_snapshot(&before) &&
    before == current_session.period && before == frame->period_id && plan->valid && plan->shadow_only &&
    plan->source_period == before && plan->target_period - before == 1U && plan->cycle == frame->cycle &&
    record->begin - frame->cycle < MOTOR_FOC_PERIOD_CYCLES &&
    window->period == FOC_CURRENT_PERIOD_TICKS && window->ready - window->trigger == FOC_CURRENT_CONVERSION_TICKS &&
    (uint32_t)window->ready + shadow_test_config.pwm.post_sample_ticks < window->period &&
    record->begin_counter >= window->ready && record->begin_counter < window->close &&
    (htim1.Instance->SR & TIM_SR_UIF) == 0U;
  for (unsigned leg = 0U; leg < 3U; ++leg)
    valid = valid && plan->duty[leg] >= FOC_CURRENT_MARGIN_TICKS &&
      (uint32_t)plan->duty[leg] + FOC_CURRENT_MARGIN_TICKS <= window->trigger;
  if (valid) {
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, plan->duty[0]);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, plan->duty[1]);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, plan->duty[2]);
    __DSB();
  }
  record->end = DWT->CYCCNT;
  record->end_counter = (uint16_t)htim1.Instance->CNT;
  valid = valid && foc_current_preload_configuration() && foc_epoch_snapshot(&after) && after == before &&
    record->end - record->begin < MOTOR_FOC_PERIOD_CYCLES &&
    record->end_counter >= record->begin_counter && record->end_counter < window->close &&
    (htim1.Instance->SR & TIM_SR_UIF) == 0U &&
    htim1.Instance->CCR1 == plan->duty[0] && htim1.Instance->CCR2 == plan->duty[1] && htim1.Instance->CCR3 == plan->duty[2];
  if (valid) {
    record->prepared = true;
    current_session.submit_pending = true;
    current_session.pending_index = index;
    ++current_session.submit_count;
  } else foc_current_submit_fail(index);
  __set_PRIMASK(saved);
  return valid;
}
static bool foc_current_update_seen(void)
{
  if (!current_session.submit_pending) return true;
  const uint32_t index = current_session.pending_index;
  if (index >= FOC_CURRENT_CAPACITY) return foc_current_submit_fail(index);
  const motor_pwm_plan_t *plan = &current_session.shadow[index];
  uint32_t epoch = 0U;
  if (!foc_current_preload_configuration() || !foc_epoch_snapshot(&epoch) ||
      epoch != current_session.period || epoch != plan->target_period || !plan->valid ||
      (htim1.Instance->SR & TIM_SR_UIF) != 0U || htim1.Instance->CNT >= current_session.stream.window.trigger ||
      htim1.Instance->CCR1 != plan->duty[0] || htim1.Instance->CCR2 != plan->duty[1] || htim1.Instance->CCR3 != plan->duty[2])
    return foc_current_submit_fail(index);
  current_session.submit[index].update_seen = true;
  current_session.submit_pending = false;
  ++current_session.update_count;
  return true;
}
#if FOC_ENABLE_SYNTHETIC_BENCH
typedef struct {
  motor_pwm_plan_t plan;
  motor_foc_shadow_profile_t profile;
  uint32_t cycles;
  bool saturated;
} foc_current_stress_result_t;
static bool foc_current_stress_benchmark(const uint16_t angles[8], foc_current_stress_result_t results[16])
{
  motor_foc_shadow_config_t config = shadow_test_config;
  config.pi.kp_d = config.pi.kp_q = 20.0f;
  config.pi.ki_d = config.pi.ki_q = 1000.0f;
  for (unsigned i = 0U; i < 8U; ++i) {
    motor_foc_shadow_t realtime, diagnostic;
    if (!motor_foc_shadow_init(&realtime, &config) || !motor_foc_shadow_init(&diagnostic, &config)) return false;
    motor_foc_shadow_output_t expected;
    float reference_d = 1.3f, reference_q = -1.4f;
    for (unsigned phase = 0U; phase < 2U; ++phase) {
      const uint32_t cycle = phase * config.pi.period_cycles;
      const motor_current_frame_t frame = {.period_id = phase, .cycle = cycle, .valid = true,
        .delta_u = 3430, .delta_v = -442, .delta_w = -2988};
      const motor_foc_angle_t angle = {.period_id = phase, .cycle = cycle, .source = MOTOR_FOC_ANGLE_COMMAND,
        .valid = true, .radians = angles[i] / 1000.0f};
      const motor_current_pi_bus_t bus = {.volts = 12.0f, .cycle = cycle, .valid = true};
      foc_current_stress_result_t *result = &results[i * 2U + phase];
      const uint32_t begin = DWT->CYCCNT;
      const bool valid = motor_foc_shadow_step_realtime(&realtime, &frame, 3290U, &angle, &bus,
        reference_d, reference_q, cycle, &result->plan);
      result->cycles = DWT->CYCCNT - begin;
      if (!valid || !motor_foc_shadow_step_profiled(&diagnostic, &frame, 3290U, &angle, &bus,
          reference_d, reference_q, cycle, &expected, foc_current_clock, &result->profile) ||
          result->profile.count != 6U) return false;
      if (memcmp(&result->plan, &expected.pwm, sizeof(result->plan)) != 0 ||
          realtime.pi.integral_d != diagnostic.pi.integral_d || realtime.pi.integral_q != diagnostic.pi.integral_q ||
          expected.pi.saturated != (phase == 0U)) return false;
      result->saturated = expected.pi.saturated;
      // 第二步沿用第一步状态，只撤掉误差，验证真实退出饱和分支。
      reference_d = expected.observation.d;
      reference_q = expected.observation.q;
    }
  }
  return true;
}
typedef struct {
  float old_d, old_q, new_d, new_q, vd, vq;
  uint32_t cycles;
  bool saturated;
} foc_current_unwind_result_t;
static bool foc_current_unwind_benchmark(const uint16_t angles[8], foc_current_unwind_result_t results[16])
{
  motor_foc_shadow_config_t config = shadow_test_config;
  config.pi.kp_d = config.pi.kp_q = 0.5f;
  config.pi.ki_d = config.pi.ki_q = 1000.0f;
  for (unsigned i = 0U; i < 8U; ++i) {
    motor_foc_shadow_t realtime, diagnostic;
    if (!motor_foc_shadow_init(&realtime, &config) || !motor_foc_shadow_init(&diagnostic, &config)) return false;
    motor_current_frame_t frame = {.valid = true, .delta_u = 3430, .delta_v = -442, .delta_w = -2988};
    motor_foc_angle_t angle = {.source = MOTOR_FOC_ANGLE_COMMAND, .valid = true, .radians = angles[i] / 1000.0f};
    motor_foc_observation_t observation;
    if (!motor_foc_observe(&frame, 3290U, &angle, &observation) || !observation.dq_valid) return false;
    realtime.pi.integral_d = diagnostic.pi.integral_d = copysignf(2.5f, observation.d);
    realtime.pi.integral_q = diagnostic.pi.integral_q = copysignf(2.5f, observation.q);
    const float reference_d = 0.95f * observation.d, reference_q = 0.95f * observation.q;
    for (unsigned step = 0U; step < 2U; ++step) {
      frame.period_id = angle.period_id = step;
      frame.cycle = angle.cycle = step * config.pi.period_cycles;
      const motor_current_pi_bus_t bus = {.volts = 12.0f, .cycle = frame.cycle, .valid = true};
      foc_current_unwind_result_t *r = &results[2U * i + step];
      motor_pwm_plan_t plan;
      motor_foc_shadow_output_t expected;
      r->old_d = realtime.pi.integral_d;
      r->old_q = realtime.pi.integral_q;
      const uint32_t begin = DWT->CYCCNT;
      const bool valid = motor_foc_shadow_step_realtime(&realtime, &frame, 3290U, &angle, &bus,
        reference_d, reference_q, frame.cycle, &plan);
      r->cycles = DWT->CYCCNT - begin;
      if (!valid || !motor_foc_shadow_step(&diagnostic, &frame, 3290U, &angle, &bus,
          reference_d, reference_q, frame.cycle, &expected)) return false;
      if (memcmp(&plan, &expected.pwm, sizeof(plan)) != 0 || !expected.pi.saturated ||
          realtime.pi.integral_d != diagnostic.pi.integral_d || realtime.pi.integral_q != diagnostic.pi.integral_q ||
          !(fabsf(realtime.pi.integral_d) < fabsf(r->old_d)) ||
          !(fabsf(realtime.pi.integral_q) < fabsf(r->old_q))) return false;
      r->new_d = realtime.pi.integral_d;
      r->new_q = realtime.pi.integral_q;
      r->vd = plan.applied_vd;
      r->vq = plan.applied_vq;
      r->saturated = expected.pi.saturated;
    }
  }
  return true;
}
typedef struct {
  uint32_t mismatch, total[2], maximum[2];
} foc_current_trig_result_t;
typedef struct {
  uint32_t minimum, maximum, over, saturated, unsaturated, worst_step;
} foc_current_long_result_t;
static bool foc_current_long_benchmark(const uint16_t angles[8], foc_current_long_result_t results[32])
{
  motor_foc_shadow_config_t config = shadow_test_config;
  config.pi.kp_d = config.pi.kp_q = 0.5f;
  config.pi.ki_d = config.pi.ki_q = 1000.0f;
  static const uint32_t intervals[3] = {MOTOR_FOC_PERIOD_CYCLES - MOTOR_FOC_JITTER_CYCLES,
    MOTOR_FOC_PERIOD_CYCLES, MOTOR_FOC_PERIOD_CYCLES + MOTOR_FOC_JITTER_CYCLES};
  for (unsigned profile = 0U; profile < 4U; ++profile) for (unsigned i = 0U; i < 8U; ++i) {
    motor_foc_shadow_t realtime, diagnostic;
    if (!motor_foc_shadow_init(&realtime, &config) || !motor_foc_shadow_init(&diagnostic, &config)) return false;
    motor_current_frame_t frame = {.period_id = UINT32_MAX - 2U, .cycle = UINT32_MAX - 2U * MOTOR_FOC_PERIOD_CYCLES,
      .valid = true, .delta_u = 3430, .delta_v = -442, .delta_w = -2988};
    motor_foc_angle_t angle = {.source = MOTOR_FOC_ANGLE_COMMAND, .valid = true, .radians = angles[i] / 1000.0f,
      .period_id = frame.period_id, .cycle = frame.cycle};
    motor_foc_observation_t observation;
    if (!motor_foc_observe(&frame, 3290U, &angle, &observation) || !observation.dq_valid) return false;
    realtime.pi.integral_d = diagnostic.pi.integral_d = copysignf(2.5f, observation.d);
    realtime.pi.integral_q = diagnostic.pi.integral_q = copysignf(2.5f, observation.q);
    foc_current_long_result_t *r = &results[profile * 8U + i];
    *r = (foc_current_long_result_t){.minimum = UINT32_MAX};
    for (unsigned step = 0U; step < 4096U; ++step) {
      if (step != 0U) { ++frame.period_id; frame.cycle += intervals[step % 3U]; }
      angle.period_id = frame.period_id;
      angle.cycle = frame.cycle;
      const float buses[4] = {4.0f, 14.0f, 4.0f + (step % 101U) * 0.1f, (step & 1U) ? 14.0f : 4.0f};
      const motor_current_pi_bus_t bus = {.volts = buses[profile],
        .cycle = frame.cycle - ((step & 1U) ? MOTOR_FOC_PERIOD_CYCLES : 0U), .valid = true};
      const float ratio = step < 1024U ? 1.05f : step < 2048U ? 0.5f : step < 3072U ? 1.0f : -0.95f;
      const float reference_d = ratio * observation.d, reference_q = ratio * observation.q;
      motor_pwm_plan_t plan;
      motor_foc_shadow_output_t expected;
      const uint32_t begin = DWT->CYCCNT;
      const bool valid = motor_foc_shadow_step_realtime(&realtime, &frame, 3290U, &angle, &bus,
        reference_d, reference_q, frame.cycle, &plan);
      const uint32_t cycles = DWT->CYCCNT - begin;
      if (!valid || !motor_foc_shadow_step(&diagnostic, &frame, 3290U, &angle, &bus,
          reference_d, reference_q, frame.cycle, &expected) ||
          memcmp(&plan, &expected.pwm, sizeof(plan)) != 0 ||
          memcmp(&realtime.pi.integral_d, &diagnostic.pi.integral_d, sizeof(float)) != 0 ||
          memcmp(&realtime.pi.integral_q, &diagnostic.pi.integral_q, sizeof(float)) != 0) return false;
      if (cycles < r->minimum) r->minimum = cycles;
      if (cycles > r->maximum) { r->maximum = cycles; r->worst_step = step; }
      if (cycles >= MOTOR_FOC_BUDGET_CYCLES) ++r->over;
      if (expected.pi.saturated) ++r->saturated;
      else ++r->unsaturated;
    }
  }
  return true;
}
typedef struct {
  motor_foc_shadow_profile_t profile;
  uint32_t cycles;
  bool saturated, integral_changed;
} foc_current_replay_result_t;
static bool foc_current_replay_benchmark(foc_current_replay_result_t results[8])
{
  motor_foc_shadow_config_t config = shadow_test_config;
  config.pi.kp_d = config.pi.kp_q = 0.5f;
  config.pi.ki_d = config.pi.ki_q = 1000.0f;
  motor_foc_shadow_t prefix;
  if (!motor_foc_shadow_init(&prefix, &config)) return false;
  motor_current_frame_t frame = {.period_id = UINT32_MAX - 2U, .cycle = UINT32_MAX - 2U * MOTOR_FOC_PERIOD_CYCLES,
    .valid = true, .delta_u = 3430, .delta_v = -442, .delta_w = -2988};
  motor_foc_angle_t angle = {.period_id = frame.period_id, .cycle = frame.cycle, .radians = 6.2f,
    .source = MOTOR_FOC_ANGLE_COMMAND, .valid = true};
  motor_foc_observation_t observation;
  if (!motor_foc_observe(&frame, 3290U, &angle, &observation) || !observation.dq_valid) return false;
  prefix.pi.integral_d = copysignf(2.5f, observation.d);
  prefix.pi.integral_q = copysignf(2.5f, observation.q);
  const float reference_d = 1.05f * observation.d, reference_q = 1.05f * observation.q;
  static const uint32_t intervals[3] = {MOTOR_FOC_PERIOD_CYCLES - MOTOR_FOC_JITTER_CYCLES,
    MOTOR_FOC_PERIOD_CYCLES, MOTOR_FOC_PERIOD_CYCLES + MOTOR_FOC_JITTER_CYCLES};
  for (unsigned step = 0U; step <= 743U; ++step) {
    if (step != 0U) { ++frame.period_id; frame.cycle += intervals[step % 3U]; }
    angle.period_id = frame.period_id;
    angle.cycle = frame.cycle;
    const motor_current_pi_bus_t bus = {.volts = 14.0f, .cycle = frame.cycle - ((step & 1U) ? MOTOR_FOC_PERIOD_CYCLES : 0U), .valid = true};
    motor_pwm_plan_t plan;
    if (step != 743U) {
      if (!motor_foc_shadow_step_realtime(&prefix, &frame, 3290U, &angle, &bus,
          reference_d, reference_q, frame.cycle, &plan)) return false;
      continue;
    }
    // 重建相同前态后重复测量；诊断插桩不进入紧凑计时窗口。
    for (unsigned i = 0U; i < 8U; ++i) {
      motor_foc_shadow_t realtime = prefix, diagnostic = prefix;
      motor_foc_shadow_output_t expected;
      foc_current_replay_result_t *r = &results[i];
      const uint32_t begin = DWT->CYCCNT;
      const bool valid = motor_foc_shadow_step_realtime(&realtime, &frame, 3290U, &angle, &bus,
        reference_d, reference_q, frame.cycle, &plan);
      r->cycles = DWT->CYCCNT - begin;
      if (!valid || !motor_foc_shadow_step_profiled(&diagnostic, &frame, 3290U, &angle, &bus,
          reference_d, reference_q, frame.cycle, &expected, foc_current_clock, &r->profile) ||
          r->profile.count != 6U || memcmp(&plan, &expected.pwm, sizeof(plan)) != 0 ||
          memcmp(&realtime.pi.integral_d, &diagnostic.pi.integral_d, sizeof(float)) != 0 ||
          memcmp(&realtime.pi.integral_q, &diagnostic.pi.integral_q, sizeof(float)) != 0) return false;
      r->saturated = expected.pi.saturated;
      r->integral_changed = realtime.pi.integral_d != prefix.pi.integral_d || realtime.pi.integral_q != prefix.pi.integral_q;
    }
  }
  return true;
}
static foc_current_trig_result_t foc_current_trig_benchmark(void)
{
  foc_current_trig_result_t result = {0};
  float (*volatile sine_function)(float) = sinf;
  float (*volatile cosine_function)(float) = cosf;
  void (*volatile joint_function)(float, float *, float *) = sincosf;
  const float pi = 3.14159265358979323846f;
  const float boundary[8] = {-0.0f, nextafterf(0.0f, 1.0f), nextafterf(pi / 2, 0), pi / 2,
    nextafterf(pi / 2, pi), nextafterf(pi, 0), pi, nextafterf(pi, 4)};
  for (unsigned i = 0U; i < 4104U; ++i) {
    const float angle = i < 4096U ? (2 * pi) * ((float)i / 4096.0f) : boundary[i - 4096U];
    float sine[2], cosine[2];
    for (unsigned pass = 0U; pass < 2U; ++pass) {
      const unsigned joint = pass ^ (i & 1U);
      const uint32_t begin = DWT->CYCCNT;
      if (joint) joint_function(angle, &sine[1], &cosine[1]);
      else { sine[0] = sine_function(angle); cosine[0] = cosine_function(angle); }
      const uint32_t cycles = DWT->CYCCNT - begin;
      result.total[joint] += cycles;
      if (cycles > result.maximum[joint]) result.maximum[joint] = cycles;
    }
    if (memcmp(&sine[0], &sine[1], sizeof(float)) || memcmp(&cosine[0], &cosine[1], sizeof(float))) ++result.mismatch;
  }
  return result;
}
bool foc_current_shadow_benchmark(void)
{
  if (current_session.active || !foc_current_outputs_off() || (htim1.Instance->CR1 & TIM_CR1_CEN) != 0U ||
      HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) != GPIO_PIN_RESET) return false;
  static const uint16_t angle_milliradians[8] = {100U, 300U, 700U, 1570U, 2100U, 3140U, 4700U, 6200U};
  uint32_t elapsed[16];
  uint32_t plain_elapsed[16];
  uint32_t realtime_elapsed[16];
  uint32_t cache_elapsed[16][2];
  motor_foc_shadow_profile_t profiles[16];
  foc_current_stress_result_t stress[16];
  foc_current_unwind_result_t unwind[16];
  foc_current_unwind_result_t sweep[128];
  foc_current_long_result_t trajectories[32];
  foc_current_replay_result_t replays[8];
  for (unsigned i = 0U; i < 16U; ++i) {
    motor_foc_shadow_t state;
    motor_foc_shadow_output_t out;
    const bool nonzero = i >= 8U;
    const motor_current_frame_t frame = {.period_id = 0, .cycle = 0, .valid = true,
      .delta_u = nonzero ? 196 : 0, .delta_v = nonzero ? -98 : 0, .delta_w = nonzero ? -98 : 0};
    const motor_foc_angle_t angle = {.source = MOTOR_FOC_ANGLE_COMMAND, .valid = true,
      .radians = nonzero ? angle_milliradians[i - 8U] / 1000.0f : 0};
    const motor_current_pi_bus_t bus = {.volts = 12.0f, .valid = true};
    motor_foc_shadow_config_t config = shadow_test_config;
    if (nonzero) {
      config.pi.kp_d = config.pi.kp_q = 0.5f;
      config.pi.ki_d = config.pi.ki_q = 10.0f;
    }
    motor_foc_shadow_output_t first = {0};
    // 奇偶样本交替先测哪条路径；两次都独立初始化，打印在全部测量之后。
    for (unsigned pass = 0U; pass < 2U; ++pass) {
      const bool profiled = pass == (i & 1U);
      if (!motor_foc_shadow_init(&state, &config)) return false;
      const uint32_t begin = DWT->CYCCNT;
      const bool valid = profiled ?
        motor_foc_shadow_step_profiled(&state, &frame, 3290U, &angle, &bus,
          nonzero ? 0.3f : 0, nonzero ? -0.2f : 0, 0, &out, foc_current_clock, &profiles[i]) :
        motor_foc_shadow_step(&state, &frame, 3290U, &angle, &bus,
          nonzero ? 0.3f : 0, nonzero ? -0.2f : 0, 0, &out);
      const uint32_t cycles = DWT->CYCCNT - begin;
      if (!valid || (profiled && profiles[i].count != 6U)) return false;
      if (profiled) elapsed[i] = cycles;
      else plain_elapsed[i] = cycles;
      if (pass == 0U) first = out;
      else if (first.observation.d != out.observation.d || first.observation.q != out.observation.q ||
          first.pi.vd != out.pi.vd || first.pi.vq != out.pi.vq || first.pi.limit_v != out.pi.limit_v ||
          first.pwm.duty[0] != out.pwm.duty[0] || first.pwm.duty[1] != out.pwm.duty[1] || first.pwm.duty[2] != out.pwm.duty[2] ||
          first.pwm.sample.trigger != out.pwm.sample.trigger || first.pwm.sample.ready != out.pwm.sample.ready ||
          first.pwm.sample.close != out.pwm.sample.close) return false;
    }
    motor_pwm_plan_t compact;
    if (!motor_foc_shadow_init(&state, &config)) return false;
    const uint32_t begin = DWT->CYCCNT;
    const bool valid = motor_foc_shadow_step_realtime(&state, &frame, 3290U, &angle, &bus,
      nonzero ? 0.3f : 0, nonzero ? -0.2f : 0, 0, &compact);
    realtime_elapsed[i] = DWT->CYCCNT - begin;
    if (!valid || compact.applied_vd != first.pwm.applied_vd || compact.applied_vq != first.pwm.applied_vq ||
        compact.duty[0] != first.pwm.duty[0] || compact.duty[1] != first.pwm.duty[1] || compact.duty[2] != first.pwm.duty[2] ||
        compact.sample.trigger != first.pwm.sample.trigger || compact.sample.ready != first.pwm.sample.ready ||
        compact.sample.close != first.pwm.sample.close || compact.source_period != first.pwm.source_period ||
        compact.target_period != first.pwm.target_period) return false;
  }
  // 原基准全部结束后再做缓存对照，避免影响前面的测量顺序。
  for (unsigned i = 0U; i < 16U; ++i) {
    const bool nonzero = i >= 8U;
    const motor_current_frame_t frame = {.valid = true,
      .delta_u = nonzero ? 196 : 0, .delta_v = nonzero ? -98 : 0, .delta_w = nonzero ? -98 : 0};
    const motor_foc_angle_t angle = {.source = MOTOR_FOC_ANGLE_COMMAND, .valid = true,
      .radians = nonzero ? angle_milliradians[i - 8U] / 1000.0f : 0};
    const motor_current_pi_bus_t bus = {.volts = 12.0f, .valid = true};
    motor_foc_shadow_config_t config = shadow_test_config;
    if (nonzero) {
      config.pi.kp_d = config.pi.kp_q = 0.5f;
      config.pi.ki_d = config.pi.ki_q = 10.0f;
    }
    motor_pwm_plan_t plans[2];
    for (unsigned pass = 0U; pass < 2U; ++pass) {
      motor_foc_shadow_t state;
      if (!motor_foc_shadow_init(&state, &config)) return false;
      if (pass == 0U) SCB_InvalidateICache();
      const uint32_t begin = DWT->CYCCNT;
      const bool valid = motor_foc_shadow_step_realtime(&state, &frame, 3290U, &angle, &bus,
        nonzero ? 0.3f : 0, nonzero ? -0.2f : 0, 0, &plans[pass]);
      cache_elapsed[i][pass] = DWT->CYCCNT - begin;
      if (!valid) return false;
    }
    const motor_pwm_plan_t *a = &plans[0], *b = &plans[1];
    if (a->applied_vd != b->applied_vd || a->applied_vq != b->applied_vq ||
        a->source_period != b->source_period || a->target_period != b->target_period || a->cycle != b->cycle ||
        a->limited != b->limited || a->shadow_only != b->shadow_only ||
        a->duty[0] != b->duty[0] || a->duty[1] != b->duty[1] || a->duty[2] != b->duty[2] ||
        a->sample.period != b->sample.period || a->sample.trigger != b->sample.trigger || a->sample.ready != b->sample.ready ||
        a->sample.close != b->sample.close) return false;
  }
  if (!foc_current_stress_benchmark(angle_milliradians, stress)) return false;
  if (!foc_current_unwind_benchmark(angle_milliradians, unwind)) return false;
  const foc_current_trig_result_t trig = foc_current_trig_benchmark();
  // 原基准全部计时后扩展角度，每个角度仍独立初始化并沿用两帧积分。
  for (unsigned group = 0U; group < 8U; ++group) {
    uint16_t angles[8];
    for (unsigned i = 0U; i < 8U; ++i) angles[i] = 13U + (group * 8U + i) * 6283U / 64U;
    if (!foc_current_unwind_benchmark(angles, &sweep[group * 16U])) return false;
  }
  if (!foc_current_long_benchmark(angle_milliradians, trajectories)) return false;
  if (!foc_current_replay_benchmark(replays)) return false;
  char text[192];
  const char header[] = "FBENCH1 kind=SYNTHETIC_NO_ADC_NO_GATE_NO_TIMER_INCLUDES_INTERRUPTS\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)header, sizeof(header) - 1U, 100U);
  const char metadata[] = "FMETA1 count=16 nonzero_first=8 angle_mrad=100,300,700,1570,2100,3140,4700,6200 delta_uv=196,-98 bus_mv=12000 kp=0.5 ki=10 ref_a=0.3,-0.2 realtime_order=LAST_WARM\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)metadata, sizeof(metadata) - 1U, 100U);
  const char cache_metadata[] = "FCMETA1 count=16 columns=index,invalidated_cycles,repeat_cycles order=INVALIDATED_THEN_REPEAT includes_interrupts=1 not_irq_wcet=1\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)cache_metadata, sizeof(cache_metadata) - 1U, 100U);
  for (unsigned i = 0U; i < 16U; ++i) {
    const motor_foc_shadow_profile_t *p = &profiles[i];
    const int length = snprintf(text, sizeof(text), "FB1,%u,%lu,%lu,%lu,%lu,%lu,%lu\r\n", i, (unsigned long)elapsed[i],
      (unsigned long)(p->cycle[1] - p->cycle[0]), (unsigned long)(p->cycle[2] - p->cycle[1]),
      (unsigned long)(p->cycle[3] - p->cycle[2]), (unsigned long)(p->cycle[4] - p->cycle[3]),
      (unsigned long)(p->cycle[5] - p->cycle[4]));
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
    const int plain_length = snprintf(text, sizeof(text), "FBU1,%u,%lu,%u\r\n", i, (unsigned long)plain_elapsed[i], (i & 1U) == 0U);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)plain_length, 100U);
    const int realtime_length = snprintf(text, sizeof(text), "FR1,%u,%lu\r\n", i, (unsigned long)realtime_elapsed[i]);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)realtime_length, 100U);
    const int cache_length = snprintf(text, sizeof(text), "FCACHE1,%u,%lu,%lu\r\n", i,
      (unsigned long)cache_elapsed[i][0], (unsigned long)cache_elapsed[i][1]);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)cache_length, 100U);
  }
  const char stress_metadata[] = "FSTRESSMETA1 count=16 phase=0:SATURATE,1:RELEASE delta_uvw=3430,-442,-2988 phase0_ref_a=1.3,-1.4 phase1_ref=previous_dq_feedback kp=20 ki=1000 bus_mv=12000 vdda_mv=3290 order=COMPACT_FIRST no_gate_no_adc=1 budget_cycles=6000 core_hz=480000000 includes_interrupts=1 columns=angle_index,phase,cycles,over_budget,saturated,vd_mv,vq_mv,duty_u,duty_v,duty_w,ready,close\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)stress_metadata, sizeof(stress_metadata) - 1U, 100U);
  const char profile_metadata[] = "FSPMETA1 count=16 columns=angle_index,phase,check,observe,budget,pi,pwm order=DIAGNOSTIC_AFTER_COMPACT includes_probe_overhead=1 includes_interrupts=1 not_realtime_budget=1\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)profile_metadata, sizeof(profile_metadata) - 1U, 100U);
  for (unsigned i = 0U; i < 16U; ++i) {
    const foc_current_stress_result_t *r = &stress[i];
    const int length = snprintf(text, sizeof(text), "FSTRESS1,%u,%u,%lu,%u,%u,%ld,%ld,%u,%u,%u,%u,%u\r\n",
      i / 2U, i & 1U, (unsigned long)r->cycles, r->cycles >= MOTOR_FOC_BUDGET_CYCLES, r->saturated,
      (long)(r->plan.applied_vd * 1000.0f), (long)(r->plan.applied_vq * 1000.0f),
      r->plan.duty[0], r->plan.duty[1], r->plan.duty[2], r->plan.sample.ready, r->plan.sample.close);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
    const motor_foc_shadow_profile_t *p = &r->profile;
    const int profile_length = snprintf(text, sizeof(text), "FSPROFILE1,%u,%u,%lu,%lu,%lu,%lu,%lu\r\n",
      i / 2U, i & 1U, (unsigned long)(p->cycle[1] - p->cycle[0]),
      (unsigned long)(p->cycle[2] - p->cycle[1]), (unsigned long)(p->cycle[3] - p->cycle[2]),
      (unsigned long)(p->cycle[4] - p->cycle[3]), (unsigned long)(p->cycle[5] - p->cycle[4]));
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)profile_length, 100U);
  }
  const char unwind_metadata[] = "FUNWINDMETA1 count=16 steps=2 seed_abs_v=2.5 kp=0.5 ki=1000 ref=0.95_feedback bus_mv=12000 vdda_mv=3290 period_cycles=24000 order=COMPACT_FIRST no_gate_no_adc=1 budget_cycles=6000 core_hz=480000000 includes_interrupts=1 columns=angle_index,step,cycles,over_budget,saturated,old_d_uv,old_q_uv,new_d_uv,new_q_uv,vd_mv,vq_mv\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)unwind_metadata, sizeof(unwind_metadata) - 1U, 100U);
  for (unsigned i = 0U; i < 16U; ++i) {
    const foc_current_unwind_result_t *r = &unwind[i];
    const int length = snprintf(text, sizeof(text), "FUNWIND1,%u,%u,%lu,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
      i / 2U, i & 1U, (unsigned long)r->cycles, r->cycles >= MOTOR_FOC_BUDGET_CYCLES, r->saturated,
      (long)(r->old_d * 1000000.0f), (long)(r->old_q * 1000000.0f),
      (long)(r->new_d * 1000000.0f), (long)(r->new_q * 1000000.0f),
      (long)(r->vd * 1000.0f), (long)(r->vq * 1000.0f));
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  }
  const char trig_metadata[] = "FTRIGMETA1 count=4104 columns=count,bit_mismatch,separate_total,joint_total,separate_max,joint_max alternating_order=1 includes_interrupts=1 sampled_not_proof=1 not_irq_wcet=1 probe_never_writes_pwm=1\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)trig_metadata, sizeof(trig_metadata) - 1U, 100U);
  const int trig_length = snprintf(text, sizeof(text), "FTRIG1,4104,%lu,%lu,%lu,%lu,%lu\r\n",
    (unsigned long)trig.mismatch, (unsigned long)trig.total[0], (unsigned long)trig.total[1],
    (unsigned long)trig.maximum[0], (unsigned long)trig.maximum[1]);
  HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)trig_length, 100U);
  const char sweep_metadata[] = "FSWEEPMETA1 angles=64 steps=2 count=128 angle_mrad=13+index*6283/64 seed_abs_v=2.5 kp=0.5 ki=1000 ref=0.95_feedback bus_mv=12000 delta_uvw=3430,-442,-2988 budget_cycles=6000 core_hz=480000000 compact_first=1 includes_interrupts=1 not_wcet=1 no_pwm_write=1 columns=index,step,angle_mrad,cycles,over_budget,saturated\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)sweep_metadata, sizeof(sweep_metadata) - 1U, 100U);
  for (unsigned i = 0U; i < 128U; ++i) {
    const foc_current_unwind_result_t *r = &sweep[i];
    const int length = snprintf(text, sizeof(text), "FSWEEP1,%u,%u,%u,%lu,%u,%u\r\n", i / 2U, i & 1U,
      13U + (i / 2U) * 6283U / 64U, (unsigned long)r->cycles, r->cycles >= MOTOR_FOC_BUDGET_CYCLES, r->saturated);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  }
  const char long_metadata[] = "FLONGMETA1 profiles=4 angles=8 steps=4096 frames=131072 bus=4,14,RAMP4TO14,ALTERNATE4_14 dt_cycles=23800,24000,24200 age_cycles=0,24000 seed_abs_v=2.5 ratios=1.05,0.5,1,-0.95 wrap_u32=1 budget_cycles=6000 core_hz=480000000 compact_first=1 includes_interrupts=1 not_wcet=1 no_pwm_write=1 columns=profile,angle_index,min,max,over,saturated,unsaturated,worst_step\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)long_metadata, sizeof(long_metadata) - 1U, 100U);
  for (unsigned i = 0U; i < 32U; ++i) {
    const foc_current_long_result_t *r = &trajectories[i];
    const int length = snprintf(text, sizeof(text), "FLONG1,%u,%u,%lu,%lu,%lu,%lu,%lu,%lu\r\n", i / 8U, i % 8U,
      (unsigned long)r->minimum, (unsigned long)r->maximum, (unsigned long)r->over,
      (unsigned long)r->saturated, (unsigned long)r->unsaturated, (unsigned long)r->worst_step);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  }
  const char replay_metadata[] = "FREPLAYMETA1 count=8 profile=1 angle_mrad=6200 step=743 bus_mv=14000 age_cycles=24000 elapsed=24200 order=COMPACT_THEN_PROFILED identical_prestate=1 includes_interrupts=1 profile_includes_probe=1 not_wcet=1 columns=index,compact,check,observe,budget,pi,pwm,saturated,integral_changed\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)replay_metadata, sizeof(replay_metadata) - 1U, 100U);
  for (unsigned i = 0U; i < 8U; ++i) {
    const foc_current_replay_result_t *r = &replays[i];
    const motor_foc_shadow_profile_t *p = &r->profile;
    const int length = snprintf(text, sizeof(text), "FREPLAY1,%u,%lu,%lu,%lu,%lu,%lu,%lu,%u,%u\r\n", i,
      (unsigned long)r->cycles, (unsigned long)(p->cycle[1] - p->cycle[0]), (unsigned long)(p->cycle[2] - p->cycle[1]),
      (unsigned long)(p->cycle[3] - p->cycle[2]), (unsigned long)(p->cycle[4] - p->cycle[3]),
      (unsigned long)(p->cycle[5] - p->cycle[4]), r->saturated, r->integral_changed);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  }
  return true;
}
#else
bool foc_current_shadow_benchmark(void)
{
  return false;
}
#endif
void foc_current_adc_vector_enter(void)
{
  if (!current_session.active) return;
  foc_current_vector_t v = {0};
  const bool hardware_before_valid = foc_epoch_snapshot(&v.hardware_before);
  v.timer_before = htim1.Instance->SR;
  v.cycle = DWT->CYCCNT;
  __DSB();
  v.counter = (uint16_t)htim1.Instance->CNT;
  __DSB();
  v.cycle_end = DWT->CYCCNT;
  v.timer_after = htim1.Instance->SR;
  v.hardware_valid = foc_epoch_snapshot(&v.hardware_after) && hardware_before_valid &&
    v.hardware_before == v.hardware_after;
  v.bracket_valid = v.counter < FOC_CURRENT_PERIOD_TICKS &&
    v.cycle_end - v.cycle < shadow_test_config.pi.period_cycles &&
    ((v.timer_before | v.timer_after) & TIM_SR_UIF) == 0U;
  v.period = current_session.period;
  v.flags1 = hadc1.Instance->ISR;
  v.flags2 = hadc2.Instance->ISR;
  v.matched = v.counter < FOC_CURRENT_PERIOD_TICKS &&
    v.hardware_valid && v.hardware_before == v.period &&
    (v.flags1 & ADC_FLAG_JEOS) != 0U && (v.flags2 & ADC_FLAG_JEOS) != 0U &&
    ((v.flags1 | v.flags2) & ADC_FLAG_JQOVF) == 0U;
#if FOC_ENABLE_TRIGGER_PROBE
  if (foc_current_trigger_probe()) {
    const uint32_t index=current_session.count;
    if (index<32U) {
      foc_epoch_trigger_t *record=&current_session.trigger[index];
      current_session.trigger_pending=true;
      v.matched=foc_epoch_trigger_read(record) && v.matched && record->pulse_before==v.period+1U;
    } else v.matched=false;
  }
#endif
  current_session.vector_pending = v;
  current_session.vector_pending_valid = true;
}
bool foc_current_adc_fast_irq(void)
{
  if (!current_session.active) return false;
  const uint32_t flags1 = hadc1.Instance->ISR, flags2 = hadc2.Instance->ISR;
  const uint32_t complete = ADC_FLAG_JEOC | ADC_FLAG_JEOS;
  if ((flags1 & ADC_FLAG_JEOS) == 0U || (flags2 & ADC_FLAG_JEOS) == 0U ||
      ((flags1 | flags2) & ADC_FLAG_JQOVF) != 0U ||
      (hadc1.Instance->IER & ADC_FLAG_JEOS) == 0U ||
      ((flags1 & hadc1.Instance->IER) & ~complete) != 0U ||
      ((flags2 & hadc2.Instance->IER) & ~complete) != 0U ||
      ((hadc1.State | hadc2.State) & HAL_ADC_STATE_ERROR_INTERNAL) != 0U ||
      (hadc1.Instance->JSQR & ADC_JSQR_JEXTEN) == 0U ||
      (hadc2.Instance->JSQR & ADC_JSQR_JEXTEN) == 0U ||
      ((hadc1.Instance->JSQR | hadc2.Instance->JSQR) & ADC_JSQR_JL) != 0U) {
    ++current_session.hal_fallback_count;
    return false;
  }
  ++current_session.fast_count;
  foc_current_adc_irq();
  // 外部触发保持INJ_BUSY，按HAL约定记录完成并消费两路标志。
  SET_BIT(hadc1.State, HAL_ADC_STATE_INJ_EOC);
  SET_BIT(hadc2.State, HAL_ADC_STATE_INJ_EOC);
  __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JEOS);
  __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOC | ADC_FLAG_JEOS);
  return true;
}
void foc_current_adc_irq(void)
{
  if (!current_session.active) return;
  const uint32_t entry = DWT->CYCCNT;
  const uint16_t entry_counter = (uint16_t)htim1.Instance->CNT;
  const bool vector_seen = current_session.vector_pending_valid;
  current_session.vector_pending_valid = false;
  if (!foc_current_safe()) return;
  const uint32_t safe_cycle = DWT->CYCCNT;
  const bool complete = __HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_JEOS) && __HAL_ADC_GET_FLAG(&hadc2, ADC_FLAG_JEOS);
  const bool error = __HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_JQOVF) || __HAL_ADC_GET_FLAG(&hadc2, ADC_FLAG_JQOVF);
  // 新DMA交付在原响应时间读数之前捕获；不将其当作同步ADC孔径。
  foc_bus_capture(current_session.period);
  const uint32_t cycle = DWT->CYCCNT;
  const uint16_t counter = (uint16_t)htim1.Instance->CNT;
  const uint16_t u = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
  const uint16_t v = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
  __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOC | ADC_FLAG_JEOS);
  if (error || u == 0U || v == 0U || u == UINT16_MAX || v == UINT16_MAX) {
    foc_current_finish(FOC_CURRENT_ADC); return;
  }
  const uint32_t response_flags = htim1.Instance->SR;
  const uint32_t response_trigger = htim1.Instance->CCR4;
  const foc_current_vector_t *pending = &current_session.vector_pending;
  uint32_t response_reason = 0U;
  if (!complete || !vector_seen || !pending->matched || pending->period != current_session.period ||
      entry - pending->cycle >= shadow_test_config.pi.period_cycles) response_reason |= 1U;
  if (counter < current_session.stream.window.ready || counter >= current_session.stream.window.close) response_reason |= 2U;
  if ((response_flags & TIM_SR_UIF) != 0U) response_reason |= 4U;
  if (response_trigger != current_session.stream.window.trigger) response_reason |= 8U;
  if (response_reason != 0U) {
    foc_current_deadline_fail(1U, response_reason, cycle, counter, response_flags, response_trigger, vector_seen); return;
  }
  if (!motor_current_stream_push(&current_session.stream, current_session.period, cycle, counter, u, v, complete)) return;
  const motor_current_frame_t frame = current_session.stream.frame;
  if (frame.valid && (frame.delta_u > FOC_CURRENT_LIMIT_RAW || frame.delta_u < -FOC_CURRENT_LIMIT_RAW ||
      frame.delta_v > FOC_CURRENT_LIMIT_RAW || frame.delta_v < -FOC_CURRENT_LIMIT_RAW ||
      frame.delta_w > FOC_CURRENT_LIMIT_RAW || frame.delta_w < -FOC_CURRENT_LIMIT_RAW)) {
    foc_current_finish(FOC_CURRENT_OVERCURRENT); return;
  }
  const uint32_t index = current_session.count;
  if (index < FOC_CURRENT_CAPACITY) {
    current_session.samples[index] = frame;
    current_session.stamps[index] = (foc_current_stamp_t){entry, safe_cycle, entry_counter, counter};
    foc_current_vector_t vector = vector_seen ? current_session.vector_pending : (foc_current_vector_t){0};
    vector.matched = vector.matched && vector.period == frame.period_id &&
      entry - vector.cycle < shadow_test_config.pi.period_cycles;
    current_session.vectors[index] = vector;
    // 母线交付窗供停桥影子计算；名义读数区间不替换原帧时间。
    foc_bus_get(cycle, MOTOR_FOC_PERIOD_CYCLES, &current_session.bus[index]);
    const motor_timer_bounds_config_t bounds_config = {FOC_CURRENT_PERIOD_TICKS,
      MOTOR_CORE_CLOCK_HZ / MOTOR_TIMER_CLOCK_HZ, 0U};
    const motor_timer_snapshot_t snapshot = {.period = frame.period_id,
      .epoch_before = vector.hardware_before, .epoch_after = vector.hardware_after,
      .before_cycle = vector.cycle, .after_cycle = vector.cycle_end, .counter = vector.counter,
      .valid = vector.bracket_valid && vector.hardware_valid && vector.matched};
    motor_timer_bounds_build(&bounds_config, &snapshot, &current_session.bounds[index]);
    current_session.count = index + 1U;
#if FOC_ENABLE_TRIGGER_PROBE
    current_session.trigger_pending=false;
#endif
    if (current_session.shadow_enabled && frame.valid) {
      const motor_foc_angle_t angle = {.period_id = frame.period_id, .cycle = frame.cycle,
        .radians = 0, .source = MOTOR_FOC_ANGLE_COMMAND, .valid = true};
      const foc_bus_record_t *delivery = &current_session.bus[index];
      // 用最早交付端保守检查年龄；无效时禁止回退合成母线。
      const motor_current_pi_bus_t bus = {.volts = (float)delivery->bus_mv / 1000.0f,
        .cycle = delivery->delivery_begin, .valid = delivery->valid};
      const uint16_t begin_counter = (uint16_t)htim1.Instance->CNT;
      const uint32_t begin = DWT->CYCCNT;
      const bool valid = motor_foc_shadow_step_realtime(&current_session.shadow_state, &frame, current_session.vdda_mv,
        &angle, &bus, 0, 0, begin, &current_session.shadow[index]);
      const uint32_t plan_end = DWT->CYCCNT;
      const uint32_t elapsed = plan_end - begin;
      const uint16_t plan_counter = (uint16_t)htim1.Instance->CNT;
      current_session.shadow_cycles[index] = elapsed;
      if (elapsed > current_session.shadow_max_cycles) current_session.shadow_max_cycles = elapsed;
      if (!valid || elapsed >= MOTOR_FOC_BUDGET_CYCLES) {
        motor_foc_clear(&current_session.shadow[index], sizeof(current_session.shadow[index]));
        current_session.shadow[index].shadow_only = true;
        foc_current_finish(FOC_CURRENT_SHADOW);
      } else {
        const uint32_t plan_flags = htim1.Instance->SR;
        const uint32_t plan_trigger = htim1.Instance->CCR4;
        uint32_t plan_reason = 0U;
        if ((plan_flags & TIM_SR_UIF) != 0U) plan_reason |= 4U;
        if (plan_trigger != current_session.stream.window.trigger) plan_reason |= 8U;
        if (plan_counter < begin_counter || plan_counter >= current_session.stream.window.close) plan_reason |= 16U;
        if (plan_reason != 0U) {
          motor_foc_clear(&current_session.shadow[index], sizeof(current_session.shadow[index]));
          current_session.shadow[index].shadow_only = true;
          foc_current_deadline_fail(2U, plan_reason, plan_end, plan_counter, plan_flags, plan_trigger, vector_seen);
        } else if (!current_session.submit_enabled || foc_current_submit(index, &frame)) ++current_session.shadow_count;
      }
      // 关断优先；软件标记不代表模拟采样孔径或真正中断退出。
      current_session.timing.index = index;
      current_session.timing.entry = entry;
      current_session.timing.begin = begin;
      current_session.timing.plan_end = plan_end;
      current_session.timing.entry_counter = entry_counter;
      current_session.timing.begin_counter = begin_counter;
      current_session.timing.plan_counter = plan_counter;
      current_session.timing.stopped = !current_session.active;
      current_session.timing.valid = true;
      current_session.timing.end_marker = DWT->CYCCNT;
      current_session.timing.end_counter = (uint16_t)htim1.Instance->CNT;
    }
  }
}
void foc_current_period_irq(void)
{
  if (!current_session.active || !foc_current_safe()) return;
  ++current_session.period;
  if (current_session.submit_enabled && !foc_current_update_seen()) return;
  if (motor_current_stream_timed_out(&current_session.stream, DWT->CYCCNT) ||
      (current_session.stream.have_period && current_session.period - current_session.stream.last_period >= 3U)) {
    foc_current_finish(FOC_CURRENT_TIMEOUT); return;
  }
  const uint32_t target_count=foc_current_trigger_probe()?32U:FOC_CURRENT_CAPACITY;
  if (current_session.count >= target_count) { foc_current_finish(0U); return; }
  if (current_session.period >= 400U) { foc_current_finish(FOC_CURRENT_TIMEOUT); return; }
  foc_bus_period_begin(current_session.period);
}
void foc_current_poll(void)
{
  const uint32_t saved = __get_PRIMASK();
  __disable_irq();
  const bool trace = current_session.active;
  const uint32_t begin = trace ? DWT->CYCCNT : 0U;
  if (current_session.active && foc_current_safe() &&
      (HAL_GetTick() - current_session.start_tick >= 100U ||
       motor_current_stream_timed_out(&current_session.stream, DWT->CYCCNT))) foc_current_finish(FOC_CURRENT_TIMEOUT);
  if (trace) {
    const uint32_t index = current_session.poll_count;
    if (index < FOC_CURRENT_POLL_CAPACITY) {
      current_session.polls[index].begin = begin;
      current_session.polls[index].saved_mask = saved;
      current_session.poll_count = index + 1U;
      current_session.polls[index].end = DWT->CYCCNT;
    } else ++current_session.poll_dropped;
  }
  __set_PRIMASK(saved);
}
bool foc_current_get_frame(motor_current_frame_t *frame)
{
  if (frame == NULL) return false;
  const uint32_t saved = __get_PRIMASK();
  __disable_irq();
  *frame = current_session.stream.frame;
  const bool valid = current_session.active && frame->valid &&
    !motor_current_stream_timed_out(&current_session.stream, DWT->CYCCNT);
  __set_PRIMASK(saved);
  frame->valid = valid;
  return valid;
}
bool foc_current_dump(void)
{
  if (current_session.active || !foc_current_outputs_off() ||
      (htim1.Instance->CR1 & TIM_CR1_CEN) != 0U ||
      HAL_GPIO_ReadPin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin) != GPIO_PIN_RESET) return false;
  char text[256];
  int length = snprintf(text, sizeof(text), "CUR1 count=%lu reason=%lu offset=%u,%u calibrated=%u rejected=%lu trigger=%u ready=%u close=%u kind=DUAL_INJECTED_DRY_NOT_POWER_PROOF\r\n",
    (unsigned long)current_session.count, (unsigned long)current_session.reason,
    current_session.stream.offset_u, current_session.stream.offset_v, current_session.stream.calibrated,
    (unsigned long)current_session.stream.rejected, current_session.stream.window.trigger,
    current_session.stream.window.ready, current_session.stream.window.close);
  HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  length = snprintf(text, sizeof(text), "FCTIMEMETA1 trigger=%u ready=%u close=%u phase=TIM1_CNT response=CF1.cycle sample_aperture_confirmed=0 deadline_reason=1_CONTEXT_2_WINDOW_4_UIF_8_TRIGGER_16_PLAN\r\n",
    current_session.stream.window.trigger, current_session.stream.window.ready, current_session.stream.window.close);
  HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  const foc_current_deadline_t *d = &current_session.deadline;
  const char segment_metadata[] = "FSEGMETA1 columns=index,entry,safe_end,frame_response adds_probe_cost=1 not_aperture=1 safe_end_not_adc_conversion=1\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)segment_metadata, sizeof(segment_metadata) - 1U, 100U);
  const char bracket_metadata[] = "FBRACKETMETA1 columns=index,dwt_before,dwt_after,cnt,sr_before,sr_after,valid adds_probe_cost=1 diagnostic_only=1 not_epoch=1 not_aperture=1\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)bracket_metadata, sizeof(bracket_metadata) - 1U, 100U);
  const char *epoch_metadata=foc_current_trigger_probe()?
    "FEPMETA1 columns=index,hw_before,hw_after,valid source=TIM5_OC4_TRIGGER_MINUS_ONE checked_against_software_period=1 not_adc_epoch=1 not_aperture=1 not_latch=1\r\n":
    "FEPMETA1 columns=index,hw_before,hw_after,valid source=TIM2_COUNTS_TIM1_UPDATE checked_against_software_period=1 not_adc_epoch=1 not_aperture=1 not_latch=1\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)epoch_metadata, (uint16_t)strlen(epoch_metadata), 100U);
#if FOC_ENABLE_TRIGGER_PROBE
  if (foc_current_trigger_probe()) {
    length=snprintf(text,sizeof(text),"TAMETA1 count=%lu pending=%u columns=index,pulse_before,pulse_after,tim1_before,tim1_after,tim2_elapsed,valid target=2790 nominal_route_margin_ticks=64 not_aperture=1 not_frame_timestamp=1 no_pi_or_submit=1\r\n",(unsigned long)current_session.count,current_session.trigger_pending);
    HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
    const uint32_t available=current_session.count+(current_session.trigger_pending?1U:0U);
    const uint32_t count=available?available:1U;
    for (uint32_t i=0U;i<count && i<32U;++i) {
      const foc_epoch_trigger_t *record=&current_session.trigger[i];
      length=snprintf(text,sizeof(text),"%s,%lu,%lu,%lu,%u,%u,%lu,%u\r\n",i<current_session.count?"TA1":"TAFAIL1",
        (unsigned long)i,(unsigned long)record->pulse_before,(unsigned long)record->pulse_after,
        record->counter_before,record->counter_after,(unsigned long)record->elapsed,record->valid);
      HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
    }
  }
#endif
  const char bounds_metadata[] = "FTBMETA1 columns=index,period,earliest,latest,width,valid ratio=4 assumed_counter_age=0 model_only=1 hardware_qualified=0 aperture_confirmed=0 not_frame_timestamp=1\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)bounds_metadata, sizeof(bounds_metadata) - 1U, 100U);
  const char bus_metadata[] = "FBUSMETA1 columns=index,seq,raw,vdda_mv,bus_mv,delivery_begin,delivery_end,valid source=ADC3_NOMINAL_DIVIDER window=PWM_PERIOD max_age_cycles=24000 sample_time_confirmed=0 hardware_qualified=0 shadow_pi_input=1 pi_time=delivery_begin\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)bus_metadata, sizeof(bus_metadata) - 1U, 100U);
  length = snprintf(text, sizeof(text), "FADCENTRY1 fast=%lu hal_fallback=%lu kind=DIAGNOSTIC_ONLY_NOT_APERTURE\r\n",
    (unsigned long)current_session.fast_count, (unsigned long)current_session.hal_fallback_count);
  HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  length = snprintf(text, sizeof(text), "FCTLATE1,%u,%lu,%lu,%lu,%lu,%u,%lu,%lu,%u,%lu,%lu\r\n", d->valid,
    (unsigned long)d->stage, (unsigned long)d->reason, (unsigned long)d->period, (unsigned long)d->cycle,
    d->counter, (unsigned long)d->timer_flags, (unsigned long)d->observed_trigger, d->vector_seen,
    (unsigned long)d->vector_period, (unsigned long)d->vector_cycle);
  HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  length = snprintf(text, sizeof(text), "FPOLLMETA1 count=%lu dropped=%lu kind=MASKED_BODY_WITH_PROBE tail_not_measured=1 not_aperture=1\r\n",
    (unsigned long)current_session.poll_count, (unsigned long)current_session.poll_dropped);
  HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  for (uint32_t i = 0U; i < current_session.poll_count && i < FOC_CURRENT_POLL_CAPACITY; ++i) {
    const foc_current_poll_stamp_t *p = &current_session.polls[i];
    length = snprintf(text, sizeof(text), "FPOLL1,%lu,%lu,%lu,%lu\r\n", (unsigned long)i,
      (unsigned long)p->begin, (unsigned long)p->end, (unsigned long)p->saved_mask);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  }
  if (current_session.shadow_enabled) {
    length = snprintf(text, sizeof(text), "FSHADOW1 count=%lu max_cycles=%lu fault=%u budget_cycles=6000 core_hz=480000000 path=COMPACT kind=TEST_ZERO_ANGLE_ADC3_BUS_ZERO_GAINS_%s\r\n",
      (unsigned long)current_session.shadow_count, (unsigned long)current_session.shadow_max_cycles,
      (unsigned)current_session.shadow_state.fault, current_session.submit_enabled ? "PRELOAD_ONLY_POWER_LOCKED" : "NO_PWM_WRITE");
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
    const foc_current_timing_t *t = &current_session.timing;
    length = snprintf(text, sizeof(text), "FIRQ1 valid=%u index=%lu stopped=%u cycles=%lu,%lu,%lu,%lu counters=%u,%u,%u,%u kind=C_HANDLER_MARKERS_NOT_APERTURE\r\n",
      t->valid, (unsigned long)t->index, t->stopped, (unsigned long)t->entry, (unsigned long)t->begin,
      (unsigned long)t->plan_end, (unsigned long)t->end_marker,
      t->entry_counter, t->begin_counter, t->plan_counter, t->end_counter);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  }
  length = snprintf(text, sizeof(text), "CU1 units=mA vdda_mv=%lu correction=%u/%u sign=ADC_DELTA historical_gain=1\r\n",
    (unsigned long)current_session.vdda_mv, MOTOR1_CURRENT_CORRECTION_NUMERATOR, MOTOR1_CURRENT_CORRECTION_DENOMINATOR);
  HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  length = snprintf(text, sizeof(text), "FAVMETA1 count=%lu kind=C_VECTOR_PRE_HAL not_aperture=1 not_epoch=1 not_active_ccr=1 adds_probe_cost=1\r\n",
    (unsigned long)current_session.count);
  HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  if (current_session.submit_enabled) {
    length = snprintf(text, sizeof(text), "FPMETA1 submitted=%lu update_seen=%lu fixed_trigger=%u power_locked=1 not_active_readback=1 not_latch_confirmation=1 candidate_window_not_programmed=1 columns=index,period,begin,end,cnt_begin,cnt_end,prepared,update_seen,failed\r\n",
      (unsigned long)current_session.submit_count, (unsigned long)current_session.update_count,
      current_session.stream.window.trigger);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  }
  for (uint32_t i = 0U; i < current_session.count && i < FOC_CURRENT_CAPACITY; ++i) {
    const motor_current_frame_t *f = &current_session.samples[i];
    const foc_current_stamp_t *stamp = &current_session.stamps[i];
    const foc_current_vector_t *v = &current_session.vectors[i];
    const motor_timer_bounds_t *b = &current_session.bounds[i];
    length = snprintf(text, sizeof(text), "FTB1,%lu,%lu,%lu,%lu,%lu,%u\r\n", (unsigned long)i,
      (unsigned long)b->period, (unsigned long)b->earliest, (unsigned long)b->latest,
      (unsigned long)b->width_cycles, b->valid);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
    const foc_bus_record_t *bus = &current_session.bus[i];
    length = snprintf(text, sizeof(text), "FBUS1,%lu,%lu,%u,%lu,%lu,%lu,%lu,%u\r\n", (unsigned long)i,
      (unsigned long)bus->sequence, bus->raw, (unsigned long)bus->vdda_mv, (unsigned long)bus->bus_mv,
      (unsigned long)bus->delivery_begin, (unsigned long)bus->delivery_end, bus->valid);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
    if (current_session.submit_enabled) {
      const foc_current_submit_t *p = &current_session.submit[i];
      length = snprintf(text, sizeof(text), "FPC1,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%u\r\n", (unsigned long)i,
        (unsigned long)p->period, (unsigned long)p->begin, (unsigned long)p->end,
        p->begin_counter, p->end_counter, p->prepared, p->update_seen, p->failed);
      HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
    }
    length = snprintf(text, sizeof(text), "FEP1,%lu,%lu,%lu,%u\r\n", (unsigned long)i,
      (unsigned long)v->hardware_before, (unsigned long)v->hardware_after, v->hardware_valid);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
    length = snprintf(text, sizeof(text), "FBRACKET1,%lu,%lu,%lu,%u,%lu,%lu,%u\r\n", (unsigned long)i,
      (unsigned long)v->cycle, (unsigned long)v->cycle_end, v->counter,
      (unsigned long)v->timer_before, (unsigned long)v->timer_after, v->bracket_valid);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
    length = snprintf(text, sizeof(text), "FAV1,%lu,%lu,%lu,%u,%lu,%lu,%u\r\n", (unsigned long)i,
      (unsigned long)v->period, (unsigned long)v->cycle, v->counter,
      (unsigned long)v->flags1, (unsigned long)v->flags2, v->matched);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
    length = snprintf(text, sizeof(text), "FSTAMP1,%lu,%lu,%u,%u\r\n", (unsigned long)i,
      (unsigned long)stamp->entry_cycle, stamp->entry_counter, stamp->sample_counter);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
    length = snprintf(text, sizeof(text), "FSEG1,%lu,%lu,%lu,%lu\r\n", (unsigned long)i,
      (unsigned long)stamp->entry_cycle, (unsigned long)stamp->safe_cycle, (unsigned long)f->cycle);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
    length = snprintf(text, sizeof(text), "CF1,%lu,%lu,%lu,%u,%u,%ld,%ld,%ld,%u\r\n", (unsigned long)i,
      (unsigned long)f->period_id, (unsigned long)f->cycle, f->raw_u, f->raw_v,
      (long)f->delta_u, (long)f->delta_v, (long)f->delta_w, f->valid);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
    if (current_session.shadow_enabled && f->valid) {
      const motor_pwm_plan_t *s = &current_session.shadow[i];
      length = snprintf(text, sizeof(text), "FS1,%lu,%lu,%lu,%lu,%ld,%ld,%u,%u,%u,%u,%u,%u,%u\r\n",
        (unsigned long)i, (unsigned long)s->source_period, (unsigned long)s->target_period,
        (unsigned long)current_session.shadow_cycles[i], (long)(s->applied_vd * 1000.0f), (long)(s->applied_vq * 1000.0f),
        s->duty[0], s->duty[1], s->duty[2], s->sample.trigger,
        s->sample.ready, s->sample.close, s->valid);
      HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
    }
    motor_current_milliamps_t current;
    motor_current_frame_to_milliamps(f, current_session.vdda_mv, &current);
    length = snprintf(text, sizeof(text), "CI1,%lu,%ld,%ld,%ld,%u\r\n", (unsigned long)i,
      (long)current.u_ma, (long)current.v_ma, (long)current.w_ma, current.valid);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
    motor_foc_observation_t observation;
    motor_foc_observe(f, current_session.vdda_mv, NULL, &observation);
    const int32_t alpha_ma = (int32_t)(observation.alpha * 1000.0f + (observation.alpha >= 0.0f ? 0.5f : -0.5f));
    const int32_t beta_ma = (int32_t)(observation.beta * 1000.0f + (observation.beta >= 0.0f ? 0.5f : -0.5f));
    length = snprintf(text, sizeof(text), "CO1,%lu,%ld,%ld,0,0,%u,%u,%u\r\n", (unsigned long)i,
      (long)alpha_ma, (long)beta_ma, observation.current_valid, observation.dq_valid, (unsigned)observation.angle_source);
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 100U);
  }
  return true;
}
bool foc_current_get_milliamps(motor_current_milliamps_t *current)
{
  if (current == NULL) return false;
  const uint32_t saved = __get_PRIMASK();
  __disable_irq();
  motor_current_frame_t frame;
  foc_current_get_frame(&frame);
  const bool valid = motor_current_frame_to_milliamps(&frame, current_session.vdda_mv, current);
  __set_PRIMASK(saved);
  return valid;
}
bool foc_current_get_observation(const motor_foc_angle_t *angle, motor_foc_observation_t *observation)
{
  if (observation == NULL) return false;
  const uint32_t saved = __get_PRIMASK();
  __disable_irq();
  motor_current_frame_t frame;
  foc_current_get_frame(&frame);
  const uint32_t vdda_mv = current_session.vdda_mv;
  __set_PRIMASK(saved);
  // 三角函数不放在关中断区；发布前重新核对会话及帧时效。
  bool valid = motor_foc_observe(&frame, vdda_mv, angle, observation);
  const uint32_t final_saved = __get_PRIMASK();
  __disable_irq();
  motor_current_frame_t latest;
  valid = foc_current_get_frame(&latest) && valid && latest.cycle == frame.cycle && latest.period_id == frame.period_id;
  if (!valid) *observation = (motor_foc_observation_t){0};
  __set_PRIMASK(final_saved);
  return valid;
}
