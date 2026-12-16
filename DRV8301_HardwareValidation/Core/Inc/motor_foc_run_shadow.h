#ifndef MOTOR_FOC_RUN_SHADOW_H
#define MOTOR_FOC_RUN_SHADOW_H
#include "motor_foc_startup.h"
#include "motor_pwm_voltage.h"
#if FOC_PHASE_TRACE && !FOC_PHASE_CAPTURE
#error 相位冻结须使用受限旁路采集配置
#endif
#if FOC_PHASE_CAPTURE && (!FOC_PHASE_CHAIN || !FOC_RUNTIME_ONLY || FOC_PHASE_BENCH || FOC_OBSERVER_LAG_CANDIDATE || !FOC_OBSERVER_LAG_POSTSTOP)
#error 受限旁路采集配置不完整或与关桥实验冲突
#endif
#if FOC_PHASE_CHAIN
#if (!FOC_OBSERVER_LAG_CANDIDATE && !FOC_PHASE_CAPTURE) || !PHASE_STREAM_CAPTURE
#error 分帧PLL须明确选择关桥硬锁或受限旁路采集，并使用流式实现
#endif
#include "motor_phase_capture_candidate.h"
#endif
#ifndef MOTOR_FOC_RUN_FILTER_HZ
#define MOTOR_FOC_RUN_FILTER_HZ 50U
#endif
#ifndef MOTOR_FOC_RUN_SPEED_WINDOW
#define MOTOR_FOC_RUN_SPEED_WINDOW 8U
#endif
#ifndef FOC_OBSERVER_LAG_CANDIDATE
#define FOC_OBSERVER_LAG_CANDIDATE 0
#endif
#ifndef FOC_OBSERVER_LAG_POSTSTOP
#define FOC_OBSERVER_LAG_POSTSTOP 0
#endif
#if FOC_OBSERVER_LAG_CANDIDATE && FOC_OBSERVER_LAG_POSTSTOP
#error "实时补偿实验与停机诊断必须独立构建"
#endif
#if FOC_OBSERVER_LAG_CANDIDATE
#include "motor_bemf_lag.h"
#endif
typedef struct {
  motor_foc_startup_t startup;
  motor_bemf_model_t model;
  motor_bemf_pll_t pll;
#if FOC_PHASE_CHAIN
  phase_context_t phase_context;
#endif
  float filter_alpha,filter_beta;
  uint32_t filter_width;
  bool initialized,filter_seeded;
} motor_foc_run_shadow_t;
typedef struct {
  motor_bemf_model_output_t raw,filtered;
  motor_bemf_pll_output_t pll;
#if FOC_PHASE_CHAIN
  uint8_t phase_rejection;
#if FOC_PHASE_TRACE
  uint32_t phase_capture_begin_cycle;
#endif
#endif
#if FOC_OBSERVER_LAG_CANDIDATE && !FOC_PHASE_CHAIN
  motor_bemf_lag_output_t lag;
#endif
} motor_foc_run_observer_output_t;
bool motor_foc_run_shadow_init(motor_foc_run_shadow_t *state,int direction);
bool motor_foc_run_shadow_init_duration(motor_foc_run_shadow_t *state,int direction,unsigned duration_ms);
/* 固定COMMAND来源，旁路PLL候选永不传给选角器。 */
bool motor_foc_run_angle(motor_foc_run_shadow_t *state,const motor_current_frame_t *frame,motor_foc_angle_t *angle);
/* 原PLL角保持未补偿；可选lag仅为独立名义补偿诊断，不回写原PLL或选角器。 */
bool motor_foc_run_observe(motor_foc_run_shadow_t *state,const motor_current_frame_t *frame,
  const motor_foc_observation_t *current,const motor_pwm_voltage_output_t *voltage,motor_foc_run_observer_output_t *output);
#endif
