#ifndef MOTOR_FOC_HANDOVER_H
#define MOTOR_FOC_HANDOVER_H
#include "motor_foc_observation.h"
#include "motor_bemf_pll.h"
typedef enum {
  MOTOR_FOC_HANDOVER_OPENLOOP=0,
  MOTOR_FOC_HANDOVER_CONFIRM,
  MOTOR_FOC_HANDOVER_BLEND,
  MOTOR_FOC_HANDOVER_ESTIMATE,
  MOTOR_FOC_HANDOVER_FAULT
} motor_foc_handover_stage_t;
typedef struct {
  uint32_t core_hz,period_cycles,jitter_cycles,maximum_age_cycles,confirm_frames,blend_frames;
  float minimum_speed,maximum_speed,maximum_speed_error,maximum_phase_error,maximum_correction_step;
} motor_foc_handover_config_t;
typedef struct {
  motor_foc_handover_config_t config,prepared_config;
  motor_foc_handover_stage_t stage;
  motor_bemf_voltage_source_t source;
  uint32_t period,cycle,confirm_count,blend_count;
  float correction,last_angle;
#if FOC_SAME_FRAME_DRY
  int direction;
#endif
  bool initialized,have_frame;
} motor_foc_handover_t;
typedef struct {
  motor_foc_angle_t angle;
  motor_foc_handover_stage_t stage;
  bool valid,source_changed,stop_requested,shadow_only,hardware_qualified;
} motor_foc_handover_output_t;
bool motor_foc_handover_init(motor_foc_handover_t *state,const motor_foc_handover_config_t *config);
/* 仅影子角度选择；开环输入须持续更新，速度单位电角rad/s。
 * 区间中点角作有限年龄的恒速模型预测，不代表物理孔径或PWM执行角。
 * 混合后失锁锁存停桥请求；source_changed要求调用者另行完成PI积分衔接。
 * 不写PWM、不授权驱动，hardware_qualified恒false。 */
bool motor_foc_handover_step(motor_foc_handover_t *state,const motor_foc_angle_t *command,
  float command_speed,const motor_bemf_pll_output_t *observer,motor_foc_handover_output_t *output);
/* 初始化后配置逐字一致才复用配置资格，动态输入与故障出口仍共用原实现。 */
bool motor_foc_handover_step_prepared(motor_foc_handover_t *state,const motor_foc_angle_t *command,
  float command_speed,const motor_bemf_pll_output_t *observer,motor_foc_handover_output_t *output);
#if FOC_SAME_FRAME_DRY
/* 仅关桥候选：估计阶段仅复用command的周期/时标，方向在进入时锁定。 */
bool motor_foc_handover_step_tracking_prepared(motor_foc_handover_t *state,const motor_foc_angle_t *command,
  float command_speed,const motor_bemf_pll_output_t *observer,motor_foc_handover_output_t *output);
#endif
#endif
