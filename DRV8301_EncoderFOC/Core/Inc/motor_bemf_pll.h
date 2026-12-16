#ifndef MOTOR_BEMF_PLL_H
#define MOTOR_BEMF_PLL_H
#include "motor_bemf_track.h"
typedef struct {
  motor_bemf_track_config_t track;
  float kp, ki, maximum_phase_error;
  uint32_t confirm_frames;
} motor_bemf_pll_config_t;
typedef struct {
  uint32_t period, midpoint_cycle;
  float angle, speed, phase_error;
  motor_bemf_voltage_source_t source;
  motor_bemf_track_status_t status;
  bool valid:1, hardware_qualified:1;
  uint8_t speed_rejection:2;
  uint8_t rejection;
} motor_bemf_pll_output_t;
typedef struct {
  motor_bemf_pll_config_t config;
  motor_bemf_pll_config_t prepared_config;
  motor_bemf_track_t track;
  float angle, speed;
  uint32_t width, confirm_count;
  bool initialized, seeded;
} motor_bemf_pll_t;
/* kp单位s^-1，ki单位s^-2，残差单位rad。配置不在活动状态下修改。 */
bool motor_bemf_pll_init(motor_bemf_pll_t *state,const motor_bemf_pll_config_t *config);
/* 仅离线影子PLL；角度仍是区间中点近似，速度为积分状态，不作PWM时刻预测。
 * 原始方向资格和PLL残差均须通过；失败清状态并预热，候选不授权硬件。
 * 不包含前置EMF滤波；有限合成测试不能替代实机参数和噪声验证。 */
bool motor_bemf_pll_step(motor_bemf_pll_t *state,const motor_bemf_model_output_t *input,
  motor_bemf_pll_output_t *output);
/* 初始化已校验配置，逐帧比较缓存配置；任何配置改动仍清状态拒绝。 */
bool motor_bemf_pll_step_prepared(motor_bemf_pll_t *state,const motor_bemf_model_output_t *input,
  motor_bemf_pll_output_t *output);
bool motor_bemf_pll_step_windowed_prepared(motor_bemf_pll_t *state,const motor_bemf_model_output_t *input,
  motor_bemf_pll_output_t *output);
#endif
