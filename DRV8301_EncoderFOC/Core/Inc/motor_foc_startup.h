#ifndef MOTOR_FOC_STARTUP_H
#define MOTOR_FOC_STARTUP_H
#include "motor_foc_handover.h"
typedef struct {
  motor_foc_handover_config_t handover;
  uint32_t align_frames,maximum_frames;
  float initial_angle,target_speed,acceleration;
} motor_foc_startup_config_t;
typedef struct {
  motor_foc_startup_config_t config;
  motor_foc_handover_t handover;
  uint32_t frames,period,cycle;
  float angle,speed;
  bool initialized,have_frame,fault;
} motor_foc_startup_t;
typedef struct {
  motor_foc_angle_t command;
  motor_foc_handover_output_t selection;
  float speed;
} motor_foc_startup_output_t;
bool motor_foc_startup_init(motor_foc_startup_t *state,const motor_foc_startup_config_t *config);
/* 仅影子轨迹，无驱动接口；输入须对应连续有效电流帧。
 * 速度/加速度单位电角rad/s、rad/s²，保持初角不代表已经物理对齐。 */
bool motor_foc_startup_step(motor_foc_startup_t *state,uint32_t period,uint32_t cycle,
  const motor_bemf_pll_output_t *observer,motor_foc_startup_output_t *output);
/* 同会话不与step混用；初始化后配置不变，仅推进指令轨迹，不调用角度交接器。 */
bool motor_foc_startup_command_step(motor_foc_startup_t *state,uint32_t period,uint32_t cycle,motor_foc_angle_t *angle);
#endif
