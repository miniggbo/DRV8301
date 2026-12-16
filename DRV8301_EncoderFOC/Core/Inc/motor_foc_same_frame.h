#ifndef MOTOR_FOC_SAME_FRAME_H
#define MOTOR_FOC_SAME_FRAME_H
#include "motor_foc_shadow.h"
#include "motor_foc_run_shadow.h"
#include "motor_pwm_execution.h"
#define MOTOR_FOC_REFERENCE_BLEND_FRAMES 2000U
typedef struct {
  motor_foc_handover_t handover;
  float reference_d,reference_q,command_reference,correction;
  float reference_start_d,reference_start_q;
  unsigned reference_blend;
  unsigned fault;
  bool initialized,have_reference;
} motor_foc_same_frame_t;
typedef struct {
  motor_foc_shadow_output_t control;
  motor_foc_run_observer_output_t observer;
  motor_pwm_voltage_output_t voltage;
  motor_foc_handover_output_t selection;
  motor_foc_angle_t command;
  bool valid;
} motor_foc_same_frame_output_t;
bool motor_foc_same_frame_init(motor_foc_same_frame_t *state);
/* 仅独立关桥构建：使用本帧电流和已执行计划，输出始终是影子规划。 */
bool motor_foc_same_frame_step(motor_foc_same_frame_t *state,motor_foc_shadow_t *control,
  motor_foc_run_shadow_t *rotation,motor_pwm_execution_t *execution,const motor_current_frame_t *frame,
  uint32_t vdda_mv,const motor_current_pi_bus_t *bus,const motor_pwm_execution_input_t *applied,
  float reference,uint32_t now,motor_foc_same_frame_output_t *out);
#endif
