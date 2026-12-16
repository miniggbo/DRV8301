#ifndef MESC_CURRENT_REUSE_H
#define MESC_CURRENT_REUSE_H
#include "mesc_observer.h"
#include "mesc_control.h"
#include "mesc_bridge.h"
/* 仅关桥ADC内部复用原保护入口的同帧换算；不得接收外部预换算数据。 */
typedef bool (*mesc_current_reuse_t)(void *context,const motor_current_frame_t *frame,uint32_t vdda,
 motor_current_milliamps_t *current);
mesc_input_result_t mesc_input_prepare_reused(mesc_input_t *state,const motor_current_frame_t *frame,uint32_t vdda,
 mesc_current_reuse_t current,mesc_voltage_provider_t voltage,void *context,MESC_motor_typedef *motor);
bool mesc_observer_step_reused(mesc_observer_t *state,const motor_current_frame_t *frame,uint32_t vdda,
 mesc_current_reuse_t current,mesc_voltage_provider_t voltage,void *context,mesc_observer_output_t *output);
bool mesc_control_step_execution_reused(mesc_control_t *state,const motor_current_frame_t *frame,uint32_t vdda,
 const motor_pwm_execution_input_t *execution,const motor_current_pi_bus_t *bus,uint32_t now,
 uint32_t (*clock_read)(void),mesc_current_reuse_t current,void *context,mesc_control_output_t *output);
bool mesc_bridge_step_reused(mesc_bridge_t *state,const motor_current_frame_t *frame,uint32_t vdda,
 const motor_pwm_execution_input_t *execution,const motor_current_pi_bus_t *bus,uint32_t now,
 uint32_t (*clock_read)(void),mesc_current_reuse_t current,void *context,mesc_bridge_output_t *output);
#endif
