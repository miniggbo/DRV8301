#ifndef MESC_CONTROL_H
#define MESC_CONTROL_H
#include "mesc_startup.h"
#include "motor_pwm_plan.h"
#include "motor_pwm_execution.h"
typedef struct {
 mesc_observer_config_t observer;
 mesc_startup_config_t startup;
 motor_current_pi_config_t pi;
 motor_pwm_config_t pwm;
 float reference_d,reference_q;
 uint16_t initial_angle;
} mesc_control_config_t;
typedef struct {
 mesc_observer_t observer;
 mesc_startup_t startup;
 motor_current_pi_t pi;
 motor_pwm_execution_t execution;
 motor_pwm_config_t pwm;
 float reference_d,reference_q;
 unsigned input_mode;
 bool initialized,fault,stopped;
} mesc_control_t;
typedef struct {
 motor_pwm_plan_t plan;
 motor_foc_angle_t angle;
 mesc_startup_stage_t stage;
 uint32_t compute_cycles;
 float observer_speed_hz;
 bool valid,saturated,source_changed,stop_requested,shadow_only,drive_authorized,observer_valid;
} mesc_control_output_t;
bool mesc_control_init(mesc_control_t *state,const mesc_control_config_t *config,motor_pwm_voltage_source_t source);
/* 电流只在输入层换算；参考与积分随额外角差旋转，三角量在同帧共用。
 * now与frame同一时间域；clock只量本次CPU耗时，可用于合成时间戳测试。
 * 只返回下一周期影子计划，不写CCR/MOE，不提供任何驱动授权。 */
bool mesc_control_step(mesc_control_t *state,const motor_current_frame_t *frame,uint32_t vdda,
 const motor_pwm_voltage_output_t *voltage,const motor_current_pi_bus_t *bus,uint32_t now,
 uint32_t (*clock_read)(void),mesc_control_output_t *output);
bool mesc_control_poll(mesc_control_t *state,uint32_t now,mesc_control_output_t *output);
/* 只清理数学状态；调用方仍须执行硬件关断。普通停止不能清除故障。 */
bool mesc_control_stop(mesc_control_t *state,mesc_control_output_t *output);
bool mesc_control_abort(mesc_control_t *state,mesc_control_output_t *output);
/* 与直接电压入口同会话不得混用。执行记录的current字段忽略，电流取本帧raw。
 * bus必须与record的电压和bus_begin来自同一快照；连续性/装载确认仍由平台提供。
 * 停桥后重启须重新init；EXECUTION_MODEL来源也不等于实测端电压。 */
bool mesc_control_step_execution(mesc_control_t *state,const motor_current_frame_t *frame,uint32_t vdda,
 const motor_pwm_execution_input_t *execution,const motor_current_pi_bus_t *bus,uint32_t now,
 uint32_t (*clock_read)(void),mesc_control_output_t *output);
#endif
