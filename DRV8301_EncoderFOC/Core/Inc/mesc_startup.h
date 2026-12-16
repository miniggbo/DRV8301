#ifndef MESC_STARTUP_H
#define MESC_STARTUP_H
#include "mesc_observer.h"
#include "motor_foc_frame_transfer.h"
typedef enum {MESC_STARTUP_ALIGN=0,MESC_STARTUP_OPEN,MESC_STARTUP_BLEND,MESC_STARTUP_TRACK,MESC_STARTUP_STOPPED,MESC_STARTUP_FAULT} mesc_startup_stage_t;
typedef struct {
 /* maximum_frames是整轮会话上限，包含TRACK，保持受限试验自动停止。 */
 uint32_t align_frames,maximum_frames,confirm_frames,blend_frames;
 float target_hz,acceleration_hz_s,minimum_hz,maximum_hz,maximum_speed_error_hz;
 float maximum_phase_error,maximum_correction_step,current_limit,voltage_limit;
} mesc_startup_config_t;
typedef struct {
 mesc_startup_config_t config;
 MESC_motor_typedef command;
 motor_pwm_voltage_source_t source;
 mesc_startup_stage_t stage;
 uint32_t frames,confirm_count,blend_count,last_period,last_cycle;
 float speed_hz,step_fraction,correction,last_angle;
 int direction;
 bool initialized,have_frame;
} mesc_startup_t;
typedef struct {
 uint32_t period,cycle;
 float angle,correction_delta;
 motor_foc_frame_vectors_t vectors;
 mesc_startup_stage_t stage;
 bool valid,source_changed,stop_requested,shadow_only,drive_authorized;
} mesc_startup_output_t;
bool mesc_startup_init(mesc_startup_t *state,const mesc_startup_config_t *config,
 motor_pwm_voltage_source_t source,uint16_t initial_angle);
/* 仅角度及坐标衔接影子结果；调用方须携带上帧PI/参考状态。
 * TRACK只用估角，不再依赖指令角。渐变后失锁必须停止，不自动重试。
 * 不写实际PI、PWM或控制入口；结果不能用作硬件授权。 */
bool mesc_startup_step(mesc_startup_t *state,uint32_t period,uint32_t cycle,
 const mesc_observer_output_t *observer,const motor_foc_frame_vectors_t *vectors,mesc_startup_output_t *output);
/* 独立旋转候选只允许ALIGN/OPEN；观测结果不能触发混合或接管。 */
bool mesc_startup_step_command(mesc_startup_t *state,uint32_t period,uint32_t cycle,
 const mesc_observer_output_t *observer,const motor_foc_frame_vectors_t *vectors,mesc_startup_output_t *output);
bool mesc_startup_poll(mesc_startup_t *state,uint32_t cycle,mesc_startup_output_t *output);
#endif
