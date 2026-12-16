#ifndef MESC_OBSERVER_H
#define MESC_OBSERVER_H
#include "mesc_input.h"
enum {MESC_OBSERVER_SPEED_WINDOW=32};
typedef struct {
 float resistance_ohm,inductance_h,flux_wb,minimum_flux_ratio,minimum_emf_v,emf_tau_s,minimum_hz,maximum_hz;
 uint32_t qualify_frames;
} mesc_observer_config_t;
typedef enum {MESC_OBSERVER_WARMUP=0,MESC_OBSERVER_LOW_SIGNAL,MESC_OBSERVER_QUALIFY,MESC_OBSERVER_VALID,MESC_OBSERVER_FAULT} mesc_observer_status_t;
typedef struct {
 mesc_observer_config_t config;
 mesc_input_t input;
 MESC_motor_typedef motor;
 uint32_t positions[MESC_OBSERVER_SPEED_WINDOW],position;
 uint16_t last_angle;
 uint32_t cycles[MESC_OBSERVER_SPEED_WINDOW],history_count,history_index,good_count;
 float emf_a,emf_b,minimum_flux_square,maximum_flux_square,minimum_emf_square,maximum_step_rate;
 bool initialized,fault,have_angle;
} mesc_observer_t;
typedef struct {
 uint32_t period,cycle;
 /* 实时路径报告平方幅值，避免仅为诊断执行平方根。 */
 float angle,speed_hz,emf_square,flux_square;
 motor_pwm_voltage_source_t source;
 mesc_observer_status_t status;
 bool valid,stop_requested,shadow_only,hardware_qualified;
} mesc_observer_output_t;
/* 初角只是启动种子，不代表已测得转子角；不调用上游通桥初始化。 */
bool mesc_observer_init(mesc_observer_t *state,const mesc_observer_config_t *config,
 motor_pwm_voltage_source_t source,uint16_t initial_angle);
/* 输入拒绝或数学异常锁存停止请求；低信号本身不等于输入故障。
 * 只运行原版MXLEMMING核心，不写PWM，不授予驱动资格。 */
bool mesc_observer_step(mesc_observer_t *state,const motor_current_frame_t *frame,uint32_t vdda_mv,
 const motor_pwm_voltage_output_t *voltage,mesc_observer_output_t *output);
bool mesc_observer_step_model(mesc_observer_t *state,const motor_current_frame_t *frame,uint32_t vdda_mv,
 mesc_voltage_provider_t provider,void *context,mesc_observer_output_t *output);
#endif
