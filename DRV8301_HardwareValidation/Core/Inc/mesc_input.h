#ifndef MESC_INPUT_H
#define MESC_INPUT_H
#include "motor_current_frame.h"
#include "motor_pwm_voltage.h"
#include "MESCfoc.h"
typedef enum {MESC_INPUT_REJECTED=0,MESC_INPUT_WARMUP,MESC_INPUT_READY} mesc_input_result_t;
typedef struct {
 uint32_t last_period,last_cycle;
 motor_pwm_voltage_source_t source;
 bool initialized,primed,fault;
} mesc_input_t;
bool mesc_input_init(mesc_input_t *state,motor_pwm_voltage_source_t source);
typedef bool (*mesc_voltage_provider_t)(void *context,const motor_current_milliamps_t *current,
 const motor_pwm_voltage_output_t **voltage);
/* 只准备输入，无观测调用、选角或驱动接口。首次须无电压区间。
 * cycle沿用响应模型时间，不代表ADC孔径；READY不代表角度有效。
 * REJECTED锁存，未来调用者须接入原停桥路径，再显式重新初始化。 */
mesc_input_result_t mesc_input_prepare(mesc_input_t *state,const motor_current_frame_t *frame,
 uint32_t vdda_mv,const motor_pwm_voltage_output_t *voltage,MESC_motor_typedef *motor);
/* 回调只在原始保护及换算通过后执行；同一换算结果供影子电压与MESC复用。 */
mesc_input_result_t mesc_input_prepare_model(mesc_input_t *state,const motor_current_frame_t *frame,
 uint32_t vdda_mv,mesc_voltage_provider_t provider,void *context,MESC_motor_typedef *motor);
#endif
