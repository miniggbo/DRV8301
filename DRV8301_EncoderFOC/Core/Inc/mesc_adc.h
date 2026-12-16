#ifndef MESC_ADC_H
#define MESC_ADC_H
#include "motor_inductance_capture.h"
#include "motor_foc_observation.h"
#include "motor_pwm_plan.h"
#include "motor_pwm_execution.h"
typedef struct {uint32_t records,math_frames,low_frames,valid_frames,stage,plans,math_max,saturated;bool fault;uint16_t model_deadtime_ticks,model_soft_current_ma;uint32_t open_frames,command_millihz;} mesc_adc_result_t;
/* 仅MESC_ADC_DRY构建替换原采集回调；真实电流、合成影子电压，无输出授权。 */
void mesc_adc_reset(void);
bool mesc_adc_push(const motor_inductance_record_t *record);
bool mesc_adc_observe(const motor_current_frame_t *frame,uint32_t vdda,const motor_foc_angle_t *angle,motor_foc_observation_t *output);
unsigned mesc_adc_math_frames(void);
/* 仅在停止后用于报告，不作为实时控制资格。 */
void mesc_adc_result(mesc_adc_result_t *result);
/* 仅关桥CCR验证：同帧电流须来自私有缓存；执行模型仍标记SYNTHETIC。 */
bool mesc_adc_plan(const motor_current_frame_t *frame,uint32_t vdda,const motor_pwm_execution_input_t *execution,
 const motor_current_pi_bus_t *bus,uint32_t now,motor_pwm_plan_t *plan);
unsigned mesc_adc_record_count(void);
/* 新桥关桥入口结束时清理数学计划；不操作硬件，硬件已由原入口先关断。 */
void mesc_adc_finish(uint32_t reason);
/* 只读许可：仅第一条真实OFF中性计划可用于首次开启。 */
bool mesc_adc_can_open(uint32_t period,const uint16_t compare[3]);
#endif
