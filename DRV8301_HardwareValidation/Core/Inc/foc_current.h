#ifndef FOC_CURRENT_H
#define FOC_CURRENT_H
#include "motor_current_frame.h"
#include "motor_foc_observation.h"
#ifndef FOC_ENABLE_SYNTHETIC_BENCH
#define FOC_ENABLE_SYNTHETIC_BENCH 0
#endif
enum {
  FOC_CURRENT_TIMEOUT = 1U, FOC_CURRENT_ADC = 2U, FOC_CURRENT_OUTPUT = 3U,
  FOC_CURRENT_DRIVER = 4U, FOC_CURRENT_CANCEL = 5U, FOC_CURRENT_OVERCURRENT = 6U, FOC_CURRENT_SHADOW = 7U,
  FOC_CURRENT_TIMING = 8U
};
bool foc_current_dry_start(void);
bool foc_current_shadow_start(void);
/* 只在功率输出锁定时写三相预装载；不启用输出，不写CCR4。 */
bool foc_current_submit_start(void);
/* 32帧同源触发锚点探针，无PI/提交，仍关闭功率输出。 */
bool foc_current_trigger_start(void);
bool foc_current_shadow_benchmark(void);
bool foc_current_active(void);
bool foc_current_get_frame(motor_current_frame_t *frame);
bool foc_current_get_milliamps(motor_current_milliamps_t *current);
bool foc_current_get_observation(const motor_foc_angle_t *angle, motor_foc_observation_t *observation);
void foc_current_adc_irq(void);
/* 仅消费诊断会话的正常双注入帧，其他事件交回HAL。 */
bool foc_current_adc_fast_irq(void);
/* HAL处理前的C路径探针，不代表ADC孔径或硬件周期起点。 */
void foc_current_adc_vector_enter(void);
void foc_current_period_irq(void);
void foc_current_poll(void);
void foc_current_stop(void);
bool foc_current_dump(void);
#endif
