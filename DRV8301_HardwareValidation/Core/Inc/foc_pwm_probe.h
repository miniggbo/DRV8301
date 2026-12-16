#ifndef FOC_PWM_PROBE_H
#define FOC_PWM_PROBE_H
#include <stdbool.h>
#include <stdint.h>
enum {FOC_PWM_PROBE_REFUSED=1,FOC_PWM_PROBE_ADC,FOC_PWM_PROBE_UPDATE,FOC_PWM_PROBE_TIMEOUT,
  FOC_PWM_PROBE_SAFETY,FOC_PWM_PROBE_WIDTH,FOC_PWM_PROBE_RESTORE};
typedef struct {
  uint32_t cycle,total,measured;
  uint16_t expected,counter;
  uint8_t channel,index;
  bool valid;
} foc_pwm_probe_record_t;
typedef struct {
  foc_pwm_probe_record_t records[18];
  uint32_t reason,count;
  bool restored;
} foc_pwm_probe_result_t;
/* 两桥关闭，短时独占TIM2；只验证内部OCREF计数，不授予门极/孔径/运行资格。 */
bool foc_pwm_probe_run(foc_pwm_probe_result_t *result);
#endif
