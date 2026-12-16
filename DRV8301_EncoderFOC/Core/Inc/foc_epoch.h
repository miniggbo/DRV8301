#ifndef FOC_EPOCH_H
#define FOC_EPOCH_H
#include <stdbool.h>
#include <stdint.h>
#ifndef FOC_ENABLE_TRIGGER_PROBE
#if defined(FOC_ENABLE_SYNTHETIC_BENCH) && FOC_ENABLE_SYNTHETIC_BENCH
#define FOC_ENABLE_TRIGGER_PROBE 0
#else
#define FOC_ENABLE_TRIGGER_PROBE 1
#endif
#endif
typedef struct {
  uint32_t pulse_before,pulse_after,elapsed;
  uint16_t counter_before,counter_after;
  bool valid;
} foc_epoch_trigger_t;
/* TIM2独占计数TIM1更新事件，无引脚、DMA或中断。
 * 只核对硬件周期计数，不证明ADC孔径或CCR锁存。
 * 启动前TIM1须停止，两桥输出关闭；清理时调用者先停止TIM1。 */
bool foc_epoch_start(void);
bool foc_epoch_snapshot(uint32_t *period);
void foc_epoch_stop(void);
/* 仅停桥探针：TIM5计同源OC4触发，TIM2复位计时；不覆盖编码器资源。 */
bool foc_epoch_start_trigger(void);
bool foc_epoch_trigger_read(foc_epoch_trigger_t *record);
#endif
