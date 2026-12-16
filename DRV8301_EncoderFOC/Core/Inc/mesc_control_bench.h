#ifndef MESC_CONTROL_BENCH_H
#define MESC_CONTROL_BENCH_H
#include "mesc_control.h"
typedef struct {
 uint32_t trajectory_frames,execution_frames,track_frames,saturated_frames,source_changes,maximum_cycles;
 bool passed;
} mesc_control_bench_result_t;
/* 合成输入及执行确认仅供关桥计时，不具有真实提交资格。 */
bool mesc_control_bench_run(uint32_t (*clock_read)(void),bool (*power_locked)(void),mesc_control_bench_result_t *result);
#endif
