#ifndef MESC_BENCH_H
#define MESC_BENCH_H
#include "mesc_startup.h"
typedef struct {uint32_t frames,track_frames,maximum_cycles;bool passed;} mesc_bench_result_t;
/* 仅合成关桥计时：时钟与关桥检查由平台提供，不输出任何驱动请求。 */
bool mesc_bench_run(uint32_t (*clock_read)(void),bool (*power_locked)(void),mesc_bench_result_t *result);
#endif
