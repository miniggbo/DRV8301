#ifndef MESC_BRIDGE_BENCH_H
#define MESC_BRIDGE_BENCH_H
#include <stdint.h>
#include <stdbool.h>
typedef struct {
 uint32_t frames,track_frames,source_changes,maximum_cycles,maximum_track_cycles;
 unsigned failed_stage,fault_reason;
 bool passed;
} mesc_bridge_bench_result_t;
/* 仅关桥逻辑基准：模拟桥记录和解析磁链激励，不能作为实桥或接管证据。 */
bool mesc_bridge_bench_run(uint32_t (*clock_read)(void),bool (*power_locked)(void),mesc_bridge_bench_result_t *result);
#endif
