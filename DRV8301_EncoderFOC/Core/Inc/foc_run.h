#ifndef FOC_RUN_H
#define FOC_RUN_H
#ifndef FOC_INDUCTANCE_DRY
#define FOC_INDUCTANCE_DRY 0
#endif
#include <stdbool.h>
#include <stdint.h>
#include "mesc_probe_profile.h"
#include "motor_speed_diagnostic.h"
#ifndef FOC_SAME_FRAME_STIMULUS
#define FOC_SAME_FRAME_STIMULUS 0
#endif
#ifndef FOC_SAME_FRAME_LTO
#define FOC_SAME_FRAME_LTO 0
#endif
#ifndef FOC_SPEED20_DIAGNOSTIC
#define FOC_SPEED20_DIAGNOSTIC 0
#endif
#if FOC_SPEED20_DIAGNOSTIC
bool foc_run_arm_speed20(void);
bool foc_run_speed20(bool powered,uint32_t generation);
#if FOC_SPEED30_DIAGNOSTIC
bool foc_run_arm_speed30(void);
bool foc_run_speed30(bool powered,uint32_t generation);
#endif
#endif
#ifndef FOC_RUNTIME_ONLY
#define FOC_RUNTIME_ONLY 0
#endif
#ifndef FOC_RESISTANCE_PROBE
#define FOC_RESISTANCE_PROBE 0
#endif
#ifndef FOC_RESISTANCE_PHASE_MAP
#define FOC_RESISTANCE_PHASE_MAP 0
#endif
#if MESC_BRIDGE_PROBE && (!FOC_RUNTIME_ONLY || !MESC_CONTROL_ADC_DRY || !MESC_CONTROL_PWM_DRY || !MESC_ADC_DRY || MESC_BRIDGE_PWM_DRY || FOC_SAME_FRAME_DRY || FOC_PHASE_CHAIN || FOC_PHASE_CAPTURE || FOC_PHASE_TRACE || FOC_PHASE_BENCH || FOC_RESISTANCE_PROBE || FOC_OBSERVER_LAG_CANDIDATE || FOC_OBSERVER_LAG_POSTSTOP)
#error 实桥候选必须独立运行，禁止混入旧控制或诊断入口
#endif
#if MESC_BRIDGE_ROTATE && !MESC_BRIDGE_PROBE
#error 旋转候选必须使用独立Probe受保护后端
#endif
#if FOC_INDUCTANCE_DRY && (!FOC_RUNTIME_ONLY || FOC_SAME_FRAME_DRY || FOC_PHASE_CHAIN || FOC_PHASE_CAPTURE || FOC_PHASE_TRACE || FOC_PHASE_BENCH || FOC_RESISTANCE_PROBE || FOC_OBSERVER_LAG_CANDIDATE || FOC_OBSERVER_LAG_POSTSTOP)
#error 电感关桥采集必须独立受限构建，禁止与通电或观测实验混用
#endif
#if FOC_RESISTANCE_PHASE_MAP && !FOC_RESISTANCE_PROBE
#error 六方向压降诊断须依附独立定角构建
#endif
#if FOC_RESISTANCE_PHASE_MAP
bool foc_run_arm_resistance_phase_map(void);
bool foc_run_resistance_phase_map(bool powered,uint32_t generation);
#endif
#if FOC_RESISTANCE_PROBE
#if !FOC_RUNTIME_ONLY || FOC_PHASE_CHAIN || FOC_PHASE_CAPTURE || FOC_PHASE_TRACE || FOC_PHASE_BENCH || FOC_OBSERVER_LAG_CANDIDATE || FOC_OBSERVER_LAG_POSTSTOP
#error 定角诊断须使用独立受限构建
#endif
bool foc_run_arm_resistance_probe(void);
bool foc_run_resistance_probe(bool powered,uint32_t generation);
#endif
enum {FOC_RUN_TIMEOUT=1,FOC_RUN_ADC,FOC_RUN_OUTPUT,FOC_RUN_DRIVER,FOC_RUN_CANCEL,
  FOC_RUN_OVERCURRENT,FOC_RUN_MATH,FOC_RUN_TIMING,FOC_RUN_BUS,FOC_RUN_MODEL};
bool foc_run_active(void);
#if MESC_BRIDGE_PROBE
bool foc_run_bridge_arm(void);
bool foc_run_bridge_start(bool powered,uint32_t generation);
#endif
bool foc_run_arm(void);
bool foc_run_arm_rotation(void);
bool foc_run_arm_rotation_200(void);
bool foc_run_arm_rotation_200_250(void);
bool foc_run_arm_rotation_long(void);
bool foc_run_arm_rotation_400(void);
bool foc_run_arm_rotation_faster(void);
bool foc_run_clear(void);
uint32_t foc_run_generation(void);
bool foc_run_start(bool powered,uint32_t generation);
bool foc_run_rotate(bool powered,uint32_t generation);
bool foc_run_rotate_200(bool powered,uint32_t generation);
bool foc_run_rotate_200_250(bool powered,uint32_t generation);
bool foc_run_rotate_long(bool powered,uint32_t generation);
bool foc_run_rotate_400(bool powered,uint32_t generation);
bool foc_run_rotate_faster(bool powered,uint32_t generation);
void foc_run_stop(void);
void foc_run_poll(void);
bool foc_run_adc_irq(void);
void foc_run_period_irq(void);
void foc_run_watchdog_irq(void);
void foc_run_observer_irq(void);
void foc_run_emergency_off(void);
bool foc_run_dump(void);
#if FOC_PHASE_CAPTURE
extern volatile uint32_t phase_capture_dry_request;
#endif
#if FOC_PHASE_BENCH
extern volatile uint32_t phase_bench_request;
bool foc_run_phase_bench(uint32_t generation);
#endif
void foc_run_receive(uint8_t byte);
void foc_run_app(void);
#endif
