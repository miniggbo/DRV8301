#ifndef MOTOR_PHASE_TRACE_H
#define MOTOR_PHASE_TRACE_H
#include <stdbool.h>
#include <stdint.h>
#ifndef FOC_PHASE_TRACE_LONG
#define FOC_PHASE_TRACE_LONG 0
#endif
#if FOC_PHASE_TRACE_LONG
#define MOTOR_PHASE_TRACE_DEPTH 8192U
bool motor_phase_trace_trigger_ready(uint32_t period,uint32_t hold_period);
#else
#define MOTOR_PHASE_TRACE_DEPTH 2048U
#endif
typedef struct {
 uint32_t period,cycle,end_cycle,applied_period,bus_mv;
 float raw_alpha,raw_beta,filtered_alpha,filtered_beta,magnitude;
 float current_alpha,current_beta,voltage_alpha,voltage_beta;
 uint16_t compare[3];
 uint8_t sign_mask,reserved;
} motor_phase_trace_record_t;
typedef struct {
 uint32_t count,trigger_period,anchor_cycle,anchor_period,skipped;
 uint8_t source;
 bool frozen,complete;
} motor_phase_trace_meta_t;
void motor_phase_trace_reset(void);
void motor_phase_trace_push(const motor_phase_trace_record_t *record,uint32_t capture_begin,uint8_t source,bool trigger);
const motor_phase_trace_meta_t *motor_phase_trace_meta(void);
bool motor_phase_trace_get(unsigned index,motor_phase_trace_record_t *record);
#endif
