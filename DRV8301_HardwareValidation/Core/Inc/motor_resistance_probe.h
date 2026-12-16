#ifndef MOTOR_RESISTANCE_PROBE_H
#define MOTOR_RESISTANCE_PROBE_H
#include <stdbool.h>
#include <stdint.h>
#ifndef FOC_RESISTANCE_PHASE_MAP
#define FOC_RESISTANCE_PHASE_MAP 0
#endif
#if FOC_RESISTANCE_PHASE_MAP
#define MOTOR_RESISTANCE_PROBE_FRAMES 192000U
#define MOTOR_RESISTANCE_PROBE_RECORDS 756U
#define MOTOR_RESISTANCE_PROBE_PLATFORM 16000U
#define MOTOR_RESISTANCE_PROBE_SAMPLE_START 12000U
#else
#define MOTOR_RESISTANCE_PROBE_FRAMES 120000U
#define MOTOR_RESISTANCE_PROBE_RECORDS 378U
#define MOTOR_RESISTANCE_PROBE_PLATFORM 20000U
#define MOTOR_RESISTANCE_PROBE_SAMPLE_START 16000U
#endif
typedef struct {
 uint32_t period,begin_cycle,end_cycle,applied_period,bus_mv;
 uint16_t compare[3];
 float current[3];
#if FOC_RESISTANCE_PHASE_MAP
 float command_angle;
 float current_start[3],current_end[3];
 uint8_t sign_mask;
#endif
 uint8_t source;
 bool valid,saturated;
} motor_resistance_probe_input_t;
typedef struct {
 motor_resistance_probe_input_t input;
 float ideal_alpha,ideal_beta,reference;
 uint8_t stage;
} motor_resistance_probe_record_t;
void motor_resistance_probe_reset(void);
float motor_resistance_probe_reference(uint32_t frame);
#if FOC_RESISTANCE_PHASE_MAP
float motor_resistance_probe_angle(uint32_t frame);
#endif
bool motor_resistance_probe_sample_due(uint32_t frame);
bool motor_resistance_probe_push(const motor_resistance_probe_input_t *input);
unsigned motor_resistance_probe_count(void);
bool motor_resistance_probe_get(unsigned index,motor_resistance_probe_record_t *record);
#endif
