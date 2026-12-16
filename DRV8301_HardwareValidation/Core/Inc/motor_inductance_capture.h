#ifndef MOTOR_INDUCTANCE_CAPTURE_H
#define MOTOR_INDUCTANCE_CAPTURE_H
#include <stdbool.h>
#include <stdint.h>
#define MOTOR_INDUCTANCE_RECORDS 256U
#if DRV8301_INJECTION_WINDOW_DRY
#if !FOC_INDUCTANCE_DRY || !DRV8301_GAIN_VERIFY_DRY
#error "连续注流记录须使用硬锁关桥增益验证版"
#endif
#define MOTOR_INDUCTANCE_STRIDE 6000U
#define MOTOR_INDUCTANCE_MAX_MS (MOTOR_INDUCTANCE_RECORDS * MOTOR_INDUCTANCE_STRIDE / 20U)
#else
#define MOTOR_INDUCTANCE_STRIDE 1U
#define MOTOR_INDUCTANCE_MAX_MS 200U
#endif
typedef struct {
 uint32_t period,frame_cycle,applied_period,bus_mv,bus_begin,bus_end;
 uint16_t raw_u,raw_v,offset_u,offset_v,vdda_mv,counter,compare[3];
 uint8_t source,applied_valid,submitted_valid,sign_mask;
} motor_inductance_record_t;
void motor_inductance_capture_reset(void);
bool motor_inductance_capture_push(const motor_inductance_record_t *record);
unsigned motor_inductance_capture_count(void);
bool motor_inductance_capture_fault(void);
void motor_inductance_capture_finish(uint32_t reason);
bool motor_inductance_capture_complete(void);
uint32_t motor_inductance_capture_reason(void);
bool motor_inductance_capture_get(unsigned index,motor_inductance_record_t *record);
#endif
