#ifndef MOTOR_FOC_FRAME_TRANSFER_H
#define MOTOR_FOC_FRAME_TRANSFER_H
#include <stdbool.h>
typedef struct {
 float reference_d,reference_q,integral_d,integral_q;
} motor_foc_frame_vectors_t;
/* 仅额外坐标校正，不包含正常电角度推进；纯软件、无驱动授权。 */
bool motor_foc_frame_transfer(const motor_foc_frame_vectors_t *input,float correction_delta,
 float current_limit,float voltage_limit,motor_foc_frame_vectors_t *output);
#endif
