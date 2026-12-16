#ifndef MOTOR_FOC_SAME_FRAME_STIMULUS_H
#define MOTOR_FOC_SAME_FRAME_STIMULUS_H
#include "motor_pwm_voltage.h"
/* 仅关桥阶段覆盖，保留原区间标签，不授予实测或硬件资格。 */
bool motor_foc_same_frame_stimulus(motor_pwm_voltage_output_t *voltage,float midpoint_angle,float speed);
#endif
