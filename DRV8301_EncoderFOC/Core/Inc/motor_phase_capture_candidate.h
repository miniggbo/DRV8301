#ifndef MOTOR_PHASE_CAPTURE_CANDIDATE_H
#define MOTOR_PHASE_CAPTURE_CANDIDATE_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#define SEED_FRAMES 512U
#if FOC_SAME_FRAME_DRY
#define MOTOR_PHASE_VALIDATION_POINTS 4U
#else
#define MOTOR_PHASE_VALIDATION_POINTS 8U
#endif
enum {PHASE_REJECT_NONE=0,PHASE_REJECT_INPUT,PHASE_REJECT_INTERVAL,PHASE_REJECT_MAGNITUDE,
 PHASE_REJECT_SEQUENCE,PHASE_REJECT_CAPTURE_SPEED,PHASE_REJECT_CAPTURE_RESIDUAL,
 PHASE_REJECT_MOTION_SPEED,PHASE_REJECT_DIRECTION,PHASE_REJECT_PLL_PHASE,PHASE_REJECT_PLL_SPEED,
 PHASE_REJECT_COUNT};
/* 独立关桥候选状态，不授予驱动或接管资格。 */
typedef struct {
 uint32_t period,cycle,cycles[SEED_FRAMES];
 float phases[SEED_FRAMES],unwrapped,measured,phase,speed;
 unsigned head,count,confirm;
 int direction;
 bool have_previous,seeded;
 uint8_t rejection;
#if PHASE_STREAM_CAPTURE
 uint32_t capture_cycles[SEED_FRAMES],capture_first_cycle;
 float capture_phases[SEED_FRAMES],capture_first_phase;
 float sum_t,sum_p,sum_tt,sum_tp,fit_speed,fit_intercept;
 unsigned capture_count,capture_checked,capture_checks;
#endif
} phase_context_t;
void phase_context_reset(phase_context_t *context);
int phase_context_step(phase_context_t *context,uint32_t period,uint32_t midpoint_cycle,float alpha,float beta,float output[4]);
/* 仅复用同一帧上游计算的幅值，不接受另帧或外部未校验幅值。 */
int phase_context_step_magnitude(phase_context_t *context,uint32_t period,uint32_t midpoint_cycle,float alpha,float beta,float magnitude,float output[4]);
#endif
