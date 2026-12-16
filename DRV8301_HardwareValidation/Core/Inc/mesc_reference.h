#ifndef MESC_REFERENCE_H
#define MESC_REFERENCE_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
 uint32_t ramp_frames,hold_frames;
 float alignment_a,current_limit_a,target_hz,maximum_hz,kp_hz,ki_hz,slew_a_s;
} mesc_reference_config_t;
typedef struct {
 mesc_reference_config_t config,prepared;
 float d,q,integral_q;
 uint32_t alignment_index;
 bool initialized,have_alignment,tracking,fault;
} mesc_reference_t;
bool mesc_reference_init(mesc_reference_t *state,const mesc_reference_config_t *config);
bool mesc_reference_align(mesc_reference_t *state,uint32_t frame,float *d,float *q);
/* 仅在实际选角交接帧后，以已旋转的引用播种，不重置电流PI积分。 */
bool mesc_reference_enter(mesc_reference_t *state,float d,float q,float speed_hz);
bool mesc_reference_step(mesc_reference_t *state,float speed_hz,float dt,float *d,float *q);
#endif
