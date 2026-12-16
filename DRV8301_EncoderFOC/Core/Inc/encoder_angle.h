#ifndef ENCODER_ANGLE_H
#define ENCODER_ANGLE_H
#include "mt6701_frame.h"
typedef struct {uint8_t pole_pairs;int8_t direction;uint16_t zero_raw,max_step;uint32_t max_interval_cycles,max_age_cycles;bool calibrated;} encoder_angle_config_t;
typedef struct {encoder_angle_config_t config;uint32_t sequence,cycle;uint16_t raw;int32_t last_step;bool initialized,have_sample,fault;} encoder_angle_t;
typedef struct {uint16_t mechanical_raw,electrical_ticks;float mechanical_radians,electrical_radians;bool mechanical_valid,electrical_valid,drive_authorized;} encoder_angle_output_t;
bool encoder_angle_init(encoder_angle_t *s,const encoder_angle_config_t *c);
/* 相邻新样本间隔允许等于截止；get读取旧样本年龄达到截止即拒绝。 */
bool encoder_angle_push(encoder_angle_t *s,const uint8_t bytes[3],uint32_t sequence,uint32_t cycle);
bool encoder_angle_get(encoder_angle_t *s,uint32_t now,encoder_angle_output_t *out);
#endif
