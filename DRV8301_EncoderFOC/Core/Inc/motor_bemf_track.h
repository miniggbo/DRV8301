#ifndef MOTOR_BEMF_TRACK_H
#define MOTOR_BEMF_TRACK_H
#include "motor_bemf_model.h"
#define MOTOR_BEMF_SPEED_WINDOW_FRAMES 8U
typedef enum {
  MOTOR_BEMF_TRACK_INVALID=0,
  MOTOR_BEMF_TRACK_WARMUP=1,
  MOTOR_BEMF_TRACK_CANDIDATE=2
} motor_bemf_track_status_t;
typedef enum {
  MOTOR_BEMF_REJECT_NONE=0,
  MOTOR_BEMF_REJECT_TRACK_INPUT,
  MOTOR_BEMF_REJECT_INTERVAL,
  MOTOR_BEMF_REJECT_MAGNITUDE,
  MOTOR_BEMF_REJECT_SEQUENCE,
  MOTOR_BEMF_REJECT_TRACK_SPEED,
  MOTOR_BEMF_REJECT_DIRECTION,
  MOTOR_BEMF_REJECT_PLL_CONFIG,
  MOTOR_BEMF_REJECT_PLL_PHASE,
  MOTOR_BEMF_REJECT_PLL_SPEED,
  MOTOR_BEMF_REJECT_COUNT
} motor_bemf_rejection_t;
enum {MOTOR_BEMF_SPEED_UNSPECIFIED=0,MOTOR_BEMF_SPEED_BELOW=1,MOTOR_BEMF_SPEED_ABOVE=2,MOTOR_BEMF_SPEED_NONFINITE=3};
typedef struct {
  uint32_t clock_hz, nominal_cycles, jitter_cycles, confirm_frames;
  float minimum_emf, minimum_speed, maximum_speed;
} motor_bemf_track_config_t;
static inline bool motor_bemf_track_config_equal(const motor_bemf_track_config_t *a,const motor_bemf_track_config_t *b)
{
  return a->clock_hz==b->clock_hz && a->nominal_cycles==b->nominal_cycles && a->jitter_cycles==b->jitter_cycles &&
    a->confirm_frames==b->confirm_frames && a->minimum_emf==b->minimum_emf &&
    a->minimum_speed==b->minimum_speed && a->maximum_speed==b->maximum_speed;
}
typedef struct {
  uint32_t period, midpoint_cycle;
  float angle, speed;
  motor_bemf_voltage_source_t source;
  motor_bemf_track_status_t status;
  bool valid:1, hardware_qualified:1;
  uint8_t speed_rejection:2;
  uint8_t rejection;
} motor_bemf_track_output_t;
typedef struct {
  motor_bemf_track_config_t config;
  motor_bemf_track_config_t prepared_config;
  uint32_t period, cycle, width, confirm_count;
  float phase;
  int8_t direction;
  motor_bemf_voltage_source_t source;
  bool initialized, have_previous;
  float window_phase[MOTOR_BEMF_SPEED_WINDOW_FRAMES];
  uint32_t window_cycle[MOTOR_BEMF_SPEED_WINDOW_FRAMES],window_width[MOTOR_BEMF_SPEED_WINDOW_FRAMES];
  uint8_t window_head,window_count;
  bool window_qualified,windowed;
} motor_bemf_track_t;
/* 速度为电角rad/s。纯软件候选，不能授权PWM；不包含PLL或滤波。 */
bool motor_bemf_track_init(motor_bemf_track_t *state,const motor_bemf_track_config_t *config);
/* 正弦、非凸极模型；真实输入须带限，速度范围检查不能排除采样混叠。
 * angle为当前区间中点近似，speed为相邻中点间的平均速度近似，不作末端预测。
 * 加速时区间平均电动势相位对应端点角平均；常加速度角偏差为加速度×dt²/8。
 * 奇数区间宽度的midpoint_cycle向终点取整，时间误差半个核心周期。
 * 低幅/低速/变向/错位/异常输入清历史并重新预热，hardware_qualified恒为false。 */
bool motor_bemf_track_step(motor_bemf_track_t *state,const motor_bemf_model_output_t *input,
  motor_bemf_track_output_t *output);
bool motor_bemf_track_step_prepared(motor_bemf_track_t *state,const motor_bemf_model_output_t *input,
  motor_bemf_track_output_t *output);
/* 逐帧校验，速度取8帧真实中点差分；角度仍对应当前区间中点，速度有窗口平均延迟。 */
bool motor_bemf_track_step_windowed_prepared(motor_bemf_track_t *state,const motor_bemf_model_output_t *input,
  motor_bemf_track_output_t *output);
#endif
