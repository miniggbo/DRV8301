#ifndef MOTOR_BEMF_MODEL_H
#define MOTOR_BEMF_MODEL_H
#include <stdbool.h>
#include <stdint.h>
typedef enum {
  MOTOR_BEMF_UNAVAILABLE=0,
  MOTOR_BEMF_SYNTHETIC=1,
  MOTOR_BEMF_APPLIED=2,
  MOTOR_BEMF_EXECUTION_MODEL=3
} motor_bemf_voltage_source_t;
static inline bool motor_bemf_source_valid(motor_bemf_voltage_source_t source)
{
  return source==MOTOR_BEMF_SYNTHETIC || source==MOTOR_BEMF_APPLIED || source==MOTOR_BEMF_EXECUTION_MODEL;
}
typedef struct {
  float resistance, inductance, minimum_emf;
  uint32_t clock_hz, nominal_cycles, jitter_cycles;
} motor_bemf_model_config_t;
typedef struct {
  uint32_t period, cycle, previous_period, previous_cycle;
  float current_alpha, current_beta, voltage_alpha, voltage_beta;
  motor_bemf_voltage_source_t voltage_source;
  bool valid;
} motor_bemf_model_input_t;
typedef struct {
  uint32_t period, cycle, previous_cycle;
  float emf_alpha, emf_beta, magnitude;
  motor_bemf_voltage_source_t source;
  bool valid, observable, hardware_qualified;
} motor_bemf_model_output_t;
typedef struct {
  motor_bemf_model_config_t config;
  motor_bemf_model_config_t prepared_config;
  uint32_t period, cycle;
  float current_alpha, current_beta;
  motor_bemf_voltage_source_t source;
  bool initialized, have_previous;
} motor_bemf_model_t;
/* 纯软件区间模型；R单位Ω，L单位H。无转子角、驱动授权或硬件接口。 */
bool motor_bemf_model_init(motor_bemf_model_t *state, const motor_bemf_model_config_t *config);
/* 电压必须是previous_cycle到cycle的平均实际电压；合成来源仅用于回放。
 * 首帧预热；失败清除连续性。输出是区间平均反电动势，不是末端瞬时量。
 * observable仅为幅值门，不是转子锁定或实机接管资格。 */
bool motor_bemf_model_step(motor_bemf_model_t *state, const motor_bemf_model_input_t *input,
  motor_bemf_model_output_t *output);
/* 初始化完整验证配置，逐帧检查全部配置位与快照一致；漂移清连续性。动态保护不变。 */
bool motor_bemf_model_step_prepared(motor_bemf_model_t *state,const motor_bemf_model_input_t *input,
  motor_bemf_model_output_t *output);
#endif
