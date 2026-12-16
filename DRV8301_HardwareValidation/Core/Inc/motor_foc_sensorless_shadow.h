#ifndef MOTOR_FOC_SENSORLESS_SHADOW_H
#define MOTOR_FOC_SENSORLESS_SHADOW_H
#include "motor_foc_startup_shadow.h"
#include "motor_pwm_voltage.h"
typedef struct {
  motor_bemf_model_config_t model;
  motor_bemf_pll_config_t pll;
  motor_foc_startup_config_t startup;
  motor_foc_shadow_config_t control;
} motor_foc_sensorless_config_t;
typedef struct {
  motor_foc_sensorless_config_t config;
  motor_bemf_model_t model;
  motor_bemf_pll_t pll;
  motor_foc_startup_t startup;
  motor_foc_shadow_t controller;
  bool initialized,fault;
} motor_foc_sensorless_t;
typedef struct {
  motor_bemf_model_output_t emf;
  motor_bemf_pll_output_t pll;
  motor_foc_startup_output_t trajectory;
  motor_foc_shadow_output_t control;
  bool hardware_qualified;
} motor_foc_sensorless_output_t;
bool motor_foc_sensorless_init(motor_foc_sensorless_t *state,const motor_foc_sensorless_config_t *config);
/* 只接同一采样区间的平均电压与端点电流，参数在会话期间不修改。
 * 电压须来自上游重构或明确的合成输入；EXECUTION_MODEL不会转成APPLIED。
 * 缺电压清观测连续性，已接管时锁停。没有硬件接口或实机资格。 */
bool motor_foc_sensorless_shadow_step(motor_foc_sensorless_t *state,const motor_current_frame_t *frame,
  uint32_t vdda_mv,const motor_pwm_voltage_output_t *voltage,const motor_current_pi_bus_t *bus,
  float reference_d,float reference_q,uint32_t now_cycle,motor_foc_sensorless_output_t *output);
#endif
