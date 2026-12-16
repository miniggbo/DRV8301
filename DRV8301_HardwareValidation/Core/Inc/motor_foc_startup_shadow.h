#ifndef MOTOR_FOC_STARTUP_SHADOW_H
#define MOTOR_FOC_STARTUP_SHADOW_H
#include "motor_foc_startup.h"
#include "motor_foc_shadow.h"
/* 连通启动轨迹、选角、电流PI和SVPWM规划；仅影子输出，没有硬件下发。
 * 观测器候选仍由外部提供，不把指令电压或未执行规划当实际施加电压。 */
bool motor_foc_startup_shadow_step(motor_foc_startup_t *startup,motor_foc_shadow_t *controller,
  const motor_current_frame_t *frame,uint32_t vdda_mv,const motor_bemf_pll_output_t *observer,
  const motor_current_pi_bus_t *bus,float reference_d,float reference_q,uint32_t now_cycle,
  motor_foc_startup_output_t *trajectory,motor_foc_shadow_output_t *output);
#endif
