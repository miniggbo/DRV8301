#ifndef MESC_BRIDGE_H
#define MESC_BRIDGE_H
#include "mesc_control.h"
#include "mesc_reference.h"
typedef enum {MESC_BRIDGE_WAIT_OFF=0,MESC_BRIDGE_WAIT_ON,MESC_BRIDGE_ON,MESC_BRIDGE_STOPPED,MESC_BRIDGE_FAULT} mesc_bridge_stage_t;
typedef enum {MESC_BRIDGE_OK=0,MESC_BRIDGE_CONFIG,MESC_BRIDGE_INPUT,MESC_BRIDGE_SEQUENCE,MESC_BRIDGE_ADMISSION,
 MESC_BRIDGE_LOST,MESC_BRIDGE_TIMEOUT,MESC_BRIDGE_TIMING,MESC_BRIDGE_CONTROL,MESC_BRIDGE_REFERENCE,MESC_BRIDGE_OVERSPEED,MESC_BRIDGE_EXTERNAL} mesc_bridge_fault_t;
typedef struct {
 mesc_control_config_t control;
 mesc_reference_config_t reference;
 uint32_t maximum_off_frames;
} mesc_bridge_config_t;
typedef struct {
 mesc_control_t control;
 mesc_reference_t reference;
 mesc_startup_config_t startup_snapshot;
 motor_pwm_plan_t last_plan;
 uint32_t last_period,last_cycle,off_frames,maximum_off_frames,prepared_off_frames,vdda;
 int32_t offset_u,offset_v;
 uint16_t last_counter;
 float last_speed_hz;
 mesc_bridge_stage_t stage;
 mesc_bridge_fault_t reason;
 bool initialized,have_frame,have_calibration,fault,simulated;
} mesc_bridge_t;
typedef struct {
 mesc_control_output_t control;
 mesc_bridge_stage_t stage;
 mesc_bridge_fault_t reason;
 bool neutral_only,first_on,simulated,shadow_only,drive_authorized;
} mesc_bridge_output_t;
mesc_bridge_config_t mesc_bridge_default(void);
bool mesc_bridge_init(mesc_bridge_t *state,const mesc_bridge_config_t *config);
/* 仅模拟基准允许压缩对齐/升速时长，仍无硬件授权。 */
bool mesc_bridge_init_simulated(mesc_bridge_t *state,const mesc_bridge_config_t *config);
/* 首次ON须确认上一OFF中性计划；开桥后掉桥或再次预热均锁存，不自动重启。 */
bool mesc_bridge_step(mesc_bridge_t *state,const motor_current_frame_t *frame,uint32_t vdda,
 const motor_pwm_execution_input_t *execution,const motor_current_pi_bus_t *bus,uint32_t now,
 uint32_t (*clock_read)(void),mesc_bridge_output_t *output);
bool mesc_bridge_poll(mesc_bridge_t *state,uint32_t now,mesc_bridge_output_t *output);
bool mesc_bridge_stop(mesc_bridge_t *state,mesc_bridge_output_t *output);
bool mesc_bridge_abort(mesc_bridge_t *state,mesc_bridge_output_t *output);
#endif
