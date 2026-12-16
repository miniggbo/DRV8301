#include "foc_run.h"
#include "encoder_abz.h"
#include "encoder_stream.h"
#include <stdio.h>
#include "foc_bus.h"
#include <usart.h>
#include <string.h>
static char receive_line[32],pending_line[32];
static uint8_t receive_length;
static bool receive_overflow;
static volatile bool command_ready;
static void reply(const char *text)
{
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)strlen(text),100U);
}
void foc_run_receive(uint8_t byte)
{
  if (byte=='\r' || byte=='\n') {
    if (!receive_overflow && receive_length) {
      receive_line[receive_length]='\0';
      if (!strcmp(receive_line,"STOP")) {
        command_ready=false;
        encoder_stream_stop();
        foc_run_stop();
      } else if (!command_ready) {
        memcpy(pending_line,receive_line,receive_length+1U);
        command_ready=true;
      }
    }
    receive_length=0U;receive_overflow=false;
  } else if (receive_length<sizeof(receive_line)-1U) {
    receive_line[receive_length++]=(char)(byte>='a' && byte<='z'?byte-'a'+'A':byte);
  } else receive_overflow=true;
}
static void dispatch(const char *command,uint32_t generation)
{
  if (foc_run_active()) {reply("RUN BUSY: STOP ONLY\r\n");return;}
  if(!strcmp(command,"ENC STREAM ON")){
    const uint32_t saved=__get_PRIMASK();__disable_irq();
    const bool accepted=generation==foc_run_generation() && encoder_stream_start(HAL_GetTick());
    __set_PRIMASK(saved);
    reply(accepted?"ENC STREAM ON RATE_HZ=10 BRIDGE_OFF\r\n":"ENC STREAM REJECTED\r\n");return;
  }
  if(!strcmp(command,"ENC STREAM OFF")){encoder_stream_stop();reply("ENC STREAM OFF\r\n");return;}
  if(!strcmp(command,"ENC2 START")){reply(encoder_abz_start_motor(1)?"ENC2 STARTED INPUT_ONLY BRIDGE_OFF\r\n":"ENC2 REJECTED\r\n");return;}
  if(!strcmp(command,"ENC2 STOP")){encoder_abz_stop_motor(1);reply("ENC2 STOPPED\r\n");return;}
  if(!strcmp(command,"ENC2 READ")){
    encoder_abz_snapshot_t r;char text[180];
    if(!encoder_abz_read_motor(1,&r)){reply("ENC2 INVALID\r\n");return;}
    (void)snprintf(text,sizeof(text),"ENC2 CNT=%u A=%u B=%u Z=%u INPUT_ONLY=1 PPR_UNKNOWN=1 CALIBRATED=0 BRIDGE_OFF=1\r\n",r.count,r.a,r.b,r.z);reply(text);return;
  }
  if(!strcmp(command,"ENC1 START")){reply(encoder_abz_start()?"ENC1 STARTED INPUT_ONLY BRIDGE_OFF\r\n":"ENC1 REJECTED\r\n");return;}
  if(!strcmp(command,"ENC1 STOP")){encoder_abz_stop();reply("ENC1 STOPPED\r\n");return;}
  if(!strcmp(command,"ENC1 READ")){
    encoder_abz_snapshot_t r;char text[180];
    if(!encoder_abz_read(&r)){reply("ENC1 INVALID\r\n");return;}
    (void)snprintf(text,sizeof(text),"ENC1 CNT=%u A=%u B=%u Z=%u INPUT_ONLY=1 PPR_UNKNOWN=1 CALIBRATED=0 BRIDGE_OFF=1\r\n",r.count,r.a,r.b,r.z);reply(text);return;
  }
  if (!strcmp(command,"RUN1 STATUS")) {(void)foc_run_dump();return;}
#if MESC_BRIDGE_PROBE
  bool accepted=false;
  if(!strcmp(command,MESC_PROBE_ARM_COMMAND) || !strcmp(command,"RUN1 CLEAR")){
    const uint32_t saved=__get_PRIMASK();__disable_irq();
    if(generation==foc_run_generation())accepted=!strcmp(command,"RUN1 CLEAR")?foc_run_clear():foc_run_bridge_arm();
    __set_PRIMASK(saved);
  }else if(!strcmp(command,MESC_PROBE_DRY_COMMAND))accepted=foc_run_bridge_start(false,generation);
  else if(!strcmp(command,MESC_PROBE_START_COMMAND))accepted=foc_run_bridge_start(true,generation);
  reply(accepted?"RUN ACCEPTED\r\n":"RUN REJECTED\r\n");return;
#elif FOC_INDUCTANCE_DRY
  bool accepted=false;
  if(!strcmp(command,"RUN1 INDDRY"))accepted=foc_run_start(false,generation);
  else if(!strcmp(command,"RUN1 CLEAR")){
    const uint32_t saved=__get_PRIMASK();__disable_irq();
    if(generation==foc_run_generation())accepted=foc_run_clear();
    __set_PRIMASK(saved);
  }
  reply(accepted?"RUN ACCEPTED\r\n":"RUN REJECTED\r\n");return;
#elif FOC_SAME_FRAME_DRY
  bool accepted=false;
  if(!strcmp(command,"RUN1 ROT6DRY"))accepted=foc_run_rotate_faster(false,generation);
  else if(!strcmp(command,"RUN1 CLEAR")){
    const uint32_t saved=__get_PRIMASK();__disable_irq();
    if(generation==foc_run_generation())accepted=foc_run_clear();
    __set_PRIMASK(saved);
  }
  reply(accepted?"RUN ACCEPTED\r\n":"RUN REJECTED\r\n");return;
#else
#if FOC_PHASE_BENCH
  if (!strcmp(command,"RUN1 PHASEBENCH")) {
    reply(foc_run_phase_bench(generation)?"PHASEBENCH DONE\r\n":"PHASEBENCH REJECTED\r\n");return;
  }
#endif
  bool accepted=false;
#if FOC_SPEED30_DIAGNOSTIC
  if(!strcmp(command,"RUN1 S30ARM")) {
    const uint32_t saved=__get_PRIMASK();__disable_irq();
    if(generation==foc_run_generation())accepted=foc_run_arm_speed30();
    __set_PRIMASK(saved);
  } else if(!strcmp(command,"RUN1 S30DRY"))accepted=foc_run_speed30(false,generation);
  else if(!strcmp(command,"RUN1 S30"))accepted=foc_run_speed30(true,generation);
  else if(!strcmp(command,"RUN1 CLEAR")){
    const uint32_t saved=__get_PRIMASK();__disable_irq();
    if(generation==foc_run_generation())accepted=foc_run_clear();
    __set_PRIMASK(saved);
  }
  reply(accepted?"RUN ACCEPTED\r\n":"RUN REJECTED\r\n");return;
#elif FOC_SPEED20_DIAGNOSTIC
  if(!strcmp(command,"RUN1 S20ARM")) {
    const uint32_t saved=__get_PRIMASK();__disable_irq();
    if(generation==foc_run_generation())accepted=foc_run_arm_speed20();
    __set_PRIMASK(saved);
  } else if(!strcmp(command,"RUN1 S20DRY"))accepted=foc_run_speed20(false,generation);
  else if(!strcmp(command,"RUN1 S20"))accepted=foc_run_speed20(true,generation);
  else
#endif
#if FOC_RESISTANCE_PHASE_MAP
  if (!strcmp(command,"RUN1 RMARM")) {
    const uint32_t saved=__get_PRIMASK();__disable_irq();
    if(generation==foc_run_generation())accepted=foc_run_arm_resistance_phase_map();
    __set_PRIMASK(saved);
  } else if (!strcmp(command,"RUN1 RMDRY")) accepted=foc_run_resistance_phase_map(false,generation);
  else if (!strcmp(command,"RUN1 RMAP")) accepted=foc_run_resistance_phase_map(true,generation);
  else
#endif
#if FOC_RESISTANCE_PROBE
  if (!strcmp(command,"RUN1 RARM")) {
    const uint32_t saved=__get_PRIMASK();__disable_irq();
    if(generation==foc_run_generation())accepted=foc_run_arm_resistance_probe();
    __set_PRIMASK(saved);
  } else if (!strcmp(command,"RUN1 RDRY")) accepted=foc_run_resistance_probe(false,generation);
  else if (!strcmp(command,"RUN1 RPROBE")) accepted=foc_run_resistance_probe(true,generation);
  else
#endif
  if (!strcmp(command,"RUN1 CLEAR") || !strcmp(command,"RUN1 ARM") || !strcmp(command,"RUN1 ROTARM") ||
      !strcmp(command,"RUN1 ROT2ARM") || !strcmp(command,"RUN1 ROT3ARM") || !strcmp(command,"RUN1 ROT4ARM") ||
      !strcmp(command,"RUN1 ROT5ARM") || !strcmp(command,"RUN1 ROT6ARM")) {
    const uint32_t saved=__get_PRIMASK();__disable_irq();
    if (generation==foc_run_generation()) {
      if (!strcmp(command,"RUN1 ARM")) accepted=foc_run_arm();
      else if (!strcmp(command,"RUN1 ROTARM")) accepted=foc_run_arm_rotation();
      else if (!strcmp(command,"RUN1 ROT2ARM")) accepted=foc_run_arm_rotation_200();
      else if (!strcmp(command,"RUN1 ROT3ARM")) accepted=foc_run_arm_rotation_200_250();
      else if (!strcmp(command,"RUN1 ROT4ARM")) accepted=foc_run_arm_rotation_long();
      else if (!strcmp(command,"RUN1 ROT5ARM")) accepted=foc_run_arm_rotation_400();
      else if (!strcmp(command,"RUN1 ROT6ARM")) accepted=foc_run_arm_rotation_faster();
      else accepted=foc_run_clear();
    }
    __set_PRIMASK(saved);
  } else if (!strcmp(command,"RUN1 CURRENT")) accepted=foc_run_start(true,generation);
  else if (!strcmp(command,"RUN1 DRY")) accepted=foc_run_start(false,generation);
  else if (!strcmp(command,"RUN1 ROTATE")) accepted=foc_run_rotate(true,generation);
  else if (!strcmp(command,"RUN1 ROTDRY")) accepted=foc_run_rotate(false,generation);
  else if (!strcmp(command,"RUN1 ROT2")) accepted=foc_run_rotate_200(true,generation);
  else if (!strcmp(command,"RUN1 ROT2DRY")) accepted=foc_run_rotate_200(false,generation);
  else if (!strcmp(command,"RUN1 ROT3")) accepted=foc_run_rotate_200_250(true,generation);
  else if (!strcmp(command,"RUN1 ROT3DRY")) accepted=foc_run_rotate_200_250(false,generation);
  else if (!strcmp(command,"RUN1 ROT4")) accepted=foc_run_rotate_long(true,generation);
  else if (!strcmp(command,"RUN1 ROT4DRY")) accepted=foc_run_rotate_long(false,generation);
  else if (!strcmp(command,"RUN1 ROT5")) accepted=foc_run_rotate_400(true,generation);
  else if (!strcmp(command,"RUN1 ROT5DRY")) accepted=foc_run_rotate_400(false,generation);
  else if (!strcmp(command,"RUN1 ROT6")) accepted=foc_run_rotate_faster(true,generation);
  else if (!strcmp(command,"RUN1 ROT6DRY")) accepted=foc_run_rotate_faster(false,generation);
  reply(accepted?"RUN ACCEPTED\r\n":"RUN REJECTED\r\n");
#endif
}
void foc_run_app(void)
{
#if MESC_BRIDGE_PROBE
#if FOC_INDUCTANCE_DRY
  reply("RUN PROFILE " MESC_PROBE_NAME "_DRY NO_AUTOSTART POWER_DISABLED | " MESC_PROBE_DRY_COMMAND " | RUN1 STATUS/CLEAR | STOP\r\n");
#else
  reply("RUN PROFILE " MESC_PROBE_NAME " NO_AUTOSTART ARMED_ONLY " MESC_PROBE_DETAILS " | " MESC_PROBE_ARM_COMMAND "/" MESC_PROBE_START_COMMAND "/" MESC_PROBE_DRY_COMMAND " | RUN1 STATUS/CLEAR | STOP\r\n");
#endif
#elif FOC_INDUCTANCE_DRY
#if MESC_BRIDGE_PWM_DRY
  reply("RUN PROFILE MESC_BRIDGE_PWM_DRY NO_AUTOSTART POWER_DISABLED | RUN1 INDDRY/STATUS/CLEAR | STOP\r\n");
#elif MESC_CONTROL_PWM_DRY
  reply("RUN PROFILE MESC_CONTROL_PWM_DRY NO_AUTOSTART POWER_DISABLED | RUN1 INDDRY/STATUS/CLEAR | STOP\r\n");
#else
  reply("RUN PROFILE INDUCTANCE_NOISE_DRY NO_AUTOSTART POWER_DISABLED | RUN1 INDDRY/STATUS/CLEAR | STOP\r\n");
#endif
#elif FOC_SAME_FRAME_DRY
#if FOC_SAME_FRAME_STIMULUS
  reply("RUN PROFILE SAME_FRAME_STIMULUS_DRY POWERED_DISABLED NO_AUTOSTART | RUN1 ROT6DRY/STATUS/CLEAR | STOP\r\n");
#else
  reply("RUN PROFILE SAME_FRAME_DRY POWERED_DISABLED NO_AUTOSTART | RUN1 ROT6DRY/STATUS/CLEAR | STOP\r\n");
#endif
#elif FOC_SPEED30_DIAGNOSTIC
  reply("RUN PROFILE SPEED30 NO_AUTOSTART | RUN1 S30ARM/S30DRY/S30/STATUS/CLEAR | STOP\r\n");
#elif FOC_SPEED20_DIAGNOSTIC
  reply("RUN PROFILE SPEED20 NO_AUTOSTART | RUN1 S20ARM/S20DRY/S20/STATUS/CLEAR | STOP\r\n");
#elif FOC_RESISTANCE_PROBE
#if FOC_RESISTANCE_PHASE_MAP
  reply("RUN PROFILE RESISTANCE_PHASE_MAP NO_AUTOSTART | RUN1 RMARM/RMDRY/RMAP/STATUS/CLEAR | STOP\r\n");
#else
  reply("RUN PROFILE RESISTANCE_PROBE NO_AUTOSTART | RUN1 RARM/RDRY/RPROBE/STATUS/CLEAR | STOP\r\n");
#endif
#else
  reply("RUN PROFILE NO_AUTOSTART | RUN1 DRY/STATUS/CLEAR/ARM/CURRENT/ROTARM/ROTDRY/ROTATE/ROT2ARM/ROT2DRY/ROT2/ROT3ARM/ROT3DRY/ROT3/ROT4ARM/ROT4DRY/ROT4/ROT5ARM/ROT5DRY/ROT5/ROT6ARM/ROT6DRY/ROT6 | STOP\r\n");
#endif
  bool was_active=false;
  for (;;) {
    char command[sizeof(pending_line)];
    const uint32_t saved=__get_PRIMASK();__disable_irq();
    const bool ready=command_ready;
    const uint32_t generation=foc_run_generation();
    if (ready) {memcpy(command,pending_line,sizeof(command));command_ready=false;}
    __set_PRIMASK(saved);
    if (ready) dispatch(command,generation);
#if FOC_PHASE_CAPTURE
    if (phase_capture_dry_request==1U) {
      phase_capture_dry_request=0U;
      phase_capture_dry_request=
#if FOC_SPEED30_DIAGNOSTIC
        foc_run_speed30(false,foc_run_generation())?2U:3U;
#elif FOC_SPEED20_DIAGNOSTIC
        foc_run_speed20(false,foc_run_generation())?2U:3U;
#else
        foc_run_rotate_faster(false,foc_run_generation())?2U:3U;
#endif
    }
#endif
#if FOC_PHASE_BENCH
    if (phase_bench_request==3U) {
      phase_bench_request=0U;
      phase_bench_request=foc_run_rotate_faster(false,foc_run_generation())?4U:5U;
    }
    if (phase_bench_request==1U) {
      phase_bench_request=0U;
      (void)foc_run_phase_bench(foc_run_generation());
      phase_bench_request=2U;
    }
#endif
    foc_run_poll();
    const bool active=foc_run_active();
    if (was_active && !active) {reply("RUN DONE\r\n");(void)foc_run_dump();}
    was_active=active;
    encoder_stream_poll(HAL_GetTick(),active,reply);
    if (!active) foc_bus_poll();
    HAL_Delay(1U);
  }
}
