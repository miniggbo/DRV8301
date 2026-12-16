#include "mesc_observer.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const mesc_observer_config_t config={
 .resistance_ohm=.0505f,.inductance_h=.0000075f,.flux_wb=.001f,
 .minimum_flux_ratio=.2f,.minimum_emf_v=.02f,.emf_tau_s=.001f,
 .minimum_hz=5,.maximum_hz=100,.qualify_frames=32
};

int main(int argc,char **argv)
{
 uint16_t seed=0;
 if(argc==2){
  char *end;
  const unsigned long value=strtoul(argv[1],&end,10);
  if(end==argv[1] || *end || value>UINT16_MAX)return EXIT_FAILURE;
  seed=(uint16_t)value;
 }else if(argc!=1)return EXIT_FAILURE;

 char line[256];
 const char *header="period,cycle,vdda_mv,delta_u,delta_v,model_alpha_v,model_beta_v,measured_uv_v,measured_vw_v";
 if(!fgets(line,sizeof(line),stdin) || strncmp(line,header,strlen(header)) ||
    strspn(line+strlen(header),"\r\n")!=strlen(line+strlen(header))){
  fputs("回放表头不符\n",stderr);return EXIT_FAILURE;
 }

 mesc_observer_t model,measured;
 if(!mesc_observer_init(&model,&config,MOTOR_PWM_VOLTAGE_EXECUTION_MODEL,seed) ||
    !mesc_observer_init(&measured,&config,MOTOR_PWM_VOLTAGE_SYNTHETIC,seed))return EXIT_FAILURE;
 puts("period,cycle,model_angle_rad,model_speed_ehz,model_valid,model_emf_v,measured_angle_rad,measured_speed_ehz,measured_valid,measured_emf_v");

 uint32_t last_period=0,last_cycle=0;
 unsigned row=1;
 while(fgets(line,sizeof(line),stdin)){
  motor_current_frame_t frame={.valid=true};
  uint32_t vdda;
  float alpha,beta,uv,vw;
  int end=0;
  ++row;
  const int fields=sscanf(line,"%" SCNu32 ",%" SCNu32 ",%" SCNu32 ",%" SCNd32 ",%" SCNd32 ",%f,%f,%f,%f %n",
   &frame.period_id,&frame.cycle,&vdda,&frame.delta_u,&frame.delta_v,&alpha,&beta,&uv,&vw,&end);
  if(fields!=9 || !end || line[end] || !strchr(line,'\n') ||
     frame.delta_u<-3500 || frame.delta_u>3500 || frame.delta_v<-3500 || frame.delta_v>3500 ||
     !isfinite(alpha) || !isfinite(beta) || !isfinite(uv) || !isfinite(vw)){
   fprintf(stderr,"第 %u 行输入不符\n",row);return EXIT_FAILURE;
  }
  frame.delta_w=-frame.delta_u-frame.delta_v;
  motor_pwm_voltage_output_t v={
   .from_period=last_period,.to_period=frame.period_id,.begin_cycle=last_cycle,
   .end_cycle=frame.cycle,.duration_cycles=frame.cycle-last_cycle,
   .alpha=alpha,.beta=beta,.source=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL,.valid=true
  };
  mesc_observer_output_t a,b;
  if(!mesc_observer_step(&model,&frame,vdda,row==2?NULL:&v,&a)){
   fprintf(stderr,"第 %u 行模型路径拒绝输入\n",row);return EXIT_FAILURE;
  }
  /* 实测线间区间均值转换至 αβ，仅作为主机回放输入。 */
  v.alpha=(2.0f*uv+vw)/3.0f;v.beta=vw/1.7320508075688772f;
  v.source=MOTOR_PWM_VOLTAGE_SYNTHETIC;
  if(!mesc_observer_step(&measured,&frame,vdda,row==2?NULL:&v,&b)){
   fprintf(stderr,"第 %u 行实测电压回放拒绝输入\n",row);return EXIT_FAILURE;
  }
  printf("%" PRIu32 ",%" PRIu32 ",%.9g,%.9g,%u,%.9g,%.9g,%.9g,%u,%.9g\n",
   frame.period_id,frame.cycle,a.angle,a.speed_hz,(unsigned)a.valid,sqrtf(a.emf_square),
   b.angle,b.speed_hz,(unsigned)b.valid,sqrtf(b.emf_square));
  last_period=frame.period_id;last_cycle=frame.cycle;
 }
 return ferror(stdin) || row<3?EXIT_FAILURE:EXIT_SUCCESS;
}
