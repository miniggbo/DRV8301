#include "encoder_abz.h"
#include <tim.h>
#include <main.h>
static bool started[2];
static bool bridges_off(void)
{
 return !htim1.Instance->CCER && !(htim1.Instance->BDTR&TIM_BDTR_MOE) && !htim8.Instance->CCER && !(htim8.Instance->BDTR&TIM_BDTR_MOE) &&
 !(DRV1_EN_GATE_GPIO_Port->IDR&DRV1_EN_GATE_Pin) && !(DRV2_EN_GATE_GPIO_Port->IDR&DRV2_EN_GATE_Pin);
}
static TIM_HandleTypeDef *handle(unsigned motor){return motor==0?&htim3:&htim4;}
static bool configured(TIM_HandleTypeDef *h)
{return h->Instance->PSC==0 && h->Instance->ARR==65535 && (h->Instance->SMCR&TIM_SMCR_SMS)==TIM_ENCODERMODE_TI12;}
void encoder_abz_stop_motor(unsigned motor)
{if(motor>1)return;if(started[motor])(void)HAL_TIM_Encoder_Stop(handle(motor),TIM_CHANNEL_ALL);started[motor]=false;}
bool encoder_abz_start_motor(unsigned motor)
{
 if(motor>1 || !bridges_off())return false;
 TIM_HandleTypeDef *h=handle(motor);
 if(!configured(h))return false;
 if(started[motor])return true;
 h->Instance->CNT=0;
 if(HAL_TIM_Encoder_Start(h,TIM_CHANNEL_ALL)!=HAL_OK)return false;
 started[motor]=true;return true;
}
bool encoder_abz_read_motor(unsigned motor,encoder_abz_snapshot_t *out)
{
 if(out)*out=(encoder_abz_snapshot_t){0};
 if(motor>1 || !out || !started[motor])return false;
 TIM_HandleTypeDef *h=handle(motor);
 if(!bridges_off() || !configured(h)){encoder_abz_stop_motor(motor);return false;}
 out->count=(uint16_t)h->Instance->CNT;
 if(motor==0){out->a=(MOTOR1_ENC_A_GPIO_Port->IDR&MOTOR1_ENC_A_Pin)!=0;out->b=(MOTOR1_ENC_B_GPIO_Port->IDR&MOTOR1_ENC_B_Pin)!=0;out->z=(MOTOR1_ENC_Z_GPIO_Port->IDR&MOTOR1_ENC_Z_Pin)!=0;}
 else{out->a=(MOTOR2_ENC_A_GPIO_Port->IDR&MOTOR2_ENC_A_Pin)!=0;out->b=(MOTOR2_ENC_B_GPIO_Port->IDR&MOTOR2_ENC_B_Pin)!=0;out->z=(MOTOR2_ENC_Z_GPIO_Port->IDR&MOTOR2_ENC_Z_Pin)!=0;}
 return true;
}
bool encoder_abz_start(void){return encoder_abz_start_motor(0);}
bool encoder_abz_read(encoder_abz_snapshot_t *out){return encoder_abz_read_motor(0,out);}
void encoder_abz_stop(void){encoder_abz_stop_motor(0);}
