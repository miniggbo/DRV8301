#include "encoder_abz.h"
#include <tim.h>
#include <main.h>
#include <assert.h>
TIM_TypeDef timer1,timer8,timer3,timer4;
TIM_HandleTypeDef htim1={&timer1},htim8={&timer8},htim3={&timer3},htim4={&timer4};
GPIO_TypeDef porta,portb,porte,portgate;
int HAL_TIM_Encoder_Start(TIM_HandleTypeDef *h,unsigned channels){assert((h==&htim3 || h==&htim4) && channels==TIM_CHANNEL_ALL);h->Instance->CR1|=1;return 0;}
int HAL_TIM_Encoder_Stop(TIM_HandleTypeDef *h,unsigned channels){(void)channels;h->Instance->CR1&=~1U;return 0;}
int main(void){encoder_abz_snapshot_t r;timer3.SMCR=3;timer3.ARR=65535;assert(encoder_abz_start());timer3.CNT=123;porta.IDR=64;porte.IDR=1;assert(encoder_abz_read(&r) && r.count==123 && r.a && !r.b && r.z);encoder_abz_stop();assert(!encoder_abz_read(&r));timer1.CCER=1;assert(!encoder_abz_start());timer1.CCER=0;timer8.BDTR=0x8000;assert(!encoder_abz_start());timer8.BDTR=0;portgate.IDR=1;assert(!encoder_abz_start());portgate.IDR=0;timer3.SMCR=1;assert(!encoder_abz_start());timer3.SMCR=3;
 for(unsigned fault=0;fault<4;fault++){assert(encoder_abz_start());if(fault==0)timer1.CCER=1;if(fault==1)timer8.CCER=1;if(fault==2)portgate.IDR=1;if(fault==3)portgate.IDR=2;r.count=999;assert(!encoder_abz_read(&r) && r.count==0 && !(timer3.CR1&1));timer1.CCER=timer8.CCER=portgate.IDR=0;}
 timer3.PSC=1;assert(!encoder_abz_start());timer3.PSC=0;timer3.ARR=1;assert(!encoder_abz_start());timer4.SMCR=3;timer4.ARR=65535;assert(!encoder_abz_start_motor(2));assert(encoder_abz_start_motor(1));timer4.CNT=321;portb.IDR=128;porte.IDR=2;assert(encoder_abz_read_motor(1,&r) && r.count==321 && !r.a && r.b && r.z);assert(!encoder_abz_read_motor(2,&r));timer1.CCER=1;assert(!encoder_abz_read_motor(1,&r) && !(timer4.CR1&1));return 0;}
