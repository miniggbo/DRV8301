import pathlib
import subprocess
import tempfile
import unittest

ROOT=pathlib.Path(__file__).resolve().parents[1]


class FocCurrentAdapterTest(unittest.TestCase):
    def test_actual_adapter_is_power_locked_and_times_out_in_timer_irq(self):
        self.assertTrue((ROOT/'Core/Src/foc_current.c').exists(),'缺少FOC电流硬件适配层')
        fake=r'''
#ifndef FAKE_H
#define FAKE_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#define MOTOR1_FOC_CURRENT_DIAG 1U
#define HAL_OK 0U
#define GPIO_PIN_RESET 0U
#define GPIO_PIN_SET 1U
#define DRV1_EN_GATE_GPIO_Port (&gpio[0])
#define DRV2_EN_GATE_GPIO_Port (&gpio[1])
#define DRV1_NFAULT_GPIO_Port (&gpio[2])
#define USER_KEY4_N_GPIO_Port (&gpio[3])
#define DRV1_EN_GATE_Pin 1U
#define DRV2_EN_GATE_Pin 1U
#define DRV1_NFAULT_Pin 1U
#define USER_KEY4_N_Pin 1U
#define TIM_BDTR_MOE 32768U
#define TIM_CR1_CEN 1U
#define TIM_CR1_CMS 0x60U
#define TIM_CR1_DIR 0x10U
#define TIM_CR1_UDIS 2U
#define TIM_CR1_OPM 8U
#define TIM_CCMR2_OC4M 0x7000U
#define TIM_CCMR2_CC4S 0x300U
#define TIM_OCMODE_PWM2 0x70U
#define TIM_DIER_UIE 1U
#define TIM_SR_UIF 1U
#define TIM_CR2_MMS2 0xF00000U
#define TIM_CR2_MMS 112U
#define TIM_TRGO_UPDATE 32U
#define TIM_TS_ITR0 0U
#define TIM_SLAVEMODE_EXTERNAL1 7U
#define TIM_EGR_UG 1U
#define RCC_APB1LENR_TIM2EN 1U
#define RCC_APB1LENR_TIM5EN 8U
#define TIM_TRGO_OC4REF 112U
#define TIM_SLAVEMODE_RESET 4U
#define TIM_TRGO2_OC4REF 0x700000U
#define ADC_CCR_DUAL 31U
#define ADC_DUALMODE_INJECSIMULT 5U
#define ADC_CCR_PRESC 0xF0000U
#define ADC_CLOCK_ASYNC_DIV2 0x40000U
#define ADC_JSQR_JL 3U
#define ADC_FLAG_JEOS 1U
#define ADC_FLAG_JEOC 2U
#define ADC_FLAG_JQOVF 4U
#define ADC_JSQR_JEXTEN 0xC0U
#define ADC_JSQR_JEXTSEL 0x3CU
#define ADC_EXTERNALTRIGINJEC_T1_TRGO2 0x60U
#define HAL_ADC_STATE_ERROR_INTERNAL 0x10U
#define HAL_ADC_STATE_INJ_EOC 0x20U
#define ADC_INJECTED_RANK_1 1U
#define TIM_CHANNEL_1 1U
#define TIM_CHANNEL_2 2U
#define TIM_CHANNEL_3 3U
#define TIM_CHANNEL_4 4U
#define TIM1_UP_IRQn 1U
#define CLEAR_BIT(r,b) ((r)&=~(b))
#define SET_BIT(r,b) ((r)|=(b))
typedef struct {uint32_t CR1,CR2,DIER,SR,CNT,ARR,PSC,CCER,BDTR,CCR1,CCR2,CCR3,CCR4,RCR,SMCR,CCMR1,CCMR2,EGR;} timer_t;
static timer_t timer1={.ARR=5999,.CR2=TIM_TRGO2_OC4REF|TIM_TRGO_UPDATE,.CCMR1=0x6868,.CCMR2=(TIM_OCMODE_PWM2<<8)|0x68},timer8,timer2,timer5;
#define TIM2 (&timer2)
#define TIM5 (&timer5)
static struct {uint32_t APB1LENR;} rcc;
#define RCC (&rcc)
#define __HAL_RCC_TIM2_CLK_ENABLE() (rcc.APB1LENR|=1U)
#define __HAL_RCC_TIM2_CLK_DISABLE() (rcc.APB1LENR&=~1U)
#define __HAL_RCC_TIM2_FORCE_RESET() (timer2=(timer_t){0})
#define __HAL_RCC_TIM2_RELEASE_RESET() ((void)0)
#define __HAL_RCC_TIM5_CLK_ENABLE() (rcc.APB1LENR|=8U)
#define __HAL_RCC_TIM5_CLK_DISABLE() (rcc.APB1LENR&=~8U)
#define __HAL_RCC_TIM5_FORCE_RESET() (timer5=(timer_t){0})
#define __HAL_RCC_TIM5_RELEASE_RESET() ((void)0)
static struct {timer_t *Instance;} htim1={&timer1},htim8={&timer8};
typedef struct {uint32_t ISR,JSQR,JDR1,IER;} adc_t;
static adc_t adc1,adc2;
static struct {uint32_t CCR;} adc_common={ADC_CLOCK_ASYNC_DIV2|ADC_DUALMODE_INJECSIMULT};
#define ADC12_COMMON (&adc_common)
typedef struct {adc_t *Instance;uint32_t State;} ADC_HandleTypeDef;
static ADC_HandleTypeDef hadc1={.Instance=&adc1},hadc2={.Instance=&adc2};
typedef struct {uint32_t CYCCNT;} fake_clock_t;
static fake_clock_t clock_register;
static uint32_t dwt_read_step;
static unsigned dwt_action_read,dwt_action;
static fake_clock_t *read_dwt(void) {
 clock_register.CYCCNT+=dwt_read_step;
 if(dwt_action_read && !--dwt_action_read) {
  if(dwt_action==1) timer1.CNT=5820;
  if(dwt_action==2) timer1.SR|=TIM_SR_UIF;
  if(dwt_action==3) timer1.CCR4++;
  if(dwt_action==4) timer1.CNT=1;
  if(dwt_action==5) timer2.CNT++;
  if(dwt_action==6) timer1.CCR1++;
 }
 return &clock_register;
}
#define DWT read_dwt()
static unsigned ug_delay=2,ug_pending;
static void fake_dsb(void) {
 if(timer2.EGR){timer2.EGR=0;timer2.SR|=TIM_SR_UIF;}
 if(timer5.EGR){timer5.EGR=0;timer5.SR|=TIM_SR_UIF;}
 if(timer1.EGR&TIM_EGR_UG){timer1.EGR=0;ug_pending=ug_delay;}
 if(ug_pending && !--ug_pending)timer1.SR|=TIM_SR_UIF;
}
#define __DSB() fake_dsb()
static uint32_t SystemCoreClock=480000000,tick,primask;
static unsigned unmask_action;
static void fake_pending_irq(void);
volatile uint32_t adc3_vdda_mv=3290;
typedef struct {volatile uint32_t IDR;} GPIO_TypeDef;
static GPIO_TypeDef gpio[4]={{0},{0},{1},{1}};
static unsigned start_order,uart_calls;
static unsigned write_fault_channel,write_fault_action;
static void compare_written(unsigned channel) {
 if(channel!=write_fault_channel)return;
 assert(!timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE));write_fault_channel=0;
 if(write_fault_action==1)timer2.CNT++;
 if(write_fault_action==2)timer1.SR|=TIM_SR_UIF;
 if(write_fault_action==3)timer1.CNT=0;
}
static unsigned cache_invalidations;
static unsigned stress_lines,stress_metadata_lines,stress_profile_lines;
static unsigned unwind_lines,unwind_metadata_lines;
static unsigned trig_lines;
static unsigned sweep_lines,sweep_metadata_lines;
static unsigned long_lines,long_metadata_lines;
static unsigned replay_lines,replay_metadata_lines;
static unsigned stamp_lines,stamp_index;
static unsigned poll_lines,poll_index;
static unsigned vector_lines,vector_index;
static unsigned vector_metadata_lines;
static bool check_vector_export;
static unsigned deadline_metadata_lines,deadline_lines;
static unsigned segment_lines,segment_metadata_lines;
static unsigned bracket_lines,epoch_lines;
static bool check_trigger_export;
static unsigned trigger_lines,trigger_failures;
static long previous_unwind_d,previous_unwind_q;
#define SCB_InvalidateICache() do {assert(!gpio[0].IDR && !gpio[1].IDR && !timer1.CR1 && !timer1.CCER && !timer8.CCER && !(timer1.BDTR&TIM_BDTR_MOE) && !(timer8.BDTR&TIM_BDTR_MOE));++cache_invalidations;} while(0)
static bool drv_ok=true;
static uint32_t HAL_GetTick(void) {return tick;}
static unsigned HAL_GPIO_ReadPin(GPIO_TypeDef *p,unsigned pin) {return (p->IDR&pin)!=0U;}
static void HAL_GPIO_WritePin(GPIO_TypeDef *p,unsigned pin,unsigned value) {(void)pin;p->IDR=value;if(p==&gpio[0] && !value)assert(primask);}
static bool drv8301_init(void) {assert(!timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE));gpio[0].IDR=drv_ok;return drv_ok;}
static unsigned HAL_ADCEx_InjectedStop_IT(ADC_HandleTypeDef *h) {(void)h;return HAL_OK;}
static unsigned HAL_ADCEx_InjectedStop(ADC_HandleTypeDef *h) {(void)h;return HAL_OK;}
static unsigned HAL_ADCEx_InjectedStart(ADC_HandleTypeDef *h) {assert(h==&hadc2);start_order=1;return HAL_OK;}
static unsigned HAL_ADCEx_InjectedStart_IT(ADC_HandleTypeDef *h) {assert(h==&hadc1 && start_order==1);start_order=2;return HAL_OK;}
static uint32_t HAL_ADCEx_InjectedGetValue(ADC_HandleTypeDef *h,unsigned rank) {(void)rank;return h->Instance->JDR1;}
#define __HAL_ADC_GET_FLAG(h,f) (((h)->Instance->ISR&(f))!=0)
#define __HAL_ADC_CLEAR_FLAG(h,f) ((h)->Instance->ISR&=~(f))
#define __HAL_TIM_SET_COUNTER(h,v) ((h)->Instance->CNT=(v))
#define __HAL_TIM_SET_COMPARE(h,ch,v) do {if((ch)==1)(h)->Instance->CCR1=(v);else if((ch)==2)(h)->Instance->CCR2=(v);else if((ch)==3)(h)->Instance->CCR3=(v);else (h)->Instance->CCR4=(v);compare_written(ch);} while(0)
static void HAL_NVIC_SetPriority(unsigned irq,unsigned p,unsigned s) {(void)irq;assert(p==1 && s==0);}
static void HAL_NVIC_ClearPendingIRQ(unsigned irq) {(void)irq;}
static void HAL_NVIC_EnableIRQ(unsigned irq) {(void)irq;}
static uint32_t __get_PRIMASK(void) {return primask;}
static void __disable_irq(void) {primask=1;}
static void __set_PRIMASK(uint32_t p) {primask=p;if(!p && unmask_action)fake_pending_irq();}
static int huart3;
static void HAL_UART_Transmit(void *h,uint8_t *b,unsigned n,unsigned t) {
 (void)h;(void)t;uart_calls++;
 if(check_trigger_export){
  if(n>=4 && !memcmp(b,"TA1,",4))trigger_lines++;
  if(n>=8 && !memcmp(b,"TAFAIL1,",8)){
   unsigned index,before,after,first,last,elapsed,valid;
   assert(sscanf((char *)b,"TAFAIL1,%u,%u,%u,%u,%u,%u,%u",&index,&before,&after,&first,&last,&elapsed,&valid)==7);
   assert(index==1 && before==2 && after==2 && elapsed==100 && !valid);trigger_failures++;
  }
  return;
 }
 if(n>=10 && !memcmp(b,"FBRACKET1,",10)) {
  unsigned index,begin,end,counter,before,after,valid;
  assert(sscanf((char *)b,"FBRACKET1,%u,%u,%u,%u,%u,%u,%u",&index,&begin,&end,&counter,&before,&after,&valid)==7);
  assert(valid<=1);if(valid)assert(counter<6000 && (uint32_t)(end-begin)<24000 && !((before|after)&TIM_SR_UIF));
  ++bracket_lines;
 }
 if(n>=5 && !memcmp(b,"FEP1,",5)) {
  unsigned index,before,after,valid;
  assert(sscanf((char *)b,"FEP1,%u,%u,%u,%u",&index,&before,&after,&valid)==4);
  if(check_vector_export)assert(before==index && after==index && valid);
  ++epoch_lines;
 }
 if(n>=10 && !memcmp(b,"FSEGMETA1",9)) {
  assert(strstr((char *)b,"adds_probe_cost=1") && strstr((char *)b,"not_aperture=1") &&
   strstr((char *)b,"safe_end_not_adc_conversion=1"));++segment_metadata_lines;
 }
 if(n>=6 && !memcmp(b,"FSEG1,",6)) {
  unsigned index,entry,safe,frame;
  assert(sscanf((char *)b,"FSEG1,%u,%u,%u,%u",&index,&entry,&safe,&frame)==4);
  assert((uint32_t)(safe-entry)<24000U && (uint32_t)(frame-safe)<24000U);
  ++segment_lines;
 }
 if(n>=11 && !memcmp(b,"FCTIMEMETA1",11)) {
  assert(strstr((char *)b,"response=CF1.cycle") && strstr((char *)b,"sample_aperture_confirmed=0"));
  ++deadline_metadata_lines;
 }
 if(n>=8 && !memcmp(b,"FCTLATE1",8)) {
  unsigned valid,stage,reason,period,cycle,counter,flags,trigger,seen,vector_period,vector_cycle;
  assert(sscanf((char *)b,"FCTLATE1,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",
   &valid,&stage,&reason,&period,&cycle,&counter,&flags,&trigger,&seen,&vector_period,&vector_cycle)==11);
  assert(valid<=1 && seen<=1);
  if(valid) {
   assert((stage==1 || stage==2) && reason && !(reason&~31U));
   if(reason&4U) assert(flags&TIM_SR_UIF);
   if(reason&8U) assert(trigger!=2790);
  } else assert(!stage && !reason);
  ++deadline_lines;
 }
 if(n>=8 && !memcmp(b,"FAVMETA1",8)) {
  assert(strstr((char *)b,"kind=C_VECTOR_PRE_HAL") && strstr((char *)b,"not_aperture=1") &&
   strstr((char *)b,"not_epoch=1") && strstr((char *)b,"not_active_ccr=1") && strstr((char *)b,"adds_probe_cost=1"));
  ++vector_metadata_lines;
 }
 if(n>=5 && !memcmp(b,"FAV1,",5)) {
  unsigned index,period,cycle,counter,flags1,flags2,matched;
  assert(sscanf((char *)b,"FAV1,%u,%u,%u,%u,%u,%u,%u",&index,&period,&cycle,&counter,&flags1,&flags2,&matched)==7);
  if(!index)vector_index=0;
  assert(index==vector_index++ && matched<=1);
  if(matched) assert(counter<6000 && (flags1&ADC_FLAG_JEOS) && (flags2&ADC_FLAG_JEOS));
  if(check_vector_export) assert(matched && period==index && flags1==(ADC_FLAG_JEOS|0x80U) && flags2==(ADC_FLAG_JEOS|0x100U));
  ++vector_lines;
 }
 if(n>=7 && !memcmp(b,"FPOLL1,",7)) {
  unsigned index,begin,end,saved;
  assert(sscanf((char *)b,"FPOLL1,%u,%u,%u,%u",&index,&begin,&end,&saved)==4);
  assert(saved<=1);
  if(!index)poll_index=0;
  assert(index==poll_index++);++poll_lines;
 }
 if(n>=8 && !memcmp(b,"FSTAMP1,",8)) {
  unsigned index,entry,entry_counter,sample_counter;
  assert(sscanf((char *)b,"FSTAMP1,%u,%u,%u,%u",&index,&entry,&entry_counter,&sample_counter)==4);
  if(!index)stamp_index=0;
  assert(index==stamp_index++);
  assert(entry_counter<6000 && sample_counter>=3210 && sample_counter<5820);++stamp_lines;
 }
 if(n>=11 && !memcmp(b,"FREPLAYMETA",11)) {assert(strstr((char *)b,"step=743") && strstr((char *)b,"count=8"));++replay_metadata_lines;}
 if(n>=9 && !memcmp(b,"FREPLAY1,",9)) {
  unsigned index,cycles,check,observe,budget,pi,pwm,saturated,changed;
  assert(sscanf((char *)b,"FREPLAY1,%u,%u,%u,%u,%u,%u,%u,%u,%u",&index,&cycles,&check,&observe,&budget,&pi,&pwm,&saturated,&changed)==9);
  assert(index==replay_lines && cycles==6000 && saturated && !changed);++replay_lines;
 }
 if(n>=10 && !memcmp(b,"FLONGMETA1",10)) {assert(strstr((char *)b,"steps=4096") && strstr((char *)b,"profiles=4"));++long_metadata_lines;}
 if(n>=7 && !memcmp(b,"FLONG1,",7)) {
  unsigned profile,angle,minimum,maximum,over,saturated,unsaturated,worst_step;
  assert(sscanf((char *)b,"FLONG1,%u,%u,%u,%u,%u,%u,%u,%u",&profile,&angle,&minimum,&maximum,&over,&saturated,&unsaturated,&worst_step)==8);
  assert(profile==long_lines/8 && angle==long_lines%8 && minimum<=maximum && worst_step<4096);
  assert(saturated+unsaturated==4096 && over<=4096);++long_lines;
  assert(minimum==6000 && maximum==6000 && over==4096);
 }
 if(n>=11 && !memcmp(b,"FSWEEPMETA1",11)) {assert(strstr((char *)b,"angles=64") && strstr((char *)b,"steps=2"));++sweep_metadata_lines;}
 if(n>=8 && !memcmp(b,"FSWEEP1,",8)) {
  unsigned index,step,angle,cycles,over,saturated;
  assert(sscanf((char *)b,"FSWEEP1,%u,%u,%u,%u,%u,%u",&index,&step,&angle,&cycles,&over,&saturated)==6);
  assert(index==sweep_lines/2 && step==(sweep_lines&1U) && angle==13U+index*6283U/64U);
  assert(saturated && over==(cycles>=6000));++sweep_lines;
 }
 if(n>=7 && !memcmp(b,"FTRIG1,",7)) {
  unsigned count,mismatch,separate,joint,separate_max,joint_max;
  assert(sscanf((char *)b,"FTRIG1,%u,%u,%u,%u,%u,%u",&count,&mismatch,&separate,&joint,&separate_max,&joint_max)==6);
  assert(count==4104 && mismatch==0);++trig_lines;
 }
 if(n>=12 && !memcmp(b,"FUNWINDMETA1",12)) {
  assert(strstr((char *)b,"seed_abs_v=2.5") && strstr((char *)b,"ref=0.95_feedback"));
  ++unwind_metadata_lines;
 }
 if(n>=9 && !memcmp(b,"FUNWIND1,",9)) {
  unsigned index,step,cycles,over,saturated;long old_d,old_q,new_d,new_q;
  assert(sscanf((char *)b,"FUNWIND1,%u,%u,%u,%u,%u,%ld,%ld,%ld,%ld",
   &index,&step,&cycles,&over,&saturated,&old_d,&old_q,&new_d,&new_q)==9);
  assert(index==unwind_lines/2 && step==(unwind_lines&1U) && saturated && over==(cycles>=6000));
  assert((old_d>0)==(new_d>0) && (old_q>0)==(new_q>0));
  assert((old_d>0?old_d:-old_d)>(new_d>0?new_d:-new_d));
  assert((old_q>0?old_q:-old_q)>(new_q>0?new_q:-new_q));
  if(step)assert(old_d==previous_unwind_d && old_q==previous_unwind_q);
  previous_unwind_d=new_d;previous_unwind_q=new_q;++unwind_lines;
 }
 if(n>=10 && !memcmp(b,"FSPROFILE1",10)) {
  unsigned index,phase,check,observe,budget,pi,pwm;
  assert(sscanf((char *)b,"FSPROFILE1,%u,%u,%u,%u,%u,%u,%u",&index,&phase,&check,&observe,&budget,&pi,&pwm)==7);
  assert(index==stress_profile_lines/2 && phase==(stress_profile_lines&1U));
  ++stress_profile_lines;
 }
 if(n>=12 && !memcmp(b,"FSTRESSMETA1",12)) {
  assert(strstr((char *)b,"phase0_ref_a=1.3,-1.4") && strstr((char *)b,"phase1_ref=previous_dq_feedback"));
  ++stress_metadata_lines;
 }
 if(n>=9 && !memcmp(b,"FSTRESS1,",9)) {
  unsigned index,phase,cycles,over,saturated;
  assert(sscanf((char *)b,"FSTRESS1,%u,%u,%u,%u,%u",&index,&phase,&cycles,&over,&saturated)==5);
  assert(index==stress_lines/2 && phase==(stress_lines&1U) && saturated==1U-phase && over==(cycles>=6000));
  ++stress_lines;
 }
}
#endif
'''
        harness=r'''
#include <assert.h>
#include "fake.h"
#include "foc_bus.h"
static bool fake_bus_valid=true;
static uint32_t fake_bus_mv=11749,fake_bus_age=12000;
static bool bus_owned;
static unsigned bus_period,bus_captures;
void foc_bus_acquire(uint32_t period) {assert(!timer1.CR1 && !timer1.CCER);bus_owned=true;bus_period=period;}
void foc_bus_period_begin(uint32_t period) {bus_period=period;}
void foc_bus_capture(uint32_t period) {(void)period;assert(!timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE));++bus_captures;}
void foc_bus_release(void) {assert(!timer1.CR1 && !timer1.CCER);bus_owned=false;}
bool foc_bus_get(uint32_t now,uint32_t maximum_age,foc_bus_record_t *out) {
 assert(maximum_age==24000U);*out=(foc_bus_record_t){0};
 if(!fake_bus_valid)return false;
 *out=(foc_bus_record_t){.sequence=7,.delivery_begin=now-fake_bus_age,.delivery_end=now-1U,
  .vdda_mv=3290,.bus_mv=fake_bus_mv,.raw=25000,.valid=true};return true;
}
#include "foc_epoch.c"
#include "foc_current.c"
static void hardware_update(void) {timer2.CNT++;foc_current_period_irq();}
static void fake_pending_irq(void) {
 const unsigned action=unmask_action;unmask_action=0;
 if(action==1)current_session.stream.frame.cycle++;
 else if(action==2)foc_current_stop();
 else clock_register.CYCCNT+=72000;
}
static void reset_session(void) {foc_epoch_stop();rcc.APB1LENR=0;current_session=(foc_current_session_t){0};timer1.CNT=timer1.DIER=timer1.CCER=timer1.BDTR=timer1.CR1=0;gpio[0].IDR=gpio[1].IDR=0;gpio[2].IDR=gpio[3].IDR=1;clock_register.CYCCNT=1000;tick=0;dwt_read_step=0;dwt_action_read=dwt_action=0;}
static void fire_adc(void) {foc_current_adc_vector_enter();foc_current_adc_irq();}
int main(void) {
#if FOC_ENABLE_TRIGGER_PROBE
 reset_session();assert(!foc_current_trigger_start());
 adc1.JSQR=adc2.JSQR=ADC_EXTERNALTRIGINJEC_T1_TRGO2;
 reset_session();assert(foc_current_trigger_start());
 const uint32_t trigger_start=current_session.start_cycle;
 for(unsigned i=0;i<32;i++){
  timer1.CNT=3300;timer2.CNT=508;timer5.CNT=i+1U;
  clock_register.CYCCNT=trigger_start+i*24000U+13200U;
  adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;adc1.JDR1=32768;adc2.JDR1=32760;fire_adc();
  assert(current_session.active && current_session.count==i+1 && current_session.trigger[i].valid);
  assert(current_session.trigger[i].pulse_before==i+1 && !timer1.CCER && !timer1.BDTR);
  timer1.CNT=0;clock_register.CYCCNT=trigger_start+(i+1U)*24000U;foc_current_period_irq();
 }
 assert(!current_session.active && !current_session.reason && !rcc.APB1LENR && !current_session.shadow_count);
 assert((timer1.CR2&TIM_CR2_MMS)==TIM_TRGO_UPDATE && !gpio[0].IDR);
 reset_session();assert(foc_current_trigger_start());
 const uint32_t rejected_start=current_session.start_cycle;
 timer1.CNT=3300;timer2.CNT=508;timer5.CNT=1;clock_register.CYCCNT=rejected_start+13200;
 adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;fire_adc();
 timer1.CNT=0;clock_register.CYCCNT=rejected_start+24000;foc_current_period_irq();
 timer1.CNT=3300;timer2.CNT=100;timer5.CNT=2;clock_register.CYCCNT+=13200;
 adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;fire_adc();
 assert(!current_session.active && current_session.reason==FOC_CURRENT_TIMING && current_session.count==1 && current_session.trigger_pending);
 check_trigger_export=true;assert(foc_current_dump());check_trigger_export=false;
 assert(trigger_lines==1 && trigger_failures==1 && !rcc.APB1LENR);
 adc1.JSQR=adc2.JSQR=0;
#else
 assert(!foc_current_trigger_start());
#endif
 reset_session();assert(foc_current_dry_start() && bus_owned && bus_period==0);
 foc_current_stop();assert(!bus_owned);
 reset_session();SystemCoreClock=240000000U;assert(!foc_current_shadow_start());
 assert(!gpio[0].IDR && !timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE));SystemCoreClock=480000000U;
 for(unsigned delay=1;delay<=16;delay*=2) {
  reset_session();ug_delay=delay;assert(foc_current_dry_start());
  assert(!ug_pending && !(timer1.SR&TIM_SR_UIF) && !timer1.EGR);
  foc_current_stop();
 }
 reset_session();ug_delay=UINT32_MAX;assert(!foc_current_dry_start());
 assert(current_session.reason==FOC_CURRENT_TIMING && !gpio[0].IDR && !rcc.APB1LENR);
 ug_delay=2;ug_pending=0;timer1.EGR=0;
 reset_session();rcc.APB1LENR=1;assert(!foc_current_dry_start());assert(rcc.APB1LENR==1 && !gpio[0].IDR);
 for(unsigned fault=0;fault<5;fault++) {
  reset_session();assert(foc_current_dry_start());timer1.CNT=3300;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;
  adc1.JDR1=32768;adc2.JDR1=32760;
  if(fault==0)timer2.CNT++;
  if(fault==1)timer2.SMCR=0;
  if(fault==2){dwt_action_read=1;dwt_action=5;}
  if(fault==3)timer2.CNT=2;
  if(fault==4)rcc.APB1LENR=0;
  foc_current_adc_vector_enter();foc_current_adc_irq();
  if(current_session.reason!=FOC_CURRENT_TIMING || current_session.active || current_session.count)
   fprintf(stderr,"epoch fault=%u reason=%u active=%u count=%u hw=%u,%u valid=%u\n",fault,current_session.reason,current_session.active,current_session.count,
    current_session.vector_pending.hardware_before,current_session.vector_pending.hardware_after,current_session.vector_pending.hardware_valid);
  assert(current_session.reason==FOC_CURRENT_TIMING && !current_session.active && !current_session.count);
  assert(!rcc.APB1LENR && !timer2.CR1 && !timer1.CCER && !gpio[0].IDR);
 }
 reset_session();assert(foc_current_dry_start());
 const uint32_t missed_start=current_session.start_cycle;
 timer1.CNT=3300;clock_register.CYCCNT=missed_start+12880;
 adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;adc1.JDR1=32768;adc2.JDR1=32760;fire_adc();
 assert(current_session.count==1);
 timer2.CNT+=2;clock_register.CYCCNT=missed_start+3U*24000U;hardware_update();
 assert(current_session.active && current_session.period==1 && timer2.CNT==3);
 clock_register.CYCCNT+=12880;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;fire_adc();
 assert(!current_session.active && current_session.reason==FOC_CURRENT_TIMING && current_session.count==1);
 assert(!rcc.APB1LENR && !timer2.CR1 && !gpio[0].IDR);
 for(unsigned faults=0;faults<256;faults++) {
  reset_session();current_session.active=true;timer1.CR1=TIM_CR1_CEN;
  timer1.BDTR=(faults&1U)?TIM_BDTR_MOE:0;timer1.CCER=(faults&2U)?1:0;
  timer8.BDTR=(faults&4U)?TIM_BDTR_MOE:0;timer8.CCER=(faults&8U)?1:0;
  gpio[1].IDR=(faults&16U)!=0;gpio[3].IDR=(faults&32U)==0;
  gpio[2].IDR=(faults&64U)==0;gpio[0].IDR=(faults&128U)==0;
  const unsigned expected=(faults&31U)?FOC_CURRENT_OUTPUT:(faults&32U)?FOC_CURRENT_CANCEL:
   (faults&192U)?FOC_CURRENT_DRIVER:0;
  assert(foc_current_safe()==(expected==0));assert(current_session.reason==expected);
  if(expected) assert(!current_session.active && !gpio[0].IDR && !timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE));
 }
 timer8.BDTR=timer8.CCER=0;
 for(unsigned fault=0;fault<6;fault++) {
  reset_session();assert(foc_current_dry_start());timer1.CNT=3300;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;
  dwt_read_step=fault==1?24000U:1U;
  if(fault==2) timer1.SR=TIM_SR_UIF;
  if(fault==3) {dwt_action_read=2;dwt_action=2;}
  if(fault==4) timer1.CNT=6000;
  if(fault==5) clock_register.CYCCNT=UINT32_MAX-1;
  foc_current_adc_vector_enter();dwt_read_step=0;
  assert(current_session.vector_pending.bracket_valid==(fault==0 || fault==5));
  assert(current_session.vector_pending.cycle_end-current_session.vector_pending.cycle==(fault==1?24000U:1U));
  if(fault==3) assert(!current_session.vector_pending.timer_before && (current_session.vector_pending.timer_after&TIM_SR_UIF));
  foc_current_stop();
 }
 reset_session();assert(!foc_current_adc_fast_irq());
 for(unsigned fault=0;fault<10;fault++) {
  reset_session();adc1.JSQR=adc2.JSQR=0;assert(foc_current_dry_start());
  adc1.JSQR=adc2.JSQR=ADC_JSQR_JEXTEN;adc1.IER=ADC_FLAG_JEOS;adc2.IER=0;
  hadc1.State=hadc2.State=0;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS|ADC_FLAG_JEOC;
  adc1.JDR1=32768;adc2.JDR1=32760;timer1.CNT=3300;
  if(fault==1) adc2.ISR=0;
  if(fault==2) adc2.ISR|=ADC_FLAG_JQOVF;
  if(fault==3) {adc2.ISR|=0x100U;adc2.IER=0x100U;}
  if(fault==4) adc1.JSQR=0;
  if(fault==5) adc2.JSQR|=1U;
  if(fault==6) hadc1.State=HAL_ADC_STATE_ERROR_INTERNAL;
  if(fault==7) adc1.IER=0;
  if(fault==8) hadc2.State=HAL_ADC_STATE_ERROR_INTERNAL;
  if(fault==9) {adc1.ISR|=0x100U;adc1.IER|=0x100U;}
  const uint32_t f1=adc1.ISR,f2=adc2.ISR;
  foc_current_adc_vector_enter();const bool handled=foc_current_adc_fast_irq();
  assert(handled==(fault==0));
  assert(current_session.fast_count==(fault==0) && current_session.hal_fallback_count==(fault!=0));
  if(handled) {assert(current_session.count==1 && current_session.active);assert(!adc1.ISR && !adc2.ISR);
   assert((hadc1.State&HAL_ADC_STATE_INJ_EOC) && (hadc2.State&HAL_ADC_STATE_INJ_EOC));}
  else {assert(!current_session.count && current_session.active);assert(adc1.ISR==f1 && adc2.ISR==f2);}
  foc_current_stop();adc1.JSQR=adc2.JSQR=0;hadc1.State=hadc2.State=0;adc1.IER=adc2.IER=0;
 }
 for(unsigned fault=0;fault<2;fault++) {
  reset_session();assert(foc_current_dry_start());adc1.JSQR=adc2.JSQR=ADC_JSQR_JEXTEN;
  adc1.IER=ADC_FLAG_JEOS;adc2.IER=0;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS|ADC_FLAG_JEOC;
  adc1.JDR1=32768;adc2.JDR1=32760;timer1.CNT=3300;
  if(fault==0) timer1.CNT=5820;else gpio[3].IDR=0;
  foc_current_adc_vector_enter();assert(foc_current_adc_fast_irq());
  assert(!current_session.active && current_session.reason==(fault==0 ? FOC_CURRENT_TIMING : FOC_CURRENT_CANCEL));
  assert(!timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE) && !adc1.ISR && !adc2.ISR);
  adc1.JSQR=adc2.JSQR=0;hadc1.State=hadc2.State=0;adc1.IER=adc2.IER=0;
 }
 reset_session();timer1.CR1=TIM_CR1_UDIS;assert(!foc_current_dry_start());
 reset_session();timer1.CR1=TIM_CR1_OPM;assert(!foc_current_dry_start());
 reset_session();timer1.RCR=1;assert(!foc_current_dry_start());timer1.RCR=0;
 reset_session();timer1.SMCR=1;assert(!foc_current_dry_start());timer1.SMCR=0;
 reset_session();timer1.CCMR2=0;assert(!foc_current_dry_start());timer1.CCMR2=TIM_OCMODE_PWM2<<8;
 reset_session();timer8.CCER=1;assert(!foc_current_dry_start());timer8.CCER=0;
 assert(foc_current_dry_start());assert(start_order==2 && !timer1.CCER && !timer1.BDTR && gpio[0].IDR);
 assert(!foc_current_dry_start());
 foc_current_poll();
 motor_current_milliamps_t current={0};
 assert(!foc_current_get_milliamps(&current) && !current.valid);
 motor_foc_observation_t observation;
 assert(!foc_current_get_observation(NULL,&observation) && !observation.current_valid);
 const uint32_t start=clock_register.CYCCNT;
 for(unsigned i=0;i<256;i++) {
  fake_bus_valid=(i&1U)==0U;
  timer1.CNT=current_session.stream.window.ready-90;
  clock_register.CYCCNT=start+i*24000U+12400U;
  adc1.ISR=ADC_FLAG_JEOS|0x80U;adc2.ISR=ADC_FLAG_JEOS|0x100U;
  foc_current_adc_vector_enter();
  timer1.CNT=current_session.stream.window.ready+10;
  clock_register.CYCCNT=start+i*24000U+12880U;
  adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;adc1.JDR1=32768;adc2.JDR1=32760;
  foc_current_adc_irq();assert(!timer1.CCER && !timer1.BDTR);
  assert(current_session.samples[i].cycle==start+i*24000U+12880U);
  assert(current_session.bus[i].valid==fake_bus_valid && !current_session.bus[i].hardware_qualified);
  if(fake_bus_valid)assert(current_session.bus[i].bus_mv==11749);
  assert(current_session.bounds[i].valid && current_session.bounds[i].model_only && !current_session.bounds[i].hardware_qualified);
  assert(current_session.vectors[i].matched && current_session.vectors[i].period==i);
  assert(current_session.vectors[i].cycle==start+i*24000U+12400U);
  assert(current_session.vectors[i].counter==current_session.stream.window.ready-90);
  assert(current_session.stamps[i].entry_cycle-current_session.vectors[i].cycle==480);
  assert(current_session.stamps[i].safe_cycle==current_session.stamps[i].entry_cycle);
  assert(current_session.vectors[i].bracket_valid && current_session.vectors[i].cycle_end==current_session.vectors[i].cycle);
  if(i>=64) {assert(foc_current_get_milliamps(&current));assert(!current.u_ma && !current.v_ma && !current.w_ma);}
  else assert(!foc_current_get_milliamps(&current));
  if(i>=64) {assert(foc_current_get_observation(NULL,&observation));assert(observation.current_valid && !observation.dq_valid);}
  else assert(!foc_current_get_observation(NULL,&observation));
  timer1.CNT=0;clock_register.CYCCNT=start+(i+1U)*24000U;
  hardware_update();
 }
 assert(!foc_current_active() && current_session.count==256 && current_session.reason==0);
 fake_bus_valid=true;
 assert(!foc_current_get_milliamps(&current) && !current.valid);
 assert(!foc_current_get_observation(NULL,&observation) && !observation.current_valid);
 foc_current_poll();foc_current_stop();assert(current_session.reason==0 && primask==0);
 assert(current_session.stream.calibrated && current_session.stream.offset_u==32768);
 assert(!gpio[0].IDR && !timer1.CCER && !timer1.BDTR && !(timer1.CR1&1));
 check_vector_export=true;assert(foc_current_dump() && uart_calls);check_vector_export=false;
 assert(stamp_lines==256);
 assert(poll_lines==1);
 assert(vector_lines==256);
 assert(vector_metadata_lines==1);
 assert(deadline_metadata_lines==1 && deadline_lines==1);
 assert(segment_lines==256 && segment_metadata_lines==1);
 assert(bracket_lines==256);
 assert(epoch_lines==256 && !rcc.APB1LENR && !timer2.CR1);
 for(unsigned fault=0;fault<7;fault++) {
  reset_session();assert(foc_current_dry_start());
  timer1.CNT=3220;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;
  clock_register.CYCCNT=current_session.start_cycle+12880;
  if(fault==1) adc2.ISR=0;
  if(fault==2) adc1.ISR|=ADC_FLAG_JQOVF;
  if(fault==3) timer1.CNT=6000;
  if(fault!=0) foc_current_adc_vector_enter();
  if(fault==4) ++current_session.period;
  if(fault==5) --clock_register.CYCCNT;
  if(fault==6) clock_register.CYCCNT+=24000;
  timer1.CNT=3220;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;
  foc_current_adc_irq();assert(!current_session.count && current_session.reason==FOC_CURRENT_TIMING);
  assert(current_session.deadline.valid && current_session.deadline.stage==1 && (current_session.deadline.reason&1U));
  assert(!current_session.active && !gpio[0].IDR && !timer1.CCER && !timer1.BDTR && !(timer1.CR1&1));
  assert(!foc_current_dry_start());
  foc_current_stop();
 }
 for(unsigned fault=0;fault<5;fault++) {
  reset_session();assert(foc_current_dry_start());timer1.CNT=3220;
  clock_register.CYCCNT=current_session.start_cycle+12880;
  adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;foc_current_adc_vector_enter();
  if(fault==0) timer1.CNT=3209;
  if(fault==1) timer1.CNT=5820;
  if(fault==2) timer1.SR|=TIM_SR_UIF;
  if(fault==3) timer1.CCR4++;
  if(fault==4) adc2.ISR=0;
  foc_current_adc_irq();assert(current_session.reason==FOC_CURRENT_TIMING && !current_session.count);
  const unsigned expected=fault<2 ? 2 : fault==2 ? 4 : fault==3 ? 8 : 1;
  assert(current_session.deadline.reason==expected && current_session.deadline.stage==1);
  assert(!gpio[0].IDR && !timer1.CCER && !timer1.BDTR && !(timer1.CR1&1));
  assert(foc_current_dump());
 }
 for(unsigned counter=3210;counter<=5819;counter+=2609) {
  reset_session();assert(foc_current_dry_start());timer1.CNT=counter;
  clock_register.CYCCNT=current_session.start_cycle+12880;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;
  fire_adc();assert(current_session.count==1 && current_session.active && !current_session.deadline.valid);foc_current_stop();
 }
 reset_session();dwt_read_step=100;foc_current_adc_vector_enter();
 assert(clock_register.CYCCNT==1000 && !current_session.vector_pending_valid);dwt_read_step=0;
 reset_session();clock_register.CYCCNT=UINT32_MAX-1000;assert(foc_current_dry_start());
 timer1.CNT=3220;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;
 clock_register.CYCCNT=UINT32_MAX-100;foc_current_adc_vector_enter();
 clock_register.CYCCNT=99;foc_current_adc_irq();
 assert(current_session.count==1 && current_session.vectors[0].matched && !current_session.vector_pending_valid);
 assert(current_session.stamps[0].entry_cycle-current_session.vectors[0].cycle==200);
 foc_current_stop();
 reset_session();assert(foc_current_dry_start());timer1.CNT=3220;
 clock_register.CYCCNT=current_session.start_cycle+12400;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;
 foc_current_adc_vector_enter();const uint32_t abandoned=current_session.vector_pending.cycle;
 ++current_session.period;++timer2.CNT;clock_register.CYCCNT+=24000;
 adc1.ISR=ADC_FLAG_JEOS|0x80U;adc2.ISR=ADC_FLAG_JEOS|0x100U;
 foc_current_adc_vector_enter();clock_register.CYCCNT+=100;foc_current_adc_irq();
 assert(current_session.count==1 && current_session.vectors[0].matched && current_session.vectors[0].period==1);
 assert(current_session.vectors[0].cycle==abandoned+24000 && current_session.vectors[0].flags1==(ADC_FLAG_JEOS|0x80U));
 foc_current_stop();
 reset_session();assert(foc_current_dry_start());
 clock_register.CYCCNT=UINT32_MAX-50U;current_session.stream.last_cycle=clock_register.CYCCNT;dwt_read_step=100;
 foc_current_poll();assert(current_session.poll_count==1 && primask==0 && current_session.active);
 assert(current_session.polls[0].begin==49 && current_session.polls[0].end==249 && !current_session.polls[0].saved_mask);
 primask=1;clock_register.CYCCNT=1000;current_session.stream.last_cycle=1000;
 foc_current_poll();assert(primask==1 && current_session.polls[1].saved_mask==1);
 assert(current_session.polls[1].end-current_session.polls[1].begin==200);
 primask=0;dwt_read_step=0;
 for(unsigned i=0;i<65;i++)foc_current_poll();
 assert(current_session.poll_count==64 && current_session.poll_dropped==3 && current_session.active);
 foc_current_stop();
 reset_session();assert(foc_current_dry_start());
 current_session.stream.frame=(motor_current_frame_t){.delta_u=1960,.delta_v=-1960,.valid=true};
 assert(foc_current_get_milliamps(&current) && current.u_ma==1000 && current.v_ma==-1000);
 motor_foc_angle_t angle={.radians=0,.source=MOTOR_FOC_ANGLE_COMMAND,.valid=true};
 assert(foc_current_get_observation(&angle,&observation) && observation.dq_valid && observation.d==1.0f);
 assert(observation.angle_source==MOTOR_FOC_ANGLE_COMMAND && primask==0);
 unmask_action=1;assert(!foc_current_get_observation(&angle,&observation) && !observation.current_valid);
 unmask_action=3;assert(!foc_current_get_observation(NULL,&observation) && !observation.current_valid);
 assert(!foc_current_get_milliamps(&current) && !current.valid && !current.u_ma);
 assert(!foc_current_get_observation(&angle,&observation) && !observation.current_valid && !observation.dq_valid && !observation.d);
 hardware_update();assert(current_session.reason==FOC_CURRENT_TIMEOUT && !gpio[0].IDR && !(timer1.CR1&1));
 assert(!foc_current_dry_start());
 reset_session();assert(foc_current_dry_start());gpio[3].IDR=0;hardware_update();
 assert(current_session.reason==FOC_CURRENT_CANCEL && !gpio[0].IDR);
 reset_session();assert(foc_current_dry_start());
 current_session.stream.frame=(motor_current_frame_t){.delta_u=1960,.delta_v=-1960,.valid=true};
 unmask_action=2;assert(!foc_current_get_observation(&angle,&observation) && !observation.current_valid);
 assert(current_session.reason==FOC_CURRENT_CANCEL && !gpio[0].IDR && !primask);
 reset_session();assert(foc_current_dry_start());timer1.BDTR=32768;foc_current_poll();
 assert(current_session.reason==FOC_CURRENT_OUTPUT && !timer1.BDTR);
 reset_session();assert(foc_current_dry_start());primask=1;foc_current_stop();
 assert(current_session.reason==FOC_CURRENT_CANCEL && primask==1);primask=0;
 reset_session();drv_ok=false;assert(!foc_current_dry_start() && !gpio[0].IDR);drv_ok=true;
 reset_session();assert(foc_current_dry_start());adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;adc1.JDR1=0;adc2.JDR1=32768;
 timer1.CNT=current_session.stream.window.ready;clock_register.CYCCNT+=12880;
 foc_current_adc_irq();assert(current_session.reason==FOC_CURRENT_ADC && !gpio[0].IDR);
#if FOC_ENABLE_SYNTHETIC_BENCH
 const unsigned benchmark_uart_before=uart_calls;
 timer1.CR1=TIM_CR1_CEN;assert(!foc_current_shadow_benchmark());timer1.CR1=0;
 gpio[0].IDR=1;assert(!foc_current_shadow_benchmark());gpio[0].IDR=0;
 timer8.BDTR=TIM_BDTR_MOE;assert(!foc_current_shadow_benchmark());timer8.BDTR=0;
 assert(cache_invalidations==0);
 dwt_read_step=6000;
 assert(foc_current_shadow_benchmark());
 dwt_read_step=0;
 assert(cache_invalidations==16);
 assert(stress_lines==16);
 assert(stress_metadata_lines==1);
 assert(stress_profile_lines==16);
 assert(unwind_lines==16 && unwind_metadata_lines==1);
 assert(trig_lines==1);
 assert(sweep_lines==128 && sweep_metadata_lines==1);
 assert(long_lines==32 && long_metadata_lines==1);
 assert(replay_lines==8 && replay_metadata_lines==1);
 assert(uart_calls-benchmark_uart_before==291);
 assert(current_session.reason==FOC_CURRENT_ADC && !gpio[0].IDR && !timer1.CR1 && !timer1.CCER && !timer1.BDTR);
#else
 assert(!foc_current_shadow_benchmark() && !cache_invalidations);
#endif
 for(unsigned fault=0;fault<8;fault++) {
  timer1.CCMR2=(TIM_OCMODE_PWM2<<8)|0x68;
  reset_session();assert(foc_current_submit_start());
  const uint32_t start=current_session.start_cycle;
  for(unsigned i=0;i<64;i++) {
   timer1.CNT=3220;clock_register.CYCCNT=start+i*24000U+12880U;
   adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;adc1.JDR1=32768;adc2.JDR1=32760;fire_adc();
   timer1.CNT=0;clock_register.CYCCNT=start+(i+1U)*24000U;hardware_update();
  }
  fake_bus_valid=fault!=0;fake_bus_age=fault==1?24001U:fault==2?UINT32_MAX:12000U;
  fake_bus_mv=fault==3?3999U:fault==4?14001U:fault==5?0U:fault==6?4000U:14000U;
  if(fault>=6)fake_bus_age=24000U;
  timer1.CNT=3220;clock_register.CYCCNT=start+64*24000U+12880U;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;fire_adc();
  if(fault<6) {
   assert(!current_session.active && current_session.reason==FOC_CURRENT_SHADOW);
   assert(current_session.shadow_state.fault==MOTOR_FOC_SHADOW_BUS && !current_session.shadow[64].valid);
   assert(!current_session.submit_count && !timer1.CCR1 && !timer1.CCR2 && !timer1.CCR3 && !gpio[0].IDR);
  } else {
   if(!current_session.active || !current_session.shadow[64].valid || current_session.submit_count!=1)
    fprintf(stderr,"bus boundary=%u reason=%u shadow_fault=%u pi_fault=%u age=%u mv=%u\n",fault,current_session.reason,
     current_session.shadow_state.fault,current_session.shadow_state.pi.fault,fake_bus_age,fake_bus_mv);
   assert(current_session.active && current_session.shadow[64].valid && current_session.submit_count==1);
   assert(timer1.CCR1 && timer1.CCR2 && timer1.CCR3);
   timer1.CNT=0;clock_register.CYCCNT=start+65*24000U;hardware_update();
   fake_bus_valid=false;timer1.CNT=3220;clock_register.CYCCNT+=12880;
   adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;fire_adc();
   assert(!current_session.active && current_session.reason==FOC_CURRENT_SHADOW && current_session.submit_count==1);
   assert(!current_session.shadow[65].valid && !timer1.CCR1 && !timer1.CCR2 && !timer1.CCR3 && !gpio[0].IDR);
  }
  foc_current_stop();fake_bus_valid=true;fake_bus_age=12000;fake_bus_mv=11749;
 }
 reset_session();assert(foc_current_shadow_start());
 const uint32_t shadow_start=clock_register.CYCCNT;
 for(unsigned i=0;i<256;i++) {
  timer1.CNT=current_session.stream.window.ready+10;
  clock_register.CYCCNT=shadow_start+i*24000U+12880U;
  adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;adc1.JDR1=32768;adc2.JDR1=32760;
  fire_adc();assert(!timer1.CCER && !timer1.BDTR && !timer1.CCR1 && !timer1.CCR2 && !timer1.CCR3);
  timer1.CNT=0;clock_register.CYCCNT=shadow_start+(i+1U)*24000U;hardware_update();
 }
 assert(!current_session.active && current_session.reason==0 && current_session.shadow_count==192);
 assert(current_session.shadow[64].valid && current_session.shadow[64].shadow_only);
 assert(current_session.shadow[64].duty[0]!=timer1.CCR1 && !current_session.shadow[64].applied_vd && !current_session.shadow[64].applied_vq);
 assert(foc_current_dump() && !gpio[0].IDR);
 for(unsigned elapsed=5999;elapsed<=6000;elapsed++) {
  reset_session();assert(foc_current_shadow_start());
  const uint32_t start=clock_register.CYCCNT;
  for(unsigned i=0;i<64;i++) {
   timer1.CNT=current_session.stream.window.ready+10;clock_register.CYCCNT=start+i*24000U+12880U;
   adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;adc1.JDR1=32768;adc2.JDR1=32760;fire_adc();
   timer1.CNT=0;clock_register.CYCCNT=start+(i+1U)*24000U;hardware_update();
  }
  timer1.CNT=current_session.stream.window.ready+10;clock_register.CYCCNT=start+64*24000U+12880U;
  adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;foc_current_adc_vector_enter();dwt_read_step=elapsed;foc_current_adc_irq();dwt_read_step=0;
  assert(current_session.shadow_cycles[64]==elapsed);
  assert(current_session.stamps[64].safe_cycle-current_session.stamps[64].entry_cycle==elapsed);
  assert(current_session.samples[64].cycle-current_session.stamps[64].safe_cycle==elapsed);
  assert(current_session.timing.valid && current_session.timing.index==64);
  assert(current_session.timing.plan_end-current_session.timing.begin==elapsed);
  assert(current_session.timing.begin-current_session.timing.entry>0);
  assert(current_session.timing.stopped==(elapsed==6000));
  assert(current_session.timing.entry_counter==current_session.stream.window.ready+10);
  if(elapsed==5999) assert(current_session.active && current_session.reason==0 && current_session.shadow[64].valid);
  else assert(!current_session.active && current_session.reason==FOC_CURRENT_SHADOW && !current_session.shadow[64].valid &&
    !current_session.shadow[64].duty[0] && !gpio[0].IDR && !timer1.CCER && !timer1.BDTR && !(timer1.CR1&1));
 }
 for(unsigned action=1;action<=4;action++) {
  reset_session();assert(foc_current_shadow_start());const uint32_t start=clock_register.CYCCNT;
  for(unsigned i=0;i<64;i++) {
   timer1.CNT=3220;clock_register.CYCCNT=start+i*24000U+12880U;
   adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;adc1.JDR1=32768;adc2.JDR1=32760;fire_adc();
   timer1.CNT=0;clock_register.CYCCNT=start+(i+1U)*24000U;hardware_update();
  }
  timer1.CNT=3220;clock_register.CYCCNT=start+64*24000U+12880U;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;
  foc_current_adc_vector_enter();dwt_read_step=1;dwt_action_read=5;dwt_action=action;foc_current_adc_irq();dwt_read_step=0;
  assert(current_session.reason==FOC_CURRENT_TIMING && current_session.deadline.stage==2);
  assert(current_session.deadline.reason==(action==2 ? 4U : action==3 ? 8U : 16U));
  assert(current_session.shadow_cycles[64]==1 && !current_session.shadow[64].valid && !current_session.shadow_count);
  assert(!gpio[0].IDR && !timer1.CCER && !timer1.BDTR && !(timer1.CR1&1));
  assert(foc_current_dump());
 }
 timer1.CCMR2=(TIM_OCMODE_PWM2<<8)|0x68;
 reset_session();assert(foc_current_submit_start());
 const uint32_t submit_start=current_session.start_cycle;
 for(unsigned i=0;i<256;i++) {
  timer1.CNT=3220;clock_register.CYCCNT=submit_start+i*24000U+12880U;
  adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;adc1.JDR1=32768;adc2.JDR1=32760;fire_adc();
  assert(current_session.active && current_session.count==i+1 && timer1.CCR4==2790);
  if(i<64)assert(!timer1.CCR1 && !timer1.CCR2 && !timer1.CCR3);
  else {
   assert(current_session.submit[i].prepared && !current_session.submit[i].update_seen);
   assert(timer1.CCR1==current_session.shadow[i].duty[0] && timer1.CCR2==current_session.shadow[i].duty[1] && timer1.CCR3==current_session.shadow[i].duty[2]);
  }
  assert(!timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE));
  timer1.CNT=0;clock_register.CYCCNT=submit_start+(i+1U)*24000U;hardware_update();
  if(i>=64)assert(current_session.submit[i].update_seen);
 }
 assert(!current_session.active && !current_session.reason && current_session.submit_count==192 && current_session.update_count==192);
 assert(!timer1.CCR1 && !timer1.CCR2 && !timer1.CCR3 && timer1.CCR4==2790 && !rcc.APB1LENR);
 assert(foc_current_dump());
 for(unsigned fault=0;fault<9;fault++) {
  reset_session();assert(foc_current_submit_start());timer1.CNT=3300;clock_register.CYCCNT=current_session.start_cycle+13200;
  const motor_current_frame_t frame={.valid=true,.cycle=clock_register.CYCCNT-100,.period_id=0};
  current_session.shadow[0]=(motor_pwm_plan_t){.valid=true,.shadow_only=true,.source_period=0,.target_period=1,
   .cycle=frame.cycle,.duty={1589,1589,1589}};
  if(fault==0)timer1.CNT=5820;
  if(fault==1)timer1.CCMR1&=~8U;
  if(fault==2)current_session.shadow[0].target_period=2;
  if(fault==3)current_session.shadow[0].duty[0]=2700;
  if(fault==4){dwt_action_read=2;dwt_action=5;}
  if(fault==5){dwt_action_read=2;dwt_action=6;}
  if(fault==6){dwt_action_read=2;dwt_action=4;}
  if(fault==7)current_session.shadow[0].cycle++;
  if(fault==8)timer1.SR=TIM_SR_UIF;
  assert(!foc_current_submit(0,&frame));
  assert(!current_session.active && current_session.reason==FOC_CURRENT_TIMING && !current_session.shadow[0].valid);
  assert(!timer1.CCR1 && !timer1.CCR2 && !timer1.CCR3 && !gpio[0].IDR && !rcc.APB1LENR);
  timer1.CCMR1=0x6868;
 }
 for(unsigned channel=1;channel<=2;channel++) for(unsigned action=1;action<=3;action++) {
  reset_session();assert(foc_current_submit_start());timer1.CNT=3300;clock_register.CYCCNT=current_session.start_cycle+13200;
  const motor_current_frame_t frame={.valid=true,.cycle=clock_register.CYCCNT-100};
  current_session.shadow[0]=(motor_pwm_plan_t){.valid=true,.shadow_only=true,.target_period=1,.cycle=frame.cycle,.duty={1589,1589,1589}};
  write_fault_channel=channel;write_fault_action=action;
  assert(!foc_current_submit(0,&frame));
  assert(!current_session.active && current_session.reason==FOC_CURRENT_TIMING && !current_session.shadow[0].valid);
  assert(!timer1.CCR1 && !timer1.CCR2 && !timer1.CCR3 && !gpio[0].IDR && !rcc.APB1LENR);
 }
 for(unsigned fault=0;fault<5;fault++) {
  reset_session();assert(foc_current_submit_start());timer1.CNT=3300;clock_register.CYCCNT=current_session.start_cycle+13200;
  const motor_current_frame_t frame={.valid=true,.cycle=clock_register.CYCCNT-100};
  current_session.shadow[0]=(motor_pwm_plan_t){.valid=true,.shadow_only=true,.target_period=1,.cycle=frame.cycle,.duty={1589,1589,1589}};
  assert(foc_current_submit(0,&frame));timer1.CNT=0;
  if(fault==0)timer1.CCR1++;
  if(fault==1)timer2.CNT++;
  if(fault==2)timer1.CNT=2790;
  if(fault==3)timer1.CCMR1&=~8U;
  if(fault==4)timer1.SR=TIM_SR_UIF;
  clock_register.CYCCNT=current_session.start_cycle+24000;hardware_update();
  assert(!current_session.active && current_session.reason==FOC_CURRENT_TIMING && !current_session.shadow[0].valid);
  assert(!timer1.CCR1 && !timer1.CCR2 && !timer1.CCR3 && !gpio[0].IDR && !rcc.APB1LENR);
  timer1.CCMR1=0x6868;
 }
 return 0;
}
'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);(folder/'fake.h').write_text(fake,encoding='utf-8')
            for name in ('adc.h','tim.h','drv8301.h','usart.h'):(folder/name).write_text('#include "fake.h"\n',encoding='utf-8')
            path=folder/'adapter.c';path.write_text(harness,encoding='utf-8')
            for opt,bench in ((o,b) for o in ('-O0','-O2') for b in (0,1)):
                binary=folder/f'adapter_{opt[1:]}_{bench}.exe'
                modules=['motor_current_frame.c','motor_foc_observation.c','foc_math.c','motor_current_pi.c','motor_pwm_plan.c','motor_foc_shadow.c','motor_timer_bounds.c']
                result=subprocess.run(['gcc','-std=gnu11',opt,f'-DFOC_ENABLE_SYNTHETIC_BENCH={bench}','-Wall','-Wextra','-Werror','-I',str(folder),'-I',str(ROOT/'Core/Inc'),'-I',str(ROOT/'Core/Src'),str(path),*[str(ROOT/'Core/Src'/name) for name in modules],'-o',str(binary),'-lm'],capture_output=True,text=True)
                self.assertEqual(result.returncode,0,result.stderr)
                result=subprocess.run([str(binary)],capture_output=True,text=True)
                self.assertEqual(result.returncode,0,result.stderr)


if __name__=='__main__':unittest.main()
