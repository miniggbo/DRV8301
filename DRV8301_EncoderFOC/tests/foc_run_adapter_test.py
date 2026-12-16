import ast
import pathlib
import subprocess
import tempfile
import unittest

ROOT=pathlib.Path(__file__).resolve().parents[1]


class FocRunAdapterTest(unittest.TestCase):
    def test_actual_adapter_guards_and_stop_during_initialization(self):
        tree=ast.parse((ROOT/'tests/foc_current_adapter_test.py').read_text(encoding='utf-8'))
        fake=next(n.value.value for n in ast.walk(tree) if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='fake' for t in n.targets))
        fake=fake.replace('#define TIM1_UP_IRQn 1U','#define TIM1_UP_IRQn 1U\n#define TIM5_IRQn 2U\n#define TIM1 (&timer1)\n#define TIM8 (&timer8)')
        fake=fake.replace('#define TIM_BDTR_MOE 32768U','#define TIM_BDTR_MOE 32768U\n#define TIM_BDTR_AOE 16384U')
        fake=fake.replace('#define TIM_BDTR_MOE 32768U','#define PendSV_IRQn 3U\n#define SCB_ICSR_PENDSVCLR_Msk 1U\n#define SCB_ICSR_PENDSVSET_Msk 2U\nstatic struct {uint32_t ICSR;} fake_scb;\n#define SCB (&fake_scb)\n#define __DMB() ((void)0)\n#define TIM_BDTR_MOE 32768U')
        fake=fake.replace('assert(p==1 && s==0)','assert(p==(irq==TIM5_IRQn?0:irq==PendSV_IRQn?2:1) && s==0)')
        fake=fake.replace('static bool drv_ok=true;','static bool drv_ok=true,stop_during_driver;\nvoid foc_run_stop(void);')
        fake=fake.replace('gpio[0].IDR=drv_ok;return drv_ok;','gpio[0].IDR=drv_ok;if(stop_during_driver)foc_run_stop();return drv_ok;')
        fake=fake.replace('start_order=2;return HAL_OK;','start_order=2;h->Instance->IER=ADC_FLAG_JEOS;return HAL_OK;')
        fake=fake.replace('static int huart3;','static void HAL_NVIC_DisableIRQ(unsigned irq){(void)irq;}\nstatic int huart3;')
        fake=fake.replace('static fake_clock_t *read_dwt(void)', 'void foc_run_stop(void);\nstatic fake_clock_t *read_dwt(void)')
        fake=fake.replace('if(dwt_action==6) timer1.CCR1++;','if(dwt_action==6) timer1.CCR1++;\n  if(dwt_action==7) foc_run_stop();')
        source=r'''
#include <assert.h>
#include "fake.h"
#include "foc_bus.h"
static void fake_pending_irq(void){if(unmask_action==1){unmask_action=0;foc_run_stop();}}
static bool bus_ok=true;
void foc_bus_acquire(uint32_t p){(void)p;}
void foc_bus_release(void){}
void foc_bus_capture(uint32_t p){(void)p;}
void foc_bus_period_begin(uint32_t p){(void)p;}
bool foc_bus_get(uint32_t now,uint32_t age,foc_bus_record_t *r){
 (void)age;*r=(foc_bus_record_t){.bus_mv=11500,.delivery_begin=now-13000,.delivery_end=now-1,.valid=true};return bus_ok;
}
#include "foc_epoch.c"
#include "foc_run.c"
#define foc_run_start(powered) foc_run_start(powered,foc_run_generation())
static void reset(void){
 foc_run_stop();run_state=(run_state_t){0};timer1=(timer_t){.ARR=5999,.CR2=TIM_TRGO2_OC4REF|TIM_TRGO_UPDATE,
  .CCMR1=0x6868,.CCMR2=0x7068,.CCR4=2790,.BDTR=60};timer8=(timer_t){0};
 gpio[0].IDR=gpio[1].IDR=0;gpio[2].IDR=gpio[3].IDR=1;adc1.JSQR=adc2.JSQR=0x60;
 hadc1.State=hadc2.State=0;adc1.IER=adc2.IER=0;adc_common.CCR=ADC_CLOCK_ASYNC_DIV2|ADC_DUALMODE_INJECSIMULT;
 drv_ok=bus_ok=true;stop_during_driver=false;dwt_read_step=0;clock_register.CYCCNT=100000;tick=0;
 write_fault_channel=0;SystemCoreClock=480000000;
}
static void update(unsigned period){
 clock_register.CYCCNT=100000+period*24000;timer1.CNT=0;timer2.CNT=period;timer1.SR=0;
 if(period){foc_run_period_irq();foc_run_observer_irq();}
}
static void frame(unsigned period){
 update(period);if(!run_state.active)return;
 timer1.CNT=3300;clock_register.CYCCNT+=13200;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;
 adc1.JDR1=32768;adc2.JDR1=32760;assert(foc_run_adc_irq());
}
static void off(void){
 assert(!run_state.active && !timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE) && !timer8.CCER);
 assert(!gpio[0].IDR && !gpio[1].IDR && !rcc.APB1LENR && !run_state.pending.valid);
}
int main(void){
#if FOC_SPEED20_DIAGNOSTIC
 {
 reset();assert(!foc_run_speed20(true,foc_run_generation()));off();
 assert(foc_run_arm_rotation_faster());assert(!foc_run_speed20(true,foc_run_generation()));off();
 assert(foc_run_arm_speed20());assert(!foc_run_rotate_faster(true,foc_run_generation()));off();
 assert(!foc_run_speed20(true,foc_run_generation()));off();
 reset();assert(foc_run_arm_speed20());tick=3000;assert(!foc_run_speed20(true,foc_run_generation()));off();
 reset();assert(foc_run_arm_speed20());const uint32_t stale=foc_run_generation();foc_run_stop();
 assert(!foc_run_speed20(true,stale));off();
 reset();assert(!foc_run_rotate_faster(false,foc_run_generation()));off();
 assert(foc_run_speed20(false,foc_run_generation()));
 assert(run_state.duration_ms==15000 && run_state.reference_ma==400 && run_state.voltage_limit_mv==400);
 assert(run_hold_period()==202064 && run_record_stride()==2813);
 assert(fabsf(run_state.rotation.startup.config.target_speed-125.663706f)<.001f);
 assert(fabsf(run_state.rotation.startup.config.acceleration-12.5663706f)<.001f);
 for(unsigned i=0;i<300064;i++){frame(i);assert(run_state.active && !timer1.CCER && !timer8.CCER);}
 update(300064);off();assert(!run_state.reason && run_state.frames==300064 && run_state.plans==300000);
 assert(run_state.record_count==107 && motor_phase_trace_meta()->count==8192);
 assert(fabsf(run_state.rotation.startup.speed-125.663706f)<.001f);
 reset();assert(foc_run_speed20(false,foc_run_generation()));tick=15049;foc_run_poll();assert(run_state.active);
 tick=15050;foc_run_poll();off();assert(run_state.reason==FOC_RUN_TIMEOUT);
 reset();assert(foc_run_arm_speed20());assert(foc_run_speed20(true,foc_run_generation()));
 for(unsigned i=0;i<70;i++)frame(i);assert(run_state.bridge);foc_run_stop();off();
 reset();assert(foc_run_speed20(false,foc_run_generation()));for(unsigned i=0;i<65;i++)frame(i);
 dwt_read_step=6000;frame(65);off();assert(run_state.reason==FOC_RUN_MATH);
 reset();stop_during_driver=true;assert(!foc_run_speed20(false,foc_run_generation()));off();
 reset();gpio[1].IDR=1;assert(!foc_run_speed20(false,foc_run_generation()));gpio[1].IDR=0;off();
 return 0;
 }
#endif
#if FOC_RESISTANCE_PHASE_MAP
 reset();assert(!foc_run_resistance_phase_map(true,foc_run_generation()));off();
 assert(foc_run_arm_resistance_probe());assert(!foc_run_resistance_phase_map(true,foc_run_generation()));off();
 assert(foc_run_arm_resistance_phase_map());assert(!foc_run_resistance_probe(true,foc_run_generation()));off();
 assert(!foc_run_resistance_phase_map(true,foc_run_generation()));off();
 reset();assert(foc_run_arm_resistance_phase_map());tick=3000;assert(!foc_run_resistance_phase_map(true,foc_run_generation()));off();
 reset();assert(foc_run_arm_resistance_phase_map());const uint32_t stale=foc_run_generation();foc_run_stop();
 assert(!foc_run_resistance_phase_map(true,stale));off();
 reset();assert(foc_run_resistance_phase_map(false,foc_run_generation()));
 for(unsigned i=0;i<192064;i++){frame(i);assert(run_state.active && !timer1.CCER && !run_state.rotating);}
 update(192064);off();assert(!run_state.reason && run_state.frames==192064 && run_state.plans==192000);
 assert(motor_resistance_probe_count()==756);
 motor_resistance_probe_record_t probe;assert(motor_resistance_probe_get(755,&probe));
 assert(probe.stage==11 && probe.input.period==192032 && probe.input.source==1);
 assert(fabsf(probe.input.command_angle-5.235987756f)<1e-6f);
 reset();assert(foc_run_arm_resistance_phase_map());assert(foc_run_resistance_phase_map(true,foc_run_generation()));
 for(unsigned i=0;i<70;i++)frame(i);assert(run_state.bridge && !run_state.rotating && !timer8.CCER);
 foc_run_stop();off();
 reset();assert(foc_run_resistance_phase_map(false,foc_run_generation()));tick=9649;foc_run_poll();assert(run_state.active);
 tick=9650;foc_run_poll();off();assert(run_state.reason==FOC_RUN_TIMEOUT);
 reset();assert(foc_run_resistance_phase_map(false,foc_run_generation()));for(unsigned i=0;i<65;i++)frame(i);
 dwt_read_step=6000;frame(65);off();assert(run_state.reason==FOC_RUN_MATH);
 reset();stop_during_driver=true;assert(!foc_run_resistance_phase_map(false,foc_run_generation()));off();
 reset();gpio[1].IDR=1;assert(!foc_run_resistance_phase_map(false,foc_run_generation()));gpio[1].IDR=0;off();
 return 0;
#endif
#if FOC_RESISTANCE_PROBE && !FOC_RESISTANCE_PHASE_MAP
 reset();assert(!foc_run_resistance_probe(true,foc_run_generation()));off();
 assert(foc_run_arm());assert(!foc_run_resistance_probe(true,foc_run_generation()));off();
 assert(foc_run_arm_resistance_probe());assert(!foc_run_rotate_faster(true,foc_run_generation()));off();
 assert(!foc_run_resistance_probe(true,foc_run_generation()));off();
 reset();assert(foc_run_arm_resistance_probe());tick=3000;assert(!foc_run_resistance_probe(true,foc_run_generation()));off();
 reset();assert(foc_run_arm_resistance_probe());const uint32_t stale=foc_run_generation();foc_run_stop();
 assert(!foc_run_resistance_probe(true,stale));off();
 reset();assert(foc_run_resistance_probe(false,foc_run_generation()));
 for(unsigned i=0;i<120064;i++){frame(i);assert(run_state.active && !timer1.CCER && !run_state.rotating);}
 update(120064);off();assert(!run_state.reason && run_state.frames==120064 && run_state.plans==120000);
 assert(motor_resistance_probe_count()==378);
 motor_resistance_probe_record_t probe;assert(motor_resistance_probe_get(377,&probe));
 assert(probe.stage==5 && probe.input.period==120032 && probe.input.source==1);
 reset();assert(foc_run_arm_resistance_probe());assert(foc_run_resistance_probe(true,foc_run_generation()));
 for(unsigned i=0;i<70;i++)frame(i);assert(run_state.bridge && !run_state.rotating && !timer8.CCER);
 foc_run_stop();off();assert(!run_state.armed);
 reset();assert(foc_run_resistance_probe(false,foc_run_generation()));tick=6049;foc_run_poll();assert(run_state.active);
 tick=6050;foc_run_poll();off();assert(run_state.reason==FOC_RUN_TIMEOUT);
 reset();assert(foc_run_resistance_probe(false,foc_run_generation()));for(unsigned i=0;i<65;i++)frame(i);
 dwt_read_step=6000;frame(65);off();assert(run_state.reason==FOC_RUN_MATH);
 reset();stop_during_driver=true;assert(!foc_run_resistance_probe(false,foc_run_generation()));off();
 reset();gpio[1].IDR=1;assert(!foc_run_resistance_probe(false,foc_run_generation()));gpio[1].IDR=0;off();
 return 0;
#endif
#if FOC_PHASE_CAPTURE
#if FOC_PHASE_TRACE_LONG
 reset();assert(!foc_run_rotate(false,foc_run_generation()));off();
 assert(foc_run_arm_rotation_faster());tick=3000;assert(!foc_run_rotate_faster(true,foc_run_generation()));off();
 reset();assert(foc_run_arm_rotation_faster());const uint32_t stale=foc_run_generation();foc_run_stop();
 assert(!foc_run_rotate_faster(true,stale));off();
 reset();assert(foc_run_rotate_faster(false,foc_run_generation()));
 for(unsigned i=0;i<200064;i++){frame(i);assert(run_state.active && !timer1.CCER && !timer8.CCER);}
 update(200064);off();assert(!run_state.reason && run_state.frames==200064 && run_state.record_count==107);
 assert(motor_phase_trace_meta()->count==8192);
#endif
 reset();assert(!foc_run_rotate_faster(true,foc_run_generation()));off();
 assert(foc_run_arm_rotation_400());assert(!foc_run_rotate_faster(true,foc_run_generation()));off();
 assert(foc_run_arm_rotation_faster());assert(foc_run_rotate_faster(true,foc_run_generation()));
 for(unsigned i=0;i<70;i++)frame(i);
 assert(run_state.powered && run_state.rotating && run_state.bridge && !timer8.CCER);
 assert(run_state.rotation.startup.handover.stage==MOTOR_FOC_HANDOVER_OPENLOOP);
 foc_run_stop();off();assert(foc_run_clear());assert(!foc_run_rotate_faster(true,foc_run_generation()));off();
 reset();assert(foc_run_arm());assert(!foc_run_start(true));off();
 reset();assert(foc_run_rotate_faster(false,foc_run_generation()));
 for(unsigned i=0;i<65;i++)frame(i);
 dwt_read_step=6000;frame(65);off();assert(run_state.reason==FOC_RUN_MATH);
 reset();gpio[1].IDR=1;assert(!foc_run_rotate_faster(false,foc_run_generation()));gpio[1].IDR=0;off();
 reset();motor_foc_run_observer_output_t classified={.raw={.valid=true},.filtered={.observable=true},.pll={.rejection=255}};
 for(unsigned i=1;i<PHASE_REJECT_COUNT;i++){
  classified.phase_rejection=i;run_observer_record(&classified,102065);
  assert(run_state.phase_rejected[2][i]==1U);
 }
 assert(run_state.quality[2].unknown==PHASE_REJECT_COUNT-1U);
 classified.phase_rejection=0;classified.pll.rejection=0;run_observer_record(&classified,102065);
 assert(run_state.quality[2].unknown==PHASE_REJECT_COUNT-1U);
 return 0;
#endif
#if FOC_PHASE_BENCH
 reset();assert(foc_run_arm_rotation_faster());assert(!foc_run_rotate_faster(true,foc_run_generation()));off();
 assert(foc_run_rotate_faster(false,foc_run_generation()));for(unsigned i=0;i<70;i++)frame(i);
 assert(!run_state.powered && run_state.rotation.initialized);foc_run_stop();off();
 reset();timer1.CCER=1;assert(!foc_run_phase_bench(foc_run_generation()));timer1.CCER=0;
 gpio[1].IDR=1;assert(!foc_run_phase_bench(foc_run_generation()));gpio[1].IDR=0;
 assert(!foc_run_phase_bench(foc_run_generation()+1));
 SystemCoreClock=240000000;assert(!foc_run_phase_bench(foc_run_generation()));SystemCoreClock=480000000;
 dwt_read_step=0;assert(!foc_run_phase_bench(foc_run_generation()));off();assert(phase_bench_reason==FOC_RUN_TIMING);
 dwt_read_step=10;assert(foc_run_phase_bench(foc_run_generation()));off();
 for(unsigned i=0;i<6;i++){assert(phase_bench_count[i]);assert(phase_bench_max[i]==10);}
 dwt_read_step=6000;assert(!foc_run_phase_bench(foc_run_generation()));off();assert(phase_bench_reason==FOC_RUN_MATH);
 dwt_read_step=10;dwt_action_read=2;dwt_action=7;
 assert(!foc_run_phase_bench(foc_run_generation()));off();return 0;
#endif
#if FOC_OBSERVER_LAG_CANDIDATE
 reset();assert(foc_run_arm_rotation());
 assert(!foc_run_rotate(true,foc_run_generation()));assert(!run_state.armed);off();
 assert(foc_run_rotate(false,foc_run_generation()));for(unsigned i=0;i<65;i++)frame(i);
 foc_run_stop();off();return 0;
#endif
#if FOC_OBSERVER_LAG_POSTSTOP
 reset();assert(foc_run_rotate(false,foc_run_generation()));frame(0);
 run_record_t lag_record={.lag_raw={.period=10,.midpoint_cycle=1234,.angle=1,.speed=62.831853f,
  .source=MOTOR_BEMF_SYNTHETIC,.status=MOTOR_BEMF_TRACK_CANDIDATE,.valid=true}};
 motor_bemf_lag_output_t lag;
 assert(!run_poststop_lag(&lag_record,&lag));assert(!lag.valid);
 foc_run_stop();off();assert(run_poststop_lag(&lag_record,&lag));
 assert(lag.valid && lag.nominal_only && !lag.hardware_qualified && lag.period==10);
 timer1.BDTR|=TIM_BDTR_MOE;assert(!run_poststop_lag(&lag_record,&lag));timer1.BDTR&=~TIM_BDTR_MOE;
 gpio[0].IDR=1;assert(!run_poststop_lag(&lag_record,&lag));gpio[0].IDR=0;
 lag_record.lag_raw.valid=false;assert(!run_poststop_lag(&lag_record,&lag));
#endif
 reset();assert(foc_run_arm_rotation_400());assert(!foc_run_rotate_faster(true,foc_run_generation()));
 assert(foc_run_arm_rotation_faster());assert(!foc_run_rotate_400(true,foc_run_generation()));
 assert(!foc_run_rotate_faster(true,foc_run_generation()));
 assert(!run_start(false,foc_run_generation(),true,200U,400U,10000U));
 assert(!run_start(false,foc_run_generation(),true,400U,250U,10000U));
 assert(!run_start(false,foc_run_generation(),true,400U,400U,5000U));
 assert(foc_run_arm_rotation_faster());tick=3000;assert(!foc_run_rotate_faster(true,foc_run_generation()));
 reset();assert(foc_run_arm_rotation_faster());foc_run_stop();assert(!foc_run_rotate_faster(true,foc_run_generation()));
 reset();assert(foc_run_rotate_faster(false,foc_run_generation()));
 assert(run_state.duration_ms==10000 && run_state.reference_ma==400 && run_state.voltage_limit_mv==400);
 assert(run_state.control.pi.config.voltage_limit_v==.4f && run_hold_period()==102064U);
 for(unsigned i=0;i<200064;i++){
  frame(i);assert(run_state.active && !timer1.CCER);
  if(run_state.record_count && run_state.records[run_state.record_count-1U].period==i){
   const run_record_t *r=&run_state.records[run_state.record_count-1U];
   assert(r->pi_integral_d==run_state.control.pi.integral_d && r->pi_integral_q==run_state.control.pi.integral_q);
  }
 }
 update(200064);off();assert(!run_state.reason && run_state.plans==200000 && run_state.record_count==107);
 assert(run_state.records[106].period==198814 && fabsf(run_state.rotation.startup.speed-62.8318531f)<.01f);
 unsigned phase_bins=0;
 for(unsigned i=0;i<run_state.record_count;i++){
  const run_record_t *r=&run_state.records[i];assert(r->pi_limit==.4f);
  if(r->period>=102064)phase_bins|=1U<<((unsigned)(r->angle*16.0f/6.28318530718f)%16U);
 }
 assert(phase_bins==65535U);
 assert(run_state.quality[1].frames==100000U && run_state.quality[2].frames==97999U);
 reset();assert(foc_run_rotate_faster(false,foc_run_generation()));tick=10049;foc_run_poll();assert(run_state.active);
 tick=10050;foc_run_poll();off();assert(run_state.reason==FOC_RUN_TIMEOUT);
 reset();assert(foc_run_arm_rotation_faster());assert(foc_run_rotate_faster(true,foc_run_generation()));
 for(unsigned i=0;i<66;i++)frame(i);assert(run_state.bridge);foc_run_stop();off();
 run_state=(run_state_t){.duration_ms=10000};
 motor_foc_run_observer_output_t fast_trace={.raw={.valid=true},.filtered={.observable=true}};
 for(unsigned p=102048;p<=102080;p++){
  fast_trace.pll.rejection=p==102064?MOTOR_BEMF_REJECT_TRACK_SPEED:0;
  fast_trace.pll.speed_rejection=p==102064?MOTOR_BEMF_SPEED_BELOW:0;run_observer_speed_trace(&fast_trace,p);
 }
 assert(run_state.speed_trace_trigger==102064 && run_state.speed_trace_count==32 && !run_state.speed_trace_remaining);
 run_state=(run_state_t){.duration_ms=5000};
 motor_foc_run_observer_output_t speed_trace={.raw={.valid=true},.filtered={.observable=true}};
 observer_job.current.alpha=.25f;observer_job.voltage.beta=-.5f;
 for(unsigned p=52000;p<52120;p++){
  observer_job.applied_period=p;observer_job.bus_mv=11000+p%10U;
  observer_job.compare[0]=1234;observer_job.compare[1]=1357;observer_job.compare[2]=1468;
  observer_job.sign_mask=33U;
  run_state.applied.duty[0]=2000;
  speed_trace.raw.cycle=p*24000U;speed_trace.raw.previous_cycle=(p-1U)*24000U;
  speed_trace.raw.emf_alpha=(float)p;speed_trace.filtered.emf_beta=-(float)p;
  speed_trace.pll.rejection=p==52080U?MOTOR_BEMF_REJECT_TRACK_SPEED:0;
  speed_trace.pll.speed_rejection=p==52080U?MOTOR_BEMF_SPEED_BELOW:0;
  run_observer_speed_trace(&speed_trace,p);
 }
 assert(run_state.speed_trace_trigger==52080U && run_state.speed_trace_count==32U && !run_state.speed_trace_remaining);
 for(unsigned i=0;i<32;i++){
  const run_speed_trace_t *r=&run_state.speed_trace[(run_state.speed_trace_head+i)%32U];
  assert(r->period==52065U+i && r->cycle==(52065U+i)*24000U);
  assert(r->raw_alpha==(float)r->period && r->filtered_beta==-(float)r->period);
  assert(r->current_alpha==.25f && r->voltage_beta==-.5f);
  assert(r->applied_period==r->period && r->bus_mv==11000+r->period%10U);
  assert(r->compare[0]==1234 && r->compare[1]==1357 && r->compare[2]==1468);
  assert(r->sign_mask==33U);
 }
 run_state=(run_state_t){.duration_ms=1000};run_observer_speed_trace(&speed_trace,52080);assert(!run_state.speed_trace_count);
 run_state=(run_state_t){.duration_ms=5000};
 speed_trace.pll.rejection=MOTOR_BEMF_REJECT_TRACK_SPEED;speed_trace.pll.speed_rejection=MOTOR_BEMF_SPEED_ABOVE;
 run_observer_speed_trace(&speed_trace,52080);assert(!run_state.speed_trace_trigger && run_state.speed_trace_count==1U);
 speed_trace.pll.speed_rejection=MOTOR_BEMF_SPEED_BELOW;speed_trace.raw.valid=false;
 run_observer_speed_trace(&speed_trace,52081);assert(!run_state.speed_trace_trigger);
 assert(run_trace_micro(NAN)==INT32_MIN && run_trace_micro(INFINITY)==INT32_MIN);
 assert(run_trace_micro(3000)==INT32_MIN && run_trace_micro(.125f)==125000);
#if !FOC_SAME_FRAME_DRY
 assert(run_current_sign(.02f)==0U && run_current_sign(-.02f)==0U);
 assert(run_current_sign(.020001f)==1U && run_current_sign(-.020001f)==2U);
#endif
 run_state=(run_state_t){.duration_ms=5000};
 motor_foc_run_observer_output_t diagnosis={.raw={.valid=true},.filtered={.observable=true},.pll={.valid=true}};
 run_observer_record(&diagnosis,100);run_observer_record(&diagnosis,101);
 diagnosis.pll.valid=false;diagnosis.pll.rejection=MOTOR_BEMF_REJECT_TRACK_SPEED;
 diagnosis.pll.speed_rejection=MOTOR_BEMF_SPEED_BELOW;run_observer_record(&diagnosis,102);
 diagnosis.pll.valid=true;run_observer_record(&diagnosis,103);
 assert(run_state.quality[0].frames==4 && run_state.quality[0].candidates==3 && run_state.quality[0].max_streak==2);
 assert(run_state.quality[0].rejected[MOTOR_BEMF_REJECT_TRACK_SPEED]==1);
 assert(run_state.quality[0].speed_rejected[MOTOR_BEMF_SPEED_BELOW]==1);
 diagnosis.pll.valid=false;diagnosis.pll.rejection=0;run_observer_record(&diagnosis,2064);
 diagnosis.filtered.observable=false;diagnosis.pll.rejection=1;run_observer_record(&diagnosis,2065);
 assert(run_state.quality[1].frames==2 && run_state.quality[1].rejected[0]==1 && run_state.quality[1].low_emf==1);
 diagnosis.filtered.observable=true;diagnosis.pll.valid=true;run_observer_record(&diagnosis,52064);
 diagnosis.raw.valid=false;run_observer_record(&diagnosis,52065);
 diagnosis.raw.valid=true;run_observer_record(&diagnosis,52066);
 diagnosis.pll.valid=false;diagnosis.pll.rejection=255;run_observer_record(&diagnosis,52067);
 assert(run_state.quality[2].frames==3 && run_state.quality[2].max_streak==1 && run_state.quality[2].unknown==1);
 for(unsigned phase=0;phase<3;phase++){
  const run_observer_quality_t *q=&run_state.quality[phase];unsigned sum=q->candidates+q->unknown;
  for(unsigned reason=0;reason<MOTOR_BEMF_REJECT_COUNT;reason++)sum+=q->rejected[reason];
  assert(sum==q->frames);
 }
 reset();assert(!foc_run_start(true));assert(foc_run_arm());tick=3000;assert(!foc_run_start(true));
 reset();assert(foc_run_start(false));assert(!run_state.speed_trace_count && !run_state.speed_trace_trigger);
 for(unsigned i=0;i<4064;i++){
  frame(i);if(!run_state.active)fprintf(stderr,"period=%u reason=%u frames=%u plans=%u\n",i,run_state.reason,run_state.frames,run_state.plans);
  assert(run_state.active && !timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE));
 }
 update(4064);off();assert(!run_state.reason && run_state.frames==4064 && run_state.plans==4000);
 assert(run_state.updates==3999 && run_state.model_count==3998);
 reset();assert(foc_run_arm());assert(foc_run_start(true));
 for(unsigned i=0;i<65;i++){frame(i);assert(!timer1.CCER);}
 frame(65);assert(run_state.bridge && timer1.CCER==0x555 && (timer1.BDTR&TIM_BDTR_MOE));
 foc_run_stop();off();assert(!foc_run_start(true));
 for(unsigned fault=0;fault<16;fault++){
  reset();assert(foc_run_start(false));for(unsigned i=0;i<65;i++)frame(i);
  update(65);timer1.CNT=3300;clock_register.CYCCNT+=13200;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;
  if(fault==0)adc1.JDR1=37000;
  if(fault==1)adc2.ISR=0;
  if(fault==2)gpio[3].IDR=0;
  if(fault==3)gpio[2].IDR=0;
  if(fault==4)timer8.CCER=1;
  if(fault==5)timer1.CNT=5820;
  if(fault==6)timer1.SR=TIM_SR_UIF;
  if(fault==7)timer2.CNT++;
  if(fault==8)write_fault_channel=1,write_fault_action=1;
  if(fault==9)bus_ok=false;
  if(fault==10)hadc1.State=HAL_ADC_STATE_ERROR_INTERNAL;
  if(fault==11)adc1.ISR|=8,adc1.IER|=8;
  if(fault==12)timer5.CR1=0;
  if(fault==13)adc_common.CCR=0;
  if(fault==14)timer1.BDTR|=TIM_BDTR_AOE;
  if(fault==15)dwt_read_step=6000;
  assert(foc_run_adc_irq());if(run_state.active)fprintf(stderr,"fault=%u not rejected\n",fault);off();assert(run_state.reason);
  if(fault==15) assert(run_state.fault_stage==1 && run_state.fault_period==65 &&
    run_state.fault_control_cycles>=6000 && !run_state.fault_observer_cycles);
 }
 reset();assert(foc_run_arm());assert(foc_run_start(true));for(unsigned i=0;i<66;i++)frame(i);
 timer1.CR1=0;timer5.SR=TIM_SR_UIF;foc_run_watchdog_irq();off();assert(run_state.reason==FOC_RUN_TIMEOUT);
 reset();assert(foc_run_start(false));clock_register.CYCCNT+=72000;foc_run_period_irq();off();
 reset();assert(foc_run_arm());stop_during_driver=true;assert(!foc_run_start(true));off();
 reset();assert(foc_run_arm());const uint32_t old=foc_run_generation();foc_run_stop();
 assert(!(foc_run_start)(true,old));off();
 reset();assert(foc_run_arm());assert(!foc_run_rotate(true,foc_run_generation()));
 assert(foc_run_arm_rotation());assert(!(foc_run_start)(true,foc_run_generation()));
 reset();assert(foc_run_rotate(false,foc_run_generation()));
 for(unsigned i=0;i<20064;i++){
  frame(i);assert(run_state.active && !timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE));
  assert(run_state.control.pi.last_source==MOTOR_FOC_ANGLE_COMMAND || i<65);
  if(i>=65){
   assert(observer_job.applied_period==i && observer_job.bus_mv==11500U);
   for(unsigned leg=0;leg<3;leg++)assert(observer_job.compare[leg]==run_state.applied.duty[leg]);
  }
 }
 update(20064);off();assert(!run_state.reason && run_state.plans==20000 && run_state.updates==19999);
 assert(run_state.rotation.startup.handover.stage==MOTOR_FOC_HANDOVER_OPENLOOP);
 assert(fabsf(run_state.rotation.startup.speed-31.4159265f)<.01f);
 assert(run_state.trace_count==32);
 for(unsigned i=0;i<32;i++){
  const run_trace_t *r=&run_state.trace[i];assert(r->period==1064+i);
  assert(r->end_cycle-r->begin_cycle==24000 && r->source==MOTOR_PWM_VOLTAGE_SYNTHETIC);
  assert(fabsf(r->voltage_alpha-r->emf_alpha)<.00001f && fabsf(r->voltage_beta-r->emf_beta)<.00001f);
 }
 reset();assert(foc_run_arm_rotation());assert(foc_run_rotate(true,foc_run_generation()));
 for(unsigned i=0;i<66;i++)frame(i);assert(run_state.bridge);foc_run_stop();off();
 reset();assert(foc_run_arm_rotation_200());assert(!foc_run_rotate_200_250(true,foc_run_generation()));
 assert(foc_run_arm_rotation_200_250());assert(!foc_run_rotate_200(true,foc_run_generation()));
 assert(foc_run_arm_rotation_200_250());assert(!foc_run_rotate(true,foc_run_generation()));
 reset();assert(foc_run_rotate_200_250(false,foc_run_generation()));
 assert(run_state.reference_ma==200 && run_state.voltage_limit_mv==250);
 assert(run_config.pi.voltage_limit_v==.15f && run_state.control.pi.config.voltage_limit_v==.25f);
 for(unsigned i=0;i<20064;i++){frame(i);assert(run_state.active && !timer1.CCER);}
 update(20064);off();assert(!run_state.reason && run_state.plans==20000 && run_state.trace_count==32);
 reset();assert(foc_run_arm_rotation_200_250());assert(foc_run_rotate_200_250(true,foc_run_generation()));
 for(unsigned i=0;i<66;i++)frame(i);assert(run_state.bridge);foc_run_stop();off();
 reset();assert(foc_run_rotate(false,foc_run_generation()));for(unsigned i=0;i<65;i++)frame(i);
 foc_run_stop();off();
 reset();assert(foc_run_arm_rotation_200_250());assert(!foc_run_rotate_long(true,foc_run_generation()));
 assert(foc_run_arm_rotation_long());assert(!foc_run_rotate_200_250(true,foc_run_generation()));
 assert(!foc_run_rotate_long(true,foc_run_generation()));
 reset();assert(!run_start(false,foc_run_generation(),true,100U,250U,5000U));
 assert(!run_start(false,foc_run_generation(),true,200U,250U,5001U));
 reset();assert(foc_run_arm_rotation_long());assert(!foc_run_rotate_400(true,foc_run_generation()));
 assert(foc_run_arm_rotation_400());assert(!foc_run_rotate_long(true,foc_run_generation()));
 assert(!foc_run_rotate_400(true,foc_run_generation()));
 assert(!run_start(false,foc_run_generation(),true,400U,250U,1000U));
 reset();assert(foc_run_rotate_400(false,foc_run_generation()));assert(run_state.reference_ma==400);
 motor_current_pi_t reference_pi;assert(motor_current_pi_init(&reference_pi,&run_state.control.config.pi));
 for(unsigned i=0;i<100064;i++){
  frame(i);assert(run_state.active && !timer1.CCER);
  if(i>=64 && i<200){
   motor_foc_observation_t o={.period_id=i,.cycle=run_state.stream.frame.cycle,
    .current_valid=true,.dq_valid=true,.angle_source=MOTOR_FOC_ANGLE_COMMAND};
   motor_current_pi_bus_t b={11.5f,o.cycle-13000U,true};motor_current_pi_output_t v;
   const float reference=i<113?(float)(i-63)*.008f:.4f;
   assert(motor_current_pi_shadow_step_limited(&reference_pi,&o,reference,0,&b,.25f,&v));
   assert(reference_pi.integral_d==run_state.control.pi.integral_d);
  }
 }
 update(100064);off();assert(!run_state.reason && run_state.plans==100000 && run_state.record_count==100);
 {
  unsigned frames=0,candidates=0;
  for(unsigned phase=0;phase<3;phase++){
   const run_observer_quality_t *q=&run_state.quality[phase];unsigned classified=q->candidates+q->unknown;
   for(unsigned reason=0;reason<MOTOR_BEMF_REJECT_COUNT;reason++)classified+=q->rejected[reason];
   assert(classified==q->frames && q->max_streak<=q->candidates);
   frames+=q->frames;candidates+=q->candidates;
  }
  assert(frames==run_state.emf_frames && candidates==run_state.pll_frames);
 }
 reset();assert(foc_run_arm_rotation_400());assert(foc_run_rotate_400(true,foc_run_generation()));
 for(unsigned i=0;i<66;i++)frame(i);assert(run_state.bridge);foc_run_stop();off();
 reset();assert(foc_run_rotate_long(false,foc_run_generation()));assert(run_state.duration_ms==5000);
 for(unsigned i=0;i<100064;i++){frame(i);assert(run_state.active && !timer1.CCER);}
 update(100064);off();assert(!run_state.reason && run_state.plans==100000 && run_state.record_count==100);
 assert(run_state.records[99].period==99064 && run_state.trace_count==32);
 assert(fabsf(run_state.rotation.startup.speed-31.4159265f)<.01f);
 reset();assert(foc_run_rotate_long(false,foc_run_generation()));tick=5049;foc_run_poll();assert(run_state.active);
 tick=5050;foc_run_poll();off();assert(run_state.reason==FOC_RUN_TIMEOUT);
 reset();assert(foc_run_arm_rotation_long());assert(foc_run_rotate_long(true,foc_run_generation()));
 for(unsigned i=0;i<66;i++)frame(i);assert(run_state.bridge);foc_run_stop();off();
 reset();assert(foc_run_rotate(false,foc_run_generation()));for(unsigned i=0;i<65;i++)frame(i);
 assert(observer_job.pending);timer2.CNT=65;timer1.CNT=0;clock_register.CYCCNT=100000+65*24000;
 foc_run_period_irq();timer1.CNT=3300;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;
 assert(foc_run_adc_irq());off();assert(run_state.reason==FOC_RUN_TIMING);
 reset();assert(foc_run_rotate(false,foc_run_generation()));for(unsigned i=0;i<65;i++)frame(i);
 observer_job.control_cycles=5999;dwt_read_step=1;update(65);off();assert(run_state.reason==FOC_RUN_MATH);
 assert(run_state.fault_stage==2 && run_state.fault_period==64 && run_state.fault_control_cycles==5999 &&
   run_state.fault_observer_cycles==1 && run_state.fault_valid);
 dwt_read_step=0;assert(foc_run_clear());assert(run_state.fault_stage==2);
 assert(foc_run_rotate(false,foc_run_generation()));assert(!run_state.fault_stage && !run_state.fault_control_cycles);
 foc_run_stop();off();
 reset();assert(foc_run_rotate(false,foc_run_generation()));for(unsigned i=0;i<64;i++)frame(i);
 unmask_action=1;frame(64);off();assert(!observer_job.pending);
 assert(run_state.record_count==1U && run_state.records[0].pi_integral_d>0);
 assert(foc_run_clear());clock_register.CYCCNT=100000;
 assert(foc_run_rotate(false,foc_run_generation()));frame(0);assert(run_state.active);foc_run_stop();off();
 reset();assert(foc_run_rotate(false,foc_run_generation()));for(unsigned i=0;i<65;i++)frame(i);
 timer2.CNT=65;timer1.CNT=0;clock_register.CYCCNT=100000+65*24000;foc_run_period_irq();
 dwt_action_read=2;dwt_action=7;foc_run_observer_irq();off();assert(!observer_job.pending && !run_state.emf_frames);
 reset();assert(foc_run_arm_rotation());assert(!foc_run_rotate_200(true,foc_run_generation()));
 assert(foc_run_arm_rotation_200());assert(!foc_run_rotate(true,foc_run_generation()));
 assert(foc_run_arm_rotation_200());assert(!(foc_run_start)(true,foc_run_generation()));
 reset();assert(foc_run_rotate_200(false,foc_run_generation()));assert(run_state.reference_ma==200);
 for(unsigned i=0;i<20064;i++){frame(i);assert(run_state.active && !timer1.CCER);}
 update(20064);off();assert(!run_state.reason && run_state.plans==20000 && run_state.trace_count==32);
 reset();assert(foc_run_arm_rotation_200());assert(foc_run_rotate_200(true,foc_run_generation()));
 for(unsigned i=0;i<66;i++)frame(i);assert(run_state.bridge);foc_run_stop();off();
 return 0;
}
'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory)
            (folder/'fake.h').write_text(fake,encoding='utf-8')
            for name in ('adc.h','tim.h','drv8301.h','usart.h'):
                (folder/name).write_text('#include "fake.h"\n',encoding='utf-8')
            path=folder/'run.c';path.write_text(source,encoding='utf-8')
            modules=['motor_current_frame.c','motor_foc_observation.c','foc_math.c','motor_current_pi.c','motor_pwm_plan.c','motor_foc_shadow.c','motor_timer_bounds.c','motor_pwm_execution.c','motor_foc_run_shadow.c','motor_foc_startup.c','motor_foc_handover.c','motor_bemf_model.c','motor_bemf_track.c','motor_bemf_pll.c','motor_bemf_lag.c','motor_bemf_lag_50hz.c','motor_bemf_filter_gain_50hz.c']
            for opt,enabled,poststop,bench,capture,trace,probe,phase_map in (('-O0',0,0,0,0,0,0,0),('-O2',0,0,0,0,0,0,0),('-O2',1,0,0,0,0,0,0),('-O2',0,1,0,0,0,0,0),('-O2',1,0,1,0,0,0,0),('-O0',0,1,0,1,0,0,0),('-O2',0,1,0,1,0,0,0),('-O2',0,1,0,1,1,0,0),('-O0',0,0,0,0,0,1,0),('-O2',0,0,0,0,0,1,0),('-O0',0,0,0,0,0,1,1),('-O2',0,0,0,0,0,1,1),('-O0',0,1,0,1,2,0,0),('-O2',0,1,0,1,2,0,0),('-O0',0,1,0,1,3,0,0),('-O2',0,1,0,1,3,0,0)):
                binary=folder/f'run{opt[1:]}lag{enabled}post{poststop}.exe'
                result=subprocess.run(['gcc','-std=gnu11',opt,f'-DFOC_SPEED20_DIAGNOSTIC={int(trace==3)}',f'-DFOC_PHASE_TRACE_LONG={int(trace>=2)}',f'-DFOC_RESISTANCE_PHASE_MAP={phase_map}',f'-DFOC_RESISTANCE_PROBE={probe}',f'-DFOC_PHASE_TRACE={int(bool(trace))}',f'-DFOC_RUNTIME_ONLY={int(bool(capture or probe))}',f'-DFOC_PHASE_CHAIN={int(bool(bench or capture))}',f'-DFOC_PHASE_CAPTURE={capture}',f'-DFOC_PHASE_BENCH={bench}','-DPHASE_STREAM_CAPTURE=1',f'-DFOC_OBSERVER_LAG_CANDIDATE={enabled}',f'-DFOC_OBSERVER_LAG_POSTSTOP={poststop}','-DFOC_ENABLE_TRIGGER_PROBE=0','-Werror=implicit-function-declaration','-I',str(folder),'-I',str(ROOT/'Core/Inc'),'-I',str(ROOT/'Core/Src'),str(path),*[str(ROOT/'Core/Src'/n) for n in modules],*([str(ROOT/'tools/foc_phase_pll_float_experiment.c')] if bench or capture else []),*([str(ROOT/'Core/Src/motor_phase_trace.c')] if trace else []),*([str(ROOT/'Core/Src/motor_resistance_probe.c')] if probe else []),'-o',str(binary),'-lm'],capture_output=True,text=True)
                self.assertEqual(result.returncode,0,result.stderr)
                result=subprocess.run([str(binary)],capture_output=True,text=True)
                self.assertEqual(result.returncode,0,result.stderr)
