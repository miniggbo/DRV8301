"""真实CCR递交/周期确认，所有试验保持关桥。"""
import pathlib,subprocess,tempfile,unittest,sys
from foc_inductance_adapter_test import fixture
ROOT=pathlib.Path(__file__).resolve().parents[1]
VENDOR=ROOT/'third_party/MESC_Firmware/MESC_Common'
class MescBridgeProbeAdapterTest(unittest.TestCase):
    def test_real_open_stop_and_guards(self):
        self.run_profiles((opt,dry,rotate,hold,0) for opt in ('-O0','-O2','-O3-lto') for dry in (0,1) for rotate,hold in ((0,0),(1,0),(0,1)))

    def test_600ma_rotation_stop_and_guards(self):
        self.run_profiles(('-O3-lto',dry,1,0,1) for dry in (0,1))

    def run_profiles(self,profiles):
        fake,prefix,modules=fixture()
        fake=fake.replace('static uint32_t HAL_ADCEx_InjectedGetValue(ADC_HandleTypeDef *h,unsigned rank) {(void)rank;return h->Instance->JDR1;}','static unsigned injected_get_calls;\nstatic uint32_t HAL_ADCEx_InjectedGetValue(ADC_HandleTypeDef *h,unsigned rank) {injected_get_calls++;(void)rank;return h->Instance->JDR1;}')
        prefix=prefix.replace('static void reset(void){','static void reset(void){injected_get_calls=0;')
        fake=fake.replace('#define SET_BIT(r,b) ((r)|=(b))','static bool drop_moe;\n#define SET_BIT(r,b) ((r)|=(b),drop_moe && (b)==TIM_BDTR_MOE?((r)&=~TIM_BDTR_MOE):(r))')
        fake=fake.replace('static unsigned write_fault_channel,write_fault_action;','static unsigned write_fault_channel,write_fault_action,compare_calls;').replace('if(channel!=write_fault_channel)return;','compare_calls++;if(channel!=write_fault_channel)return;')
        prefix=prefix.replace('#include "foc_run.c"','#include "mesc_adc.h"\n#define motor_foc_observe mesc_adc_observe\n#define motor_inductance_capture_reset mesc_adc_reset\n#include "foc_run.c"\n#undef motor_foc_observe\n#undef motor_inductance_capture_reset')
        prefix=prefix.replace('static void fake_pending_irq(void){if(unmask_action==1){unmask_action=0;foc_run_stop();}}','static void fake_pending_irq(void);')
        code=prefix+r'''
static unsigned host_tail_after_plans;
static void fake_pending_irq(void){
 if(unmask_action==1){unmask_action=0;foc_run_stop();return;}
 if(unmask_action>=10 && unmask_action<=15 && run_state.plans==host_tail_after_plans){
  unsigned action=unmask_action;unmask_action=0;
  if(action==10 || action==14)timer2.CNT=run_state.period+1;
  if(action==11 || action==14)timer1.CNT=5820;
  if(action==12 || action==14)timer1.SR|=TIM_SR_UIF;
  if(action==13 || action==14)clock_register.CYCCNT=run_state.stream.frame.cycle+24000;
  if(action==15)timer1.CNT=5819;
 }
}
#define mesc_observer_step_reused mesc_host_real_observer
#include "mesc_observer.c"
#undef mesc_observer_step_reused
static bool host_hold_observer_low,host_force_overspeed;
bool mesc_observer_step_reused(mesc_observer_t *s,const motor_current_frame_t *f,uint32_t vdda,
 mesc_current_reuse_t current,mesc_voltage_provider_t voltage,void *context,mesc_observer_output_t *out){
 bool ok=mesc_host_real_observer(s,f,vdda,current,voltage,context,out);
 if(ok && host_hold_observer_low){out->valid=false;out->status=MESC_OBSERVER_LOW_SIGNAL;}
 if(ok && host_force_overspeed){out->valid=true;out->status=MESC_OBSERVER_VALID;out->speed_hz=21;}
 return ok;
}
uint32_t mesc_adc_clock(void){return DWT->CYCCNT;}
static void start_probe(void){reset();drop_moe=false;host_hold_observer_low=host_force_overspeed=false;dwt_read_step=1;assert(foc_run_bridge_arm());assert(foc_run_bridge_start(true,foc_run_generation()));}
static float voltage_model(unsigned deadtime){
 motor_pwm_execution_t s;motor_pwm_voltage_output_t v;
 const motor_pwm_execution_config_t c={6000,4,2790,3210,5820,180,deadtime,200,24000,4,14,.02f};
 assert(motor_pwm_execution_init(&s,&c));
 motor_pwm_execution_input_t r={.period=1,.cycle=24000,.command_period=1,.bus_begin=23900,.bus_end=23950,
  .counter=3300,.compare={1603,1575,1580},.current={.052f,-.023f,-.029f},.bus_v=10.902f,
  .source=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL,.valid=true,.bus_valid=true,.submission_confirmed=true,.update_observed=true,.bridge_enabled=true,.bridge_continuous=true};
 assert(motor_pwm_execution_step_prepared(&s,&r,&v)==MOTOR_PWM_EXECUTION_WARMUP);
 r.period=r.command_period=2;r.cycle+=24000;r.bus_begin+=24000;r.bus_end+=24000;
 assert(motor_pwm_execution_step_prepared(&s,&r,&v)==MOTOR_PWM_EXECUTION_READY);return v.alpha;
}
int main(void){
 float raw=voltage_model(0),corrected=voltage_model(60);assert(raw>.0308f && raw<.0310f && corrected<-.114f && corrected>-.115f);
 reset();assert(!foc_run_bridge_start(true,foc_run_generation()));off();
 reset();assert(foc_run_bridge_arm());tick=3000;assert(!foc_run_bridge_start(true,foc_run_generation()));off();
 reset();assert(foc_run_bridge_arm());assert(!foc_run_bridge_start(true,foc_run_generation()+1));assert(!foc_run_bridge_start(true,foc_run_generation()));off();
 reset();assert(foc_run_arm());assert(!foc_run_start(true));off();
 reset();stop_during_driver=true;assert(foc_run_bridge_arm());assert(!foc_run_bridge_start(true,foc_run_generation()));off();
 reset();dwt_read_step=1;assert(foc_run_bridge_start(false,foc_run_generation()));
 for(unsigned n=0;n<72;n++){frame(n);assert(run_state.active && !timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE));}
 update(72);off();assert(run_state.reason==0 && run_state.plans==8 && run_state.updates==7);
#if FOC_INDUCTANCE_DRY
 reset();assert(foc_run_bridge_arm());assert(!foc_run_bridge_start(true,foc_run_generation()));off();
#else
 start_probe();
#if MESC_BRIDGE_ROTATE || MESC_BRIDGE_HOLD
 /* 完整时长只验调度：恒定假电流不是机电模型，显式保持影子估角不合格。 */
 host_hold_observer_low=true;
#endif
 for(unsigned n=0;n<MESC_PROBE_FRAMES+64U;n++){
  frame(n);
  if(!run_state.active)fprintf(stderr,"rotate=%u frame=%u reason=%u math=%u plans=%u\n",MESC_BRIDGE_ROTATE,n,run_state.reason,run_state.math_max,run_state.plans);
  assert(run_state.active && !timer8.CCER && !gpio[1].IDR);
  if(n<=64)assert(!run_state.bridge && !timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE));
  else assert(run_state.bridge && timer1.CCER==RUN_CCER && (timer1.BDTR&TIM_BDTR_MOE));
 }
 mesc_adc_result_t r;mesc_adc_result(&r);assert(!r.fault && r.records==MESC_PROBE_FRAMES && r.math_frames==MESC_PROBE_FRAMES-1U);
 #if MESC_BRIDGE_HOLD
 assert(r.open_frames==0 && r.stage==MESC_STARTUP_ALIGN);
#endif
 assert(r.model_deadtime_ticks==60 && r.model_soft_current_ma==200);
 assert(r.valid_frames+r.low_frames==r.math_frames);
 #if MESC_BRIDGE_ROTATE
 assert(injected_get_calls==0);
#else
 assert(injected_get_calls==2U*(MESC_PROBE_FRAMES+64U));
#endif
 #if MESC_BRIDGE_ROTATE
 assert(r.open_frames==93999 && r.command_millihz==5000);
#endif
 update(MESC_PROBE_FRAMES+64U);off();assert(!run_state.reason && run_state.plans==MESC_PROBE_FRAMES && run_state.updates==MESC_PROBE_FRAMES-1U);
 for(unsigned fault=0;fault<21;fault++){
  start_probe();for(unsigned n=0;n<68;n++)frame(n);
  update(68);timer1.CNT=3300;clock_register.CYCCNT+=13200;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;adc1.JDR1=32768;adc2.JDR1=32760;
  if(fault==0)adc1.JDR1=65000;if(fault==1)bus_ok=false;if(fault==2)timer5.SR=TIM_SR_UIF;if(fault==3)timer8.CCER=1;
  if(fault==4)dwt_read_step=6000;if(fault==5)timer1.CCR4=2791;if(fault==6)timer2.CNT++;
  if(fault==7)timer1.CCR1++;if(fault==8)timer1.CCR2++;if(fault==9)timer1.CCR3++;
  if(fault==10)run_state.applied.valid=false;if(fault==11)run_state.pending.valid=true;if(fault==12)timer1.CNT=5820;
  if(fault==13)timer1.BDTR&=~TIM_BDTR_MOE;if(fault==14)gpio[1].IDR=1;if(fault==15)run_state.stream.offset_u++;
  if(fault==16)run_state.vdda_mv--;if(fault==17)timer1.CCER=0;if(fault==18)run_state.bridge=false;
  if(fault==19)timer1.BDTR^=1U;
  if(fault==20)host_force_overspeed=true;
  assert(foc_run_adc_irq());off();assert(run_state.reason);mesc_adc_result(&r);assert(r.fault);
  assert(!foc_run_bridge_start(true,foc_run_generation()));
 }
 start_probe();for(unsigned n=0;n<68;n++)frame(n);foc_run_stop();off();assert(run_state.reason==FOC_RUN_CANCEL);
 start_probe();for(unsigned n=0;n<64;n++)frame(n);unmask_action=1;frame(64);off();
 for(unsigned fault=0;fault<3;fault++){
  start_probe();for(unsigned n=0;n<=64;n++)frame(n);
  if(fault==0){run_state.pending.duty[0]++;timer1.CCR1++;update(65);}
  else if(fault==1){clock_register.CYCCNT=100000+65*24000;timer1.CNT=1320;timer2.CNT=65;timer1.SR=0;foc_run_period_irq();}
  else{run_state.bridge_sampled=true;update(65);}
  off();assert(run_state.reason);
 }
 start_probe();for(unsigned n=0;n<=64;n++)frame(n);drop_moe=true;update(65);off();assert(run_state.reason==FOC_RUN_OUTPUT);
#endif
#if MESC_BRIDGE_ROTATE
 for(unsigned fault=0;fault<6;fault++){
  reset();drop_moe=false;host_hold_observer_low=host_force_overspeed=false;dwt_read_step=1;assert(foc_run_bridge_arm());assert(foc_run_bridge_start(!FOC_INDUCTANCE_DRY,foc_run_generation()));
  for(unsigned n=0;n<68;n++)frame(n);
  host_tail_after_plans=run_state.plans+1;unmask_action=10+fault;frame(68);
  if(fault==5){assert(run_state.active && !run_state.tail_site);foc_run_stop();off();continue;}
  off();assert(run_state.reason==FOC_RUN_TIMING);
  unsigned site=fault==4?1:fault+1;assert(run_state.tail_site==site && run_state.tail_period==68);
  if(site==1)assert(run_state.tail_actual==69 && run_state.tail_expected==68);
  if(site==2)assert(run_state.tail_actual==5820 && run_state.tail_expected==5820);
  if(site==3)assert(run_state.tail_actual==TIM_SR_UIF && run_state.tail_expected==0);
  if(site==4)assert(run_state.tail_actual>=24000 && run_state.tail_actual<=24010 && run_state.tail_expected==24000);
  uint32_t actual=run_state.tail_actual;run_tail_finish(4,99999,24000,99);
  assert(run_state.tail_site==site && run_state.tail_actual==actual && run_state.tail_period==68);
 }
#endif
 return 0;
}'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);(folder/'fake.h').write_text(fake,encoding='utf-8');(folder/'test.c').write_text(code,encoding='utf-8')
            for name in ('adc.h','tim.h','drv8301.h','usart.h'):(folder/name).write_text('#include "fake.h"\n',encoding='utf-8')
            generated=folder/'math.c'
            r=subprocess.run([sys.executable,'-X','utf8',str(ROOT/'tools/mesc_extract_math.py'),'--source',str(VENDOR/'Src/MESCfoc.c'),'--output',str(generated)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
            extra=['mesc_bridge.c','mesc_reference.c','mesc_adc.c','mesc_input.c','mesc_startup.c','mesc_control.c','motor_foc_frame_transfer.c','motor_inductance_capture.c']
            for opt,dry,rotate,hold,current600 in profiles:
                flags=['-O3','-flto'] if opt=='-O3-lto' else [opt]
                command=['gcc','-std=gnu11',*flags,'-DMESC_BRIDGE_PROBE=1',f'-DMESC_BRIDGE_ROTATE={rotate}',f'-DMESC_BRIDGE_HOLD={hold}',f'-DMESC_HOLD_R101={current600}',f'-DMESC_ROTATE_600MA={current600}','-DMESC_CONTROL_PWM_DRY=1','-DMESC_CONTROL_ADC_DRY=1','-DMESC_ADC_DRY=1',f'-DFOC_INDUCTANCE_DRY={dry}','-DFOC_RUNTIME_ONLY=1','-DFOC_ENABLE_TRIGGER_PROBE=0','-DUSE_CLAMPED_OBSERVER_CENTERING','-I',str(folder),'-I',str(ROOT/'tests/mesc_host'),'-I',str(ROOT/'Core/Inc'),'-I',str(ROOT/'Core/Src'),'-I',str(VENDOR/'Inc'),str(folder/'test.c'),*[str(ROOT/'Core/Src'/m) for m in modules+extra],str(VENDOR/'Src/MESCfluxobs.c'),str(generated),'-lm','-o',str(folder/f'test{opt}-{dry}.exe')]
                r=subprocess.run(command,capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
                r=subprocess.run([str(folder/f'test{opt}-{dry}.exe')],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
if __name__=='__main__':unittest.main()
