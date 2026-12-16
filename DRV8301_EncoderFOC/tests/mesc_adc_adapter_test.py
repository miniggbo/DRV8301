"""在原ADC/停桥入口内执行新影子链，验证宏适配不绕过保护。"""
import pathlib,subprocess,tempfile,unittest,sys
from foc_inductance_adapter_test import fixture
ROOT=pathlib.Path(__file__).resolve().parents[1]
VENDOR=ROOT/'third_party/MESC_Firmware/MESC_Common'
class MescAdcAdapterTest(unittest.TestCase):
    def run_adapter(self,control=False):
        self.assertTrue((ROOT/'Core/Src/mesc_adc.c').exists(),'缺少真实ADC到MESC影子链适配')
        fake,prefix,modules=fixture()
        if control:
            fake=fake.replace('static unsigned write_fault_channel,write_fault_action;','static unsigned write_fault_channel,write_fault_action,compare_calls;').replace('if(channel!=write_fault_channel)return;','compare_calls++;if(channel!=write_fault_channel)return;')
        prefix=prefix.replace('#include "foc_run.c"','#include "mesc_adc.h"\n#define motor_foc_observe mesc_adc_observe\n#define motor_inductance_capture_reset mesc_adc_reset\n#define motor_inductance_capture_push mesc_adc_push\n#include "foc_run.c"\n#undef motor_foc_observe\n#undef motor_inductance_capture_reset\n#undef motor_inductance_capture_push')
        prefix=prefix.replace('static void reset(void){','static uint32_t test_cycle_base=100000;\nstatic void reset(void){test_cycle_base=100000;').replace('clock_register.CYCCNT=100000+period*24000','clock_register.CYCCNT=test_cycle_base+period*24000')
        prefix=prefix.replace('adc1.JDR1=32768;adc2.JDR1=32760;assert(foc_run_adc_irq());','adc1.JDR1=32768+(period>=64?((period&1)?100:-100):0);adc2.JDR1=32760;assert(foc_run_adc_irq());')
        code=prefix+r'''
unsigned mesc_adc_math_frames(void);
#include "mesc_adc.h"
int main(void){
 for(int i=-2000;i<=2000;i++){float x=((float)i/1000.f)*1000.f;int restored=(int)(x+(x<0?-.5f:.5f));assert(restored==i);}
 for(unsigned mismatch=0;mismatch<2;mismatch++){
  mesc_adc_reset();motor_inductance_record_t r={.period=0,.frame_cycle=100000,.bus_mv=11000,.bus_begin=99800,.bus_end=99900,
   .raw_u=32768,.raw_v=32768,.offset_u=32768,.offset_v=32768,.vdda_mv=3300,.counter=3300,.source=1,.submitted_valid=1};
  assert(mesc_adc_push(&r));r.period=1;r.applied_period=1;r.applied_valid=1;r.frame_cycle+=24000;r.bus_begin+=24000;r.bus_end+=24000;
  for(unsigned i=0;i<3;i++)r.compare[i]=1500;
  if(mismatch){motor_current_frame_t f={.period_id=1,.cycle=r.frame_cycle,.raw_u=32769,.raw_v=32768,.delta_u=1,.delta_w=-1,.valid=true};motor_foc_observation_t o;assert(mesc_adc_observe(&f,3300,NULL,&o));}
  assert(!mesc_adc_push(&r));mesc_adc_result_t status;mesc_adc_result(&status);assert(status.fault);assert(!mesc_adc_push(&r));
 }
 reset();dwt_read_step=1;assert(foc_run_start(false));
 for(unsigned i=0;i<320;i++){frame(i);assert(run_state.active && !run_state.powered && !run_state.bridge && !timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE) && !timer8.CCER);}
 assert(motor_inductance_capture_count()==256 && mesc_adc_math_frames()==254);
 update(320);off();assert(!run_state.reason && motor_inductance_capture_complete());
 mesc_adc_result_t result;mesc_adc_result(&result);assert(result.records==256 && result.math_frames==254 && result.low_frames==255 && !result.valid_frames && !result.fault);
 assert(foc_run_clear());test_cycle_base=clock_register.CYCCNT+24000;clock_register.CYCCNT=test_cycle_base;
 assert(foc_run_start(false));mesc_adc_result(&result);assert(!result.records && !result.math_frames && !result.low_frames && !result.valid_frames && !result.fault);
 for(unsigned i=0;i<320;i++)frame(i);update(320);off();mesc_adc_result(&result);
 assert(result.records==256 && result.math_frames==254 && result.low_frames==255 && !result.valid_frames && !result.fault);
 for(unsigned fault=0;fault<21;fault++){
  reset();dwt_read_step=1;assert(foc_run_start(false));for(unsigned i=0;i<68;i++)frame(i);
  update(68);timer1.CNT=3300;clock_register.CYCCNT+=13200;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;adc1.JDR1=32768;adc2.JDR1=32760;
  if(fault==0)adc1.JDR1=65000;if(fault==1)bus_ok=false;if(fault==2)timer5.SR=TIM_SR_UIF;
  if(fault==3)timer8.CCER=1;if(fault==4)dwt_read_step=6000;
  if(fault==5)timer1.PSC=1;if(fault==6)timer1.ARR=5998;if(fault==7)timer1.RCR=1;if(fault==8)timer1.SMCR=1;
  if(fault==9)timer1.CR2^=1;if(fault==10)timer1.CCMR1^=1;if(fault==11)timer1.CCMR2^=1;
  if(fault==12)timer1.CCR4=2791;if(fault==13)timer5.PSC=1;if(fault==14)timer5.ARR=17998;
  if(fault==15)timer5.SMCR=1;if(fault==16)timer5.DIER=0;if(fault==17)timer1.DIER=0;
  if(fault==18)timer1.CR1&=~TIM_CR1_CEN;if(fault==19)gpio[0].IDR=0;if(fault==20)gpio[1].IDR=1;
  assert(foc_run_adc_irq());off();assert(run_state.reason!=0);
 }
 return 0;
}'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);(folder/'fake.h').write_text(fake,encoding='utf-8');(folder/'test.c').write_text(code,encoding='utf-8')
            for name in ('adc.h','tim.h','drv8301.h','usart.h'):(folder/name).write_text('#include "fake.h"\n',encoding='utf-8')
            generated=folder/'math.c';r=subprocess.run([sys.executable,str(ROOT/'tools/mesc_extract_math.py'),'--source',str(VENDOR/'Src/MESCfoc.c'),'--output',str(generated)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
            extra=['mesc_adc.c','mesc_input.c','mesc_observer.c','mesc_startup.c','motor_foc_frame_transfer.c','motor_inductance_capture.c']
            if control:
                extra+=['mesc_control.c']
                code=code.replace('unsigned mesc_adc_math_frames(void);','uint32_t mesc_adc_clock(void){return DWT->CYCCNT;}\nunsigned mesc_adc_math_frames(void);')
                checks=r'''
 for(unsigned supply=2700;supply<=3600;supply+=300)for(int delta=-3500;delta<=3500;delta+=7){
  mesc_adc_reset();motor_current_frame_t f={.period_id=1,.cycle=100000,.raw_u=32768+delta,.raw_v=32768-delta/2,.delta_u=delta,.delta_v=-delta/2,.delta_w=-delta+delta/2,.valid=true};
  motor_foc_observation_t original,actual;
  assert(motor_foc_observe(&f,supply,NULL,&original) && mesc_adc_observe(&f,supply,NULL,&actual));
  assert(original.phase_a==actual.phase_a && original.phase_b==actual.phase_b && original.phase_c==actual.phase_c && original.alpha==actual.alpha && original.beta==actual.beta && actual.current_valid && !actual.dq_valid);
  float inner=1.4f;bool fast=(fabsf(actual.alpha)<=inner && fabsf(actual.beta)<=inner) || !(hypotf(actual.alpha,actual.beta)>2.f);
  assert(fast==!(hypotf(original.alpha,original.beta)>2.f));
 }
 reset();dwt_read_step=1;assert(foc_run_start(false));for(unsigned i=0;i<64;i++)frame(i);
 unsigned writes=compare_calls;frame(64);frame(65);assert(compare_calls==writes && !timer1.CCR1 && !timer1.CCR2 && !timer1.CCR3);foc_run_stop();off();
 reset();dwt_read_step=1;assert(foc_run_start(false));for(unsigned i=0;i<68;i++)frame(i);
 write_fault_channel=1;write_fault_action=1;frame(68);
 assert(run_state.active && write_fault_channel==1);foc_run_stop();off();
 for(unsigned fault=0;fault<12;fault++){
  reset();dwt_read_step=1;assert(foc_run_start(false));for(unsigned i=0;i<68;i++)frame(i);
  update(68);timer1.CNT=3300;clock_register.CYCCNT+=13200;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;adc1.JDR1=32768;adc2.JDR1=32760;
  if(fault==0)timer2.PSC=1;if(fault==1)timer2.ARR=0;if(fault==2)timer2.DIER=1;if(fault==3)timer2.CR1=0;
  if(fault==4)timer2.CR2=1;if(fault==5)timer2.SMCR=0;if(fault==6)timer2.CCER=1;if(fault==7)timer2.CNT++;
  if(fault==8)timer1.CCR1=1499;if(fault==9)timer1.CCR2=1501;if(fault==10)timer1.CCR3=1500;if(fault==11)run_state.pending.valid=true;
  assert(foc_run_adc_irq());off();assert(run_state.reason!=0);
 }
'''
                code=code.replace('int main(void){','int main(void){'+checks)
                code=code.replace('assert(motor_inductance_capture_count()==256 && mesc_adc_math_frames()==254);','assert(motor_inductance_capture_count()==256 && mesc_adc_math_frames()==254);mesc_adc_result_t full;mesc_adc_result(&full);assert(full.plans==255 && full.math_max>0);')
                (folder/'test.c').write_text(code,encoding='utf-8')
            for opt in ('-O0','-O2','-O3','-O3-lto'):
                command=['gcc','-std=gnu11',opt,'-DMESC_ADC_DRY=1','-DFOC_INDUCTANCE_DRY=1','-DFOC_RUNTIME_ONLY=1','-DFOC_ENABLE_TRIGGER_PROBE=0','-DUSE_CLAMPED_OBSERVER_CENTERING','-I',str(folder),'-I',str(ROOT/'tests/mesc_host'),'-I',str(ROOT/'Core/Inc'),'-I',str(ROOT/'Core/Src'),'-I',str(VENDOR/'Inc'),str(folder/'test.c'),*[str(ROOT/'Core/Src'/m) for m in modules+extra],str(VENDOR/'Src/MESCfluxobs.c'),str(generated),'-lm','-o',str(folder/'test.exe')]
                if control:command.insert(1,'-DMESC_CONTROL_ADC_DRY=1')
                if opt=='-O3-lto':command[command.index(opt)]='-O3';command.insert(1,'-flto')
                r=subprocess.run(command,capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
                r=subprocess.run([str(folder/'test.exe')],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
    def test_real_entry_with_shadow_model(self):self.run_adapter()
    def test_real_entry_with_full_control(self):self.run_adapter(True)
if __name__=='__main__':unittest.main()
