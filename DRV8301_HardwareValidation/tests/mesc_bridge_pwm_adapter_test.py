"""真实CCR递交/周期确认，所有试验保持关桥。"""
import pathlib,subprocess,tempfile,unittest,sys
from foc_inductance_adapter_test import fixture
ROOT=pathlib.Path(__file__).resolve().parents[1]
VENDOR=ROOT/'third_party/MESC_Firmware/MESC_Common'
class MescBridgePwmAdapterTest(unittest.TestCase):
    def test_real_off_frames_have_no_synthetic_warmup(self):
        fake,prefix,modules=fixture()
        fake=fake.replace('static unsigned write_fault_channel,write_fault_action;','static unsigned write_fault_channel,write_fault_action,compare_calls;').replace('if(channel!=write_fault_channel)return;','compare_calls++;if(channel!=write_fault_channel)return;')
        prefix=prefix.replace('#include "foc_run.c"','#include "mesc_adc.h"\n#define motor_foc_observe mesc_adc_observe\n#define motor_inductance_capture_reset mesc_adc_reset\n#include "foc_run.c"\n#undef motor_foc_observe\n#undef motor_inductance_capture_reset')
        code=prefix+r'''
uint32_t mesc_adc_clock(void){return DWT->CYCCNT;}
int main(void){
 reset();assert(!foc_run_start(true));off();
 reset();dwt_read_step=1;assert(foc_run_start(false));unsigned writes=compare_calls;
 for(unsigned i=0;i<72;i++){
  frame(i);assert(run_state.active && !run_state.powered && !run_state.bridge && !timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE) && !timer8.CCER && !gpio[1].IDR);
  if(i>=64){assert(timer1.CCR1>=180 && timer1.CCR1+180<=2790);assert(timer1.CCR4==2790);}
 }
 mesc_adc_result_t status;mesc_adc_result(&status);
 assert(status.records==8 && status.plans==8 && status.math_frames==0 && !status.fault);
 assert(run_state.plans==8 && run_state.updates==7 && compare_calls==writes+24 && !motor_inductance_capture_count());
 update(72);off();assert(run_state.reason==0);
 for(unsigned channel=1;channel<=3;channel++)for(unsigned action=1;action<=3;action++){
  reset();dwt_read_step=1;assert(foc_run_start(false));for(unsigned i=0;i<64;i++)frame(i);
  write_fault_channel=channel;write_fault_action=action;frame(64);off();assert(run_state.reason==FOC_RUN_TIMING);
 }
 for(unsigned fault=0;fault<17;fault++){
  reset();dwt_read_step=1;assert(foc_run_start(false));for(unsigned i=0;i<68;i++)frame(i);
  update(68);timer1.CNT=3300;clock_register.CYCCNT+=13200;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;adc1.JDR1=32768;adc2.JDR1=32760;
  if(fault==0)adc1.JDR1=65000;if(fault==1)bus_ok=false;if(fault==2)timer5.SR=TIM_SR_UIF;if(fault==3)timer8.CCER=1;
  if(fault==4)dwt_read_step=6000;if(fault==5)timer1.CCR4=2791;if(fault==6)timer2.CNT++;
  if(fault==7)timer1.CCR1++;if(fault==8)timer1.CCR2++;if(fault==9)timer1.CCR3++;
  if(fault==10)run_state.applied.valid=false;if(fault==11)run_state.pending.valid=true;
  if(fault==12)timer1.CNT=5820;if(fault==13)timer1.BDTR|=TIM_BDTR_MOE;if(fault==14)gpio[1].IDR=1;
  if(fault==15)run_state.stream.offset_u++;if(fault==16)run_state.vdda_mv--;
  assert(foc_run_adc_irq());off();assert(run_state.reason!=0);
 }
 mesc_adc_reset();motor_current_frame_t f={.period_id=0,.cycle=100000,.raw_u=32768,.raw_v=32768,.valid=true};
 motor_pwm_execution_input_t execution={0};motor_current_pi_bus_t bus={12,100000,true};motor_pwm_plan_t plan;
 assert(!mesc_adc_plan(&f,3300,&execution,&bus,100000,&plan));mesc_adc_result(&status);assert(status.fault && !plan.valid);
 return 0;
}'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);(folder/'fake.h').write_text(fake,encoding='utf-8');(folder/'test.c').write_text(code,encoding='utf-8')
            for name in ('adc.h','tim.h','drv8301.h','usart.h'):(folder/name).write_text('#include "fake.h"\n',encoding='utf-8')
            generated=folder/'math.c'
            r=subprocess.run([sys.executable,'-X','utf8',str(ROOT/'tools/mesc_extract_math.py'),'--source',str(VENDOR/'Src/MESCfoc.c'),'--output',str(generated)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
            extra=['mesc_bridge.c','mesc_reference.c','mesc_adc.c','mesc_input.c','mesc_observer.c','mesc_startup.c','mesc_control.c','motor_foc_frame_transfer.c','motor_inductance_capture.c']
            for opt in ('-O0','-O2','-O3','-O3-lto'):
                flags=['-O3','-flto'] if opt=='-O3-lto' else [opt]
                command=['gcc','-std=gnu11',*flags,'-DMESC_BRIDGE_PWM_DRY=1','-DMESC_CONTROL_PWM_DRY=1','-DMESC_CONTROL_ADC_DRY=1','-DMESC_ADC_DRY=1','-DFOC_INDUCTANCE_DRY=1','-DFOC_RUNTIME_ONLY=1','-DFOC_ENABLE_TRIGGER_PROBE=0','-DUSE_CLAMPED_OBSERVER_CENTERING','-I',str(folder),'-I',str(ROOT/'tests/mesc_host'),'-I',str(ROOT/'Core/Inc'),'-I',str(ROOT/'Core/Src'),'-I',str(VENDOR/'Inc'),str(folder/'test.c'),*[str(ROOT/'Core/Src'/m) for m in modules+extra],str(VENDOR/'Src/MESCfluxobs.c'),str(generated),'-lm','-o',str(folder/f'test{opt}.exe')]
                r=subprocess.run(command,capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
                r=subprocess.run([str(folder/f'test{opt}.exe')],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
if __name__=='__main__':unittest.main()
