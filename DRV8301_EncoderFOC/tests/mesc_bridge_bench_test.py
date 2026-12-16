"""完整桥生命周期与交接引用测试，激励明确为模拟，不访问硬件。"""
import pathlib,subprocess,tempfile,unittest,sys
ROOT=pathlib.Path(__file__).resolve().parents[1]
VENDOR=ROOT/'third_party/MESC_Firmware/MESC_Common'
class MescBridgeBenchTest(unittest.TestCase):
    def test_simulated_lifecycle_handover_and_budget(self):
        self.assertTrue((ROOT/'Core/Src/mesc_bridge_bench.c').exists(),'缺少完整桥交接基准')
        code=r'''
#include <assert.h>
#include <stdio.h>
#include "mesc_bridge_bench.h"
static uint32_t ticks,increment=100,checks,fail_at;
static uint32_t clock_read(void){ticks+=increment;return ticks;}
static bool locked(void){return !fail_at || ++checks<fail_at;}
int main(void){mesc_bridge_bench_result_t r;
 bool good=mesc_bridge_bench_run(clock_read,locked,&r);
 printf("pass=%u frames=%u track=%u changes=%u max=%u stage=%u fault=%u\n",good,r.frames,r.track_frames,r.source_changes,r.maximum_cycles,r.failed_stage,r.fault_reason);
 fflush(stdout);assert(good && r.frames==240000 && r.track_frames>100000 && r.source_changes==2);
 increment=2000;assert(!mesc_bridge_bench_run(clock_read,locked,&r) && !r.passed);
 increment=100;checks=0;fail_at=100;assert(!mesc_bridge_bench_run(clock_read,locked,&r) && !r.passed && r.frames<100);
 return 0;}
'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);(folder/'test.c').write_text(code,encoding='utf-8');generated=folder/'math.c'
            r=subprocess.run([sys.executable,'-X','utf8',str(ROOT/'tools/mesc_extract_math.py'),'--source',str(VENDOR/'Src/MESCfoc.c'),'--output',str(generated)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
            sources=['mesc_bridge','mesc_reference','mesc_bridge_bench','mesc_control','mesc_input','mesc_observer','mesc_startup','motor_current_frame','motor_foc_frame_transfer','motor_foc_observation','motor_current_pi','motor_pwm_plan','foc_math']
            for opt in ('-O0','-O2','-O3-lto'):
                flags=['-O3','-flto'] if opt=='-O3-lto' else [opt];exe=folder/f'test{opt}.exe';model=folder/f'model{opt}.o'
                common=['gcc','-std=gnu11',*flags,'-DMESC_ADC_DRY=1','-DMOTOR_CURRENT_PI_SATURATION_CERTIFICATE','-DUSE_CLAMPED_OBSERVER_CENTERING','-I',str(ROOT/'tests/mesc_host'),'-I',str(ROOT/'Core/Inc'),'-I',str(VENDOR/'Inc')]
                r=subprocess.run([*common,'-Dmotor_pwm_execution_step_prepared=mesc_bridge_bench_execution','-c',str(ROOT/'Core/Src/motor_pwm_execution.c'),'-o',str(model)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
                r=subprocess.run([*common,str(folder/'test.c'),*[str(ROOT/'Core/Src'/f'{s}.c') for s in sources],str(model),str(VENDOR/'Src/MESCfluxobs.c'),str(generated),'-lm','-o',str(exe)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
                r=subprocess.run([str(exe)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stdout+r.stderr);print(opt,r.stdout.strip())
if __name__=='__main__':unittest.main()
