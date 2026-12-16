import pathlib,subprocess,tempfile,unittest,sys
ROOT=pathlib.Path(__file__).resolve().parents[1]
VENDOR=ROOT/'third_party/MESC_Firmware/MESC_Common'
class MescControlBenchTest(unittest.TestCase):
    def test_control_budget_and_power_lock(self):
        self.assertTrue((ROOT/'Core/Src/mesc_control_bench.c').exists(),'缺少整链关桥计时器')
        code=r'''
#include <assert.h>
#include "mesc_control_bench.h"
static unsigned ticks,step=100,checks,fail_at;
static uint32_t clock_read(void){ticks+=step;return ticks;}
static bool locked(void){return !fail_at || ++checks<fail_at;}
int main(void){
 mesc_control_bench_result_t r;
 assert(mesc_control_bench_run(clock_read,locked,&r));
 assert(r.passed && r.trajectory_frames==24000 && r.execution_frames==512 && r.track_frames>20000 && r.source_changes==2 && r.saturated_frames>1000 && r.maximum_cycles==100);
 step=6000;assert(!mesc_control_bench_run(clock_read,locked,&r));assert(!r.passed);
 step=100;checks=0;fail_at=100;assert(!mesc_control_bench_run(clock_read,locked,&r));assert(!r.passed && r.trajectory_frames<100);
 return 0;
}'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);(folder/'test.c').write_text(code,encoding='utf-8');generated=folder/'math.c'
            r=subprocess.run([sys.executable,str(ROOT/'tools/mesc_extract_math.py'),'--source',str(VENDOR/'Src/MESCfoc.c'),'--output',str(generated)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
            sources=['mesc_input','mesc_observer','mesc_startup','mesc_control','mesc_control_bench','motor_current_frame','motor_foc_frame_transfer','motor_foc_observation','motor_current_pi','motor_pwm_plan','motor_pwm_execution','foc_math']
            command=['gcc','-O3','-flto','-std=gnu11','-DMESC_ADC_DRY=1','-DMOTOR_CURRENT_PI_SATURATION_CERTIFICATE','-DUSE_CLAMPED_OBSERVER_CENTERING','-I',str(ROOT/'tests/mesc_host'),'-I',str(ROOT/'Core/Inc'),'-I',str(VENDOR/'Inc'),str(folder/'test.c'),*[str(ROOT/'Core/Src'/f'{s}.c') for s in sources],str(VENDOR/'Src/MESCfluxobs.c'),str(generated),'-lm','-o',str(folder/'test.exe')]
            r=subprocess.run(command,capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
            r=subprocess.run([str(folder/'test.exe')],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stdout+r.stderr)
if __name__=='__main__':unittest.main()
