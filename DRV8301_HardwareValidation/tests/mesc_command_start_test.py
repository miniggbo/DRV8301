"""即使估角完全合格，旋转候选仍只能使用指令角。"""
import pathlib,subprocess,tempfile,unittest,sys
ROOT=pathlib.Path(__file__).resolve().parents[1]
VENDOR=ROOT/'third_party/MESC_Firmware/MESC_Common'
class CommandStartTest(unittest.TestCase):
    def test_command_only_and_session_stop(self):
        code=r'''
#include "mesc_startup.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static mesc_startup_config_t config={.align_frames=6000,.maximum_frames=100000,.confirm_frames=200,.blend_frames=2000,
 .target_hz=5,.acceleration_hz_s=2,.minimum_hz=5,.maximum_hz=20,.maximum_speed_error_hz=3,
 .maximum_phase_error=.4f,.maximum_correction_step=.002f,.current_limit=.4f,.voltage_limit=.4f};
int main(void){
 mesc_startup_t state;mesc_startup_output_t out;assert(mesc_startup_init(&state,&config,MOTOR_PWM_VOLTAGE_EXECUTION_MODEL,0));
 const mesc_startup_t initial=state;const motor_foc_frame_vectors_t vectors={.reference_d=.4f};
 float previous=0;unsigned open=0,moving=0;
 for(unsigned n=1;n<=100000;n++){
  mesc_observer_output_t observer={.period=n,.cycle=n*24000,.source=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL,
   .angle=previous,.speed_hz=5,.valid=true,.status=MESC_OBSERVER_VALID,.shadow_only=true};
  assert(mesc_startup_step_command(&state,n,n*24000,&observer,&vectors,&out));
  assert(!out.source_changed && !out.drive_authorized && out.shadow_only && out.correction_delta==0);
  if(n<=6000)assert(out.stage==MESC_STARTUP_ALIGN && out.angle==0);
  else{assert(out.stage==MESC_STARTUP_OPEN);open++;moving+=out.angle!=previous;}
  assert(state.confirm_count==0 && state.blend_count==0 && state.correction==0);
  previous=out.angle;
 }
 assert(open==94000 && moving>90000 && fabsf(state.speed_hz-5)<1e-6f);
 mesc_observer_output_t observer={.period=100001,.cycle=100001U*24000U,.source=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL,.shadow_only=true};
 assert(!mesc_startup_step_command(&state,observer.period,observer.cycle,&observer,&vectors,&out));
 assert(out.stage==MESC_STARTUP_STOPPED && out.stop_requested);
 for(unsigned n=0;n<3;n++){
  state=initial;observer.period=1;observer.cycle=24000;observer.stop_requested=n==2;
  if(n<2)state.stage=n?MESC_STARTUP_TRACK:MESC_STARTUP_BLEND;
  assert(!mesc_startup_step_command(&state,1,24000,&observer,&vectors,&out));assert(out.stage==MESC_STARTUP_FAULT);
 }
 puts("300ms对齐、5电Hz慢升速、全程拒绝接管及5秒停止边界通过");return 0;
}
'''
        folder=ROOT/'build/host-tests';folder.mkdir(parents=True,exist_ok=True)
        with tempfile.TemporaryDirectory(dir=folder) as directory:
            path=pathlib.Path(directory);source=path/'test.c';source.write_text(code,encoding='utf-8');generated=path/'math.c'
            subprocess.run([sys.executable,'-X','utf8',str(ROOT/'tools/mesc_extract_math.py'),'--source',str(VENDOR/'Src/MESCfoc.c'),'--output',str(generated)],check=True,capture_output=True)
            for flags in (['-O0'],['-O2'],['-O3','-flto']):
                exe=path/'test.exe';command=['gcc','-std=gnu11',*flags,'-Wall','-Wextra','-Werror','-I',str(ROOT/'tests/mesc_host'),'-I',str(ROOT/'Core/Inc'),'-I',str(VENDOR/'Inc'),str(source),str(ROOT/'Core/Src/mesc_startup.c'),str(ROOT/'Core/Src/motor_foc_frame_transfer.c'),str(generated),'-lm','-o',str(exe)]
                built=subprocess.run(command,capture_output=True,text=True,encoding='utf-8');self.assertEqual(built.returncode,0,built.stderr)
                ran=subprocess.run([str(exe)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(ran.returncode,0,ran.stdout+ran.stderr);print(' '.join(flags),ran.stdout.strip())
if __name__=='__main__':unittest.main()
