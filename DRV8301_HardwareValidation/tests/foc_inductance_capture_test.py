import pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class InductanceCaptureTest(unittest.TestCase):
    def test_raw_capture_sequence_fault_latch_and_bounds(self):
        self.assertTrue((ROOT/'Core/Src/motor_inductance_capture.c').exists(),'缺少原始连续采集模块')
        code=r'''
#include <assert.h>
#include "motor_inductance_capture.h"
static motor_inductance_record_t input(unsigned n){
 uint32_t cycle=UINT32_MAX-30000U+n*24000U;
 return (motor_inductance_record_t){.period=64U+n,.frame_cycle=cycle,.applied_period=n?64U+n:0,
  .bus_mv=11500,.bus_begin=cycle-13000,.bus_end=cycle-1,.raw_u=32768,.raw_v=32760,
  .offset_u=32768,.offset_v=32760,.vdda_mv=3300,.counter=3300,
  .compare={n?1500:0,n?1500:0,n?1500:0},.source=1,.applied_valid=n!=0,.submitted_valid=1};
}
int main(void){
 motor_inductance_capture_reset();
 for(unsigned i=0;i<MOTOR_INDUCTANCE_RECORDS;i++){motor_inductance_record_t in=input(i);assert(motor_inductance_capture_push(&in));}
 assert(motor_inductance_capture_count()==256 && !motor_inductance_capture_fault());
 motor_inductance_record_t out;assert(motor_inductance_capture_get(255,&out) && out.period==319 && out.raw_v==32760);
 assert(!motor_inductance_capture_get(256,&out) && !motor_inductance_capture_get(0,0));
 motor_inductance_record_t next=input(256);assert(!motor_inductance_capture_push(&next) && motor_inductance_capture_fault());
 for(unsigned fault=0;fault<16;fault++){
  motor_inductance_capture_reset();motor_inductance_record_t first=input(0);assert(motor_inductance_capture_push(&first));
  next=input(1);
  if(fault==0)next.period++;if(fault==1)next.frame_cycle+=201;if(fault==2)next.offset_u++;
  if(fault==3)next.vdda_mv++;if(fault==4)next.raw_u=0;if(fault==5)next.raw_v=UINT16_MAX;
  if(fault==6)next.raw_u+=3501;if(fault==7)next.bus_mv=14001;if(fault==8)next.counter=5820;
  if(fault==9)next.applied_period--;if(fault==10)next.applied_valid=0;if(fault==11)next.source=3;
  if(fault==12)next.submitted_valid=0;if(fault==13)next.compare[1]++;if(fault==14)next.bus_end=next.frame_cycle+1;if(fault==15)next.sign_mask=3;
  assert(!motor_inductance_capture_push(&next) && motor_inductance_capture_fault());
  next=input(1);assert(!motor_inductance_capture_push(&next) && motor_inductance_capture_count()==1);
 }
 motor_inductance_capture_reset();assert(!motor_inductance_capture_push(0) && motor_inductance_capture_fault());
 return 0;
}'''
        with tempfile.TemporaryDirectory() as directory:
            path=pathlib.Path(directory)/'capture.c';path.write_text(code,encoding='utf-8')
            for opt in ('-O0','-O2'):
                exe=path.with_suffix('.exe');r=subprocess.run(['gcc','-std=c11',opt,'-Wall','-Wextra','-Werror','-Wno-misleading-indentation','-I',str(ROOT/'Core/Inc'),str(path),str(ROOT/'Core/Src/motor_inductance_capture.c'),'-o',str(exe)],capture_output=True,text=True)
                self.assertEqual(r.returncode,0,r.stderr);r=subprocess.run([str(exe)],capture_output=True,text=True);self.assertEqual(r.returncode,0,r.stderr)
if __name__=='__main__':unittest.main()
