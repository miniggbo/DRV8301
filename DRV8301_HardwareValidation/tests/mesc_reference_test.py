"""验证渐入和交接后引用的连续性、限幅及异常锁存。"""
import pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class MescReferenceTest(unittest.TestCase):
    def test_ramp_bumpless_track_and_limits(self):
        self.assertTrue((ROOT/'Core/Src/mesc_reference.c').exists(),'缺少启动引用策略')
        code=r'''
#include <assert.h>
#include <math.h>
#include "mesc_reference.h"
static mesc_reference_config_t config(int sign){return (mesc_reference_config_t){.ramp_frames=4,.hold_frames=4,.alignment_a=.4f,.current_limit_a=.4f,.target_hz=sign*10.f,.maximum_hz=20,.kp_hz=.02f,.ki_hz=.01f,.slew_a_s=.4f};}
static void align(mesc_reference_t *s){float d,q;for(unsigned i=0;i<=8;i++){assert(mesc_reference_align(s,i,&d,&q));assert(fabsf(d-fminf(.4f,i*.1f))<1e-7f && q==0);}}
int main(void){
 for(int sign=-1;sign<=1;sign+=2){
  mesc_reference_t s;mesc_reference_config_t c=config(sign);float d,q;
  assert(mesc_reference_init(&s,&c));align(&s);
  assert(mesc_reference_enter(&s,.3f,sign*.2f,sign*10.f));assert(s.d==.3f && s.q==sign*.2f);
  for(unsigned n=0;n<20000;n++){
   float a=s.d,b=s.q;assert(mesc_reference_step(&s,sign*10.f,.00005f,&d,&q));
   assert(hypotf(d,q)<=.4000001f && fabsf(d-a)+fabsf(q-b)<=.0000202f);assert(sign*q>0 && isfinite(s.integral_q));
  }
  assert(fabsf(d)<1e-6f && fabsf(q-sign*.2f)<1e-6f);
  assert(!mesc_reference_step(&s,sign*21.f,.00005f,&d,&q) && s.fault && d==0 && q==0);
  assert(!mesc_reference_step(&s,sign*10.f,.00005f,&d,&q));
 }
 mesc_reference_t s;mesc_reference_config_t c=config(1);float d,q;
 assert(mesc_reference_init(&s,&c));align(&s);assert(mesc_reference_enter(&s,.4f,0,5));
 for(unsigned n=0;n<200000;n++){assert(mesc_reference_step(&s,5,.00005f,&d,&q));assert(hypotf(d,q)<=.4000001f && fabsf(s.integral_q)<=.4000001f);}
 assert(q>.39f && s.integral_q<.301f);
 for(unsigned n=0;n<300000;n++)assert(mesc_reference_step(&s,15,.00005f,&d,&q));assert(q<-.39f);
 for(unsigned problem=0;problem<5;problem++){
  assert(mesc_reference_init(&s,&c));align(&s);assert(mesc_reference_enter(&s,.3f,.2f,10));
  float speed=10,dt=.00005f;if(problem==0)speed=NAN;if(problem==1)dt=.001f;if(problem==2)s.config.current_limit_a=.5f;
  if(problem==3)s.integral_q=INFINITY;if(problem==4)speed=-10;
  assert(!mesc_reference_step(&s,speed,dt,&d,&q) && s.fault);
 }
 assert(mesc_reference_init(&s,&c));assert(mesc_reference_align(&s,0,&d,&q));assert(!mesc_reference_align(&s,0,&d,&q));
 c.current_limit_a=.401f;assert(!mesc_reference_init(&s,&c));c=config(1);assert(mesc_reference_init(&s,&c));align(&s);assert(!mesc_reference_enter(&s,.4f,.1f,10));
 return 0;
}'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);source=folder/'test.c';source.write_text(code,encoding='utf-8')
            for opt in ('-O0','-O2','-O3'):
                exe=folder/f'test{opt}.exe'
                r=subprocess.run(['gcc','-std=gnu11',opt,'-DMESC_ADC_DRY=1','-I',str(ROOT/'Core/Inc'),str(source),str(ROOT/'Core/Src/mesc_reference.c'),'-lm','-o',str(exe)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
                r=subprocess.run([str(exe)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
if __name__=='__main__':unittest.main()
