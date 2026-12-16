"""直接编译上游观测源码；仅HAL类型壳，不连接或模拟功率硬件。"""
import pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
MESC=ROOT/'third_party/MESC_Firmware/MESC_Common'
def function(text,name):
    start=text.index('float '+name+'(');opening=text.index('{',start);depth=1;end=opening+1
    while depth:
        depth+=(text[end]=='{')-(text[end]=='}');end+=1
    return text[start:end]
class MescUpstreamTest(unittest.TestCase):
    def test_original_flux_observer_forward_reverse(self):
        self.assertTrue((ROOT/'tests/mesc_host/stm32fxxx_hal.h').exists(),'缺少上游头文件的主机HAL类型适配')
        original=(MESC/'Src/MESCfoc.c').read_text(encoding='utf-8')
        atan_source=original[:original.index('#include')]+'\n#include <math.h>\n'+original[original.index('// fast_atan2 based'):original.index('float min(float')]+ '\n'.join(function(original,n) for n in ('min','max','fast_atan2'))
        code=r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "MESCfluxobs.h"
int main(void){
 const float pi=3.14159265358979323846f,dt=.00005f,r=.2421f,l=.0000075f,flux=.001f;
 for(int direction=-1;direction<=1;direction+=2){
  MESC_motor_typedef motor={0};motor.options.observer_type=MXLEMMING;
  motor.m.R=r;motor.m.L_D=l;motor.m.L_Q=l;motor.FOC.pwm_period=dt;motor.FOC.flux_observed=flux;
  float previous_a=0,previous_b=.4f,previous_flux_a=flux,previous_flux_b=0,max_error=0;
  motor.FOC.Ia_last=previous_a;motor.FOC.Ib_last=previous_b;
  for(unsigned i=1;i<=16000;i++){
   float theta=direction*2*pi*30*dt*i,ca=cosf(theta),sa=sinf(theta),a=-.4f*sa,b=.4f*ca;
   motor.FOC.Iab.a=a;motor.FOC.Iab.b=b;
   motor.FOC.Vab.a=r*a+l*(a-previous_a)/dt+(flux*ca-previous_flux_a)/dt;
   motor.FOC.Vab.b=r*b+l*(b-previous_b)/dt+(flux*sa-previous_flux_b)/dt;
   MESCfluxobs_run(&motor);
   float angle=(float)motor.FOC.FOCAngle*(2*pi/65536.f);
   float error=fabsf(remainderf(angle-theta,2*pi));if(i>12000 && error>max_error)max_error=error;
   assert(isfinite(motor.FOC.flux_a) && isfinite(motor.FOC.flux_b));
   previous_a=a;previous_b=b;previous_flux_a=flux*ca;previous_flux_b=flux*sa;
  }
  assert(max_error<.03f);printf("MESC upstream direction=%d max_angle_error_rad=%.9g synthetic_only=1\n",direction,max_error);
 }
 return 0;
}'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);(folder/'atan.c').write_text(atan_source,encoding='utf-8');(folder/'test.c').write_text(code,encoding='utf-8')
            for opt in ('-O0','-O2'):
                exe=folder/'test.exe';r=subprocess.run(['gcc','-std=gnu11',opt,'-DUSE_CLAMPED_OBSERVER_CENTERING','-I',str(ROOT/'tests/mesc_host'),'-I',str(MESC/'Inc'),str(folder/'test.c'),str(MESC/'Src/MESCfluxobs.c'),str(folder/'atan.c'),'-lm','-o',str(exe)],capture_output=True,text=True)
                self.assertEqual(r.returncode,0,r.stderr);r=subprocess.run([str(exe)],capture_output=True,text=True);self.assertEqual(r.returncode,0,r.stderr);print(opt,r.stdout.strip())
if __name__=='__main__':unittest.main()
