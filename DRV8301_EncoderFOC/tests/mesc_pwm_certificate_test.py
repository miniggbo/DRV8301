import pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class MescPwmCertificateTest(unittest.TestCase):
    def test_inner_proof_preserves_original_voltage_gate(self):
        code=r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include "motor_pwm_plan.c"
#include "motor_foc_frame_transfer.c"
static bool original(float d,float q,float limit){
 if(limit>=1e-6f && limit<=1e6f){double r=(double)limit*1.000004;if((double)d*d+(double)q*q<=r*r)return true;}
 float m=hypotf(d,q);return isfinite(m) && !(m-limit>limit*.00001f);
}
int main(void){
 assert(motor_pwm_voltage_inner_certificate(.4f,0,.4f));
 assert(!motor_pwm_voltage_inner_certificate(.4001f,0,.4f));
 assert(!motor_pwm_voltage_inner_certificate(NAN,0,.4f));
 assert(!motor_pwm_voltage_inner_certificate(INFINITY,0,.4f));
 assert(motor_foc_frame_l1_certificate(.37f,.01f,.4f));
 assert(!motor_foc_frame_l1_certificate(.4f,.01f,.4f));
 motor_pwm_config_t fixed={6000,420,180,180,2400};
 for(unsigned i=0;i<=10000;i++){
  float bus=4+i*.001f,budget;assert(motor_pwm_voltage_budget(&fixed,bus,&budget));
  assert(fminf(.6f,budget*.99999f)==.6f);
 }
 const float limits[]={1e-8f,1e-6f,.0001f,.15f,.4f,.6f,1.f,1000.f,1e6f,1e8f};
 for(unsigned n=0;n<sizeof(limits)/sizeof(*limits);n++)for(unsigned a=0;a<2048;a++)for(int edge=-32;edge<=40;edge++){
  float radius=limits[n]*(1+edge*.0000005f),angle=a*(6.283185307179586f/2048.f);
  float d=radius*cosf(angle),q=radius*sinf(angle);motor_current_pi_output_t v={.vd=d,.vq=q,.limit_v=limits[n]};
  bool proof=motor_pwm_voltage_inner_certificate(d,q,limits[n]);
  assert(!proof || (double)d*d+(double)q*q<=((double)limits[n]*1.000004)*((double)limits[n]*1.000004));
  assert(motor_pwm_voltage_within_limit(&v)==original(d,q,limits[n]));
  bool l1=motor_foc_frame_l1_certificate(d,q,limits[n]);
  assert(!l1 || (double)d*d+(double)q*q<=(double)limits[n]*limits[n]);
  assert(within(d,q,limits[n])==((double)d*d+(double)q*q<=(double)limits[n]*limits[n]));
 }
 return 0;
}'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);source=folder/'test.c';source.write_text(code,encoding='utf-8')
            for flags in (['-O0'],['-O3','-flto']):
                command=['gcc','-std=gnu11',*flags,'-DMESC_CONTROL_ADC_DRY=1','-DMESC_ADC_DRY=1','-I',str(ROOT/'Core/Inc'),'-I',str(ROOT/'Core/Src'),str(source),str(ROOT/'Core/Src/motor_current_frame.c'),str(ROOT/'Core/Src/foc_math.c'),'-lm','-o',str(folder/'test.exe')]
                r=subprocess.run(command,capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
                r=subprocess.run([str(folder/'test.exe')],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
if __name__=='__main__':unittest.main()
