import pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class MescFiniteTest(unittest.TestCase):
    def test_ieee_classification_all_exponents_signs_and_mantissa_edges(self):
        code=r'''
#include <assert.h>
#include "motor_float_finite.h"
int main(void){const uint32_t mantissa[]={0,1,0x3fffff,0x7fffff};
 for(unsigned sign=0;sign<2;sign++)for(unsigned exponent=0;exponent<256;exponent++)for(unsigned m=0;m<4;m++){
  union {uint32_t bits;float value;} x={.bits=(sign<<31)|(exponent<<23)|mantissa[m]};
  assert(motor_float_finite(x.value)==(exponent!=255));
 }return 0;}
'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);(folder/'test.c').write_text(code,encoding='utf-8')
            for opt in ('-O0','-O2','-O3'):
                executable=folder/f'test{opt}.exe'
                r=subprocess.run(['gcc','-std=gnu11',opt,'-DMESC_ADC_DRY=1','-I',str(ROOT/'Core/Inc'),str(folder/'test.c'),'-o',str(executable)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
                r=subprocess.run([str(executable)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
if __name__=='__main__':unittest.main()
