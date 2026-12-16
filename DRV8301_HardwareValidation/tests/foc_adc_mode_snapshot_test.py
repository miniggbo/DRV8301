"""ADC本次配置快照与原模式谓词黄金对照，不操作硬件。"""
import pathlib,re,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class AdcModeSnapshotTest(unittest.TestCase):
 def test_mode_equivalence(self):
  source=(ROOT/'Core/Src/foc_run.c').read_text(encoding='utf-8')
  body=source.split('static bool run_adc_mode(void)',1)[1].split('uint32_t foc_run_generation',1)[0]
  self.assertIn('const uint32_t common=ADC12_COMMON->CCR;',body)
  branch=body.split('#if MESC_BRIDGE_ROTATE',1)[1].split('#else',1)[0]
  self.assertEqual(branch.count('ADC12_COMMON->CCR'),1)
  self.assertEqual(branch.count('hadc1.Instance->JSQR'),1)
  self.assertEqual(branch.count('hadc2.Instance->JSQR'),1)
  header=(ROOT/'Drivers/CMSIS/Device/ST/STM32H7xx/Include/stm32h750xx.h').read_text(encoding='utf-8')
  for name,expected in (('ADC_CCR_DUAL',31),('ADC_CCR_PRESC',0x3C0000),('ADC_JSQR_JL',3),('ADC_JSQR_JEXTSEL',0x7C),('ADC_JSQR_JEXTEN',0x180)):
   position=int(re.search(r'#define '+name+r'_Pos\s+\((\d+)U\)',header)[1])
   mask=int(re.search(r'#define '+name+r'_Msk\s+\((0x[0-9A-Fa-f]+)U[L]?\s*<<',header)[1],16)<<position
   self.assertEqual(mask,expected)
  code=r'''
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#define ADC_CCR_DUAL 31U
#define ADC_DUALMODE_INJECSIMULT 5U
#define ADC_CCR_PRESC 0x3C0000U
#define ADC_CLOCK_ASYNC_DIV2 0x40000U
#define ADC_JSQR_JL 3U
#define ADC_JSQR_JEXTEN 0x180U
#define ADC_JSQR_JEXTSEL 0x7CU
#define ADC_EXTERNALTRIGINJEC_T1_TRGO2 0xA0U
static struct {volatile uint32_t CCR;} common_register;
static struct {volatile uint32_t JSQR;} u,v;
static struct {typeof(u) *Instance;} hadc1={&u},hadc2={&v};
#define ADC12_COMMON (&common_register)
_Static_assert((ADC_JSQR_JL&ADC_JSQR_JEXTSEL)==0 && (ADC_JSQR_JEXTSEL&ADC_JSQR_JEXTEN)==0 && (ADC_CCR_DUAL&ADC_CCR_PRESC)==0,"字段不得重叠");
static bool reference(void){
return (common_register.CCR&ADC_CCR_DUAL)==ADC_DUALMODE_INJECSIMULT &&
(common_register.CCR&ADC_CCR_PRESC)==ADC_CLOCK_ASYNC_DIV2 &&
((u.JSQR|v.JSQR)&ADC_JSQR_JL)==0U &&
(u.JSQR&ADC_JSQR_JEXTSEL)==(ADC_EXTERNALTRIGINJEC_T1_TRGO2&ADC_JSQR_JEXTSEL) &&
(v.JSQR&ADC_JSQR_JEXTSEL)==(ADC_EXTERNALTRIGINJEC_T1_TRGO2&ADC_JSQR_JEXTSEL) &&
(u.JSQR&ADC_JSQR_JEXTEN)!=0U && (v.JSQR&ADC_JSQR_JEXTEN)!=0U;}
static bool candidate(void)'''+body+r'''
static void check(void){assert(reference()==candidate());}
int main(void){
uint32_t seed=17;
for(unsigned a=0;a<4;a++)for(unsigned b=0;b<4;b++){
common_register.CCR=ADC_CLOCK_ASYNC_DIV2|ADC_DUALMODE_INJECSIMULT;
u.JSQR=0x20U|(a<<7);v.JSQR=0x20U|(b<<7);check();
for(unsigned bit=0;bit<32;bit++){
common_register.CCR^=1U<<bit;check();common_register.CCR^=1U<<bit;
u.JSQR^=1U<<bit;check();u.JSQR^=1U<<bit;
v.JSQR^=1U<<bit;check();v.JSQR^=1U<<bit;}}
for(unsigned i=0;i<200000;i++){
seed=seed*1664525U+1013904223U;common_register.CCR=seed;
seed=seed*1664525U+1013904223U;u.JSQR=seed;
seed=seed*1664525U+1013904223U;v.JSQR=seed;check();
common_register.CCR=(common_register.CCR&~(ADC_CCR_DUAL|ADC_CCR_PRESC))|ADC_CLOCK_ASYNC_DIV2|ADC_DUALMODE_INJECSIMULT;
u.JSQR=(u.JSQR&~(ADC_JSQR_JL|ADC_JSQR_JEXTSEL))|0x20U;
v.JSQR=(v.JSQR&~(ADC_JSQR_JL|ADC_JSQR_JEXTSEL))|0x20U;check();}
return 0;}
'''
  with tempfile.TemporaryDirectory() as folder:
   path=pathlib.Path(folder);(path/'test.c').write_text(code,encoding='utf-8')
   for option in ('-O0','-O2','-O3'):
    for rotate in (0,1):
     subprocess.run(['gcc',option,'-std=gnu11',f'-DMESC_BRIDGE_ROTATE={rotate}',str(path/'test.c'),'-o',str(path/'test.exe')],check=True,capture_output=True)
     subprocess.run([str(path/'test.exe')],check=True)
if __name__=='__main__':unittest.main()
