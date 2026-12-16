"""以仓库内实际HAL取值函数为基准，验证固定Rank1的逐值等价。"""
import pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class AdcRank1Test(unittest.TestCase):
    def test_hal_equivalence_and_assert_fallback(self):
        self.assertTrue((ROOT/'Core/Inc/foc_adc_rank1.h').exists(),'缺少固定Rank1等价读取辅助')
        original=(ROOT/'Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_adc_ex.c').read_text(encoding='utf-8')
        start=original.index('uint32_t HAL_ADCEx_InjectedGetValue(');end=original.index('{',start)+1;depth=1
        while depth:
            depth+=(original[end]=='{')-(original[end]=='}');end+=1
        function=original[start:end].replace('HAL_ADCEx_InjectedGetValue','vendor_rank_read')
        header=r'''
#ifndef TEST_ADC_H
#define TEST_ADC_H
#include <stdint.h>
typedef struct {volatile uint32_t JDR1,JDR2,JDR3,JDR4,ISR;} ADC_TypeDef;
typedef struct {ADC_TypeDef *Instance;uint32_t State;} ADC_HandleTypeDef;
#define ADC_INJECTED_RANK_1 1U
#define ADC_INJECTED_RANK_2 2U
#define ADC_INJECTED_RANK_3 3U
#define ADC_INJECTED_RANK_4 4U
uint32_t HAL_ADCEx_InjectedGetValue(const ADC_HandleTypeDef *,uint32_t);
#endif
'''
        source=r'''
#include <assert.h>
#include <stdio.h>
#include "foc_adc_rank1.h"
static ADC_TypeDef bank;
static unsigned hal_calls;
#define IS_ADC_ALL_INSTANCE(instance) ((instance)==&bank)
#define IS_ADC_INJECTED_RANK(rank) ((rank)>=1 && (rank)<=4)
#ifdef USE_FULL_ASSERT
#define assert_param(value) assert(value)
#else
#define assert_param(value) ((void)0)
#endif
'''+function+r'''
uint32_t HAL_ADCEx_InjectedGetValue(const ADC_HandleTypeDef *adc,uint32_t rank){hal_calls++;return vendor_rank_read(adc,rank);}
int main(void){
 ADC_HandleTypeDef adc={.Instance=&bank,.State=0x12345678};uint32_t random=0xa52f17c3;
 bank.JDR2=0x1234;bank.JDR3=0x5678;bank.JDR4=0x9abc;bank.ISR=0x55aa;
 for(unsigned n=0;n<66560;n++){
  random=random*1664525U+1013904223U;bank.JDR1=n<65536?n:random;
  uint16_t expected=(uint16_t)vendor_rank_read(&adc,ADC_INJECTED_RANK_1);
  assert(foc_adc_read_rank1(&adc)==expected);
  assert(bank.ISR==0x55aa && adc.State==0x12345678 && bank.JDR2==0x1234 && bank.JDR3==0x5678 && bank.JDR4==0x9abc);
 }
#ifdef USE_FULL_ASSERT
 assert(hal_calls==66560);
#else
 assert(hal_calls==0);
#endif
 puts("66560个取值与状态不变对照、完整断言回退通过");return 0;
}
'''
        folder=ROOT/'build/host-tests';folder.mkdir(parents=True,exist_ok=True)
        with tempfile.TemporaryDirectory(dir=folder) as directory:
            path=pathlib.Path(directory);(path/'adc.h').write_text(header,encoding='utf-8');(path/'test.c').write_text(source,encoding='utf-8')
            for flags in (['-O0'],['-O2'],['-O3','-flto']):
                for full_assert in (False,True):
                    exe=path/'test.exe';command=['gcc','-std=gnu11',*flags,*(['-DUSE_FULL_ASSERT=1'] if full_assert else []),'-Wall','-Wextra','-Werror','-I',str(path),'-I',str(ROOT/'Core/Inc'),str(path/'test.c'),'-o',str(exe)]
                    built=subprocess.run(command,capture_output=True,text=True,encoding='utf-8');self.assertEqual(built.returncode,0,built.stderr)
                    ran=subprocess.run([str(exe)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(ran.returncode,0,ran.stdout+ran.stderr);print(' '.join(flags),'完整断言=',full_assert,ran.stdout.strip())
if __name__=='__main__':unittest.main()
