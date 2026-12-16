import pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class MescBenchAppTest(unittest.TestCase):
    def test_gate_pin_feedback_and_wrapper_stay_off(self):
        header=r'''
#ifndef TEST_MAIN_H
#define TEST_MAIN_H
#include <stdint.h>
#include <stdbool.h>
typedef struct {uint32_t CR1,CCER,BDTR;} Timer;
typedef struct {uint32_t ODR,IDR;} Gpio;
typedef struct {uint32_t CYCCNT;} Counter;
extern Timer timer1,timer8;extern Gpio gpio;extern Counter counter;extern uint32_t SystemCoreClock;
#define TIM1 (&timer1)
#define TIM8 (&timer8)
#define DWT (&counter)
#define TIM_CR1_CEN 1U
#define TIM_BDTR_MOE 32768U
#define DRV1_EN_GATE_Pin 8U
#define DRV2_EN_GATE_Pin 128U
#define DRV1_EN_GATE_GPIO_Port (&gpio)
#define DRV2_EN_GATE_GPIO_Port (&gpio)
#define GPIOE (&gpio)
#define GPIO_PIN_RESET 0
void HAL_GPIO_WritePin(Gpio *,uint32_t,int);
#endif
'''
        bench=r'''
#include "main.h"
typedef struct {uint32_t frames,track_frames,maximum_cycles;bool passed;} mesc_bench_result_t;
bool mesc_bench_run(uint32_t (*clock_read)(void),bool (*power_locked)(void),mesc_bench_result_t *result);
'''
        uart=r'''
#include "main.h"
extern int huart3;int HAL_UART_Transmit(int *,uint8_t *,uint16_t,uint32_t);
'''
        test=r'''
#include <assert.h>
#include <string.h>
#include "mesc_bench.h"
#include "usart.h"
Timer timer1,timer8;Gpio gpio;Counter counter={55};uint32_t SystemCoreClock=480000000;int huart3;
static unsigned baseline_calls;static bool expected;
void foc_run_app(void);
void HAL_GPIO_WritePin(Gpio *port,uint32_t pin,int value){assert(value==0);port->ODR&=~pin;}
bool mesc_bench_run(uint32_t (*clock_read)(void),bool (*power_locked)(void),mesc_bench_result_t *r){
 assert(clock_read()==55);assert(timer1.CCER==0 && timer8.CCER==0 && gpio.ODR==0);
 bool locked=power_locked();assert(locked==expected);*r=(mesc_bench_result_t){.passed=locked};return locked;
}
int HAL_UART_Transmit(int *uart,uint8_t *text,uint16_t length,uint32_t timeout){
 (void)uart;(void)length;(void)timeout;assert(strstr((char *)text,expected?"pass=1":"pass=0"));return 0;
}
void foc_run_baseline_app(void){baseline_calls++;assert(timer1.CR1==0 && timer8.CR1==0 && gpio.ODR==0);}
int main(void){
 for(unsigned trial=0;trial<2;trial++){
  timer1=timer8=(Timer){1,65535,32768};gpio=(Gpio){136,trial?8:0};expected=trial==0;foc_run_app();
 }assert(baseline_calls==2);return 0;
}
'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory)
            for name,content in [('main.h',header),('mesc_bench.h',bench),('usart.h',uart),('test.c',test)]: (folder/name).write_text(content,encoding='utf-8')
            for control in (False,True):
                executable=folder/f'bench-{int(control)}.exe'
                if control:
                    bench=bench.replace('frames,track_frames,maximum_cycles','frames,track_frames,source_changes,maximum_cycles,maximum_track_cycles;unsigned failed_stage,fault_reason').replace('mesc_bench','mesc_bridge_bench')
                    test=test.replace('mesc_bench','mesc_bridge_bench')
                    (folder/'mesc_bridge_bench.h').write_text(bench,encoding='utf-8');(folder/'test.c').write_text(test,encoding='utf-8')
                r=subprocess.run(['gcc','-O2','-std=gnu11',f'-DMESC_CONTROL_BENCH_DRY={int(control)}','-I',str(folder),'-I',str(ROOT/'Core/Inc'),str(folder/'test.c'),str(ROOT/'Core/Src/mesc_bench_app.c'),'-o',str(executable)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
                r=subprocess.run([str(executable)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
            (folder/'foc_run.h').write_text('#include "main.h"\nbool foc_run_dump(void);bool foc_run_active(void);\n',encoding='utf-8')
            test=test.replace('expected?"pass=1":"pass=0"','expected?"locked=1":"locked=0"')
            test=test.replace('int main(void){','#include "mesc_adc.h"\nbool foc_run_dump(void){return true;}\nbool foc_run_active(void){return false;}\nvoid mesc_adc_result(mesc_adc_result_t *r){*r=(mesc_adc_result_t){0};}\nint main(void){')
            (folder/'test.c').write_text(test,encoding='utf-8')
            for pwm in (0,1,2,3,4,5,6):
                executable=folder/f'adc-{pwm}.exe'
                r=subprocess.run(['gcc','-O2','-std=gnu11','-DMESC_ADC_DRY=1','-DMESC_CONTROL_ADC_DRY=1',f'-DMESC_CONTROL_PWM_DRY={int(pwm!=0)}',f'-DMESC_BRIDGE_PWM_DRY={int(pwm==2)}',f'-DMESC_BRIDGE_PROBE={int(pwm>=3)}',f'-DFOC_INDUCTANCE_DRY={int(pwm not in (4,6))}',f'-DMESC_BRIDGE_ROTATE={int(pwm>=5)}','-I',str(folder),'-I',str(ROOT/'Core/Inc'),str(folder/'test.c'),str(ROOT/'Core/Src/mesc_bench_app.c'),'-o',str(executable)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
                r=subprocess.run([str(executable)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
if __name__=='__main__':unittest.main()
