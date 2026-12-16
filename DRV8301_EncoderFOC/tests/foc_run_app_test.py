import pathlib
import subprocess
import tempfile
import unittest

ROOT=pathlib.Path(__file__).resolve().parents[1]


class FocRunAppTest(unittest.TestCase):
    def test_actual_parser_cancellation_and_command_isolation(self):
        fake=r'''
#ifndef APP_FAKE_H
#define APP_FAKE_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <assert.h>
static uint32_t mask,generation;
static unsigned arms,starts,stops,clears,powered_starts;
static unsigned rotation_arms,rotation_starts;
static unsigned comparison_arms,comparison_starts;
static unsigned voltage_arms,voltage_starts;
static unsigned long_arms,long_starts;
static unsigned current400_arms,current400_starts;
static unsigned faster_arms,faster_starts;
static bool active;
static int huart3;
static uint32_t __get_PRIMASK(void){return mask;}
static void __disable_irq(void){mask=1;}
static void __set_PRIMASK(uint32_t v){mask=v;}
static void HAL_UART_Transmit(void *h,uint8_t *b,uint16_t n,unsigned t){(void)h;(void)b;(void)n;(void)t;}
static void HAL_Delay(unsigned t){(void)t;}
#endif
'''
        source=r'''
#include "usart.h"
#include "foc_run.h"
#if FOC_SPEED20_DIAGNOSTIC
static unsigned speed20_arms,speed20_starts;
bool foc_run_arm_speed20(void){assert(mask);++speed20_arms;return true;}
bool foc_run_speed20(bool powered,uint32_t token){if(token!=generation)return false;++speed20_starts;powered_starts+=powered;return true;}
#endif
#if FOC_RESISTANCE_PROBE
static unsigned resistance_arms,resistance_starts;
bool foc_run_arm_resistance_probe(void){assert(mask);++resistance_arms;return true;}
bool foc_run_resistance_probe(bool powered,uint32_t token){if(token!=generation)return false;++resistance_starts;powered_starts+=powered;return true;}
#endif
#if FOC_RESISTANCE_PHASE_MAP
static unsigned map_arms,map_starts;
bool foc_run_arm_resistance_phase_map(void){assert(mask);++map_arms;return true;}
bool foc_run_resistance_phase_map(bool powered,uint32_t token){if(token!=generation)return false;++map_starts;powered_starts+=powered;return true;}
#endif
bool foc_run_active(void){return active;}
uint32_t foc_run_generation(void){return generation;}
bool foc_run_arm(void){assert(mask);++arms;return true;}
bool foc_run_arm_rotation(void){assert(mask);++rotation_arms;return true;}
bool foc_run_arm_rotation_200(void){assert(mask);++comparison_arms;return true;}
bool foc_run_arm_rotation_200_250(void){assert(mask);++voltage_arms;return true;}
bool foc_run_arm_rotation_long(void){assert(mask);++long_arms;return true;}
bool foc_run_arm_rotation_400(void){assert(mask);++current400_arms;return true;}
bool foc_run_arm_rotation_faster(void){assert(mask);++faster_arms;return true;}
bool foc_run_clear(void){assert(mask);++clears;return true;}
bool foc_run_start(bool powered,uint32_t token){if(token!=generation)return false;++starts;powered_starts+=powered;return true;}
bool foc_run_rotate(bool powered,uint32_t token){(void)powered;if(token!=generation)return false;++rotation_starts;return true;}
bool foc_run_rotate_200(bool powered,uint32_t token){(void)powered;if(token!=generation)return false;++comparison_starts;return true;}
bool foc_run_rotate_200_250(bool powered,uint32_t token){(void)powered;if(token!=generation)return false;++voltage_starts;return true;}
bool foc_run_rotate_long(bool powered,uint32_t token){(void)powered;if(token!=generation)return false;++long_starts;return true;}
bool foc_run_rotate_400(bool powered,uint32_t token){(void)powered;if(token!=generation)return false;++current400_starts;return true;}
bool foc_run_rotate_faster(bool powered,uint32_t token){if(token!=generation)return false;++faster_starts;powered_starts+=powered;return true;}
void foc_run_stop(void){++generation;++stops;active=false;}
bool foc_run_dump(void){return true;}
void foc_run_poll(void){}
void foc_bus_poll(void){}
#include "foc_run_app.c"
static void line(const char *s){while(*s)foc_run_receive((uint8_t)*s++);foc_run_receive('\n');}
int main(void){
#if FOC_SAME_FRAME_DRY
 const char *blocked[]={"RUN1 ARM","RUN1 CURRENT","RUN1 DRY","RUN1 ROT6ARM","RUN1 ROT6","RUN1 S20ARM","RUN1 S20","RUN1 PHASEBENCH","TEST2"};
 for(unsigned i=0;i<sizeof(blocked)/sizeof(*blocked);i++)dispatch(blocked[i],generation);
 assert(!arms && !starts && !faster_arms && !faster_starts && !powered_starts);
 dispatch("RUN1 ROT6DRY",generation-1);assert(!faster_starts);
 dispatch("RUN1 ROT6DRY",generation);assert(faster_starts==1 && !powered_starts);
 active=true;dispatch("RUN1 ROT6DRY",generation);assert(faster_starts==1);active=false;
 line("RUN1 ROT6DRY");line("STOP");assert(!command_ready && stops==1);
 dispatch("RUN1 CLEAR",generation);assert(clears==1);return 0;
#endif
#if FOC_SPEED20_DIAGNOSTIC
 dispatch("RUN1 S20ARM",generation-1);assert(!speed20_arms);
 dispatch("RUN1 S20ARM",generation);assert(speed20_arms==1);
 dispatch("RUN1 S20DRY",generation);assert(speed20_starts==1 && !powered_starts);
 dispatch("RUN1 S20",generation-1);assert(speed20_starts==1);
 active=true;dispatch("RUN1 S20",generation);assert(speed20_starts==1);active=false;
 line("RUN1 S20ARM");line("STOP");assert(!command_ready && speed20_arms==1);
 dispatch("RUN1 S20",generation);assert(speed20_starts==2 && powered_starts==1);
 return 0;
#endif
 line("RUN1 ARM");assert(command_ready);line("STOP");assert(!command_ready && stops==1 && !arms && !starts);
 dispatch("RUN1 ARM",generation-1);assert(!arms);
 dispatch("RUN1 DRY",generation-1);assert(!starts);
 dispatch("RUN1 ARM",generation);assert(arms==1);
 dispatch("RUN1 DRY",generation);assert(starts==1 && !powered_starts);
 dispatch("SPEED 45",generation);dispatch("TEST2",generation);assert(starts==1);
 active=true;dispatch("RUN1 CURRENT",generation);assert(starts==1);active=false;
 line("aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaRUN1 ARM");assert(!command_ready);
 line("run1 clear");assert(command_ready && !strcmp(pending_line,"RUN1 CLEAR"));
 line("stop");assert(!command_ready && stops==2);
 dispatch("RUN1 ROTARM",generation);assert(rotation_arms==1);
 dispatch("RUN1 ROTDRY",generation);assert(rotation_starts==1);
 dispatch("RUN1 ROTATE",generation-1);assert(rotation_starts==1);
 active=true;dispatch("RUN1 ROTATE",generation);assert(rotation_starts==1);
 active=false;dispatch("RUN1 ROT2ARM",generation);assert(comparison_arms==1);
 dispatch("RUN1 ROT2DRY",generation);assert(comparison_starts==1);
 dispatch("RUN1 ROT2",generation-1);assert(comparison_starts==1);
 active=true;dispatch("RUN1 ROT2",generation);assert(comparison_starts==1);
 active=false;dispatch("RUN1 ROT3ARM",generation);assert(voltage_arms==1);
 dispatch("RUN1 ROT3DRY",generation);assert(voltage_starts==1);
 dispatch("RUN1 ROT3",generation-1);assert(voltage_starts==1);
 active=true;dispatch("RUN1 ROT3",generation);assert(voltage_starts==1);
 active=false;dispatch("RUN1 ROT4ARM",generation);assert(long_arms==1);
 dispatch("RUN1 ROT4DRY",generation);assert(long_starts==1);
 dispatch("RUN1 ROT4",generation-1);assert(long_starts==1);
 active=true;dispatch("RUN1 ROT4",generation);assert(long_starts==1);
 active=false;dispatch("RUN1 ROT5ARM",generation);assert(current400_arms==1);
 dispatch("RUN1 ROT5DRY",generation);assert(current400_starts==1);
 dispatch("RUN1 ROT5",generation-1);assert(current400_starts==1);
 active=true;dispatch("RUN1 ROT5",generation);assert(current400_starts==1);
 active=false;dispatch("RUN1 ROT6ARM",generation);assert(faster_arms==1);
 dispatch("RUN1 ROT6DRY",generation);assert(faster_starts==1);
 dispatch("RUN1 ROT6",generation-1);assert(faster_starts==1);
 active=true;dispatch("RUN1 ROT6",generation);assert(faster_starts==1);
 active=false;line("RUN1 ROT6ARM");line("STOP");assert(!command_ready && faster_arms==1);
#if FOC_RESISTANCE_PROBE
 dispatch("RUN1 RARM",generation-1);assert(!resistance_arms);
 dispatch("RUN1 RARM",generation);assert(resistance_arms==1);
 dispatch("RUN1 RDRY",generation);assert(resistance_starts==1 && !powered_starts);
 dispatch("RUN1 RPROBE",generation-1);assert(resistance_starts==1);
 active=true;dispatch("RUN1 RPROBE",generation);assert(resistance_starts==1);active=false;
 line("RUN1 RARM");line("STOP");assert(!command_ready && resistance_arms==1);
#endif
#if FOC_RESISTANCE_PHASE_MAP
 dispatch("RUN1 RMARM",generation-1);assert(!map_arms);
 dispatch("RUN1 RMARM",generation);assert(map_arms==1);
 dispatch("RUN1 RMDRY",generation);assert(map_starts==1 && !powered_starts);
 dispatch("RUN1 RMAP",generation-1);assert(map_starts==1);
 active=true;dispatch("RUN1 RMAP",generation);assert(map_starts==1);active=false;
 line("RUN1 RMARM");line("STOP");assert(!command_ready && map_arms==1);
#endif
 return 0;
}
'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);(folder/'usart.h').write_text(fake,encoding='utf-8')
            (folder/'app.c').write_text(source,encoding='utf-8')
            for probe,phase_map,speed20,same in ((0,0,1,0),(0,0,0,0),(1,0,0,0),(1,1,0,0),(0,0,0,1)):
                binary=folder/f'app{probe}{phase_map}{speed20}{same}.exe'
                result=subprocess.run(['gcc','-std=c11','-O2',f'-DFOC_SAME_FRAME_DRY={same}',f'-DFOC_SPEED20_DIAGNOSTIC={speed20}',f'-DFOC_RESISTANCE_PHASE_MAP={phase_map}',f'-DFOC_RESISTANCE_PROBE={probe}',f'-DFOC_RUNTIME_ONLY={probe}','-Wall','-Wextra','-Werror','-I',str(folder),'-I',str(ROOT/'Core/Inc'),'-I',str(ROOT/'Core/Src'),str(folder/'app.c'),'-o',str(binary)],capture_output=True,text=True)
                self.assertEqual(result.returncode,0,result.stderr)
                result=subprocess.run([str(binary)],capture_output=True,text=True)
                self.assertEqual(result.returncode,0,result.stderr)
