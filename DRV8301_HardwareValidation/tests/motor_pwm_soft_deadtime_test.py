"""连续模型的数值性质、历史帧与失效拒绝；全部在主机执行。"""
import pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class SoftDeadtimeTest(unittest.TestCase):
    def test_continuity_history_and_guards(self):
        code=r'''
#include "motor_pwm_execution.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static motor_pwm_execution_config_t config={6000,4,2790,3210,5820,180,60,200,24000,4,14,.02f};
static motor_pwm_execution_input_t record(void){return (motor_pwm_execution_input_t){
 .period=1,.cycle=24000,.command_period=1,.bus_begin=23900,.bus_end=23950,.counter=3300,
 .compare={1500,1500,1500},.bus_v=12,.source=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL,
 .valid=true,.bus_valid=true,.submission_confirmed=true,.update_observed=true,.bridge_enabled=true,.bridge_continuous=true};}
static motor_pwm_voltage_output_t evaluate(float current,float soft){
 motor_pwm_execution_t s;motor_pwm_voltage_output_t out;
 assert(motor_pwm_execution_init(&s,&config));
 if(soft)assert(motor_pwm_execution_set_soft_current(&s,soft));
 motor_pwm_execution_input_t in=record();in.current[0]=current;in.current[1]=in.current[2]=-current/2;
 assert(motor_pwm_execution_step_prepared(&s,&in,&out)==MOTOR_PWM_EXECUTION_WARMUP);
 assert(!motor_pwm_execution_set_soft_current(&s,.3f));
 in.period=in.command_period=2;in.cycle+=24000;in.bus_begin+=24000;in.bus_end+=24000;
 assert(motor_pwm_execution_step_prepared(&s,&in,&out)==MOTOR_PWM_EXECUTION_READY);
 assert(fabsf(out.phase[0]+out.phase[1]+out.phase[2])<1e-6f);
 assert(!out.measured && !out.hardware_qualified);return out;
}
static void frozen(void){
 const float current[2][3]={{.052f,-.023f,-.029f},{.401f,-.193f,-.208f}};
 const unsigned compare[2][3]={{1603,1575,1580},{1687,1500,1491}};
 for(unsigned n=0;n<2;n++){
  motor_pwm_execution_t s;motor_pwm_voltage_output_t out;assert(motor_pwm_execution_init(&s,&config));
  assert(motor_pwm_execution_set_soft_current(&s,.2f));motor_pwm_execution_input_t in=record();in.bus_v=n?10.87f:10.902f;
  for(unsigned leg=0;leg<3;leg++){in.current[leg]=current[n][leg];in.compare[leg]=compare[n][leg];}
  assert(motor_pwm_execution_step_prepared(&s,&in,&out)==MOTOR_PWM_EXECUTION_WARMUP);
  in.period=in.command_period=2;in.cycle+=24000;in.bus_begin+=24000;in.bus_end+=24000;
  assert(motor_pwm_execution_step_prepared(&s,&in,&out)==MOTOR_PWM_EXECUTION_READY);
  float residual=out.alpha-.2421f*current[n][0];assert(fabsf(residual)<.02f);
  printf("冻结帧%u：模型α=%.7fV，V-Ri=%.7fV（非实测EMF）\n",n,out.alpha,residual);
 }
}
int main(void){
 float previous=evaluate(-.6f,.2f).alpha;
 for(int n=-5999;n<=6000;n++){
  float current=n*.0001f;motor_pwm_voltage_output_t out=evaluate(current,.2f),opposite=evaluate(-current,.2f);
  assert(fabsf(out.alpha+opposite.alpha)<2e-6f);assert(fabsf(out.alpha-previous)<.00013f);
  assert(fabsf(out.alpha)<=.160001f);assert(out.alpha<=previous+1e-6f);previous=out.alpha;
 }
 assert(fabsf(evaluate(0,.2f).alpha)<1e-7f);
 assert(fabsf(evaluate(.4f,.2f).alpha-evaluate(.4f,0).alpha)<1e-6f);
 assert(fabsf(evaluate(.020001f,.2f).alpha-evaluate(.019999f,.2f).alpha)<.00001f);
 assert(fabsf(evaluate(.200001f,.2f).alpha-evaluate(.199999f,.2f).alpha)<.00001f);
 for(unsigned n=0;n<5;n++){
  motor_pwm_execution_t s;assert(motor_pwm_execution_init(&s,&config));
  float bad[]={0,-1,.02f,INFINITY,NAN};assert(!motor_pwm_execution_set_soft_current(&s,bad[n]));assert(s.soft_current_a==0);
 }
 motor_pwm_execution_t s;motor_pwm_voltage_output_t out;
 assert(!motor_pwm_execution_set_soft_current(NULL,.2f));
 assert(motor_pwm_execution_init(&s,&config));assert(motor_pwm_execution_set_soft_current(&s,.2f));
 motor_pwm_execution_input_t in=record();s.soft_current_a=.3f;
 assert(motor_pwm_execution_step_prepared(&s,&in,&out)==MOTOR_PWM_EXECUTION_REJECTED);
 assert(motor_pwm_execution_step(&s,&in,&out)==MOTOR_PWM_EXECUTION_REJECTED);
 assert(motor_pwm_execution_init(&s,&config));assert(motor_pwm_execution_set_soft_current(&s,.2f));
 s.prepared_soft_current_a=.3f;assert(motor_pwm_execution_step_prepared(&s,&in,&out)==MOTOR_PWM_EXECUTION_REJECTED);
 frozen();
 puts("连续/奇对称/限幅/三相和/预热锁及配置拒绝通过");return 0;
}
'''
        folder=ROOT/'build/host-tests';folder.mkdir(parents=True,exist_ok=True)
        with tempfile.TemporaryDirectory(dir=folder) as directory:
            path=pathlib.Path(directory);source=path/'test.c';source.write_text(code,encoding='utf-8')
            for flags in (['-O0'],['-O2'],['-O3','-flto']):
                exe=path/'test.exe'
                command=['gcc','-std=gnu11',*flags,'-Wall','-Wextra','-Werror','-I',str(ROOT/'Core/Inc'),str(source),str(ROOT/'Core/Src/motor_pwm_execution.c'),'-lm','-o',str(exe)]
                built=subprocess.run(command,capture_output=True,text=True,encoding='utf-8');self.assertEqual(built.returncode,0,built.stderr)
                ran=subprocess.run([str(exe)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(ran.returncode,0,ran.stdout+ran.stderr);print(' '.join(flags),ran.stdout.strip())
    def test_hold_curve_and_recorded_steady_frames(self):
        import struct
        code=r"""
#include "motor_pwm_execution.h"
#include <assert.h>
#include <stdio.h>
int main(void){
 const motor_pwm_execution_config_t config={6000,4,2790,3210,5820,180,60,200,24000,4,14,.02f};
 motor_pwm_execution_input_t in;
 unsigned u,v,w;
 float iu,iv,iw,bus;
 while(scanf("%f %f %f %f %u %u %u",&iu,&iv,&iw,&bus,&u,&v,&w)==7){
  in=(motor_pwm_execution_input_t){
   .period=1,.cycle=24000,.command_period=1,.bus_begin=23900,.bus_end=23950,.counter=3300,
   .current={iu,iv,iw},.compare={u,v,w},.bus_v=bus,.source=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL,
   .valid=true,.bus_valid=true,.submission_confirmed=true,.update_observed=true,.bridge_enabled=true,.bridge_continuous=true};
  motor_pwm_execution_t s;
  motor_pwm_voltage_output_t out;
  assert(motor_pwm_execution_init(&s,&config));
  assert(motor_pwm_execution_set_soft_current(&s,.2f));
  assert(motor_pwm_execution_step_prepared(&s,&in,&out)==MOTOR_PWM_EXECUTION_WARMUP);
  in.period=in.command_period=2;in.cycle+=24000;in.bus_begin+=24000;in.bus_end+=24000;
  assert(motor_pwm_execution_step_prepared(&s,&in,&out)==MOTOR_PWM_EXECUTION_READY);
  printf("%a %a %a\n",out.phase[0],out.phase[1],out.phase[2]);
 }
 return 0;
}
"""
        probes=[(.149,-.063,-.086),(.16,-.06,-.10),(.24,-.10,-.14),
                (.32,-.08,-.24),(-.089,-.270,.359),(.12,.12,-.24),(.12,-.24,.12)]
        rows=[(*current,12,1500,1500,1500) for current in probes]
        for revision in ('cal-live-board-v1','r101-live-board-v1','r101-live-board-v2'):
            raw=(ROOT/f'evidence/mesc-bridge-hold-{revision}-hold_samples.bin').read_bytes()
            self.assertEqual(len(raw),750*24)
            rows.extend((iu/1000,iv/1000,iw/1000,bus,u,v,w)
                        for _,_,bus,iu,iv,iw,u,v,w in struct.iter_unpack('<IIfhhhHHH',raw))
        inputs=''.join(' '.join(map(str,row))+'\n' for row in rows)
        output=[]
        folder=ROOT/'build/host-tests';folder.mkdir(parents=True,exist_ok=True)
        with tempfile.TemporaryDirectory(dir=folder) as directory:
            path=pathlib.Path(directory);source=path/'test.c';source.write_text(code,encoding='utf-8')
            for version in (0,1):
                exe=path/f'test-{version}.exe'
                subprocess.run(['gcc','-std=gnu11','-O3','-Wall','-Wextra','-Werror',
                                f'-DMESC_HOLD_DEADTIME_CURVE={version}','-I',str(ROOT/'Core/Inc'),
                                str(source),str(ROOT/'Core/Src/motor_pwm_execution.c'),'-lm','-o',str(exe)],check=True)
                lines=subprocess.run([str(exe)],input=inputs,capture_output=True,text=True,check=True).stdout.splitlines()
                self.assertEqual(len(lines),len(rows))
                output.append(lines)
        for index,current in enumerate(probes):
            peak=max(map(abs,current))
            scale=.40 if peak<=.16 else min(1,.40+(peak-.16)*3.75)
            original=map(float.fromhex,output[0][index].split())
            candidate=map(float.fromhex,output[1][index].split())
            for before,after in zip(original,candidate):
                self.assertAlmostEqual(after,before*scale,places=6)
        self.assertEqual(output[0][len(probes):],output[1][len(probes):])
if __name__=='__main__':unittest.main()
