import ast,pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class MescBridgeProbeCliTest(unittest.TestCase):
    def test_only_dedicated_commands_allow_probe(self):
        tree=ast.parse((ROOT/'tests/foc_run_app_test.py').read_text(encoding='utf-8'))
        values={t.id:n.value.value for n in ast.walk(tree) if isinstance(n,ast.Assign) and isinstance(n.value,ast.Constant) and isinstance(n.value.value,str) for t in n.targets if isinstance(t,ast.Name)}
        prefix=values['source'].split('int main(void){')[0]
        stubs=r'''static unsigned probe_arms,probe_starts;
bool foc_run_bridge_arm(void){assert(mask);probe_arms++;return true;}
bool foc_run_bridge_start(bool powered,uint32_t token){if(token!=generation)return false;
#if FOC_INDUCTANCE_DRY
if(powered)return false;
#endif
probe_starts++;powered_starts+=powered;return true;}
'''
        code=prefix.replace('#include "foc_run_app.c"',stubs+'#include "foc_run_app.c"')+r'''
int main(void){
 const char *blocked[]={"RUN1 ARM","RUN1 CURRENT","RUN1 DRY","RUN1 ROT6ARM","RUN1 ROT6","RUN1 INDDRY","RUN1 S30","TEST2"};
 for(unsigned i=0;i<sizeof(blocked)/sizeof(*blocked);i++)dispatch(blocked[i],generation);
 #if MESC_BRIDGE_ROTATE
 dispatch("RUN1 BRIDGEARM",generation);dispatch("RUN1 BRIDGESTART",generation);
#else
 dispatch("RUN1 ROTATEARM",generation);dispatch("RUN1 ROTATESTART",generation);
#endif
 assert(!starts && !arms && !powered_starts && !faster_starts && !probe_starts && !probe_arms);
 dispatch(MESC_PROBE_ARM_COMMAND,generation-1);assert(!probe_arms);
 dispatch(MESC_PROBE_ARM_COMMAND,generation);assert(probe_arms==1);
 dispatch(MESC_PROBE_DRY_COMMAND,generation-1);assert(!probe_starts);
 dispatch(MESC_PROBE_DRY_COMMAND,generation);assert(probe_starts==1 && !powered_starts);
 active=true;dispatch(MESC_PROBE_START_COMMAND,generation);assert(probe_starts==1);active=false;
 dispatch(MESC_PROBE_START_COMMAND,generation);
 assert(probe_starts==(FOC_INDUCTANCE_DRY?1U:2U) && powered_starts==(FOC_INDUCTANCE_DRY?0U:1U));
 line(MESC_PROBE_START_COMMAND);line("STOP");assert(!command_ready && stops==1);
 dispatch("RUN1 CLEAR",generation);assert(clears==1);
 return 0;
}'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);(folder/'usart.h').write_text(values['fake'],encoding='utf-8');path=folder/'test.c';path.write_text(code,encoding='utf-8');exe=path.with_suffix('.exe')
            for dry,rotate in ((dry,rotate) for dry in (0,1) for rotate in (0,1)):
                exe=folder/f'test-{dry}.exe'
                r=subprocess.run(['gcc','-std=c11','-O2','-DMESC_BRIDGE_PROBE=1',f'-DMESC_BRIDGE_ROTATE={rotate}','-DMESC_CONTROL_ADC_DRY=1','-DMESC_CONTROL_PWM_DRY=1','-DMESC_ADC_DRY=1',f'-DFOC_INDUCTANCE_DRY={dry}','-DFOC_RUNTIME_ONLY=1','-Wall','-Wextra','-Werror','-I',str(folder),'-I',str(ROOT/'Core/Inc'),'-I',str(ROOT/'Core/Src'),str(path),'-o',str(exe)],capture_output=True,text=True)
                self.assertEqual(r.returncode,0,r.stderr);r=subprocess.run([str(exe)],capture_output=True,text=True);self.assertEqual(r.returncode,0,r.stderr)
if __name__=='__main__':unittest.main()
