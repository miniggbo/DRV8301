import ast,pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class InductanceAppTest(unittest.TestCase):
    def test_parser_rejects_every_powered_command(self):
        tree=ast.parse((ROOT/'tests/foc_run_app_test.py').read_text(encoding='utf-8'))
        values={t.id:n.value.value for n in ast.walk(tree) if isinstance(n,ast.Assign) and isinstance(n.value,ast.Constant) and isinstance(n.value.value,str) for t in n.targets if isinstance(t,ast.Name)}
        code=values['source'].split('int main(void){')[0]+r'''
int main(void){
 const char *blocked[]={"RUN1 ARM","RUN1 CURRENT","RUN1 DRY","RUN1 ROT6ARM","RUN1 ROT6","RUN1 RARM","RUN1 RPROBE","RUN1 S30","TEST2"};
 for(unsigned i=0;i<sizeof(blocked)/sizeof(*blocked);i++)dispatch(blocked[i],generation);
 assert(!starts && !arms && !powered_starts && !faster_starts);
 dispatch("RUN1 INDDRY",generation-1);assert(!starts);
 dispatch("RUN1 INDDRY",generation);assert(starts==1 && !powered_starts);
 active=true;dispatch("RUN1 INDDRY",generation);assert(starts==1);active=false;
 line("RUN1 INDDRY");line("STOP");assert(!command_ready && stops==1);
 dispatch("RUN1 CLEAR",generation);assert(clears==1);
 return 0;
}'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);(folder/'usart.h').write_text(values['fake'],encoding='utf-8');path=folder/'test.c';path.write_text(code,encoding='utf-8');exe=path.with_suffix('.exe')
            for pwm in (0,1):
                exe=folder/f'test-{pwm}.exe'
                r=subprocess.run(['gcc','-std=c11','-O2',f'-DMESC_CONTROL_PWM_DRY={pwm}','-DFOC_INDUCTANCE_DRY=1','-DFOC_RUNTIME_ONLY=1','-Wall','-Wextra','-Werror','-I',str(folder),'-I',str(ROOT/'Core/Inc'),'-I',str(ROOT/'Core/Src'),str(path),'-o',str(exe)],capture_output=True,text=True)
                self.assertEqual(r.returncode,0,r.stderr);r=subprocess.run([str(exe)],capture_output=True,text=True);self.assertEqual(r.returncode,0,r.stderr)
if __name__=='__main__':unittest.main()
