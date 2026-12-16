"""核对真实MESC结构的输入边界，合成输入不授予硬件资格。"""
import pathlib,subprocess,tempfile,unittest
from mesc_upstream_test import function
ROOT=pathlib.Path(__file__).resolve().parents[1]
MESC=ROOT/'third_party/MESC_Firmware/MESC_Common'
class MescInputTest(unittest.TestCase):
    def test_pairing_protection_and_upstream_execution(self):
        self.assertTrue((ROOT/'Core/Src/mesc_input.c').exists(),'缺少MESC输入适配层')
        original=(MESC/'Src/MESCfoc.c').read_text(encoding='utf-8')
        atan=original[:original.index('#include')]+'\n#include <math.h>\n'+original[original.index('// fast_atan2 based'):original.index('float min(float')]+ '\n'.join(function(original,n) for n in ('min','max','fast_atan2'))
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);(folder/'atan.c').write_text(atan,encoding='utf-8')
            for opt in ('-O0','-O2'):
                exe=folder/'test.exe'
                command=['gcc','-std=gnu11',opt,'-Wall','-Wextra','-DUSE_CLAMPED_OBSERVER_CENTERING','-I',str(ROOT/'tests/mesc_host'),'-I',str(ROOT/'Core/Inc'),'-I',str(MESC/'Inc'),str(ROOT/'tests/mesc_input_test.c'),str(ROOT/'Core/Src/mesc_input.c'),str(ROOT/'Core/Src/motor_current_frame.c'),str(ROOT/'Core/Src/motor_pwm_execution.c'),str(MESC/'Src/MESCfluxobs.c'),str(folder/'atan.c'),'-lm','-o',str(exe)]
                result=subprocess.run(command,capture_output=True,text=True,encoding='utf-8');self.assertEqual(result.returncode,0,result.stderr)
                result=subprocess.run([str(exe)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(result.returncode,0,result.stdout+result.stderr);print(opt,result.stdout.strip())
if __name__=='__main__':unittest.main()
