"""同帧MESC、受限PI及PWM计划的无输出整链。"""
import pathlib,subprocess,tempfile,unittest,sys
ROOT=pathlib.Path(__file__).resolve().parents[1]
VENDOR=ROOT/'third_party/MESC_Firmware/MESC_Common'
class MescControlTest(unittest.TestCase):
    def test_full_control_chain(self):
        self.assertTrue((ROOT/'Core/Src/mesc_control.c').exists(),'缺少MESC电流环与PWM计划整链')
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);generated=folder/'math.c'
            r=subprocess.run([sys.executable,str(ROOT/'tools/mesc_extract_math.py'),'--source',str(VENDOR/'Src/MESCfoc.c'),'--output',str(generated)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
            sources=['mesc_input','mesc_observer','mesc_startup','mesc_control','motor_current_frame','motor_foc_frame_transfer','motor_foc_observation','motor_current_pi','motor_pwm_plan','motor_pwm_execution','foc_math']
            for opt in ('-O0','-O2','-O3-lto'):
                flags=['-O3','-flto'] if opt=='-O3-lto' else [opt]
                cmd=['gcc','-std=gnu11',*flags,'-DMESC_ADC_DRY=1','-DUSE_CLAMPED_OBSERVER_CENTERING','-I',str(ROOT/'tests/mesc_host'),'-I',str(ROOT/'Core/Inc'),'-I',str(VENDOR/'Inc'),str(ROOT/'tests/mesc_control_test.c'),*[str(ROOT/'Core/Src'/f'{s}.c') for s in sources],str(VENDOR/'Src/MESCfluxobs.c'),str(generated),'-lm','-o',str(folder/'test.exe')]
                r=subprocess.run(cmd,capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
                r=subprocess.run([str(folder/'test.exe')],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stdout+r.stderr);print(opt,r.stdout.strip())
if __name__=='__main__':unittest.main()
