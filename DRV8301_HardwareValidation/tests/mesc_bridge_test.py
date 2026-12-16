"""真实来源的逻辑桥边界测试，不访问实际硬件。"""
import pathlib,subprocess,tempfile,unittest,sys
ROOT=pathlib.Path(__file__).resolve().parents[1]
VENDOR=ROOT/'third_party/MESC_Firmware/MESC_Common'
class MescBridgeTest(unittest.TestCase):
    def test_bridge_start_requires_neutral_ack_and_one_warmup(self):
        self.assertTrue((ROOT/'Core/Src/mesc_bridge.c').exists(),'缺少实桥启动边界')
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);generated=folder/'math.c'
            r=subprocess.run([sys.executable,'-X','utf8',str(ROOT/'tools/mesc_extract_math.py'),'--source',str(VENDOR/'Src/MESCfoc.c'),'--output',str(generated)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
            sources=['mesc_bridge','mesc_reference','mesc_control','mesc_input','mesc_observer','mesc_startup','motor_current_frame','motor_foc_frame_transfer','motor_foc_observation','motor_current_pi','motor_pwm_plan','motor_pwm_execution','foc_math']
            for opt,resistance,reference in (('-O0',.2421,.4),('-O2',.2421,.4),('-O3-lto',.2421,.4),('-O3-lto',.0505,.4),('-O3-lto',.0505,.6)):
                flags=['-O3','-flto'] if opt=='-O3-lto' else [opt];exe=folder/f'test{opt}-{resistance}-{reference}.exe'
                command=['gcc','-std=gnu11',*flags,'-DMESC_ADC_DRY=1',f'-DMESC_HOLD_R101={int(resistance==.0505)}',f'-DMESC_BRIDGE_ROTATE={int(reference==.6)}',f'-DMESC_ROTATE_600MA={int(reference==.6)}',f'-DEXPECTED_REFERENCE={reference}f',f'-DEXPECTED_RESISTANCE={resistance}f','-DUSE_CLAMPED_OBSERVER_CENTERING','-I',str(ROOT/'tests/mesc_host'),'-I',str(ROOT/'Core/Inc'),'-I',str(VENDOR/'Inc'),str(ROOT/'tests/mesc_bridge_test.c'),*[str(ROOT/'Core/Src'/f'{s}.c') for s in sources],str(VENDOR/'Src/MESCfluxobs.c'),str(generated),'-lm','-o',str(exe)]
                r=subprocess.run(command,capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stderr)
                r=subprocess.run([str(exe)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(r.returncode,0,r.stdout+r.stderr)
if __name__=='__main__':unittest.main()
