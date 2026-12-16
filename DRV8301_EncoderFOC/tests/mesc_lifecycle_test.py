"""执行原版MESC观测核心及本板无输出生命周期。"""
import pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
VENDOR=ROOT/'third_party/MESC_Firmware/MESC_Common'
class MescLifecycleTest(unittest.TestCase):
    def test_observer_and_startup(self):
        self.assertTrue((ROOT/'Core/Src/mesc_observer.c').exists(),'缺少观测生命周期')
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);generated=folder/'math.c'
            result=subprocess.run(['python',str(ROOT/'tools/mesc_extract_math.py'),'--source',str(VENDOR/'Src/MESCfoc.c'),'--output',str(generated)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(result.returncode,0,result.stderr)
            for opt in ('-O0','-O2','-O3','-O3-lto'):
                exe=folder/'test.exe'
                command=['gcc','-std=gnu11',opt,'-DMESC_ADC_DRY=1','-Wall','-Wextra','-DUSE_CLAMPED_OBSERVER_CENTERING','-I',str(ROOT/'tests/mesc_host'),'-I',str(ROOT/'Core/Inc'),'-I',str(VENDOR/'Inc'),str(ROOT/'tests/mesc_lifecycle_test.c'),str(ROOT/'Core/Src/mesc_input.c'),str(ROOT/'Core/Src/mesc_observer.c'),str(ROOT/'Core/Src/motor_current_frame.c'),str(VENDOR/'Src/MESCfluxobs.c'),str(generated),'-lm','-o',str(exe)]
                if (ROOT/'Core/Src/mesc_startup.c').exists():command[2:2]=[str(ROOT/'Core/Src/mesc_startup.c'),str(ROOT/'Core/Src/motor_foc_frame_transfer.c')]
                if opt=='-O3-lto':command[command.index(opt)]='-O3';command.insert(1,'-flto')
                result=subprocess.run(command,capture_output=True,text=True,encoding='utf-8');self.assertEqual(result.returncode,0,result.stderr)
                result=subprocess.run([str(exe)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(result.returncode,0,result.stdout+result.stderr);print(opt,result.stdout.strip())
if __name__=='__main__':unittest.main()
