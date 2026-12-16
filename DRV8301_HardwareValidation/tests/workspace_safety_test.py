import pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class WorkspaceSafetyTest(unittest.TestCase):
    def test_powered_presets_reject_dry_or_unprotected_mix(self):
        for stage in ('MESC_BRIDGE_PROBE','MESC_BRIDGE_ROTATE','MESC_BRIDGE_HOLD'):
            for option in ('-DFOC_INDUCTANCE_DRY=ON','-DFOC_RUNTIME_ONLY=OFF','-DFOC_PHASE_CHAIN=ON'):
                with self.subTest(stage=stage,option=option),tempfile.TemporaryDirectory() as directory:
                    result=subprocess.run(['cmake','-S',str(ROOT),'-B',directory,'-DVALIDATION_STAGE='+stage,option],capture_output=True,text=True,encoding='utf-8')
                    self.assertNotEqual(result.returncode,0)
                    self.assertRegex(result.stderr,'禁止混入关桥配置|硬件验证基线禁止|独立硬件基线禁止')
    def test_unsafe_baseline_overrides_are_rejected(self):
        for stage,option in ((stage,option) for stage in ('BASELINE_DRY','MESC_BENCH_DRY','MESC_ADC_DRY','MESC_CONTROL_BENCH_DRY','MESC_CONTROL_ADC_DRY','MESC_CONTROL_PWM_DRY','MESC_BRIDGE_PWM_DRY','MESC_BRIDGE_PROBE_DRY','MESC_BRIDGE_ROTATE_DRY','MESC_BRIDGE_HOLD_DRY') for option in ('-DFOC_INDUCTANCE_DRY=OFF','-DFOC_RUNTIME_ONLY=OFF','-DFOC_PHASE_CHAIN=ON','-DVALIDATION_STAGE=POWERED')):
            with self.subTest(stage=stage,option=option),tempfile.TemporaryDirectory() as directory:
                result=subprocess.run(['cmake','-S',str(ROOT),'-B',directory,'-DVALIDATION_STAGE='+stage,option],capture_output=True,text=True,encoding='utf-8')
                self.assertNotEqual(result.returncode,0);self.assertRegex(result.stderr,'硬件验证基线禁止|独立硬件基线禁止|尚未开放成熟主干通电')
if __name__=='__main__':unittest.main()
