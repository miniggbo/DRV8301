import pathlib,subprocess,tempfile,unittest,sys,json
ROOT=pathlib.Path(__file__).resolve().parents[1]
class WorkspaceReportTest(unittest.TestCase):
    def test_each_stage_reports_linkage_without_guessing_board_state(self):
        with tempfile.TemporaryDirectory() as directory:
            for build,linked in [('BaselineDry',False),('MescBenchDry',True),('MescAdcDry',True),('MescControlBenchDry',True),('MescControlAdcDry',True),('MescControlPwmDry',True),('MescBridgePwmDry',True),('MescBridgeProbeDry',True),('MescBridgeProbe',True),('MescBridgeRotateDry',True),('MescBridgeRotate',True),('MescBridgeHoldDry',True),('MescBridgeHold',True)]:
                output=pathlib.Path(directory)/(build+'.json')
                r=subprocess.run([sys.executable,'-X','utf8',str(ROOT/'tools/verify_workspace.py'),'--build',build,'--output',str(output)],capture_output=True,text=True,encoding='utf-8')
                self.assertEqual(r.returncode,0,r.stderr);data=json.loads(output.read_text(encoding='utf-8'))
                self.assertEqual(data['mesc_linked_into_firmware'],linked);self.assertFalse(data['output_enabled']);self.assertEqual(data['board_state'],'NOT_QUERIED')
                self.assertNotIn('new_project_flashed',data)
if __name__=='__main__':unittest.main()
