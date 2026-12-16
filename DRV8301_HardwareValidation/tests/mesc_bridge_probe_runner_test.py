"""试验编排仅用假串口，验证单次消费和异常后关桥读回，不访问硬件。"""
import contextlib,hashlib,importlib.util,io,json,pathlib,tempfile,unittest
from unittest import mock
ROOT=pathlib.Path(__file__).resolve().parents[1]
import sys
sys.path.insert(0,str(ROOT/'tools'))
import mesc_bridge_probe_run as runner
class ProbeRunnerTest(unittest.TestCase):
    def test_old_model_cannot_reach_hardware(self):
        for model in ({'model_dt':'0'},{'model_dt':'60'},{'model_dt':'60','model_soft_ma':'201'}):
            with self.subTest(model=model),tempfile.TemporaryDirectory() as directory:
                root=pathlib.Path(directory);evidence=root/'evidence';evidence.mkdir()
                for build,content in [('MescBridgeProbe',b'live'),('MescBridgeProbeDry',b'dry')]:
                    elf=root/'build'/build/'DRV8301_HardwareValidation.elf';elf.parent.mkdir(parents=True);elf.write_bytes(content)
                for name,data in [('live-audit',dict(stage='MESC_BRIDGE_PROBE',power_capable=True,automatic_start=False,elf_sha256=hashlib.sha256(b'live').hexdigest())),('dry-audit',dict(elf_sha256=hashlib.sha256(b'dry').hexdigest())),('dry-board',dict(passed=True,motor_started=False,elf_sha256=hashlib.sha256(b'dry').hexdigest(),math=model))]:
                    suffix='-result' if name=='dry-board' else ''
                    (evidence/f'mesc-bridge-probe-{name}-v6{suffix}.json').write_text(json.dumps(data),encoding='utf-8')
                with mock.patch.object(runner,'ROOT',root),mock.patch.object(runner.serial,'Serial') as opened,mock.patch.object(sys,'argv',['runner','--revision','v6','--observed-start']):
                    with self.assertRaises(ValueError):runner.main()
                    opened.assert_not_called()
                self.assertFalse((evidence/'mesc-bridge-probe-live-board-v6-attempt.json').exists())
    def test_attempt_and_shutdown_survive_failures(self):
        for rotation,hold,r101,current600,problem in ((rotation,hold,r101,current600,problem) for rotation,hold,r101,current600 in ((False,False,False,False),(True,False,False,False),(True,False,True,False),(True,False,True,True),(False,True,False,False),(False,True,True,False)) for problem in (('normal','interrupt','stop','readback','log')+(('tail',) if rotation else ()))):
            with self.subTest(problem=problem),tempfile.TemporaryDirectory() as directory:
                root=pathlib.Path(directory);evidence=root/'evidence';evidence.mkdir()
                stem='mesc-bridge-hold' if hold else ('mesc-bridge-rotate' if rotation else 'mesc-bridge-probe');firmware_name='MESC_BRIDGE_HOLD' if hold else ('MESC_BRIDGE_ROTATE' if rotation else 'MESC_BRIDGE_PROBE');build='MescBridgeHold' if hold else ('MescBridgeRotate' if rotation else 'MescBridgeProbe')
                if r101:stem+='-r101';firmware_name+='_R101';build+='R101'
                if current600:stem+='-600';firmware_name+='_600';build+='600'
                live=root/'build'/build/'DRV8301_HardwareValidation.elf';live.parent.mkdir(parents=True);live.write_bytes(b'live')
                dry=root/'build'/(build+'Dry')/'DRV8301_HardwareValidation.elf';dry.parent.mkdir(parents=True);dry.write_bytes(b'dry')
                live_sha=hashlib.sha256(b'live').hexdigest();dry_sha=hashlib.sha256(b'dry').hexdigest()
                for name,data in [(stem+'-live-audit-v2',dict(stage=firmware_name,power_capable=True,automatic_start=False,elf_sha256=live_sha)),(stem+'-dry-audit-v2',dict(elf_sha256=dry_sha)),(stem+'-dry-board-v2-result',dict(passed=True,motor_started=False,elf_sha256=dry_sha,timing={'detail':'1','site':'0'},math={'model_dt':'60','model_soft_ma':'200'}))]:
                    (evidence/(name+'.json')).write_text(json.dumps(data),encoding='utf-8')
                class Port:
                    def __enter__(self):return self
                    def __exit__(self,*args):pass
                    def reset_input_buffer(self):pass
                    def flush(self):pass
                    def close(self):pass
                    def write(self,data):
                        if problem=='stop' and data==b'STOP\r\n':raise OSError('STOP失败')
                def receive(port,data,marker,**kwargs):
                    if marker==b'RUN PROFILE':
                        details='ID_MA=400 LIMIT_MV=400 MAX_MS=5000 TARGET_MHZ=5000 ACCEL_MHZ_S=2000 ALIGN_MS=300 TAKEOVER=0 TIMING_DETAIL=1' if rotation else ('ID_MA=400 LIMIT_MV=400 MAX_MS=2000 FIXED_ANGLE=1 TAKEOVER=0' if hold else 'ID_MA=400 LIMIT_MV=400 MAX_MS=200')
                        if current600:details=details.replace('ID_MA=400','ID_MA=600',1)
                        data.extend((firmware_name+' no_autostart=1 dry_lock=0 locked=1\r\n'+firmware_name+' NO_AUTOSTART ARMED_ONLY '+details+'\r\n').encode())
                    else:
                        if problem=='tail':
                            data.extend((f'{firmware_name}_RUN powered=1 reason=8 frames=19622 plans=19558 updates=19557 math_max=5612 body_max=11266\r\n{firmware_name}_ADC records=19558 math=19557 fault=1 takeover=0 model_dt=60 model_soft_ma=200 open=13557 command_mhz=1356\r\n{firmware_name}_TIMING detail=1 site=2 actual=5820 expected=5820 period=19621\r\n').encode());return
                        plans=100000 if rotation else (40000 if hold else 4000)
                        data.extend((f'{firmware_name}_RUN powered=1 reason=0 frames={plans+64} plans={plans} updates={plans-1} math_max=5000 body_max=9000\r\n{firmware_name}_ADC records={plans} math={plans-1} fault=0 takeover=0 model_dt=60 model_soft_ma=200'+(' open=93999 command_mhz=5000' if rotation else '')+'\r\n'+(f'{firmware_name}_TIMING detail=1 site=0 actual=0 expected=0 period=0\r\n' if rotation else '')).encode())
                start_command='RUN1 '+('R6TSTART' if current600 else 'RRTSTART' if rotation and r101 else 'RHDSTART' if r101 else 'ROTATESTART' if rotation else 'HOLDSTART' if hold else 'BRIDGESTART')
                commands=[]
                def command(port,data,text):
                    commands.append(text)
                    if rotation:self.assertNotIn(text,('RUN1 BRIDGEARM','RUN1 BRIDGESTART'))
                    if hold:self.assertNotIn(text,('RUN1 BRIDGEARM','RUN1 BRIDGESTART','RUN1 ROTATEARM','RUN1 ROTATESTART'))
                    if text==start_command:
                        self.assertTrue((evidence/(stem+'-live-board-v2-attempt.json')).exists(),'START前须独占持久消费单次资格')
                        if problem=='interrupt':raise KeyboardInterrupt()
                def copy(args,**kwargs):pathlib.Path(args[-1]).write_bytes(b'code')
                def hardware(name,args):
                    if name=='upload':pathlib.Path(args[-1]).write_bytes(b'code')
                    return ''
                def snapshot(connect,label):
                    if problem=='readback' and label=='after':raise OSError('SWD失败')
                    return True,{}
                original_write=pathlib.Path.write_text
                def write(path,*args,**kwargs):
                    if problem=='log' and path.name.endswith('-boot.txt'):raise OSError('日志失败')
                    return original_write(path,*args,**kwargs)
                with mock.patch.object(runner,'ROOT',root),mock.patch.object(runner.serial,'Serial',return_value=Port()) as opened,mock.patch.object(runner,'receive',side_effect=receive),mock.patch.object(runner,'command',side_effect=command),mock.patch.object(runner,'locked_snapshot',side_effect=snapshot) as checked,mock.patch.object(runner.hardware,'run',side_effect=hardware),mock.patch.object(runner.subprocess,'run',side_effect=copy),mock.patch.object(runner.time,'sleep'),mock.patch.object(pathlib.Path,'write_text',write),mock.patch.object(sys,'argv',['runner','--revision','v2','--observed-start']+(['--rotation-600ma'] if current600 else ['--rotation-r101'] if rotation and r101 else ['--rotation'] if rotation else ['--hold-r101'] if r101 else ['--hold'] if hold else [])),contextlib.redirect_stdout(io.StringIO()):
                    if problem=='normal':
                        runner.main()
                        if r101:self.assertEqual(commands,['RUN1 CLEAR',start_command.replace('START','ARM'),start_command])
                    else:
                        with self.assertRaises(SystemExit):runner.main()
                    self.assertEqual(checked.call_count,2,'异常后也必须尝试独立读回')
                    self.assertTrue((evidence/(stem+'-live-board-v2-attempt.json')).exists())
                    result=json.loads((evidence/(stem+'-live-board-v2-result.json')).read_text(encoding='utf-8'))
                    self.assertEqual(result['passed'],problem=='normal')
                    if problem=='tail':self.assertEqual(result['timing'],{'detail':'1','site':'2','actual':'5820','expected':'5820','period':'19621'})
                    (evidence/(stem+'-live-board-v2-result.json')).unlink()
                    with self.assertRaises((FileExistsError,ValueError)):runner.main()
                    self.assertEqual(opened.call_count,1,'同一版本禁止自动重复访问串口')
if __name__=='__main__':unittest.main()
