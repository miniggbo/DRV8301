"""默认只核对候选；--rotation选择5秒旋转候选，--observed-start仅用于已获单次现场授权的试验。"""
import argparse,datetime,hashlib,json,os,pathlib,re,subprocess,time
import serial
import mesc_control_board_check as hardware
from mesc_bridge_probe_board_check import receive
ROOT=pathlib.Path(__file__).resolve().parents[1]
def locked_snapshot(connect,label):
    registers={}
    for name,address,size in [('tim1',0x40010000,72),('tim8',0x40010400,72),('gpioe',0x58021010,8)]:registers[name]=hardware.words(hardware.run(label+'-'+name,connect+['-r32',hex(address),str(size)]),address,size//4)
    locked=all(registers[t][0]&1==0 and registers[t][8]==0 and registers[t][17]&0x8000==0 for t in ('tim1','tim8')) and all(x&0x88==0 for x in registers['gpioe'])
    return locked,registers
def command(port,data,text):
    response=bytearray();port.write(text.encode()+b'\r\n');port.flush();deadline=time.monotonic()+2
    while time.monotonic()<deadline:
        block=port.read(4096);response.extend(block);data.extend(block)
        if b'RUN REJECTED' in response:raise RuntimeError('候选拒绝命令：'+text)
        if b'RUN ACCEPTED' in response:return
    raise TimeoutError('命令未确认：'+text)
def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--port',default='COM23');parser.add_argument('--revision',required=True);parser.add_argument('--observed-start',action='store_true');parser.add_argument('--wait-for-go',action='store_true');parser.add_argument('--rotation',action='store_true');args=parser.parse_args()
    if not re.fullmatch(r'COM[1-9][0-9]*',args.port) or not re.fullmatch(r'v[0-9]+',args.revision):raise ValueError('参数无效')
    stem='mesc-bridge-rotate' if args.rotation else 'mesc-bridge-probe';name='MESC_BRIDGE_ROTATE' if args.rotation else 'MESC_BRIDGE_PROBE'
    build='MescBridgeRotate' if args.rotation else 'MescBridgeProbe';maximum_ms=5000 if args.rotation else 200;plans=maximum_ms*20
    details='ID_MA=400 LIMIT_MV=400 MAX_MS='+str(maximum_ms)+(' TARGET_MHZ=5000 ACCEL_MHZ_S=2000 ALIGN_MS=300 TAKEOVER=0 TIMING_DETAIL=1' if args.rotation else '')
    elf=ROOT/'build'/build/'DRV8301_HardwareValidation.elf';audit=json.loads((ROOT/'evidence'/f'{stem}-live-audit-{args.revision}.json').read_text(encoding='utf-8'))
    preflight=json.loads((ROOT/'evidence'/f'{stem}-dry-board-{args.revision}-result.json').read_text(encoding='utf-8'))
    dry_audit=json.loads((ROOT/'evidence'/f'{stem}-dry-audit-{args.revision}.json').read_text(encoding='utf-8'))
    if audit.get('stage')!=name or audit.get('power_capable') is not True or audit.get('automatic_start') is not False or hashlib.sha256(elf.read_bytes()).hexdigest()!=audit['elf_sha256'] or not preflight.get('passed') or preflight.get('motor_started') is not False or (preflight.get('math',{}).get('model_dt')!='60' or preflight.get('math',{}).get('model_soft_ma')!='200') or preflight.get('elf_sha256')!=dry_audit.get('elf_sha256') or hashlib.sha256((ROOT/'build'/(build+'Dry')/'DRV8301_HardwareValidation.elf').read_bytes()).hexdigest()!=dry_audit.get('elf_sha256'):raise ValueError('候选或关桥预检不符')
    if args.rotation and (preflight.get('timing',{}).get('detail')!='1' or preflight.get('timing',{}).get('site')!='0'):raise ValueError('缺少空白的首次尾部故障冻结预检')
    if not args.observed_start:
        print(json.dumps(dict(prepared=True,hardware_accessed=False,elf_sha256=audit['elf_sha256'],id_ma=400,limit_mv=400,maximum_ms=maximum_ms,angle='COMMAND_ROTATION' if args.rotation else 'FIXED',model='CCR_SOFT_DEADTIME',model_deadtime_ticks=60,model_soft_current_ma=200,takeover=False),ensure_ascii=False));return
    prefix=stem+'-live-board-'+args.revision;hardware.PREFIX=prefix;target=ROOT/'evidence'/f'{prefix}-result.json'
    if target.exists():raise ValueError('本次版本已执行，不允许自动重复')
    attempt=ROOT/'evidence'/f'{prefix}-attempt.json'
    with attempt.open('x',encoding='utf-8') as reserved:
        json.dump(dict(consumed=True,elf_sha256=audit['elf_sha256'],maximum_ms=maximum_ms),reserved);reserved.flush();os.fsync(reserved.fileno())
    connect=['-c','port=SWD',f'sn={hardware.SN}','mode=HOTPLUG','freq=1000'];data=bytearray();started=False;start_time='';errors=[]
    port=None;before={};after={};exact=False;final_locked=False;stop_sent=False
    try:
        port=serial.Serial(args.port,115200,timeout=.1)
        port.reset_input_buffer();hardware.run('flash',['-c','port=SWD',f'sn={hardware.SN}','mode=UR','freq=1000','-d',str(elf),'-v','-rst'])
        receive(port,data,b'RUN PROFILE')
        if b'no_autostart=1 dry_lock=0 locked=1' not in data or (name+' NO_AUTOSTART ARMED_ONLY '+details).encode() not in data:raise ValueError('启动状态或受限参数不符')
        before_locked,before=locked_snapshot(connect,'before')
        expected=ROOT/'evidence'/f'{prefix}-expected.bin';readback=ROOT/'evidence'/f'{prefix}-readback.bin'
        subprocess.run([hardware.OBJCOPY,'-O','binary','--only-section=.itcm',str(elf),str(expected)],check=True)
        hardware.run('upload',connect+['-u','0x100',str(expected.stat().st_size),str(readback)]);exact=expected.read_bytes()==readback.read_bytes()
        if not before_locked or not exact:raise ValueError('启动前两桥或ITCM读回不符')
        if args.wait_for_go:
            print('PRECHECK_READY',flush=True)
            if input().strip()!='GO':raise RuntimeError('未收到单次GO令牌')
        print('风险提示：'+('本次最长5秒，电机可能持续旋转' if args.rotation else '本次固定角200ms可能短促对齐或摆动')+'；5秒后仅启动一次。',flush=True)
        for remaining in range(5,0,-1):print(str(remaining),flush=True);time.sleep(1)
        command(port,data,'RUN1 CLEAR');command(port,data,'RUN1 ROTATEARM' if args.rotation else 'RUN1 BRIDGEARM')
        start_time=datetime.datetime.now(datetime.timezone(datetime.timedelta(hours=8))).isoformat();started=True
        command(port,data,'RUN1 ROTATESTART' if args.rotation else 'RUN1 BRIDGESTART');receive(port,data,(name+'_ADC input=').encode(),seconds=7 if args.rotation else 2)
    except BaseException as exc:errors.append(type(exc).__name__+': '+str(exc))
    finally:
        if port is not None:
            try:port.write(b'STOP\r\n');port.flush();stop_sent=True
            except BaseException as exc:errors.append('STOP: '+type(exc).__name__+': '+str(exc))
            try:port.close()
            except BaseException as exc:errors.append('关闭串口: '+str(exc))
        try:final_locked,after=locked_snapshot(connect,'after')
        except BaseException as exc:errors.append('结束独立读回: '+type(exc).__name__+': '+str(exc))
    boot=data.decode('utf-8',errors='replace')
    try:(ROOT/'evidence'/f'{prefix}-boot.txt').write_text(boot,encoding='utf-8')
    except BaseException as exc:errors.append('保存日志: '+type(exc).__name__+': '+str(exc))
    def fields(marker):
        match=re.search(marker+r' .*',boot);return dict(re.findall(r'(\w+)=([^\s]+)',match[0])) if match else {}
    run=fields(name+'_RUN');math=fields(name+'_ADC');timing=fields(name+'_TIMING') if args.rotation else {}
    passed=not errors and final_locked and run.get('powered')=='1' and run.get('reason')=='0' and run.get('frames')==str(plans+64) and run.get('plans')==str(plans) and run.get('updates')==str(plans-1) and 0<int(run.get('math_max','0'))<6000 and 0<int(run.get('body_max','0'))<24000 and math.get('records')==str(plans) and math.get('math')==str(plans-1) and math.get('fault')=='0' and math.get('takeover')=='0' and math.get('model_dt')=='60' and math.get('model_soft_ma')=='200'
    if args.rotation:passed=passed and math.get('open')=='93999' and math.get('command_mhz')=='5000' and timing.get('detail')=='1' and timing.get('site')=='0'
    result=dict(passed=passed,error='; '.join(errors),start_time=start_time,elf_sha256=audit['elf_sha256'],start_command_attempted=started,stop_sent=stop_sent,run=run,math=math,before=before,after=after,final_bridges_locked=final_locked,itcm_exact_match=exact,sensorless_takeover=False,timing=timing)
    try:target.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    except BaseException as exc:result.update(passed=False,error=result['error']+'; 保存结果: '+str(exc))
    print(json.dumps(result,ensure_ascii=False))
    if not result['passed']:raise SystemExit(1)
if __name__=='__main__':main()
