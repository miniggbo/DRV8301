"""默认只核对候选；--rotation为5秒旋转、--hold为2秒定角；实机启动须单次现场授权。"""
import argparse,datetime,hashlib,json,os,pathlib,re,subprocess,time
import serial
import mesc_control_board_check as hardware
from mesc_bridge_probe_board_check import receive
from mesc_rotate_trace_decode import decode,decode_flux_path,decode_stop_marker,summarize_residual_cycles
ROOT=pathlib.Path(__file__).resolve().parents[1]
def locked_snapshot(connect,label):
    registers={}
    for name,address,size in [('tim1',0x40010000,72),('tim8',0x40010400,72),('gpioe',0x58021010,8)]:registers[name]=hardware.words(hardware.run(label+'-'+name,connect+['-r32',hex(address),str(size)]),address,size//4)
    locked=all(registers[t][0]&1==0 and registers[t][8]==0 and registers[t][17]&0x8000==0 for t in ('tim1','tim8')) and all(x&0x88==0 for x in registers['gpioe'])
    return locked,registers
def export_rotation_trace(elf,connect,prefix):
    symbols=subprocess.check_output(['arm-none-eabi-nm','-S',str(elf)],text=True)
    fields={}
    for symbol in ('rotate_trace_count','rotate_trace','rotate_stop_marker','rotate_flux_path'):
        match=re.search(r'^([0-9a-f]+) ([0-9a-f]+) b '+symbol+r'$',symbols,re.M)
        if not match:raise ValueError('缺少旋转记录符号：'+symbol)
        address,size=(int(value,16) for value in match.groups())
        path=ROOT/'evidence'/f'{prefix}-{symbol}.bin'
        hardware.run(symbol,connect+['-u',hex(address),str(size),str(path)])
        fields[symbol]=path.read_bytes()
    rows=decode(fields['rotate_trace'],fields['rotate_trace_count'])
    marker=decode_stop_marker(fields['rotate_stop_marker'],rows,fields['rotate_trace_count'])
    path,matched=decode_flux_path(fields['rotate_flux_path'],rows,fields['rotate_trace_count'])
    residual_available=len(path[0])==14
    return dict(saved_frames=len(rows),model_valid_frames=sum(bool(row[-1]&1) for row in rows),
                flux_points=len(path),flux_model_valid_points=sum(bool(row[6]&1) for row in path),
                flux_points_matched_to_dense=matched,residual_record_available=residual_available,
                complete_residual_blocks=sum(row[12]==16 for row in path) if residual_available else 0,
                model_residual_cycles=summarize_residual_cycles(path),marker=marker)


def command(port,data,text):
    response=bytearray();port.write(text.encode()+b'\r\n');port.flush();deadline=time.monotonic()+2
    while time.monotonic()<deadline:
        block=port.read(4096);response.extend(block);data.extend(block)
        if b'RUN REJECTED' in response:raise RuntimeError('候选拒绝命令：'+text)
        if b'RUN ACCEPTED' in response:return
    raise TimeoutError('命令未确认：'+text)
def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--port',default='COM23');parser.add_argument('--revision',required=True);parser.add_argument('--attempt-revision',help='同一已审计固件的新单次试验编号');parser.add_argument('--observed-start',action='store_true');parser.add_argument('--wait-for-go',action='store_true');mode=parser.add_mutually_exclusive_group();mode.add_argument('--rotation',action='store_true');mode.add_argument('--hold',action='store_true');mode.add_argument('--hold-cal',action='store_true');mode.add_argument('--hold-r101',action='store_true');mode.add_argument('--hold-voltage',action='store_true');mode.add_argument('--hold-curve',action='store_true');mode.add_argument('--rotation-r101',action='store_true');mode.add_argument('--rotation-600ma',action='store_true');mode.add_argument('--rotation-600ma-trace',action='store_true');args=parser.parse_args()
    args.hold_voltage=args.hold_voltage or args.hold_curve
    args.hold_r101=args.hold_r101 or args.hold_voltage
    args.hold=args.hold or args.hold_cal or args.hold_r101
    args.rotation_600ma=args.rotation_600ma or args.rotation_600ma_trace
    args.rotation_r101=args.rotation_r101 or args.rotation_600ma
    args.rotation=args.rotation or args.rotation_r101
    attempt_revision=args.attempt_revision or args.revision
    if not re.fullmatch(r'COM[1-9][0-9]*',args.port) or any(not re.fullmatch(r'v[0-9]+',r) for r in (args.revision,attempt_revision)):raise ValueError('参数无效')
    stem='mesc-bridge-hold' if args.hold else ('mesc-bridge-rotate' if args.rotation else 'mesc-bridge-probe');name='MESC_BRIDGE_HOLD' if args.hold else ('MESC_BRIDGE_ROTATE' if args.rotation else 'MESC_BRIDGE_PROBE')
    if args.hold_r101 or args.rotation_r101:stem+='-r101';name+='_R101'
    elif args.hold_cal:stem+='-cal';name+='_CAL'
    if args.rotation_600ma:stem+='-600';name+='_600'
    if args.rotation_600ma_trace:stem+='-trace';name+='_TRACE'
    if args.hold_voltage:stem+='-voltage';name+='_VOLTAGE'
    if args.hold_curve:stem+='-curve';name+='_CURVE'
    build='MescBridgeHold' if args.hold else ('MescBridgeRotate' if args.rotation else 'MescBridgeProbe');maximum_ms=2000 if args.hold else (5000 if args.rotation else 200);plans=maximum_ms*20
    if args.rotation_600ma_trace:build='MescBridgeRotateR101600Trace'
    elif args.rotation_600ma:build='MescBridgeRotateR101600'
    elif args.rotation_r101:build='MescBridgeRotateR101'
    elif args.hold_curve:build='MescBridgeHoldR101Curve'
    elif args.hold_voltage:build='MescBridgeHoldR101Voltage'
    elif args.hold_r101:build='MescBridgeHoldR101'
    elif args.hold_cal:build='MescBridgeHoldCal'
    id_ma=600 if args.rotation_600ma else 400
    details=f'ID_MA={id_ma} LIMIT_MV=400 MAX_MS={maximum_ms}'+(' TARGET_MHZ=5000 ACCEL_MHZ_S=2000 ALIGN_MS=300 TAKEOVER=0 TIMING_DETAIL=1' if args.rotation else (' FIXED_ANGLE=1 TAKEOVER=0' if args.hold else ''))
    elf=ROOT/'build'/build/'DRV8301_HardwareValidation.elf';audit=json.loads((ROOT/'evidence'/f'{stem}-live-audit-{args.revision}.json').read_text(encoding='utf-8'))
    preflight=json.loads((ROOT/'evidence'/f'{stem}-dry-board-{args.revision}-result.json').read_text(encoding='utf-8'))
    dry_audit=json.loads((ROOT/'evidence'/f'{stem}-dry-audit-{args.revision}.json').read_text(encoding='utf-8'))
    if audit.get('stage')!=name or audit.get('power_capable') is not True or audit.get('automatic_start') is not False or hashlib.sha256(elf.read_bytes()).hexdigest()!=audit['elf_sha256'] or not preflight.get('passed') or preflight.get('motor_started') is not False or (preflight.get('math',{}).get('model_dt')!='60' or preflight.get('math',{}).get('model_soft_ma')!='200') or preflight.get('elf_sha256')!=dry_audit.get('elf_sha256') or hashlib.sha256((ROOT/'build'/(build+'Dry')/'DRV8301_HardwareValidation.elf').read_bytes()).hexdigest()!=dry_audit.get('elf_sha256'):raise ValueError('候选或关桥预检不符')
    if args.rotation and (preflight.get('timing',{}).get('detail')!='1' or preflight.get('timing',{}).get('site')!='0'):raise ValueError('缺少空白的首次尾部故障冻结预检')
    if args.rotation_600ma_trace:
        marker_proof=json.loads((ROOT/'evidence'/f'{stem}-dry-board-{args.revision}-marker-verified.json').read_text(encoding='utf-8'))
        if (marker_proof.get('elf_sha256')!=preflight['elf_sha256'] or marker_proof.get('final_bridges_locked') is not True
            or marker_proof['marker'].get('recorded_frames')!=8 or marker_proof['marker'].get('reason')!=0
            or marker_proof['marker'].get('edge_bracket_cycles',0)<=0 or marker_proof.get('flux_points_matched_to_dense')!=1):
            raise ValueError('关桥停机标记与连续记录预检不符')
    if not args.observed_start:
        print(json.dumps(dict(prepared=True,hardware_accessed=False,elf_sha256=audit['elf_sha256'],id_ma=id_ma,limit_mv=400,maximum_ms=maximum_ms,angle='COMMAND_ROTATION' if args.rotation else 'FIXED',model='CCR_SOFT_DEADTIME_CURVE' if args.hold_curve else 'CCR_SOFT_DEADTIME',model_deadtime_ticks=60,model_soft_current_ma=200,takeover=False),ensure_ascii=False));return
    prefix=stem+'-live-board-'+attempt_revision;hardware.PREFIX=prefix;target=ROOT/'evidence'/f'{prefix}-result.json'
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
        print('风险提示：'+('本次最长5秒，电机可能持续旋转' if args.rotation else ('本次固定角最长2秒可能对齐、摆动或发热' if args.hold else '本次固定角200ms可能短促对齐或摆动'))+'；5秒后仅启动一次。',flush=True)
        for remaining in range(5,0,-1):print(str(remaining),flush=True);time.sleep(1)
        command(port,data,'RUN1 CLEAR');command(port,data,'RUN1 R6TARM' if args.rotation_600ma else 'RUN1 RRTARM' if args.rotation_r101 else 'RUN1 RVAARM' if args.hold_voltage else 'RUN1 RHDARM' if args.hold_r101 else 'RUN1 HCDARM' if args.hold_cal else 'RUN1 HOLDARM' if args.hold else ('RUN1 ROTATEARM' if args.rotation else 'RUN1 BRIDGEARM'))
        start_time=datetime.datetime.now(datetime.timezone(datetime.timedelta(hours=8))).isoformat();started=True
        command(port,data,'RUN1 R6TSTART' if args.rotation_600ma else 'RUN1 RRTSTART' if args.rotation_r101 else 'RUN1 RVASTART' if args.hold_voltage else 'RUN1 RHDSTART' if args.hold_r101 else 'RUN1 HCDSTART' if args.hold_cal else 'RUN1 HOLDSTART' if args.hold else ('RUN1 ROTATESTART' if args.rotation else 'RUN1 BRIDGESTART'));receive(port,data,(name+'_ADC input=').encode(),seconds=7 if args.rotation else (4 if args.hold else 2))
    except BaseException as exc:errors.append(type(exc).__name__+': '+str(exc))
    finally:
        if port is not None:
            try:port.write(b'STOP\r\n');port.flush();stop_sent=True
            except BaseException as exc:errors.append('STOP: '+type(exc).__name__+': '+str(exc))
            try:port.close()
            except BaseException as exc:errors.append('关闭串口: '+str(exc))
        try:final_locked,after=locked_snapshot(connect,'after')
        except BaseException as exc:errors.append('结束独立读回: '+type(exc).__name__+': '+str(exc))
    trace_capture={}
    if args.rotation_600ma_trace and started and final_locked:
        try:trace_capture=export_rotation_trace(elf,connect,prefix)
        except Exception as exc:errors.append('旋转记录：'+str(exc))
    boot=data.decode('utf-8',errors='replace')
    try:(ROOT/'evidence'/f'{prefix}-boot.txt').write_text(boot,encoding='utf-8')
    except BaseException as exc:errors.append('保存日志: '+type(exc).__name__+': '+str(exc))
    def fields(marker):
        match=re.search(marker+r' .*',boot);return dict(re.findall(r'(\w+)=([^\s]+)',match[0])) if match else {}
    run=fields(name+'_RUN');math=fields(name+'_ADC');timing=fields(name+'_TIMING') if args.rotation else {}
    passed=not errors and final_locked and run.get('powered')=='1' and run.get('reason')=='0' and run.get('frames')==str(plans+64) and run.get('plans')==str(plans) and run.get('updates')==str(plans-1) and 0<int(run.get('math_max','0'))<6000 and 0<int(run.get('body_max','0'))<24000 and math.get('records')==str(plans) and math.get('math')==str(plans-1) and math.get('fault')=='0' and math.get('takeover')=='0' and math.get('model_dt')=='60' and math.get('model_soft_ma')=='200'
    if args.rotation:passed=passed and math.get('open')=='93999' and math.get('command_mhz')=='5000' and timing.get('detail')=='1' and timing.get('site')=='0'
    voltage=fields('HOLDUV DONE') if args.hold_voltage else {}
    if args.hold_voltage:passed=passed and voltage.get('bad')=='0' and voltage.get('points')=='64' and len(re.findall(r'(?m)^HOLDUV ROW ',boot))==64
    result=dict(voltage=voltage,trace_capture=trace_capture,passed=passed,firmware_revision=args.revision,attempt_revision=attempt_revision,error='; '.join(errors),start_time=start_time,elf_sha256=audit['elf_sha256'],start_command_attempted=started,stop_sent=stop_sent,run=run,math=math,before=before,after=after,final_bridges_locked=final_locked,itcm_exact_match=exact,sensorless_takeover=False,timing=timing)
    try:target.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    except BaseException as exc:result.update(passed=False,error=result['error']+'; 保存结果: '+str(exc))
    print(json.dumps(result,ensure_ascii=False))
    if not result['passed']:raise SystemExit(1)
if __name__=='__main__':main()
