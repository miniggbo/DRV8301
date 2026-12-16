"""只烧录硬锁Dry；--rotation选择ROTATEDRY，均不具备通桥启动选项。"""
import argparse,hashlib,json,pathlib,re,subprocess,time
import serial
import mesc_control_board_check as hardware
ROOT=pathlib.Path(__file__).resolve().parents[1]
def receive(port,data,marker,seconds=20):
    deadline=time.monotonic()+seconds
    while time.monotonic()<deadline:
        data.extend(port.read(4096))
        if marker in data and b'\n' in data[data.index(marker):]:return
    raise TimeoutError('未收到完整关桥报告：'+marker.decode())
def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--port',default='COM23');parser.add_argument('--revision',required=True);parser.add_argument('--rotation',action='store_true');args=parser.parse_args()
    if not re.fullmatch(r'COM[1-9][0-9]*',args.port) or not re.fullmatch(r'v[0-9]+',args.revision):raise ValueError('参数无效')
    stem='mesc-bridge-rotate' if args.rotation else 'mesc-bridge-probe';name='MESC_BRIDGE_ROTATE' if args.rotation else 'MESC_BRIDGE_PROBE'
    prefix=stem+'-dry-board-'+args.revision;hardware.PREFIX=prefix
    target=ROOT/'evidence'/f'{prefix}-result.json'
    if target.exists():raise ValueError('禁止覆盖已有结果')
    elf=ROOT/'build'/('MescBridgeRotateDry' if args.rotation else 'MescBridgeProbeDry')/'DRV8301_HardwareValidation.elf'
    audit=json.loads((ROOT/'evidence'/f'{stem}-dry-audit-{args.revision}.json').read_text(encoding='utf-8'))
    if audit['stage']!=name+'_DRY' or audit.get('power_capable') is not False or audit.get('automatic_start') is not False or hashlib.sha256(elf.read_bytes()).hexdigest()!=audit['elf_sha256']:raise ValueError('只允许已审计硬锁关桥候选')
    data=bytearray()
    with serial.Serial(args.port,115200,timeout=.2) as port:
        port.reset_input_buffer()
        hardware.run('flash',['-c','port=SWD',f'sn={hardware.SN}','mode=UR','freq=1000','-d',str(elf),'-v','-rst'])
        receive(port,data,b'RUN PROFILE')
        if (name+' input=REAL_UV no_autostart=1 dry_lock=1 locked=1').encode() not in data or b'POWER_DISABLED' not in data:raise ValueError('未证明关桥启动，拒绝发送采集命令')
        try:
            port.write(b'RUN1 ROTATEDRY\r\n' if args.rotation else b'RUN1 BRIDGEDRY\r\n');port.flush();receive(port,data,(name+'_ADC input=').encode())
        finally:
            port.write(b'STOP\r\n');port.flush()
    boot=data.decode('utf-8',errors='replace');(ROOT/'evidence'/f'{prefix}-boot.txt').write_text(boot,encoding='utf-8')
    def fields(marker):
        match=re.search(marker+r' .*',boot);return dict(re.findall(r'(\w+)=([^\s]+)',match[0])) if match else {}
    run=fields(name+'_RUN');math=fields(name+'_ADC');timing=fields(name+'_TIMING') if args.rotation else {}
    connect=['-c','port=SWD',f'sn={hardware.SN}','mode=HOTPLUG','freq=1000'];registers={}
    for name,address,size in [('tim1',0x40010000,72),('tim8',0x40010400,72),('gpioe',0x58021010,8)]:registers[name]=hardware.words(hardware.run(name,connect+['-r32',hex(address),str(size)]),address,size//4)
    locked=all(registers[t][0]&1==0 and registers[t][8]==0 and registers[t][17]&0x8000==0 for t in ('tim1','tim8')) and all(x&0x88==0 for x in registers['gpioe'])
    expected=ROOT/'evidence'/f'{prefix}-expected.bin';readback=ROOT/'evidence'/f'{prefix}-readback.bin'
    subprocess.run([hardware.OBJCOPY,'-O','binary','--only-section=.itcm',str(elf),str(expected)],check=True)
    hardware.run('upload',connect+['-u','0x100',str(expected.stat().st_size),str(readback)]);exact=expected.read_bytes()==readback.read_bytes()
    passed=locked and exact and run.get('powered')=='0' and run.get('reason')=='0' and run.get('frames')=='72' and run.get('plans')=='8' and run.get('updates')=='7' and 0<int(run.get('math_max','0'))<6000 and 0<int(run.get('body_max','0'))<24000 and math.get('records')=='8' and math.get('math')=='0' and math.get('fault')=='0' and math.get('plans')=='8' and math.get('valid')=='0' and math.get('takeover')=='0' and math.get('model_dt')=='60' and math.get('model_soft_ma')=='200'
    if args.rotation:passed=passed and math.get('open')=='0' and math.get('command_mhz')=='0' and timing.get('detail')=='1' and all(timing.get(field)=='0' for field in ('site','actual','expected','period'))
    result=dict(passed=passed,elf_sha256=audit['elf_sha256'],run=run,math=math,registers=registers,final_bridges_locked=locked,itcm_bytes=expected.stat().st_size,itcm_exact_match=exact,motor_started=False,power_capable=False,timing=timing)
    target.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(result,ensure_ascii=False))
    if not passed:raise SystemExit(1)
if __name__=='__main__':main()
