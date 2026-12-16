"""固定关桥候选的烧录、无输出采集及独立读回，不发送电机启动命令。"""
import argparse,hashlib,json,pathlib,re,subprocess,time
import serial
ROOT=pathlib.Path(__file__).resolve().parents[1]
CLI='D:/Study/STM32Cube/STM32CubeProgrammer/bin/STM32_Programmer_CLI.exe'
OBJCOPY='D:/Study/STM32Cube/STM32CubeCLT_1.21.0/GNU-tools-for-STM32/bin/arm-none-eabi-objcopy.exe'
SN='1A250315C216303030303032'
PREFIX='mesc-control-board'
def run(name,args):
    result=subprocess.run([CLI,*args],capture_output=True,timeout=55)
    text=(result.stdout+result.stderr).decode('utf-8',errors='replace')
    (ROOT/'evidence'/f'{PREFIX}-{name}.txt').write_text(text,encoding='utf-8')
    if result.returncode or 'Error:' in text:raise RuntimeError(text[-2000:])
    return text
def words(text,address,count):
    found=[]
    for line in text.splitlines():
        m=re.match(r'0x([0-9A-Fa-f]+)\s*:\s*(.*)',line)
        if m and int(m[1],16)==address+4*len(found):found.extend(int(x,16) for x in m[2].split())
    if len(found)!=count:raise ValueError('寄存器读取长度不符')
    return found
def main():
    global PREFIX
    parser=argparse.ArgumentParser(description=__doc__);mode=parser.add_mutually_exclusive_group();mode.add_argument('--adc',action='store_true');mode.add_argument('--pwm',action='store_true');mode.add_argument('--bridge-pwm',action='store_true');parser.add_argument('--baseline-dry',action='store_true');parser.add_argument('--revision',default='');parser.add_argument('--port',default='COM11');args=parser.parse_args()
    if not re.fullmatch(r'COM[1-9][0-9]*',args.port):raise ValueError('串口号无效')
    if args.revision and not re.fullmatch(r'v[0-9]+',args.revision):raise ValueError('版本标签无效')
    suffix='-'+args.revision if args.revision else ''
    capture=args.adc or args.pwm or args.bridge_pwm
    if capture and args.baseline_dry:raise ValueError('原始关桥回归只能用于主循环基准候选')
    PREFIX=('mesc-bridge-pwm-board' if args.bridge_pwm else 'mesc-pwm-board' if args.pwm else 'mesc-control-adc-board' if args.adc else 'mesc-control-board')+suffix
    build='MescBridgePwmDry' if args.bridge_pwm else 'MescControlPwmDry' if args.pwm else 'MescControlAdcDry' if args.adc else 'MescControlBenchDry'
    stage='MESC_BRIDGE_PWM_DRY' if args.bridge_pwm else 'MESC_CONTROL_PWM_DRY' if args.pwm else 'MESC_CONTROL_ADC_DRY' if args.adc else 'MESC_CONTROL_BENCH_DRY'
    elf=ROOT/'build'/build/'DRV8301_HardwareValidation.elf'
    audit=json.loads((ROOT/'evidence'/(('mesc-bridge-pwm-workspace-audit' if args.bridge_pwm else 'mesc-pwm-workspace-audit' if args.pwm else 'mesc-control-adc-workspace-audit' if args.adc else 'mesc-control-workspace-audit')+suffix+'.json')).read_text(encoding='utf-8'))
    if hashlib.sha256(elf.read_bytes()).hexdigest()!=audit['elf_sha256'] or audit['stage']!=stage:raise ValueError('候选与审计不符')
    target=ROOT/'evidence'/f'{PREFIX}-result.json'
    if target.exists():raise ValueError('禁止覆盖已有上板结果')
    with serial.Serial(args.port,115200,timeout=.2) as port:
        port.reset_input_buffer()
        run('flash',['-c','port=SWD',f'sn={SN}','mode=UR','freq=1000','-d',str(elf),'-v','-rst'])
        data=bytearray();deadline=time.monotonic()+20
        while time.monotonic()<deadline:
            data.extend(port.read(4096))
            marker=b'RUN PROFILE' if capture or args.baseline_dry else b'MESC_CONTROL_BENCH'
            if marker in data and b'\n' in data[data.index(marker):]:break
        if capture or args.baseline_dry:
            if b'POWER_DISABLED' not in data:raise ValueError('缺少关桥启动标志，拒绝发送采集命令')
            if args.baseline_dry and not re.search(rb'MESC_CONTROL_BENCH [^\r\n]*bridge=SIMULATED [^\r\n]*stimulus=ANALYTIC [^\r\n]*pass=1 ',data):raise ValueError('新桥关桥基准未通过，拒绝自动追加采集')
            if args.pwm and b'MESC_CONTROL_PWM_DRY input=REAL_UV ccr_updates=REAL source=SYNTHETIC' not in data:raise ValueError('缺少CCR关桥候选标志')
            if args.bridge_pwm and b'MESC_BRIDGE_PWM_DRY input=REAL_UV ccr_updates=REAL bridge=OFF no_fake_warmup=1' not in data:raise ValueError('缺少真实OFF中性提交标志')
            port.write(b'RUN1 INDDRY\r\n');port.flush();deadline=time.monotonic()+20
            while time.monotonic()<deadline:
                data.extend(port.read(4096))
                marker=b'INDEND1 count=' if args.baseline_dry else b'MESC_BRIDGE_ADC input=' if args.bridge_pwm else b'MESC_ADC_DRY input='
                if marker in data and b'\n' in data[data.index(marker):]:break
            port.write(b'STOP\r\n');port.flush()
    boot=data.decode('utf-8',errors='replace');(ROOT/'evidence'/f'{PREFIX}-boot.txt').write_text(boot,encoding='utf-8')
    connect=['-c','port=SWD',f'sn={SN}','mode=HOTPLUG','freq=1000']
    registers={}
    for name,address,size in [('tim1',0x40010000,72),('tim8',0x40010400,72),('gpioe',0x58021010,8)]:
        registers[name]=words(run(name,connect+['-r32',hex(address),str(size)]),address,size//4)
    locked=all(registers[t][0]&1==0 and registers[t][8]==0 and registers[t][17]&0x8000==0 for t in ('tim1','tim8')) and all(x&0x88==0 for x in registers['gpioe'])
    expected=ROOT/'evidence'/f'{PREFIX}-expected.bin';readback=ROOT/'evidence'/f'{PREFIX}-readback.bin'
    subprocess.run([OBJCOPY,'-O','binary','--only-section=.itcm',str(elf),str(expected)],check=True)
    run('upload',connect+['-u','0x100',str(expected.stat().st_size),str(readback)])
    exact=expected.read_bytes()==readback.read_bytes()
    match=re.search(r'MESC_BRIDGE_ADC input=.*' if args.bridge_pwm else r'MESC_ADC_DRY input=.*' if capture else r'MESC_CONTROL_BENCH .*',boot)
    fields=dict(re.findall(r'(\w+)=([^\s]+)',match[0])) if match else {}
    run_match=re.search(r'MESC_BRIDGE_RUN active=.*' if args.bridge_pwm else r'MESC_PWM_RUN active=.*' if args.pwm else r'RUN1 active=.*',boot)
    run_fields=dict(re.findall(r'(\w+)=([^\s]+)',run_match[0])) if run_match else {}
    if args.bridge_pwm:
        passed=run_fields.get('reason')=='0' and run_fields.get('powered')=='0' and run_fields.get('frames')=='72' and run_fields.get('plans')=='8' and run_fields.get('updates')=='7' and run_fields.get('bridge')=='OFF' and run_fields.get('model')=='WAITING' and 0<int(run_fields.get('math_max','0'))<6000 and 0<int(run_fields.get('body_max','0'))<24000 and fields.get('fault')=='0' and fields.get('records')=='8' and fields.get('plans')=='8' and fields.get('math')=='0' and fields.get('valid')=='0' and fields.get('low')=='0' and fields.get('bridge')=='OFF' and fields.get('voltage')=='NOT_APPLIED' and fields.get('takeover')=='0' and locked and exact
    elif args.pwm:
        passed=run_fields.get('reason')=='0' and run_fields.get('powered')=='0' and run_fields.get('frames')=='320' and run_fields.get('plans')=='256' and run_fields.get('updates')=='255' and 0<int(run_fields.get('math_max','0'))<6000 and 0<int(run_fields.get('body_max','0'))<24000 and fields.get('fault')=='0' and fields.get('records')=='256' and fields.get('plans')=='256' and fields.get('math')=='255' and fields.get('voltage')=='SYNTHETIC_SHADOW' and fields.get('takeover')=='0' and locked and exact
    elif args.adc:
        passed=run_fields.get('reason')=='0' and run_fields.get('powered')=='0' and run_fields.get('frames')=='320' and 0<int(run_fields.get('math_max','0'))<6000 and fields.get('fault')=='0' and fields.get('records')=='256' and fields.get('plans')=='255' and fields.get('math')=='254' and fields.get('voltage')=='SYNTHETIC_SHADOW' and 0<int(fields.get('math_max','0'))<6000 and locked and exact
    else:passed=fields.get('pass')=='1' and fields.get('locked')=='1' and fields.get('powered')=='0' and fields.get('bridge')=='SIMULATED' and fields.get('stimulus')=='ANALYTIC' and fields.get('frames')=='240000' and int(fields.get('track','0'))>100000 and fields.get('changes')=='2' and fields.get('fault')=='0' and fields.get('takeover')=='0' and 0<int(fields.get('max_cycles','0'))<6000 and locked and exact
    if args.baseline_dry:
        meta=re.search(r'INDMETA1 .*',boot);raw=dict(re.findall(r'(\w+)=([^\s]+)',meta[0])) if meta else {}
        passed=passed and run_fields.get('reason')=='0' and run_fields.get('powered')=='0' and run_fields.get('frames')=='320' and raw.get('count')=='256' and raw.get('complete')=='1' and raw.get('fault')=='0' and raw.get('powered')=='0' and raw.get('excitation')=='0' and 'INDEND1 count=256' in boot
    result=dict(passed=passed,elf_sha256=audit['elf_sha256'],report=fields,adc_run=run_fields,baseline_dry_requested=args.baseline_dry,registers=registers,final_bridges_locked=locked,itcm_bytes=expected.stat().st_size,itcm_exact_match=exact,motor_started=False,sensorless_takeover=False)
    target.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(result,ensure_ascii=False))
    if not passed:raise SystemExit(1)
if __name__=='__main__':main()
