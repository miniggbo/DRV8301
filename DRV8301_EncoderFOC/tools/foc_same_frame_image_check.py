"""只读核对ITCM节与启动复制边界，不连接硬件。"""
import argparse,json,pathlib,re,subprocess,tempfile
def verify_itcm(sections,symbol_text,required_symbols=('motor_foc_same_frame_step','foc_run_adc_irq')):
    match=re.search(r'^\s*\d+\s+\.itcm\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)',sections,re.M)
    if not match:raise ValueError('缺少ITCM节')
    size,begin,load=(int(value,16) for value in match.groups())
    symbols={name:int(value,16) for value,name in re.findall(r'^([0-9a-fA-F]+)\s+\w\s+(\S+)\s*$',symbol_text,re.M)}
    for name in ('_sitcm','_eitcm','_siitcm',*required_symbols):
        if name not in symbols:raise ValueError('缺少符号：'+name)
    if symbols['_sitcm']!=begin:raise ValueError('启动复制起点未覆盖ITCM节首部')
    if symbols['_eitcm']!=begin+size:raise ValueError('启动复制长度与ITCM节不一致')
    if symbols['_siitcm']!=load:raise ValueError('启动复制加载地址与ITCM节不一致')
    if not size or begin!=0x100 or begin+size>0x10000 or load<0x08000000 or load+size>0x08020000:
        raise ValueError('ITCM或Flash地址范围异常')
    for name in required_symbols:
        if not begin<=symbols[name]<begin+size:raise ValueError('入口未驻留ITCM：'+name)
    return {'valid':True,'begin':begin,'end':begin+size,'load':load,'bytes':size}
def verify_ram(layout,expected,log):
    if len(expected)!=layout['bytes']:raise ValueError('ELF节字节数不一致')
    actual=bytearray(len(expected));seen=set()
    for line in log.splitlines():
        row=re.match(r'^0x([0-9a-fA-F]+)\s*:\s*(.*)',line)
        if not row:continue
        base=int(row[1],16)
        for index,word in enumerate(re.findall(r'\b[0-9a-fA-F]{8}\b',row[2])):
            address=base+index*4;offset=address-layout['begin']
            if offset<0 or offset>len(actual)-4 or address in seen:raise ValueError('ITCM读回地址重复或越界')
            seen.add(address);actual[offset:offset+4]=int(word,16).to_bytes(4,'little')
    if len(seen)*4!=len(expected):raise ValueError('ITCM读回不完整')
    if actual!=expected:raise ValueError('ITCM实际内容与ELF不一致')
    return True
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--elf',type=pathlib.Path,required=True)
    parser.add_argument('--toolchain-bin',type=pathlib.Path,default=pathlib.Path('D:/Study/STM32Cube/STM32CubeCLT_1.21.0/GNU-tools-for-STM32/bin'))
    parser.add_argument('--ram-log',type=pathlib.Path)
    parser.add_argument('--profile',choices=('same_frame','runtime','inductance'),default='same_frame')
    args=parser.parse_args()
    if not args.elf.is_file():raise SystemExit('ELF文件不存在')
    def read(tool,flag):
        return subprocess.run([str(args.toolchain_bin/f'arm-none-eabi-{tool}.exe'),flag,str(args.elf)],check=True,capture_output=True,text=True).stdout
    try:
        profiles={'runtime':('foc_run_adc_irq','foc_run_observer_irq','motor_foc_run_observe'),
            'same_frame':('motor_foc_same_frame_step','foc_run_adc_irq'),'inductance':('foc_run_adc_irq','run_inductance_frame','motor_inductance_capture_push')}
        required=profiles[args.profile]
        result=verify_itcm(read('objdump','-h'),read('nm','-n'),required)
        result['profile']=args.profile
        if args.ram_log:
            with tempfile.TemporaryDirectory() as directory:
                section=pathlib.Path(directory)/'itcm.bin'
                subprocess.run([str(args.toolchain_bin/'arm-none-eabi-objcopy.exe'),'-O','binary','-j','.itcm',str(args.elf),str(section)],check=True,capture_output=True)
                result['ram_equal']=verify_ram(result,section.read_bytes(),args.ram_log.read_text(encoding='utf-8',errors='replace'))
    except ValueError as error:raise SystemExit('ITCM镜像布局无效：'+str(error)) from error
    print(json.dumps(result,ensure_ascii=False))
if __name__=='__main__':main()
