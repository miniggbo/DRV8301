"""只读检查新工程的构建独立性、关桥配置及固定上游来源。"""
import argparse,hashlib,json,pathlib,subprocess
ROOT=pathlib.Path(__file__).resolve().parents[1]
REVISION='aa159cc6f0b55aee0d07dabd10055dfd89d20317'
def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=pathlib.Path,required=True);parser.add_argument('--build',choices=('BaselineDry','MescBenchDry','MescAdcDry','MescControlBenchDry','MescControlAdcDry','MescControlPwmDry','MescBridgePwmDry','MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate'),default='BaselineDry');args=parser.parse_args()
    live=args.build in ('MescBridgeProbe','MescBridgeRotate')
    if args.output.exists():raise ValueError('禁止覆盖已有结果')
    origin=json.loads((ROOT/'docs/baseline-origin.json').read_text(encoding='utf-8'))
    manifest=ROOT/'docs/baseline-adaptations.json';adaptations=json.loads(manifest.read_text(encoding='utf-8')) if manifest.exists() else {};audited=[]
    for name,digest in origin['copied_files_sha256'].items():
        if name=='CMakeLists.txt':continue
        actual=hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
        if actual!=digest:
            change=adaptations.get(name,{})
            if change.get('baseline_sha256')!=digest or change.get('sha256')!=actual:raise ValueError('存在未登记的硬件基线适配：'+name)
            audited.append(name)
    build=ROOT/'build'/args.build;commands=json.loads((build/'compile_commands.json').read_text(encoding='utf-8'))
    old=origin['source'].replace('\\','/').lower()
    for command in commands:
        if old in json.dumps(command).replace('\\\\','/').replace('\\','/').lower():raise ValueError('编译依赖仍引用旧工程')
        if not pathlib.Path(command['file']).resolve().is_relative_to(ROOT):raise ValueError('编译源文件不属于新工程')
    hal_commands=[command for command in commands if 'Drivers/STM32H7xx_HAL_Driver/Src/' in command['file'].replace('\\','/')]
    hal_size_optimized=args.build in ('MescControlBenchDry','MescBridgePwmDry','MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate')
    if hal_size_optimized and (not hal_commands or any('-Os' not in command['command'] for command in hal_commands)):raise ValueError('关桥候选HAL体积编译配置缺失')
    cache=(build/'CMakeCache.txt').read_text(encoding='utf-8')
    for field in ('FOC_INDUCTANCE_DRY:BOOL='+('OFF' if live else 'ON'),'FOC_RUNTIME_ONLY:BOOL=ON','FOC_PHASE_CHAIN:BOOL=OFF','FOC_SAME_FRAME_DRY:BOOL=OFF'):
        if field not in cache:raise ValueError('构建配置不符：'+field)
    stage={'BaselineDry':'BASELINE_DRY','MescBenchDry':'MESC_BENCH_DRY','MescAdcDry':'MESC_ADC_DRY','MescControlBenchDry':'MESC_CONTROL_BENCH_DRY','MescControlAdcDry':'MESC_CONTROL_ADC_DRY','MescControlPwmDry':'MESC_CONTROL_PWM_DRY','MescBridgePwmDry':'MESC_BRIDGE_PWM_DRY','MescBridgeProbeDry':'MESC_BRIDGE_PROBE_DRY','MescBridgeProbe':'MESC_BRIDGE_PROBE','MescBridgeRotateDry':'MESC_BRIDGE_ROTATE_DRY','MescBridgeRotate':'MESC_BRIDGE_ROTATE'}[args.build]
    if 'VALIDATION_STAGE:STRING='+stage not in cache:raise ValueError('构建阶段不符')
    nm=next(line.split('=',1)[1] for line in cache.splitlines() if line.startswith('CMAKE_NM:FILEPATH='))
    symbols=subprocess.run([nm,'-g','--defined-only',str(build/'DRV8301_HardwareValidation.elf')],check=True,capture_output=True,text=True).stdout
    linked=' T MESCfluxobs_run' in symbols
    if linked!=(args.build!='BaselineDry'):raise ValueError('MESC链接状态与阶段不符')
    if (args.build in ('MescAdcDry','MescControlAdcDry'))!=(' T mesc_adc_push' in symbols):raise ValueError('真实ADC适配链接状态与阶段不符')
    if (args.build in ('MescControlPwmDry','MescBridgePwmDry','MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate'))!=(' T mesc_adc_plan' in symbols):raise ValueError('CCR关桥适配链接状态与阶段不符')
    hot_names=('mesc_adc_push','mesc_observer_step','mesc_startup_step','mesc_input_prepare','MESCfluxobs_run')
    if args.build.startswith('MescControl') or args.build in ('MescBridgePwmDry','MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate'):hot_names=('mesc_control_step','mesc_control_step_execution','mesc_observer_step','mesc_startup_step','mesc_input_prepare','MESCfluxobs_run')+(('mesc_adc_push',) if args.build=='MescControlAdcDry' else ())
    if args.build in ('MescControlPwmDry','MescBridgePwmDry','MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate'):hot_names+=('mesc_adc_plan','mesc_adc_clock','foc_run_adc_irq')
    if args.build in ('MescBridgePwmDry','MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate'):hot_names+=('mesc_bridge_step',)
    if args.build in ('MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate'):hot_names+=('mesc_adc_can_open',)
    if args.build=='MescControlBenchDry':hot_names=('mesc_startup_step','MESCfluxobs_run','mesc_bridge_step','mesc_reference_step','memcpy')
    if args.build.startswith('MescBridgeRotate'):hot_names+=('mesc_startup_step_command','foc_run_emergency_off')
    hot_addresses={name:int(next(line.split()[0] for line in symbols.splitlines() if line.split()[-1]==name),16) for name in hot_names} if args.build in ('MescAdcDry','MescControlBenchDry','MescControlAdcDry','MescControlPwmDry','MescBridgePwmDry','MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate') else {}
    if args.build.startswith('MescBridgeRotate'):
        local_symbols=subprocess.run([nm,'--defined-only',str(build/'DRV8301_HardwareValidation.elf')],check=True,capture_output=True,text=True).stdout
        hot_addresses['run_tail_finish']=int(next(line.split()[0] for line in local_symbols.splitlines() if line.split()[-1]=='run_tail_finish'),16)
    if hot_addresses and not all(0x100<=address<0x10000 for address in hot_addresses.values()):raise ValueError('MESC实时链没有完整驻留ITCM')
    vendor=ROOT/'third_party/MESC_Firmware'
    revision=subprocess.run(['git','-C',str(vendor),'rev-parse','HEAD'],check=True,capture_output=True,text=True).stdout.strip()
    if revision!=REVISION:raise ValueError('MESC版本不符')
    if subprocess.run(['git','-C',str(vendor),'status','--porcelain'],check=True,capture_output=True,text=True).stdout.strip():raise ValueError('上游源码存在改动')
    result=dict(project=str(ROOT),baseline_source=origin['source'],copied_hardware_sources_unchanged=not audited,audited_hardware_adaptations=audited,
        build_depends_on_old_project=False,compiled_source_count=len(commands),mesc_revision=revision,
        mesc_reference_sha256={name:hashlib.sha256((vendor/name).read_bytes()).hexdigest() for name in ('MESC_Common/Src/MESCfluxobs.c','MESC_Common/Src/MESCfoc.c','MESC_Common/Inc/MESCfoc.h','MESC_Common/Inc/MESCfluxobs.h')},
        elf_sha256=hashlib.sha256((build/'DRV8301_HardwareValidation.elf').read_bytes()).hexdigest(),
        stage=stage,output_enabled=False,power_capable=live,automatic_start=False,hal_size_optimized=hal_size_optimized,mesc_linked_into_firmware=linked,mesc_hot_addresses=hot_addresses,sensorless_takeover=False,board_state='NOT_QUERIED')
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(result,ensure_ascii=False))
if __name__=='__main__':main()
