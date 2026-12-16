"""只读检查新工程的构建独立性、关桥配置及固定上游来源。"""
import argparse,hashlib,json,pathlib,subprocess
ROOT=pathlib.Path(__file__).resolve().parents[1]
REVISION='aa159cc6f0b55aee0d07dabd10055dfd89d20317'
def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=pathlib.Path,required=True);parser.add_argument('--build',choices=('BaselinePhaseAdcSweepDry','BaselinePhaseAdcDmaDry','BaselinePhaseAdcSyncDry','BaselinePhaseAdcDry','BaselineInjectionLinearityDry','BaselineInjectionDry','BaselineGainDry','BaselineScopeMarkerDry','BaselineDry','MescBenchDry','MescAdcDry','MescControlBenchDry','MescControlAdcDry','MescControlPwmDry','MescBridgePwmDry','MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate','MescBridgeHoldDry','MescBridgeHold','MescBridgeHoldCalDry','MescBridgeHoldCal','MescBridgeHoldR101Dry','MescBridgeHoldR101','MescBridgeHoldR101VoltageDry','MescBridgeHoldR101Voltage','MescBridgeHoldR101CurveDry','MescBridgeHoldR101Curve','MescBridgeRotateR101Dry','MescBridgeRotateR101','MescBridgeRotateR101600Dry','MescBridgeRotateR101600TraceDry','MescBridgeRotateR101600Trace','MescBridgeRotateR101600'),default='BaselineDry');args=parser.parse_args()
    build_name=args.build
    scope_marker=build_name=="BaselineScopeMarkerDry"
    if scope_marker:args.build="BaselineDry"
    phase_adc_dma=build_name=='BaselinePhaseAdcDmaDry'
    phase_adc_sweep=build_name=='BaselinePhaseAdcSweepDry'
    phase_adc_sync=phase_adc_dma or phase_adc_sweep or build_name=='BaselinePhaseAdcSyncDry'
    phase_adc_dry=phase_adc_sync or build_name=='BaselinePhaseAdcDry'
    if phase_adc_dry:args.build='BaselineDry'
    hold_curve=build_name in ('MescBridgeHoldR101CurveDry','MescBridgeHoldR101Curve')
    hold_voltage=hold_curve or build_name in ('MescBridgeHoldR101VoltageDry','MescBridgeHoldR101Voltage')
    hold_r101=hold_voltage or build_name in ('MescBridgeHoldR101Dry','MescBridgeHoldR101')
    rotate_trace=build_name in ('MescBridgeRotateR101600TraceDry','MescBridgeRotateR101600Trace')
    rotate_600ma=rotate_trace or build_name in ('MescBridgeRotateR101600Dry','MescBridgeRotateR101600')
    rotate_r101=rotate_600ma or build_name in ('MescBridgeRotateR101Dry','MescBridgeRotateR101')
    hold_current_cal=hold_r101 or rotate_r101 or build_name in ('MescBridgeHoldCalDry','MescBridgeHoldCal')
    if hold_current_cal:args.build=build_name.replace('RotateR101600Trace','Rotate').replace('RotateR101600','Rotate').replace('RotateR101','Rotate').replace('HoldR101Curve','Hold').replace('HoldR101Voltage','Hold').replace('HoldR101','Hold').replace('HoldCal','Hold')
    live=args.build in ('MescBridgeProbe','MescBridgeRotate','MescBridgeHold')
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
    build=ROOT/'build'/build_name;commands=json.loads((build/'compile_commands.json').read_text(encoding='utf-8'))
    old=origin['source'].replace('\\','/').lower()
    for command in commands:
        if old in json.dumps(command).replace('\\\\','/').replace('\\','/').lower():raise ValueError('编译依赖仍引用旧工程')
        if not pathlib.Path(command['file']).resolve().is_relative_to(ROOT):raise ValueError('编译源文件不属于新工程')
    hal_commands=[command for command in commands if 'Drivers/STM32H7xx_HAL_Driver/Src/' in command['file'].replace('\\','/')]
    hal_size_optimized=args.build in ('MescControlBenchDry','MescBridgePwmDry','MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate','MescBridgeHoldDry','MescBridgeHold')
    if hal_size_optimized and (not hal_commands or any('-Os' not in command['command'] for command in hal_commands)):raise ValueError('关桥候选HAL体积编译配置缺失')
    cache=(build/'CMakeCache.txt').read_text(encoding='utf-8')
    for field in ('FOC_INDUCTANCE_DRY:BOOL='+('OFF' if live else 'ON'),'FOC_RUNTIME_ONLY:BOOL=ON','FOC_PHASE_CHAIN:BOOL=OFF','FOC_SAME_FRAME_DRY:BOOL=OFF'):
        if field not in cache:raise ValueError('构建配置不符：'+field)
    marker_flag=next((line.partition('=')[2] for line in cache.splitlines() if line.startswith('DRV8301_SCOPE_MARKER_DRY:BOOL=')),'OFF')
    if marker_flag not in ('TRUE','ON','FALSE','OFF') or (marker_flag in ('TRUE','ON'))!=scope_marker:raise ValueError('关桥示波器标记配置不符')
    stage={'BaselineInjectionLinearityDry':'BASELINE_DRY','BaselineInjectionDry':'BASELINE_DRY','BaselineGainDry':'BASELINE_DRY','BaselineDry':'BASELINE_DRY','MescBenchDry':'MESC_BENCH_DRY','MescAdcDry':'MESC_ADC_DRY','MescControlBenchDry':'MESC_CONTROL_BENCH_DRY','MescControlAdcDry':'MESC_CONTROL_ADC_DRY','MescControlPwmDry':'MESC_CONTROL_PWM_DRY','MescBridgePwmDry':'MESC_BRIDGE_PWM_DRY','MescBridgeProbeDry':'MESC_BRIDGE_PROBE_DRY','MescBridgeProbe':'MESC_BRIDGE_PROBE','MescBridgeRotateDry':'MESC_BRIDGE_ROTATE_DRY','MescBridgeRotate':'MESC_BRIDGE_ROTATE','MescBridgeHoldDry':'MESC_BRIDGE_HOLD_DRY','MescBridgeHold':'MESC_BRIDGE_HOLD'}[args.build]
    if 'VALIDATION_STAGE:STRING='+stage not in cache:raise ValueError('构建阶段不符')
    phase_flag=next((line.partition('=')[2] for line in cache.splitlines() if line.startswith('DRV8301_PHASE_ADC_DRY:BOOL=')),'OFF')
    if phase_flag not in ('TRUE','ON','FALSE','OFF') or (phase_flag in ('TRUE','ON'))!=phase_adc_dry:raise ValueError('端电压 ADC 配置不符')
    sync_flag=next((line.partition('=')[2] for line in cache.splitlines() if line.startswith('DRV8301_PHASE_ADC_SYNC_DRY:BOOL=')),'OFF')
    if sync_flag not in ('TRUE','ON','FALSE','OFF') or (sync_flag in ('TRUE','ON'))!=phase_adc_sync:raise ValueError('端电压 ADC 统一触发配置不符')
    dma_flag=next((line.partition('=')[2] for line in cache.splitlines() if line.startswith('DRV8301_PHASE_ADC_DMA_DRY:BOOL=')),'OFF')
    if dma_flag not in ('TRUE','ON','FALSE','OFF') or (dma_flag in ('TRUE','ON'))!=phase_adc_dma:raise ValueError('端电压 ADC 连续 DMA 配置不符')
    sweep_flag=next((line.partition('=')[2] for line in cache.splitlines() if line.startswith('DRV8301_PHASE_ADC_SWEEP_DRY:BOOL=')),'OFF')
    if sweep_flag not in ('TRUE','ON','FALSE','OFF') or (sweep_flag in ('TRUE','ON'))!=phase_adc_sweep:raise ValueError('端电压 ADC 分时采样配置不符')
    if phase_adc_sweep:stage='BASELINE_PHASE_ADC_SWEEP_DRY'
    elif phase_adc_dma:stage='BASELINE_PHASE_ADC_DMA_DRY'
    elif phase_adc_dry:stage='BASELINE_PHASE_ADC_SYNC_DRY' if phase_adc_sync else 'BASELINE_PHASE_ADC_DRY'
    hold_flag=next((line.partition('=')[2] for line in cache.splitlines() if line.startswith('MESC_HOLD_CURRENT_CAL:BOOL=')),'OFF')
    if hold_flag not in ('TRUE','ON','FALSE','OFF') or (hold_flag in ('TRUE','ON'))!=hold_current_cal:raise ValueError('定角电流校准配置不符')
    resistance_flag=next((line.partition('=')[2] for line in cache.splitlines() if line.startswith('MESC_HOLD_R101:BOOL=')),'OFF')
    if resistance_flag not in ('TRUE','ON','FALSE','OFF') or (resistance_flag in ('TRUE','ON'))!=(hold_r101 or rotate_r101):raise ValueError('线间电阻配置不符')
    current_flag=next((line.partition('=')[2] for line in cache.splitlines() if line.startswith('MESC_ROTATE_600MA:BOOL=')),'OFF')
    if current_flag not in ('TRUE','ON','FALSE','OFF') or (current_flag in ('TRUE','ON'))!=rotate_600ma:raise ValueError('旋转参考电流配置不符')
    trace_flag=next((line.partition('=')[2] for line in cache.splitlines() if line.startswith('MESC_ROTATE_TRACE:BOOL=')),'OFF')
    if trace_flag not in ('TRUE','ON','FALSE','OFF') or (trace_flag in ('TRUE','ON'))!=rotate_trace:raise ValueError('旋转连续帧配置不符')
    voltage_flag=next((line.partition('=')[2] for line in cache.splitlines() if line.startswith('MESC_HOLD_VOLTAGE:BOOL=')),'OFF')
    if voltage_flag not in ('TRUE','ON','FALSE','OFF') or (voltage_flag in ('TRUE','ON'))!=hold_voltage:raise ValueError('定角端电压配置不符')
    curve_flag=next((line.partition('=')[2] for line in cache.splitlines() if line.startswith('MESC_HOLD_DEADTIME_CURVE:BOOL=')),'OFF')
    if curve_flag not in ('TRUE','ON','FALSE','OFF') or (curve_flag in ('TRUE','ON'))!=hold_curve:raise ValueError('定角渐入死区配置不符')
    if hold_voltage:stage=stage.replace('HOLD','HOLD_R101_VOLTAGE_CURVE' if hold_curve else 'HOLD_R101_VOLTAGE')
    elif rotate_r101:stage=stage.replace('ROTATE','ROTATE_R101_600_TRACE' if rotate_trace else 'ROTATE_R101_600' if rotate_600ma else 'ROTATE_R101')
    elif hold_current_cal:stage=stage.replace('HOLD','HOLD_R101' if hold_r101 else 'HOLD_CAL')
    gain_verify=args.build in ('BaselineGainDry','BaselineInjectionDry','BaselineInjectionLinearityDry')
    injection_window=args.build in ('BaselineInjectionDry','BaselineInjectionLinearityDry')
    adc2_linearity=args.build=='BaselineInjectionLinearityDry'
    adc2_flag=next((line.partition('=')[2] for line in cache.splitlines() if line.startswith('DRV8301_ADC2_LINEARITY_DRY:BOOL=')),'OFF')
    if adc2_flag not in ('TRUE','ON','FALSE','OFF') or (adc2_flag in ('TRUE','ON'))!=adc2_linearity:raise ValueError('ADC2 线性校准配置不符')
    injection_flag=next((line.partition('=')[2] for line in cache.splitlines() if line.startswith('DRV8301_INJECTION_WINDOW_DRY:BOOL=')),'OFF')
    if injection_flag not in ('TRUE','ON','FALSE','OFF') or (injection_flag in ('TRUE','ON'))!=injection_window:raise ValueError('连续采集配置不符')
    gain_flag=next((line.partition('=')[2] for line in cache.splitlines() if line.startswith('DRV8301_GAIN_VERIFY_DRY:BOOL=')),'OFF')
    if gain_flag not in ('TRUE','ON','FALSE','OFF') or (gain_flag in ('TRUE','ON'))!=gain_verify:raise ValueError('增益验证配置不符')
    nm=next(line.split('=',1)[1] for line in cache.splitlines() if line.startswith('CMAKE_NM:FILEPATH='))
    symbols=subprocess.run([nm,'-g','--defined-only',str(build/'DRV8301_HardwareValidation.elf')],check=True,capture_output=True,text=True).stdout
    if scope_marker:
        if any(line.split()[-1] in ('foc_run_app','MX_TIM1_Init','MX_TIM8_Init','drv8301_init')
               for line in symbols.splitlines() if line.split()):raise ValueError('标记镜像含电机控制入口')
        stage='BASELINE_SCOPE_MARKER_DRY'
    linked=' T MESCfluxobs_run' in symbols
    if linked!=(args.build not in ('BaselineDry','BaselineGainDry','BaselineInjectionDry','BaselineInjectionLinearityDry')):raise ValueError('MESC链接状态与阶段不符')
    if (args.build in ('MescAdcDry','MescControlAdcDry'))!=(' T mesc_adc_push' in symbols):raise ValueError('真实ADC适配链接状态与阶段不符')
    if (args.build in ('MescControlPwmDry','MescBridgePwmDry','MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate','MescBridgeHoldDry','MescBridgeHold'))!=(' T mesc_adc_plan' in symbols):raise ValueError('CCR关桥适配链接状态与阶段不符')
    hot_names=('mesc_adc_push','mesc_observer_step','mesc_startup_step','mesc_input_prepare','MESCfluxobs_run')
    if args.build.startswith('MescControl') or args.build in ('MescBridgePwmDry','MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate','MescBridgeHoldDry','MescBridgeHold'):hot_names=('mesc_control_step','mesc_control_step_execution','mesc_observer_step','mesc_startup_step','mesc_input_prepare','MESCfluxobs_run')+(('mesc_adc_push',) if args.build=='MescControlAdcDry' else ())
    if args.build in ('MescControlPwmDry','MescBridgePwmDry','MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate','MescBridgeHoldDry','MescBridgeHold'):hot_names+=('mesc_adc_plan','mesc_adc_clock','foc_run_adc_irq')
    if args.build in ('MescBridgePwmDry','MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate','MescBridgeHoldDry','MescBridgeHold'):hot_names+=('mesc_bridge_step',)
    if args.build in ('MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate','MescBridgeHoldDry','MescBridgeHold'):hot_names+=('mesc_adc_can_open',)
    if args.build=='MescControlBenchDry':hot_names=('mesc_startup_step','MESCfluxobs_run','mesc_bridge_step','mesc_reference_step','memcpy')
    if args.build.startswith('MescBridgeRotate'):hot_names+=('mesc_startup_step_command','foc_run_emergency_off')
    hot_addresses={name:int(next(line.split()[0] for line in symbols.splitlines() if line.split()[-1]==name),16) for name in hot_names} if args.build in ('MescAdcDry','MescControlBenchDry','MescControlAdcDry','MescControlPwmDry','MescBridgePwmDry','MescBridgeProbeDry','MescBridgeProbe','MescBridgeRotateDry','MescBridgeRotate','MescBridgeHoldDry','MescBridgeHold') else {}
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
        stage=stage,phase_adc_dry=phase_adc_dry,phase_adc_sync=phase_adc_sync,phase_adc_dma=phase_adc_dma,phase_adc_sweep=phase_adc_sweep,hold_r101=hold_r101,hold_voltage=hold_voltage,hold_curve=hold_curve,rotate_r101=rotate_r101,rotate_600ma=rotate_600ma,hold_current_cal=hold_current_cal,gain_verify_dry=gain_verify,injection_window_dry=injection_window,adc2_linearity_dry=adc2_linearity,output_enabled=False,power_capable=live,automatic_start=False,hal_size_optimized=hal_size_optimized,mesc_linked_into_firmware=linked,mesc_hot_addresses=hot_addresses,sensorless_takeover=False,board_state='NOT_QUERIED')
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(result,ensure_ascii=False))
if __name__=='__main__':main()
