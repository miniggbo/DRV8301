"""只读历史文件并在主机回放执行电压模型，不访问硬件、不修改固件。"""
import hashlib,itertools,json,math,pathlib,re,subprocess,tempfile
from elftools.elf.elffile import ELFFile
ROOT=pathlib.Path(__file__).resolve().parents[1]
EVIDENCE=ROOT/'evidence'
def plain(kind):
    while kind.tag in ('DW_TAG_typedef','DW_TAG_const_type','DW_TAG_volatile_type'):
        kind=kind.get_DIE_from_attribute('DW_AT_type')
    return kind
def frozen(version):
    import struct
    prefix=EVIDENCE/f'mesc-bridge-probe-live-board-{version}'
    with prefix.with_suffix('.elf').open('rb') as stream:
        elf=ELFFile(stream);symbol=next(x for x in elf.get_section_by_name('.symtab').iter_symbols() if x.name=='bridge')
        log=pathlib.Path(str(prefix)+'-state-read.txt').read_text(encoding='utf-8',errors='replace')
        capture=int(re.search(r'Address:\s*:\s*(0x[0-9A-Fa-f]+)',log)[1],16)
        raw=pathlib.Path(str(prefix)+'-state.bin').read_bytes();base=symbol['st_value']-capture
        assert 0<=base and base+symbol['st_size']<=len(raw),'桥状态不在保存的RAM区间内'
        dwarf=elf.get_dwarf_info()
        variable=next(x for cu in dwarf.iter_CUs() for x in cu.iter_DIEs() if x.tag=='DW_TAG_variable' and x.attributes.get('DW_AT_name') and x.attributes['DW_AT_name'].value==b'bridge')
        kind=variable.get_DIE_from_attribute('DW_AT_type')
        def get(path):
            offset=base;t=kind
            for name in path.split('.'):
                t=plain(t);field=next(x for x in t.iter_children() if x.tag=='DW_TAG_member' and x.attributes['DW_AT_name'].value.decode()==name)
                offset+=field.attributes['DW_AT_data_member_location'].value;t=field.get_DIE_from_attribute('DW_AT_type')
            t=plain(t);count=1
            if t.tag=='DW_TAG_array_type':
                count=next(t.iter_children()).attributes['DW_AT_upper_bound'].value+1;t=plain(t.get_DIE_from_attribute('DW_AT_type'))
            size=t.attributes['DW_AT_byte_size'].value;floating=t.attributes.get('DW_AT_encoding') and t.attributes['DW_AT_encoding'].value==4
            values=[struct.unpack('<f',raw[offset+i*size:offset+(i+1)*size])[0] if floating else int.from_bytes(raw[offset+i*size:offset+(i+1)*size],'little') for i in range(count)]
            return values if count>1 else values[0]
        result={name:get('control.execution.previous.'+name) for name in ('compare','current','bus_v','counter')}
        result['modeled_deadtime_ticks']=get('control.execution.config.deadtime_ticks')
        result['elf_sha256']=hashlib.sha256(prefix.with_suffix('.elf').read_bytes()).hexdigest()
        assert all(180<=x<=2610 for x in result['compare']) and 4<=result['bus_v']<=14
        assert all(math.isfinite(x) and abs(x)<=2 for x in result['current'])
        return result
def ideal(case,deadtime):
    # 相邻响应点均在共同低区，区间只包含当前周期的完整高脉冲。
    ticks=[c-deadtime*(1 if i>.02 else -1 if i<-.02 else 0) for c,i in zip(case['compare'],case['current'])]
    poles=[case['bus_v']*x/6000 for x in ticks];mean=sum(poles)/3
    return poles[0]-mean,(poles[1]-poles[2])/math.sqrt(3)
def replay(cases):
    source=['#include "motor_pwm_execution.h"\n#include <assert.h>\n#include <stdio.h>\nint main(void){']
    for case,deadtime in cases:
        compare=','.join(map(str,case['compare']));current=','.join(f'{x:.10f}f' for x in case['current'])
        source.append('''{
 motor_pwm_execution_t s;motor_pwm_voltage_output_t out;
 const motor_pwm_execution_config_t c={6000,4,2790,3210,5820,180,%d,200,24000,4,14,.02f};
 assert(motor_pwm_execution_init(&s,&c));
 motor_pwm_execution_input_t in={.period=1,.cycle=24000,.command_period=1,.bus_begin=23900,.bus_end=23950,
 .counter=3300,.compare={%s},.current={%s},.bus_v=%.10ff,
 .source=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL,.valid=true,.bus_valid=true,.submission_confirmed=true,
 .update_observed=true,.bridge_enabled=true,.bridge_continuous=true};
 assert(motor_pwm_execution_step_prepared(&s,&in,&out)==MOTOR_PWM_EXECUTION_WARMUP);
 in.period=in.command_period=2;in.cycle+=24000;in.bus_begin+=24000;in.bus_end+=24000;
 assert(motor_pwm_execution_step_prepared(&s,&in,&out)==MOTOR_PWM_EXECUTION_READY);
 printf("%%.9g %%.9g\\n",out.alpha,out.beta);
}'''%(deadtime,compare,current,case['bus_v']))
    source.append('return 0;}');outputs={}
    folder=ROOT/'build/host-tests';folder.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=folder) as temporary:
        path=pathlib.Path(temporary);code=path/'replay.c';code.write_text('\n'.join(source),encoding='utf-8')
        for flags in (['-O0'],['-O2'],['-O3','-flto']):
            exe=path/'replay.exe';command=['gcc','-std=gnu11',*flags,'-Wall','-Wextra','-Werror','-I',str(ROOT/'Core/Inc'),str(code),str(ROOT/'Core/Src/motor_pwm_execution.c'),'-lm','-o',str(exe)]
            subprocess.run(command,check=True,capture_output=True)
            rows=[list(map(float,line.split())) for line in subprocess.check_output([str(exe)],text=True).splitlines()]
            assert len(rows)==len(cases)
            for row,(case,deadtime) in zip(rows,cases):
                assert max(abs(a-b) for a,b in zip(row,ideal(case,deadtime)))<2e-6
            outputs[' '.join(flags)]=rows
    return outputs
def main():
    inputs={version:frozen(version) for version in ('v3','v5')}
    cases=[(case,dt) for case in inputs.values() for dt in (0,60)]
    sensitivity=[]
    for errors in itertools.product((-.005,0,.005),repeat=2):
        case=dict(inputs['v3']);i=case['current'];case['current']=[i[0]+errors[0],i[1]+errors[1],i[2]-sum(errors)]
        cases.append((case,60));sensitivity.append(ideal(case,60))
    native=replay(cases);rows=native['-O2'];results={}
    for index,(version,case) in enumerate(inputs.items()):
        raw,compensated=rows[index*2:index*2+2];ri=case['current'][0]*.2421
        results[version]={'raw_alpha_v':raw[0],'nominal_compensated_alpha_v':compensated[0],'ri_alpha_v':ri,
            'raw_minus_ri_alpha_v':raw[0]-ri,'nominal_minus_ri_alpha_v':compensated[0]-ri}
    assert results['v3']['nominal_compensated_alpha_v']<0<results['v3']['raw_alpha_v']
    assert abs(results['v5']['nominal_minus_ri_alpha_v'])<.02 and results['v5']['raw_minus_ri_alpha_v']>.12
    report={'hardware_accessed':False,'firmware_modified':False,'frozen_inputs':inputs,'results':results,
        'native_optimizations':list(native),'native_cases_per_optimization':len(cases),
        'hypothetical_noise_a':.005,'hypothetical_noise_note':'灵敏度假设，不是实测噪声；保持三相电流和为零',
        'v3_compensated_alpha_span_v':max(x[0] for x in sensitivity)-min(x[0] for x in sensitivity),
        'limitations':['两帧不是同一电流条件，不能用差值辨识真实死区或器件压降','缺少完整电流导数及实际转速，V-Ri不是已证实反电动势','未补偿模型通过200ms不等于无感估角准确','不修改原保护、不授予通桥或接管资格']}
    target=EVIDENCE/'mesc-probe-voltage-review-2026-12-07.json';target.write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(report,ensure_ascii=False,indent=2))
if __name__=='__main__':main()
