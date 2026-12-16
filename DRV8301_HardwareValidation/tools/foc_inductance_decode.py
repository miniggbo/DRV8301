"""严格解码单次关桥原始噪声记录；不把噪声统计当电感或未来误差界。"""
import argparse,hashlib,json,pathlib,statistics
FIELDS='period frame_cycle applied_period bus_mv bus_begin bus_end raw_u raw_v offset_u offset_v vdda_mv counter compare_u compare_v compare_w source applied_valid submitted_valid sign_mask'.split()
def decode(text, *, injection_window=False):
    lines=[line.strip() for line in text.splitlines() if line.strip().startswith(('INDMETA1','INDRAW1','INDEND1'))]
    if len(lines)!=258 or not lines[0].startswith('INDMETA1 ') or lines[-1]!='INDEND1 count=256':raise ValueError('缺少完整单次采集头尾或记录数量不符')
    pairs=[part.split('=',1) for part in lines[0].split()[1:]]
    if any(len(p)!=2 for p in pairs):raise ValueError('元数据格式无效')
    meta=dict(pairs)
    expected=dict(count='256',capacity='256',complete='1',reason='0',fault='0',source='1',powered='0',excitation='0',hardware_qualified='0',
        frame_clock='480000000',frame_time='SOFTWARE',trigger='2790',ready='3210',close='5820',timer_period='6000',
        gain='20',shunt_mohm='5',correction_num='10161',correction_den='10000')
    stride=1
    if injection_window:
        if meta.get('stride') not in ('2000','6000'):raise ValueError('不支持的连续采集步长')
        expected['stride']=meta['stride']
        stride=int(meta['stride'])
    if len(meta)!=len(pairs) or meta!=expected:raise ValueError('采集域、终止状态、时标或标定版本不符')
    rows=[];currents=[[],[]]
    for line in lines[1:-1]:
        parts=line.split(',')
        if parts[0]!='INDRAW1' or len(parts)!=20:raise ValueError('原始行格式无效')
        try:values=[int(x) for x in parts[1:]]
        except ValueError:raise ValueError('原始整数无效') from None
        if any(not 0<=v<=(0xffffffff if i<6 else 65535 if i<15 else 255) for i,v in enumerate(values)):raise ValueError('原始字段溢出')
        row=dict(zip(FIELDS,values));cycle=row['frame_cycle']
        if row['source']!=1 or row['submitted_valid']!=1 or row['applied_valid']!=int(bool(rows)):raise ValueError('来源或提交/更新状态不符')
        if not 4000<=row['bus_mv']<=14000 or not 2700<=row['vdda_mv']<=3600 or not 3210<=row['counter']<5820:raise ValueError('母线、参考电压或窗口无效')
        age_begin=(cycle-row['bus_begin'])&0xffffffff;age_end=(cycle-row['bus_end'])&0xffffffff
        if not 0<age_end<=age_begin<=24000:raise ValueError('母线时标过期或来自未来')
        if row['sign_mask']>63 or any((row['sign_mask']>>(2*j))&3==3 for j in range(3)):raise ValueError('电流符号分支无效')
        deltas=[row['raw_u']-row['offset_u'],row['raw_v']-row['offset_v']];deltas.append(-sum(deltas))
        if any(not 0<row[k]<65535 for k in ('raw_u','raw_v')) or max(map(abs,deltas))>3500:raise ValueError('原始ADC饱和或越过原始过流界')
        def milliamps(delta):
            value=(abs(delta)*row['vdda_mv']*10161+65535000//2)//65535000
            return -value if delta<0 else value
        current_ma=[milliamps(d) for d in deltas[:2]];current_ma.append(-sum(current_ma))
        mask=sum((1 if value>20 else 2 if value<-20 else 0)<<(2*j) for j,value in enumerate(current_ma))
        if row['sign_mask']!=mask:raise ValueError('符号分支与同帧原始电流不符')
        expected_compare=1500 if rows else 0
        if any(row[k]!=expected_compare for k in ('compare_u','compare_v','compare_w')):raise ValueError('影子CCR非固定值')
        if rows:
            previous=rows[-1];width=(cycle-previous['frame_cycle'])&0xffffffff
            if (row['period']-previous['period'])&0xffffffff!=stride or not 23800*stride<=width<=24200*stride:raise ValueError('记录间距或时标不符')
            if row['applied_period']!=row['period'] or any(row[k]!=previous[k] for k in ('offset_u','offset_v','vdda_mv')):raise ValueError('影子应用周期或校零状态改变')
        elif row['period']!=64 or row['applied_period']:raise ValueError('校零后首记录不符')
        coefficient=row['vdda_mv']/65535/(20*.005)*1.0161
        for j in range(2):currents[j].append(deltas[j]*coefficient)
        rows.append(row)
    def stats(values):
        mean=statistics.fmean(values)
        return dict(mean_ma=mean,std_ma=statistics.pstdev(values),min_ma=min(values),max_ma=max(values),
            peak_from_calibration_ma=max(map(abs,values)),max_deviation_from_sample_mean_ma=max(abs(x-mean) for x in values))
    return dict(domain='INDUCTANCE_NO_OUTPUT_NOISE',timestamp_domain='SOFTWARE_FRAME_NOT_ADC_APERTURE',metadata=meta,rows=rows,
        noise=dict(u=stats(currents[0]),v=stats(currents[1])),current_error_bound_certified=False,
        inductance_identification_allowed=False,hardware_qualified=False,apply_to_firmware=False)
def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('log',type=pathlib.Path);parser.add_argument('--output',type=pathlib.Path,required=True);args=parser.parse_args()
    if args.output.exists() or args.output.resolve()==args.log.resolve():raise ValueError('禁止覆盖已有文件')
    result=decode(args.log.read_text(encoding='utf-8'));result['input_sha256']=hashlib.sha256(args.log.read_bytes()).hexdigest()
    result['decoder_sha256']=hashlib.sha256(pathlib.Path(__file__).read_bytes()).hexdigest()
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps(result['noise'],ensure_ascii=False))
if __name__=='__main__':main()
