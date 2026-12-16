"""解析定角样本并用同期 2110 读数对照 U−V 周期平均电压。"""
import argparse
import json
from pathlib import Path
import re

from mesc_phase_period_average import average, TICKS


def decode(text, edges, reference_mv, u_scale, v_scale, delay_ticks):
    done = re.search(r'HOLDUV DONE points=(\d+) dma_samples=(\d+) bad=(\d+) vdda_mv=(\d+)', text)
    if not done:
        raise ValueError('缺少定角电压结果')
    points, dma, bad, vdda = map(int, done.groups())
    rows = [tuple(map(int, m.groups())) for m in re.finditer(
        r'(?m)^HOLDUV ROW (\d+) (\d+) (\d+) (\d+) (\d+) (\d+)', text)]
    if bad or len(rows) != points or points != 64 or not 2700 <= vdda <= 3600:
        raise ValueError('采集异常或不完整')
    lsb = vdda * (168.0 / 18.0) / 65535.0
    data = []
    total = 0
    for i, (index, compare, begin, end, u, v) in enumerate(rows):
        count = end-begin
        if (index != i or not 10000 <= begin < end <= dma or
                (i and begin < rows[i-1][3]) or not 0 <= max(u, v) <= 65535*count):
            raise ValueError(f'采样区间 {i} 无效')
        data.append(((compare+delay_ticks) % TICKS, u/count*lsb*u_scale,
                     v/count*lsb*v_scale, v/count*lsb*v_scale))
        total += count
    gap = (1850+delay_ticks,3420+delay_ticks)
    result = average(sorted(data), gap, edges, [17.0714]*3)
    measured = result['uv_mean_mv']
    return dict(board_adc_uv_mean_mv=measured, reference_2110_mv=reference_mv,
                residual_mv=measured-reference_mv, phase_points=points, samples=total,
                vdda_mv=vdda, sample_delay_ticks=delay_ticks, divider_scale='NOMINAL' if u_scale==v_scale==1 else 'USER_CALIBRATED')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    parser.add_argument('--edges', type=int, nargs='+', required=True, help='须确认缺口之间无实际开关沿')
    parser.add_argument('--reference-mv', type=float, required=True, help='同一稳定段的 2110 均值')
    parser.add_argument('--u-scale', type=float, default=1.0)
    parser.add_argument('--v-scale', type=float, default=1.0)
    parser.add_argument('--delay-ticks', type=int, required=True, help='经过校验的触发到电压采样孔径偏移')
    args = parser.parse_args()
    print(json.dumps(decode(args.log.read_text(encoding='utf-8'), args.edges, args.reference_mv,
                            args.u_scale, args.v_scale, args.delay_ticks), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
