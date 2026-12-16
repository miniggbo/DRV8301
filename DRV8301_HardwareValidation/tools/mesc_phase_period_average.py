"""对有已知无边沿缺口的重复 PWM 周期做相电压积分。"""
import argparse
import csv
import json
import math
from pathlib import Path

TICKS = 6000
TICK_US = 1.0 / 120.0
HEADER = ('counter', 'u_mv', 'v_mv', 'w_mv')


def average(rows, gap, edges, tau):
    """时间戳须已经按各通道的 ADC 孔径对齐。"""
    if len(rows) < 3 or not all(len(row) == 4 for row in rows):
        raise ValueError('缺少三相同步样本')
    if not all(math.isfinite(x) for row in rows for x in row):
        raise ValueError('样本含非有限数值')
    if not 0 <= rows[0][0] < rows[-1][0] < TICKS or any(
        b[0] <= a[0] for a, b in zip(rows, rows[1:])
    ):
        raise ValueError('采样相位顺序或周期范围错误')
    if not edges or any(not 0 <= edge < TICKS for edge in edges):
        raise ValueError('缺少已确认的开关边沿')
    if any(not math.isfinite(x) or x <= 0 for x in tau):
        raise ValueError('滤波时间常数不合法')
    if not rows[0][0] < gap[0] < gap[1] < rows[-1][0] or any(
        gap[0] <= edge <= gap[1] for edge in edges
    ):
        raise ValueError('缺口未被采样包围或其间存在开关边沿')

    integral = [0.0, 0.0, 0.0]
    intervals = zip(rows, rows[1:] + [(rows[0][0] + TICKS, *rows[0][1:])])
    repaired = 0
    for a, b in intervals:
        span = b[0] - a[0]
        repair = a[0] <= gap[0] and b[0] >= gap[1]
        if repair:
            if any(a[0] <= edge <= b[0] for edge in edges):
                raise ValueError('用于插值的实测边界之间存在开关边沿')
            repaired += 1
        elif span > 150:
            raise ValueError('存在未申报的采样缺口')
        for axis, tc in enumerate(tau):
            start, end = a[axis+1], b[axis+1]
            if repair:
                ratio = span*TICK_US/tc
                weight = -1.0/math.expm1(-ratio)-1.0/ratio
                mid = start+(end-start)*weight
            else:
                mid = (start+end)*0.5
            integral[axis] += mid*span
    if repaired != 1:
        raise ValueError('没有找到唯一的无边沿缺口')
    u, v, w = (x/TICKS for x in integral)
    return dict(phase_mean_mv=[u,v,w], uv_mean_mv=u-v, vw_mean_mv=v-w,
                points=len(rows), repaired_intervals=repaired)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('--gap', type=int, nargs=2, default=(1850,3420))
    parser.add_argument('--edges', type=int, nargs='+', required=True,
                        help='实际开关边沿的 TIM1 计数')
    parser.add_argument('--tau-us', type=float, nargs=3, default=(17.0714,)*3)
    args = parser.parse_args()
    with args.input.open(encoding='utf-8-sig', newline='') as file:
        source = csv.reader(file)
        if tuple(next(source, ())) != HEADER:
            parser.error('表头应为 '+','.join(HEADER))
        rows = [tuple(map(float, row)) for row in source]
    print(json.dumps(average(rows, args.gap, args.edges, args.tau_us), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
