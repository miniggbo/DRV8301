"""将已同步到 DWT 时基的两路线电压积分成可回放的区间均值。"""
import argparse
from bisect import bisect_left, bisect_right
import csv
from decimal import Decimal, InvalidOperation
import math
from pathlib import Path

FRAME_FIELDS = ("period", "cycle", "vdda_mv", "delta_u", "delta_v", "model_alpha_v", "model_beta_v")
SCOPE_FIELDS = ("cycle_unwrapped", "uv_v", "vw_v")
SCOPE_TIME_FIELDS = ("time_s", "uv_v", "vw_v")
REPLAY_FIELDS = (*FRAME_FIELDS, "measured_uv_v", "measured_vw_v")
COUNTER_MASK = (1 << 32) - 1


def read_rows(path, fields):
    with path.open(encoding="utf-8-sig", newline="") as handle:
        reader = csv.reader(handle)
        if tuple(next(reader, ())) != fields:
            raise ValueError(f"{path.name} 的表头不符")
        for row in reader:
            if len(row) != len(fields):
                raise ValueError(f"{path.name} 第 {reader.line_num} 行列数不符")
            yield row


def align_scope_times(scope, trigger_cycle, trigger_time, cycles_per_second):
    """使用同次触发锚点和已校准时钟比例，不外推触发路径延迟。"""
    if trigger_cycle < 0 or not trigger_time.is_finite() or not cycles_per_second.is_finite() or cycles_per_second <= 0:
        raise ValueError("电压采集的触发锚点或时钟比例无效")
    for time_s, uv_v, vw_v in scope:
        time = Decimal(time_s)
        if not time.is_finite():
            raise ValueError("示波器采样时刻无效")
        cycle = trigger_cycle + round((time - trigger_time) * cycles_per_second)
        yield cycle, uv_v, vw_v


def interval_means(frames, scope, first_cycle, max_gap):
    if first_cycle < 0 or max_gap <= 0:
        raise ValueError("首帧展开时标或最大采样间隔无效")
    samples = [(int(cycle), float(uv), float(vw)) for cycle, uv, vw in scope]
    ticks = [cycle for cycle, _, _ in samples]
    if len(ticks) < 2 or any(a >= b for a, b in zip(ticks, ticks[1:])):
        raise ValueError("线电压采样时标必须严格递增")
    if any(not (math.isfinite(uv) and math.isfinite(vw)) for _, uv, vw in samples):
        raise ValueError("线电压含无效数值")

    def voltage_at(tick):
        index = bisect_left(ticks, tick)
        if ticks[index] == tick:
            return samples[index][1:]
        before, after = samples[index - 1], samples[index]
        fraction = (tick - before[0]) / (after[0] - before[0])
        return tuple(a + (b - a) * fraction for a, b in zip(before[1:], after[1:]))

    output = []
    previous_period = previous_cycle = None
    begin = first_cycle
    for row in frames:
        period, cycle = map(int, row[:2])
        if not (0 <= period <= COUNTER_MASK and 0 <= cycle <= COUNTER_MASK):
            raise ValueError("周期号或 DWT 值不在 32 位范围")
        if previous_period is None:
            if cycle != (first_cycle & COUNTER_MASK):
                raise ValueError("首帧展开时标与 DWT 低 32 位不匹配")
            output.append((*row, 0.0, 0.0))
        else:
            length = (cycle - previous_cycle) & COUNTER_MASK
            if ((period - previous_period) & COUNTER_MASK) != 1 or not 23800 <= length <= 24200:
                raise ValueError(f"周期 {period} 的电流帧缺失或间隔不符")
            end = begin + length
            if begin < ticks[0] or end > ticks[-1]:
                raise ValueError(f"周期 {period} 缺少覆盖区间两端的电压采样")
            left, right = bisect_right(ticks, begin) - 1, bisect_left(ticks, end)
            if any(ticks[k + 1] - ticks[k] > max_gap for k in range(left, right)):
                raise ValueError(f"周期 {period} 的电压采样存在过大缺口")
            points = [(begin, *voltage_at(begin)), *samples[left + 1:right], (end, *voltage_at(end))]
            means = tuple(math.fsum((b[0] - a[0]) * (a[leg] + b[leg]) * 0.5
                                    for a, b in zip(points, points[1:])) / length for leg in (1, 2))
            output.append((*row, *means))
            begin = end
        previous_period, previous_cycle = period, cycle
    if len(output) < 2:
        raise ValueError("至少需要两帧连续电流数据")
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frames", type=Path, help="固件保存的已配对电流和模型电压")
    parser.add_argument("scope", type=Path, help="同步线电压采样，可使用展开 DWT 时标或示波器时间")
    parser.add_argument("output", type=Path, help="供 mesc_voltage_replay.py 读取的 CSV")
    parser.add_argument("--first-cycle", type=int, required=True, help="首帧电流采样的展开 DWT 时标")
    parser.add_argument("--max-gap-cycles", type=int, required=True, help="依据采集配置验证的最大插值间隔")
    parser.add_argument("--trigger-cycle", type=int, help="与示波器触发标记对应的展开 DWT 时标")
    parser.add_argument("--trigger-time-s", type=Decimal, help="同一标记在示波器时间轴上的时间")
    parser.add_argument("--cycles-per-second", type=Decimal, help="经校准的示波器时间到 DWT 周期比例")
    args = parser.parse_args()
    anchor = (args.trigger_cycle, args.trigger_time_s, args.cycles_per_second)
    try:
        if all(value is None for value in anchor):
            scope = read_rows(args.scope, SCOPE_FIELDS)
        elif any(value is None for value in anchor):
            raise ValueError("示波器时间模式必须提供完整触发锚点和时钟比例")
        else:
            scope = align_scope_times(read_rows(args.scope, SCOPE_TIME_FIELDS), *anchor)
        rows = interval_means(read_rows(args.frames, FRAME_FIELDS), scope, args.first_cycle, args.max_gap_cycles)
    except (ValueError, InvalidOperation) as exc:
        parser.error(str(exc))
    with args.output.open("x", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(REPLAY_FIELDS)
        writer.writerows(rows)


if __name__ == "__main__":
    main()
