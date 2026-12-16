"""解码关桥后导出的 128 帧旋转记录。"""
import argparse
from bisect import bisect_left
import csv
import math
from pathlib import Path
from struct import Struct

CAPACITY = 128
SAMPLE = Struct("<II5f2h6H")
FLUX_CAPACITY = 512
FLUX_STRIDE = 16
FLUX_SAMPLE = Struct("<II3f2H")
FLUX_RESIDUAL_SAMPLE = Struct("<II3f2H5f2H")
FIELDS = ("period", "cycle", "model_alpha_v", "model_beta_v", "bus_v", "observer_ehz",
          "command_angle_rad", "delta_u", "delta_v", "ccr_u", "ccr_v", "ccr_w",
          "vdda_mv", "observer_angle_counts", "flags")


def decode(buffer, count_bytes):
    if len(buffer) != SAMPLE.size * CAPACITY or len(count_bytes) != 4:
        raise ValueError("旋转记录缓冲区或计数长度错误")
    count = int.from_bytes(count_bytes, "little")
    if not count:
        raise ValueError("无旋转记录")
    rows = []
    for sequence in range(max(0, count - CAPACITY), count):
        row = SAMPLE.unpack_from(buffer, (sequence % CAPACITY) * SAMPLE.size)
        period, cycle, alpha, beta, bus, speed, angle, du, dv, cu, cv, cw, vdda, _, flags = row
        if (not all(map(math.isfinite, (alpha, beta, bus, speed, angle))) or not 4 <= bus <= 14
                or max(abs(du), abs(dv)) > 3500 or not 2700 <= vdda <= 3600 or flags & ~7
                or (flags & 1 and flags & 4 == 0) or (flags & 2 and flags & 1 == 0)
                or (not flags & 1 and (alpha != 0 or beta != 0))
                or (flags & 4 and not all(180 <= c <= 2610 for c in (cu, cv, cw)))
                or (not flags & 4 and any((cu, cv, cw)))):
            raise ValueError(f"周期 {period} 的记录内容无效")
        if rows:
            period_gap = (period - rows[-1][0]) & 0xffffffff
            cycle_gap = (cycle - rows[-1][1]) & 0xffffffff
            if period_gap != 1 or not 23800 <= cycle_gap <= 24200:
                raise ValueError(f"周期 {period} 的记录不连续")
        rows.append(row)
    return rows


def decode_flux_path(buffer, dense_rows, count_bytes):
    formats = {fmt.size * FLUX_CAPACITY: fmt for fmt in (FLUX_SAMPLE, FLUX_RESIDUAL_SAMPLE)}
    sample = formats.get(len(buffer))
    if sample is None or len(count_bytes) != 4 or not dense_rows:
        raise ValueError("磁链轨迹缓冲区或帧计数长度错误")
    count = int.from_bytes(count_bytes, "little")
    points = (count + FLUX_STRIDE - 1) // FLUX_STRIDE
    dense_by_period = {row[0]: row for row in dense_rows}
    path = []
    matched = 0
    for slot in range(max(0, points - FLUX_CAPACITY), points):
        row = sample.unpack_from(buffer, (slot % FLUX_CAPACITY) * sample.size)
        period, cycle, alpha, beta, speed, angle, flags = row[:7]
        if sample is FLUX_RESIDUAL_SAMPLE:
            integral_a, integral_b, current_a, current_b, command, intervals, reserved = row[7:]
            if (reserved or not 0 <= intervals <= FLUX_STRIDE
                    or (not intervals and (integral_a != 0 or integral_b != 0))
                    or not all(map(math.isfinite, (integral_a, integral_b, current_a, current_b, command)))):
                raise ValueError(f"周期 {period} 的积分残差记录无效")
        if not all(map(math.isfinite, (alpha, beta, speed))) or flags & ~7:
            raise ValueError(f"周期 {period} 的磁链轨迹无效")
        if path:
            period_gap = (period - path[-1][0]) & 0xffffffff
            cycle_gap = (cycle - path[-1][1]) & 0xffffffff
            if period_gap != FLUX_STRIDE or not 23800 * FLUX_STRIDE <= cycle_gap <= 24200 * FLUX_STRIDE:
                raise ValueError(f"周期 {period} 的磁链轨迹不连续")
        if period in dense_by_period:
            dense = dense_by_period[period]
            if (cycle, speed, angle, flags) != (dense[1], dense[5], dense[-2], dense[-1]):
                raise ValueError(f"周期 {period} 的磁链轨迹与连续帧不匹配")
            if sample is FLUX_RESIDUAL_SAMPLE and command != dense[6]:
                raise ValueError(f"周期 {period} 的指令角与连续帧不匹配")
            matched += 1
        path.append(row)
    if not matched:
        raise ValueError("磁链轨迹缺少与连续帧的共同时间点")
    return path, matched


def summarize_residual_cycles(path, inductance_h=0.0000075):
    """在已到达目标频率的连续区段内，按指令角切出完整电周期。"""
    if not path or len(path[0]) != 14:
        return []
    segment = [(0.0, 0.0, 0.0, 0.0, path[0][9], path[0][10])]
    for preceding, point in zip(path, path[1:]):
        dt = ((point[1] - preceding[1]) & 0xffffffff) / 480e6
        phase = math.remainder(point[11] - preceding[11], math.tau)
        elapsed_hz = phase / (math.tau * dt)
        if not (preceding[6] & 1 and point[6] & 1 and point[12] == FLUX_STRIDE and 4.95 <= elapsed_hz <= 5.05):
            segment = [(0.0, 0.0, 0.0, 0.0, point[9], point[10])]
            continue
        angle, time, integrated_a, integrated_b, _, _ = segment[-1]
        segment.append((angle + phase, time + dt, integrated_a + point[7], integrated_b + point[8],
                        point[9], point[10]))

    phase_values = [row[0] for row in segment]
    cycles = []
    origin = segment[0]
    for cycle in range(1, len(segment)):
        target = cycle * math.tau
        if target > phase_values[-1]:
            break
        index = bisect_left(phase_values, target)
        left, right = segment[index - 1], segment[index]
        ratio = (target - left[0]) / (right[0] - left[0])
        boundary = tuple(a + (b - a) * ratio for a, b in zip(left, right))
        duration = boundary[1] - origin[1]
        mean_a = (boundary[2] - origin[2] - inductance_h * (boundary[4] - origin[4])) / duration
        mean_b = (boundary[3] - origin[3] - inductance_h * (boundary[5] - origin[5])) / duration
        cycles.append(dict(cycle=cycle, duration_ms=duration * 1000, model_residual_ab_mv=[mean_a * 1000, mean_b * 1000],
                           reference="COMMAND_ANGLE"))
        origin = boundary
    return cycles


def decode_stop_marker(data, rows, count_bytes):
    if len(data) != 24 or len(count_bytes) != 4 or not rows:
        raise ValueError("停机标记、帧记录或计数长度错误")
    valid, reason, stop_period, marked_count, before, after = Struct("<6I").unpack(data)
    if valid != 1 or marked_count != int.from_bytes(count_bytes, "little"):
        raise ValueError("缺少有效停机标记或与当前记录不同步")
    period, cycle = rows[-1][:2]
    period_offset = (stop_period - period) & 0xffffffff
    before_offset = (before - cycle) & 0xffffffff
    bracket = (after - before) & 0xffffffff
    after_offset = before_offset + bracket
    if period_offset >= 2**31 or not 0 < bracket or after_offset >= 2**31:
        raise ValueError("停机标记时序无效")
    return dict(reason=reason, stop_period=stop_period, recorded_frames=marked_count,
                last_frame_period=period, periods_after_last_record=period_offset,
                edge_before_dwt=before, edge_after_dwt=after, edge_bracket_cycles=bracket,
                edge_after_last_record_cycles=[before_offset, after_offset])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("samples", type=Path)
    parser.add_argument("count", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    try:
        rows = decode(args.samples.read_bytes(), args.count.read_bytes())
    except ValueError as exc:
        parser.error(str(exc))
    with args.output.open("x", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(FIELDS)
        writer.writerows(rows)


if __name__ == "__main__":
    main()
