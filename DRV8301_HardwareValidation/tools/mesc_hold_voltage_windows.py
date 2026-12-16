"""解码停桥后导出的定角样本，计算六段模型电压。"""
import argparse
import json
import math
from pathlib import Path
from statistics import fmean
from struct import Struct

SAMPLE = Struct("<IIf3h3H")


def summarize(data, count):
    if count != 750 or len(data) != count * SAMPLE.size:
        raise ValueError("稳定窗口记录不完整")
    windows = [[] for _ in range(6)]
    for index, row in enumerate(SAMPLE.iter_unpack(data)):
        frame, cycles, bus, iu, iv, iw, cu, cv, cw = row
        if (frame != 10000 + 32 * index or not 23800 <= cycles <= 24200
                or not math.isfinite(bus) or not 4 <= bus <= 14
                or iu + iv + iw != 0 or max(abs(iu), abs(iv), abs(iw)) > 2000
                or not all(180 <= c <= 2610 for c in (cu, cv, cw))):
            raise ValueError(f"第 {index} 个记录不符")
        soft_u = min(1, max(-1, iu / 200))
        soft_v = min(1, max(-1, iv / 200))
        scale = 4 * bus / cycles
        windows[index // 125].append((*row[2:], (cu - cv) * scale,
                                      (cu - cv - 60 * (soft_u - soft_v)) * scale))
    fields = ("bus_v", "u_ma", "v_ma", "w_ma", "ccr_u", "ccr_v", "ccr_w", "uv_ideal_v", "uv_model_v")
    return [dict(begin_ms=500 + 200 * i, end_ms=700 + 200 * i, samples=len(rows),
                 **dict(zip(fields, map(fmean, zip(*rows)))))
            for i, rows in enumerate(windows)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("samples", type=Path)
    parser.add_argument("count", type=Path)
    args = parser.parse_args()
    counter = args.count.read_bytes()
    if len(counter) != 4:
        raise ValueError("计数记录长度错误")
    print(json.dumps(summarize(args.samples.read_bytes(), int.from_bytes(counter, "little")), indent=2))


if __name__ == "__main__":
    main()
