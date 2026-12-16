"""用实际固件观测核心离线比较模型电压和同步实测线电压。"""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
VENDOR = ROOT / 'third_party/MESC_Firmware/MESC_Common'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path, help='连续 PWM 区间的配对 CSV')
    parser.add_argument('output', type=Path, help='每帧估角、估速及资格的 CSV')
    parser.add_argument('--initial-angle-counts', type=int, default=0, help='两路共用的 16 位电角初值')
    args = parser.parse_args()
    if not 0 <= args.initial_angle_counts <= 65535:
        parser.error('初始电角超出范围')
    if args.output.exists():
        parser.error('禁止覆盖现有输出')
    with tempfile.TemporaryDirectory() as directory:
        folder = Path(directory)
        math_source = folder / 'math.c'
        executable = folder / 'replay.exe'
        csv = folder / 'result.csv'
        subprocess.run([sys.executable, str(ROOT / 'tools/mesc_extract_math.py'),
                        '--source', str(VENDOR / 'Src/MESCfoc.c'), '--output', str(math_source)], check=True)
        sources = [ROOT / 'tools/mesc_voltage_replay.c',
                   *(ROOT / 'Core/Src' / name for name in
                     ('mesc_input.c', 'mesc_observer.c', 'motor_current_frame.c')),
                   VENDOR / 'Src/MESCfluxobs.c', math_source]
        subprocess.run(['gcc', '-std=gnu11', '-O3', '-flto', '-DMESC_ADC_DRY=1',
                        '-DUSE_CLAMPED_OBSERVER_CENTERING', '-I', str(ROOT / 'tests/mesc_host'),
                        '-I', str(ROOT / 'Core/Inc'), '-I', str(VENDOR / 'Inc'),
                        *map(str, sources), '-lm', '-o', str(executable)], check=True)
        with args.input.open('rb') as source, csv.open('wb') as output:
            subprocess.run([str(executable), str(args.initial_angle_counts)], stdin=source, stdout=output, check=True)
        with args.output.open('xb') as output:
            output.write(csv.read_bytes())


if __name__ == '__main__':
    main()
