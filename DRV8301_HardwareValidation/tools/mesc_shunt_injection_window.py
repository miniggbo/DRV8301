"""采集一次 25.6 秒关桥注流窗口，独立注流由现场人员控制。"""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import subprocess

import serial

from foc_inductance_decode import decode
import mesc_bridge_probe_run as board


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("revision", type=int)
    parser.add_argument("--flash", action="store_true")
    parser.add_argument("--adc2-linearity", action="store_true")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    evidence = root / "evidence"
    prefix = f"mesc-shunt-window-v-phase-v{args.revision}"
    target = evidence / f"{prefix}-result.json"
    log = evidence / f"{prefix}-boot.txt"
    if target.exists() or log.exists():
        raise ValueError("该记录编号已使用")
    board.hardware.PREFIX = prefix
    if args.adc2_linearity:
        audit_path, build = "mesc-shunt-window-adc2-linearity-audit-v1.json", "BaselineInjectionLinearityDry"
    else:
        audit_path, build = "mesc-shunt-window-dry-audit-v2.json", "BaselineInjectionDry"
    audit = json.loads((evidence / audit_path).read_text(encoding="utf-8"))
    elf = root / "build" / build / "DRV8301_HardwareValidation.elf"
    if (audit.get("power_capable") is not False or audit.get("injection_window_dry") is not True
            or bool(audit.get("adc2_linearity_dry")) != args.adc2_linearity
            or hashlib.sha256(elf.read_bytes()).hexdigest() != audit["elf_sha256"]):
        raise ValueError("缺少同一关桥连续采集固件")
    connect = ["-c", "port=SWD", f"sn={board.hardware.SN}", "mode=HOTPLUG", "freq=1000"]
    if not board.locked_snapshot(connect, "before")[0]:
        raise RuntimeError("两桥未关闭")
    expected = evidence / f"{prefix}-expected.bin"
    readback = evidence / f"{prefix}-readback.bin"
    subprocess.run([board.hardware.OBJCOPY, "-O", "binary", "--only-section=.itcm",
                    str(elf), str(expected)], check=True)
    data = bytearray()
    try:
        with serial.Serial("COM23", 115200, timeout=.2) as port:
            port.reset_input_buffer()
            try:
                if args.flash:
                    board.hardware.run("flash", ["-c", "port=SWD", f"sn={board.hardware.SN}",
                                                "mode=UR", "freq=1000", "-d", str(elf), "-v", "-rst"])
                    board.receive(port, data, b"RUN PROFILE INDUCTANCE_NOISE_DRY NO_AUTOSTART POWER_DISABLED")
                if not board.locked_snapshot(connect, "before-sample")[0]:
                    raise RuntimeError("采集前两桥未关闭")
                board.hardware.run("code-readback", connect + ["-u", "0x100", str(expected.stat().st_size), str(readback)])
                if expected.read_bytes() != readback.read_bytes():
                    raise RuntimeError("连续采集镜像读回不一致")
                board.command(port, data, "RUN1 CLEAR")
                print("PRECHECK_READY", flush=True)
                if input().strip() != "GO":
                    raise RuntimeError("未发出采样指令")
                board.command(port, data, "RUN1 INDDRY")
                start = datetime.datetime.now(datetime.timezone(datetime.timedelta(hours=8))).isoformat()
                print("CAPTURE_STARTED " + start, flush=True)
                board.receive(port, data, b"INDEND1 count=", seconds=88)
            finally:
                port.write(b"STOP\r\n")
                port.flush()
    finally:
        log.write_text(data.decode("utf-8", errors="replace"), encoding="utf-8")
        if not board.locked_snapshot(connect, "after")[0]:
            raise RuntimeError("结束时未确认两桥关闭")
    report = decode(data.decode("utf-8", errors="replace"), injection_window=True)
    report.update(elf_sha256=audit["elf_sha256"], start_time=start,
                  final_bridges_locked=True, itcm_exact_match=True, adc2_linearity_dry=args.adc2_linearity)
    target.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"已保存 {len(report['rows'])} 个样本，两桥关闭", flush=True)


if __name__ == "__main__":
    main()
