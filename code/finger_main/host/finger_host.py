#!/usr/bin/env python3
"""
finger_host.py — Mglove 食指力反馈上位机

串口连接 → TELEM 解析 → 交互 REPL + CSV 记录

用法:
  python finger_host.py COM6 115200              # 交互 REPL
  python finger_host.py COM6 115200 --csv out.csv # 记录到 CSV
  python finger_host.py COM6 115200 --auto        # 自动模式 (不进入 REPL)
  python finger_host.py COM6 115200 --calibration calibration.json

依赖: pyserial (已安装在项目 .venv 中)
"""

import argparse
import csv
import re
import time
from pathlib import Path

import serial

from joint_calibration import JointCalibration, JointCalibrationError

# =====================================================================
# 遥测解析
# =====================================================================

# 匹配 TELEM 行: T <ms> <name> p=<raw> d=<deg> td=<total> s=<str> tq=<0|1> cur=<mA> ...
_TELEM_HEAD = re.compile(r"^T\s+(\d+)\s+(.*)$")
_KV = re.compile(r"([a-z_][a-z0-9_]*)=([-+]?\d*\.?\d+)")


def parse_telem_line(line: str) -> dict | None:
    """解析单行遥测, 返回 dict 或 None (非遥测行)."""
    m = _TELEM_HEAD.match(line.strip())
    if not m:
        return None

    ts_ms = int(m.group(1))
    rest = m.group(2)

    record: dict = {"ts": ts_ms}
    current_name: str | None = None

    # 按空白分隔 token, 区分 name 标记 vs key=value
    for token in rest.split():
        if "=" in token:
            for k, v in _KV.findall(token):
                key = f"{current_name}_{k}" if current_name else k
                try:
                    record[key] = float(v) if "." in v or k in ("d", "td", "s") else int(v)
                except ValueError:
                    record[key] = v
        else:
            # name 标记 (非 key=value 的 token)
            current_name = token

    return record


def print_telem(record: dict, calibrated: bool = False) -> None:
    """友好打印一行遥测."""
    ts = record.get("ts", 0)
    parts = [f"[{ts:>8}ms]"]
    for joint in ("pip_flex", "mcp_abd", "mcp_flex"):
        raw = record.get(f"{joint}_p", "?")
        deg = record.get(f"{joint}_d", "?")
        total = record.get(f"{joint}_td", "?")
        strength = record.get(f"{joint}_s", "?")
        tq = record.get(f"{joint}_tq", "?")
        cur = record.get(f"{joint}_cur", "?")
        joint_deg = record.get(f"{joint}_joint_deg")
        calibrated_text = "" if not calibrated else f" joint={joint_deg if joint_deg is not None else 'OUT'}"
        parts.append(
            f"{joint}: raw={raw} deg={deg} total={total}{calibrated_text} str={strength} tq={tq} cur={cur}"
        )
    print(" | ".join(parts))


# =====================================================================
# CSV 记录
# =====================================================================

class CsvRecorder:
    """将遥测记录写入 CSV 文件."""

    def __init__(self, path: Path):
        self._file = path.open("w", newline="", encoding="utf-8")
        self._writer = None
        self._fieldnames: list[str] = []
        print(f"[记录] CSV: {path}")

    def write(self, record: dict) -> None:
        if self._writer is None:
            # 首行: 确定列名
            self._fieldnames = sorted(record.keys())
            self._writer = csv.DictWriter(self._file, fieldnames=self._fieldnames)
            self._writer.writeheader()
        self._writer.writerow(record)
        self._file.flush()

    def close(self) -> None:
        self._file.close()


# =====================================================================
# 串口行迭代器
# =====================================================================

def serial_lines(ser: serial.Serial):
    """生成器: 从串口逐行读取."""
    buf = b""
    while True:
        chunk = ser.read(ser.in_waiting or 1)
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            try:
                yield line.decode("utf-8", errors="replace").strip()
            except Exception:
                pass


# =====================================================================
# 交互 REPL
# =====================================================================

def repl(ser: serial.Serial, calibration: JointCalibration | None = None) -> None:
    """交互式命令 REPL."""
    import threading

    print("输入命令 (h=帮助, q=退出):")
    print("  m force/free/position  — 切换模式")
    print("  s <joint> <0-100>      — 设定力度")
    print("  a <joint> [deg]        — 设定锚点")
    print("  p <joint> <deg>        — 位置目标")
    print("  z [joint]              — 重置角度")
    print("  t 0/1                  — 遥测开关")
    print("  T <ms>                 — 遥测周期")
    print("  !                      — 重新扫描总线")
    print("  ?                      — 状态快照")
    print()

    stop = threading.Event()
    last_warning_time: dict[str, float] = {}

    def augment(record: dict) -> None:
        if calibration is None:
            return
        for warning in calibration.augment_record(record):
            key = warning.split()[0]
            now = time.monotonic()
            if now - last_warning_time.get(key, 0.0) >= 5.0:
                print(f"[标定警告] {warning}")
                last_warning_time[key] = now

    def reader_thread():
        for line in serial_lines(ser):
            record = parse_telem_line(line)
            if record:
                augment(record)
                print_telem(record, calibrated=calibration is not None)
            else:
                print(f"< {line}")

    t = threading.Thread(target=reader_thread, daemon=True)
    t.start()

    try:
        while True:
            try:
                cmd = input("> ").strip()
            except (EOFError, KeyboardInterrupt):
                print("\n[退出]")
                break

            if not cmd:
                continue
            if cmd.lower() in ("q", "quit", "exit"):
                break

            # 发送命令
            ser.write((cmd + "\n").encode("utf-8"))
            time.sleep(0.05)   # 给 Arduino 一点响应时间
    finally:
        stop.set()
        ser.close()


# =====================================================================
# 主函数
# =====================================================================

def main() -> None:
    parser = argparse.ArgumentParser(description="Mglove finger_main host")
    parser.add_argument("port", help="串口号, 如 COM6")
    parser.add_argument("baud", type=int, nargs="?", default=115200, help="波特率 (默认 115200)")
    parser.add_argument("--csv", type=Path, help="CSV 输出路径")
    parser.add_argument("--auto", action="store_true", help="自动模式: 只打印遥测, 不进入 REPL")
    parser.add_argument("--init", action="append", default=[], help="启动时发送的初始化命令 (可重复)")
    parser.add_argument("--calibration", type=Path, help="视觉连杆标定 JSON（只增加关节角显示/CSV）")
    parser.add_argument("--allow-unverified", action="store_true", help="允许读取尚未通过连续验证的标定文件")
    args = parser.parse_args()

    calibration = None
    if args.calibration:
        try:
            calibration = JointCalibration.from_path(args.calibration, allow_unverified=args.allow_unverified)
        except JointCalibrationError as exc:
            parser.error(str(exc))
        state = "accepted" if calibration.accepted else "UNVERIFIED"
        print(f"[标定] {args.calibration} ({state})")

    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    print(f"[连接] {args.port} @ {args.baud}")

    # 发送初始化命令
    for cmd in args.init:
        ser.write((cmd + "\n").encode("utf-8"))
        time.sleep(0.1)
        print(f"[init] {cmd}")

    recorder = CsvRecorder(args.csv) if args.csv else None

    try:
        if args.auto:
            last_warning_time: dict[str, float] = {}
            # 自动模式
            for line in serial_lines(ser):
                record = parse_telem_line(line)
                if record:
                    if calibration is not None:
                        for warning in calibration.augment_record(record):
                            key = warning.split()[0]
                            now = time.monotonic()
                            if now - last_warning_time.get(key, 0.0) >= 5.0:
                                print(f"[标定警告] {warning}")
                                last_warning_time[key] = now
                    print_telem(record, calibrated=calibration is not None)
                    if recorder:
                        recorder.write(record)
                else:
                    print(line)
        else:
            # 交互模式 (后台线程读遥测 + 前台 REPL)
            repl(ser, calibration=calibration)
    except KeyboardInterrupt:
        print("\n[中断]")
    finally:
        if recorder:
            recorder.close()
        if ser.is_open:
            ser.close()
        print("[断开]")


if __name__ == "__main__":
    main()
