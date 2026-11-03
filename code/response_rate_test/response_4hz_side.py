#!/usr/bin/env python3
"""在已见证的侧摆保守区间内做50%摆幅、4 Hz单点探测。"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import time
from datetime import datetime
from pathlib import Path
from typing import Callable

import response_analyze
import response_capture as capture_lib


BASE_DIR = Path(__file__).resolve().parent
CONFIG_PATH = BASE_DIR / "test_config_P01_side_anchor2197_span459.json"
DOF = "side"
ROM_PERCENT = 50
PREFLIGHT_HZ = 0.50
PROBE_HZ = 4.00
PROBE_TRIALS = 3
EXPECTED_INTERVAL = (1738, 2197, 1968, 114)  # low, high, center, 50% peak amplitude
ALLOWED_TIMING_FAILURES = {"phase_lag", "nrmse"}


class OperatorCancelled(RuntimeError):
    """操作者拒绝继续；不是舵机响应失败。"""


def load_probe_config(path: Path = CONFIG_PATH) -> dict[str, object]:
    """打开串口前核实来源、固件配置和本次固定的安全区间。"""
    config = json.loads(path.read_text(encoding="utf-8"))
    if config.get("schema_version") != capture_lib.CONFIG_SCHEMA_VERSION:
        raise ValueError("配置版本不符")
    if config.get("participant") != "P01" or config.get("condition") != "assembled-bench-unworn":
        raise ValueError("本程序只接受P01无人佩戴台架配置")
    if set(config.get("dofs", {})) != {DOF} or config.get("selected_dofs") != [DOF]:
        raise ValueError("本程序只允许侧摆ID 3单轴配置")
    item = config["dofs"][DOF]
    if int(item.get("servo_id", -1)) != 3:
        raise ValueError("侧摆舵机ID必须为3")
    capture_lib.validate_firmware_profile(config)
    capture_lib.validate_decision_policy(config)
    capture_lib.validate_dof_motion_config(DOF, item)
    capture_lib.validate_source_rom_config(DOF, item, "P01")
    reanchor = item.get("manual_range_reanchor")
    if not isinstance(reanchor, dict) or reanchor.get("method") != "source_span_with_firmware_witnessed_subset":
        raise ValueError("必须使用上次固件遥测见证的侧摆保守区间")
    if float(config.get("supply_voltage_v", -1)) != 7.4:
        raise ValueError("配置供电设定值不是7.4 V")
    capture_lib.apply_selected_rom_percent(config, ROM_PERCENT)
    actual_interval = (
        int(item["low_raw"]), int(item["high_raw"]),
        int(item["center_raw"]), int(item["formal_amplitude_raw"]),
    )
    if actual_interval != EXPECTED_INTERVAL:
        raise ValueError(f"测试区间与已见证的{EXPECTED_INTERVAL}不符，拒绝运行")
    peak_speed = 2.0 * math.pi * PROBE_HZ * actual_interval[3]
    if peak_speed >= int(config["firmware"]["test_speed_raw"]):
        raise ValueError("4 Hz目标峰值速度超过固件位置命令速度设置")
    config["test_name"] = "Mglove SIDE 50% conservative interval 4 Hz single-point probe"
    config["probe_protocol"] = {
        "kind": "single_frequency_not_bandwidth_sweep",
        "frequency_hz": PROBE_HZ,
        "preflight_frequency_hz": PREFLIGHT_HZ,
        "trials": PROBE_TRIALS,
        "phase_advance_ms": 0,
        "timing_failures_are_recorded_not_ignored": True,
    }
    return config


def require_yes(prompt: str, ask: Callable[[str], str] | None = None) -> None:
    if ask is None:
        ask = input
    if not capture_lib.confirmed_yes(ask(prompt)):
        raise OperatorCancelled("操作者未确认，测试已安全取消")


def check_probe_result(record: dict[str, object], *, preflight: bool) -> None:
    """4 Hz允许时序指标超标，但任何非时序问题均停止后续运动。"""
    reasons = set(filter(None, str(record.get("failure_reasons", "")).split(";")))
    if not int(record.get("valid", 0)) or not int(record.get("firmware_completed", 0)):
        raise RuntimeError(f"运动段未安全完成: {record.get('fault') or reasons}")
    if record.get("fault") or not reasons.issubset(ALLOWED_TIMING_FAILURES):
        raise RuntimeError(f"出现非时序故障，停止后续运动: {record.get('fault') or reasons}")
    if preflight and not bool(record.get("pass")):
        raise RuntimeError(f"0.50 Hz预检未通过: {reasons}")


def execute_motion_plan(
    runner: capture_lib.ExperimentRunner,
    ask: Callable[[str], str] = input,
) -> list[dict[str, object]]:
    """只发一次0.50 Hz预检和三次4.00 Hz；不扫频、不提前指令。"""
    require_yes(
        "确认无人佩戴、绳路和限位安全，开始侧摆50%区间、0.50 Hz预检？[y/n]: ", ask,
    )
    preflight = runner.run_segment(DOF, 0, PREFLIGHT_HZ, EXPECTED_INTERVAL[3], "preflight")
    check_probe_result(preflight, preflight=True)
    require_yes(
        "确认预检方向、绳路和限位正常，开始4.00 Hz侧摆测试（最多3次）？[y/n]: ", ask,
    )
    results: list[dict[str, object]] = []
    for repetition in range(1, PROBE_TRIALS + 1):
        if repetition > 1:
            require_yes(f"前一次已断扭矩，继续第{repetition}次4.00 Hz测试？[y/n]: ", ask)
        record = runner.run_segment(DOF, repetition, PROBE_HZ, EXPECTED_INTERVAL[3], "probe")
        results.append(record)
        check_probe_result(record, preflight=False)
    return results


def _running_samples(rows: list[dict[str, str]], frequency_hz: float) -> tuple[list[float], list[float], list[float]]:
    running = [row for row in rows if int(row["st"]) == response_analyze.RUNNING_STATE]
    if not running:
        return [], [], []
    micros = response_analyze.unwrap_micros([int(row["us"]) for row in running])
    first = micros[0]
    times: list[float] = []
    targets: list[float] = []
    actuals: list[float] = []
    for row, stamp in zip(running, micros):
        t = (stamp - first) / 1_000_000.0
        if int(row["ap"]) < 0 or t < capture_lib.TRANSIENT_CYCLES / frequency_hz:
            continue
        times.append(t)
        targets.append(float(row["tp"]))
        actuals.append(float(row["ap"]))
    return times, targets, actuals


def phase_aligned_nrmse(rows: list[dict[str, str]], frequency_hz: float) -> float:
    """事后仅去除最佳固定相位差；不代表已实现实时预测补偿。"""
    times, targets, actuals = _running_samples(rows, frequency_hz)
    if len(times) < 50:
        return math.nan
    target_fit = response_analyze.fit_sine(times, targets, frequency_hz)
    actual_fit = response_analyze.fit_sine(times, actuals, frequency_hz)
    if target_fit.amplitude <= 0:
        return math.nan
    aligned = [
        target_fit.offset + target_fit.amplitude * math.sin(
            2.0 * math.pi * frequency_hz * t + actual_fit.phase_rad
        )
        for t in times
    ]
    return math.sqrt(statistics.fmean(
        (actual - target) ** 2 for actual, target in zip(actuals, aligned)
    )) / (2.0 * target_fit.amplitude)


def _write_csv(path: Path, rows: list[dict[str, object]]) -> None:
    if not rows:
        return
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def analyze_probe(run_dir: Path) -> Path:
    """离线重算原始误差与事后相位对齐误差，生成逐次曲线。"""
    config = json.loads((run_dir / "test_config.json").read_text(encoding="utf-8"))
    if config.get("probe_protocol", {}).get("frequency_hz") != PROBE_HZ:
        raise ValueError("这不是本程序采集的4 Hz探测数据")
    segments = response_analyze.read_csv(run_dir / "segments.csv")
    telemetry = response_analyze.read_csv(run_dir / "telemetry.csv")
    health = response_analyze.read_csv(run_dir / "health.csv")
    centers = config["runtime_neutral_centers_raw"]
    output = BASE_DIR / "results" / run_dir.name
    output.mkdir(parents=True, exist_ok=True)
    metrics: list[dict[str, object]] = []
    plots: list[tuple[int, list[dict[str, str]], dict[str, object]]] = []
    for segment in segments:
        key = (segment["dof"], segment["repeat"], segment["segment"])
        frames = [row for row in telemetry if (row["dof"], row["repeat"], row["segment"]) == key]
        health_rows = [row for row in health if (row["dof"], row["repeat"], row["segment"]) == key]
        frequency = float(segment["frequency_hz"])
        evaluated = response_analyze.evaluate_segment(
            frames, health_rows, frequency_hz=frequency,
            center_raw=EXPECTED_INTERVAL[2], test_servo_id=3, neutral_centers=centers,
        )
        aligned = phase_aligned_nrmse(frames, frequency)
        completed = int(segment["firmware_completed"])
        row: dict[str, object] = {
            "kind": segment["kind"],
            "trial": int(segment["repeat"]),
            "frequency_hz": frequency,
            "rom_percent": ROM_PERCENT,
            "center_raw": EXPECTED_INTERVAL[2],
            "amplitude_raw": EXPECTED_INTERVAL[3],
            "firmware_completed": completed,
            "fault": segment.get("fault", ""),
            "amplitude_ratio": evaluated["amplitude_ratio"],
            "phase_lag_deg": evaluated["phase_lag_deg"],
            "delay_ms": float(evaluated["phase_lag_deg"]) / (360.0 * frequency) * 1000.0,
            "nrmse_uncompensated": evaluated["nrmse"],
            "nrmse_phase_aligned_diagnostic": aligned,
            "dropout_pct": evaluated["dropout_pct"],
            "hold_drift_counts": evaluated["hold_drift_counts"],
            "legacy_tracking_pass": bool(evaluated["pass"]) and bool(completed),
            "failure_reasons": evaluated["failure_reasons"],
        }
        metrics.append(row)
        if segment["kind"] == "probe":
            plots.append((int(segment["repeat"]), frames, row))
    _write_csv(output / "probe_metrics.csv", metrics)
    probe_rows = [row for row in metrics if row["kind"] == "probe"]
    lines = [
        "# MCP侧摆 50% 保守区间：4 Hz单点探测\n\n",
        "本实验不执行扫频，也不声称测出了最高稳定频率。使用旧ROM跨度重新锚定的"
        "1738..2197舵机区间，中心1968、峰值半幅114格，目标1854..2082。"
        "无人佩戴，供电设定值7.4 V（未在舵机端独立测量）。\n\n",
        "**无提前指令。** 原始NRMSE逐时刻比较目标与实测；事后相位对齐NRMSE只用于"
        "估计波形变形，不能当作已实现的实时预判效果。\n\n",
        "| 试次 | 完成 | 幅值比 | 延迟 | 原始NRMSE | 相位对齐NRMSE | 故障/原因 |\n",
        "|---:|:---:|---:|---:|---:|---:|---|\n",
    ]
    for row in probe_rows:
        lines.append(
            f"| {row['trial']} | {'是' if row['firmware_completed'] else '否'} | "
            f"{float(row['amplitude_ratio']):.3f} | {float(row['delay_ms']):.1f} ms | "
            f"{float(row['nrmse_uncompensated']):.1%} | "
            f"{float(row['nrmse_phase_aligned_diagnostic']):.1%} | "
            f"{row['fault'] or row['failure_reasons'] or '无'} |\n"
        )
    complete = [row for row in probe_rows if row["firmware_completed"]]
    if complete:
        nrmse_values = [float(row["nrmse_uncompensated"]) for row in complete]
        lines.append(f"\n已完成{len(complete)}/{PROBE_TRIALS}次4 Hz运动；原始NRMSE范围 "
                     f"{min(nrmse_values):.1%}–{max(nrmse_values):.1%}。\n")
    (output / "summary.md").write_text("".join(lines), encoding="utf-8")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("未安装matplotlib：CSV和Markdown已生成，可安装依赖后运行analyze补图。")
        return output
    for trial, frames, row in plots:
        running = [
            item for item in frames
            if int(item["st"]) == response_analyze.RUNNING_STATE and int(item["ap"]) >= 0
        ]
        if not running:
            continue
        stamps = response_analyze.unwrap_micros([int(item["us"]) for item in running])
        times = [(stamp - stamps[0]) / 1_000_000.0 for stamp in stamps]
        target = [(int(item["tp"]) - EXPECTED_INTERVAL[2]) * response_analyze.DEG_PER_COUNT for item in running]
        actual = [(int(item["ap"]) - EXPECTED_INTERVAL[2]) * response_analyze.DEG_PER_COUNT for item in running]
        fig, ax = plt.subplots(figsize=(11, 4.8))
        ax.plot(times, target, label="Target", linewidth=1.6)
        ax.plot(times, actual, label="Measured encoder", linewidth=1.4)
        ax.set(title=f"SIDE 50% interval, 4.00 Hz, trial {trial} — NRMSE {float(row['nrmse_uncompensated']):.1%}",
               xlabel="Time (s)", ylabel="Servo-shaft angle from center (deg)")
        ax.grid(alpha=0.25)
        ax.legend()
        fig.tight_layout()
        fig.savefig(output / f"side_4hz_trial_{trial}.png", dpi=160)
        plt.close(fig)
    return output


def run_probe(port: str) -> Path:
    config = load_probe_config()
    low, high, center, amplitude = EXPECTED_INTERVAL
    print(
        "警告：此程序会主动驱动侧摆ID 3至4.00 Hz。仅限无人佩戴的完整台架。\n"
        f"固定区间{low}..{high}，中心{center}，50%目标{center-amplitude}..{center+amplitude}；"
        "不实施提前指令，不修改固件或EEPROM。"
    )
    require_yes(
        f"确认装配/绳路自上次见证区间后未变、Mega2560接{port}、STS3020 ID1/2/3、"
        "7.4 V稳压、物理断电可用，并允许打开串口？[y/n]: "
    )
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_name = f"response_P01_side_rom50_probe4hz_{timestamp}"
    output = BASE_DIR / "data" / "P01" / run_name
    output.mkdir(parents=True, exist_ok=False)
    config_path = output / "test_config.json"
    metadata_path = output / "metadata.json"
    config_path.write_text(json.dumps(config, ensure_ascii=False, indent=2), encoding="utf-8")
    metadata: dict[str, object] = {
        "schema_version": 1,
        "kind": "4hz_single_point_probe",
        "participant": "P01", "dof": DOF, "servo_id": 3,
        "frequency_hz": PROBE_HZ, "selected_rom_percent": ROM_PERCENT,
        "port": port, "started_at": datetime.now().astimezone().isoformat(),
        "capture_status": "running", "physical_action": True,
        "prepared_config_path": str(CONFIG_PATH),
    }
    metadata_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
    ser = None
    capture = None
    status = "failed"
    failure: BaseException | None = None
    try:
        serial = capture_lib._load_serial_module()
        ser = serial.Serial(port, 115200, timeout=0.05)
        capture = capture_lib.SerialCapture(ser, output)
        capture.start()
        time.sleep(2.0)  # Mega打开USB串口可能复位；等待安全固件重新启动
        capture.wait_firmware_ready(str(config["firmware"]["expected_banner"]), port, 115200)
        capture.send_wait("x", "OK torque_off", 5.0)
        health = capture.wait_health(3.0)
        position = int(health["p3"])
        if not low <= position <= high:
            raise RuntimeError(f"侧摆当前读数{position}不在{low}..{high}内，未使能扭矩")
        centers = capture_lib.runtime_neutral_centers(config, health)
        config["runtime_neutral_centers_raw"] = centers
        config["tested_dofs"] = [DOF]
        config_path.write_text(json.dumps(config, ensure_ascii=False, indent=2), encoding="utf-8")
        metadata["runtime_neutral_centers_raw"] = centers
        metadata["startup_side_raw"] = position
        metadata_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
        capture.start_heartbeat()
        runner = capture_lib.ExperimentRunner(capture, config, output)
        execute_motion_plan(runner)
        status = "completed"
    except (capture_lib.EmergencyStopError, OperatorCancelled, KeyboardInterrupt) as exc:
        status = "aborted"
        failure = exc
    except Exception as exc:
        failure = exc
    finally:
        if capture is not None:
            capture.close()  # 即使发生故障，也发送x关闭三轴扭矩
        if ser is not None:
            ser.close()
        metadata["capture_status"] = status
        metadata["ended_at"] = datetime.now().astimezone().isoformat()
        if failure is not None:
            metadata["failure_reason"] = str(failure)
        metadata_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
    if (output / "segments.csv").is_file():
        try:
            result_dir = analyze_probe(output)
            print(f"图表与指标: {result_dir}")
        except Exception as exc:
            print(f"原始数据已保存，但自动分析失败：{exc}；可离线运行analyze重试。")
    print(f"原始数据: {output}")
    if failure is not None:
        raise SystemExit(f"测试{status}: {failure}")
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description="P01 MCP侧摆50%保守区间4 Hz单点测试；不会扫频或提前指令")
    subparsers = parser.add_subparsers(dest="command", required=True)
    run = subparsers.add_parser("run", help="需要人工确认的真实舵机运动")
    run.add_argument("--port", required=True, help="Mega USB串口，例如COM8")
    analyze = subparsers.add_parser("analyze", help="离线重算已有4 Hz数据，不连接硬件")
    analyze.add_argument("run_dir", type=Path)
    args = parser.parse_args()
    if args.command == "run":
        run_probe(args.port)
    else:
        print(f"图表与指标: {analyze_probe(args.run_dir.resolve())}")


if __name__ == "__main__":
    main()
