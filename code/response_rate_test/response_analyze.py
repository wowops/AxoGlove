#!/usr/bin/env python3
"""分析 Mglove 三自由度舵机轴响应频率测试数据。"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence


ENCODER_COUNTS_PER_REV = 4096
DEG_PER_COUNT = 360.0 / ENCODER_COUNTS_PER_REV
AMPLITUDE_RATIO_MIN = 0.90
AMPLITUDE_RATIO_MAX = 1.10
MAX_PHASE_LAG_DEG = 20.0
MAX_NRMSE = 0.10
MAX_DROPOUT_PCT = 1.0
MAX_HOLD_DRIFT_COUNTS = 25
MAX_DELAY_MS = 20.0
MAX_PHASE_ALIGNED_NRMSE = 0.10
TRACKING_CRITERION_LEGACY = "legacy"
TRACKING_CRITERION_DELAY20 = "delay20"
TRANSIENT_CYCLES = 2
ANALYSIS_CYCLES = 5
RUNNING_STATE = 4


def range_basis_for_dof(config: dict[str, object], dof: str) -> str:
    """区分人体ROM来源端点与重新安装后手动见证的保守舵机区间。"""
    dofs = config.get("dofs", {})
    item = dofs.get(dof, {}) if isinstance(dofs, dict) else {}
    return (
        "conservative_reanchored_servo_interval"
        if isinstance(item, dict) and item.get("manual_range_reanchor")
        else "quality_checked_human_rom_servo_endpoints"
    )


@dataclass(frozen=True)
class SineFit:
    offset: float
    sin_coefficient: float
    cos_coefficient: float
    amplitude: float
    phase_rad: float


def _as_float(value: object, default: float | None = None) -> float | None:
    try:
        return float(value)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return default


def _as_int(value: object, default: int | None = None) -> int | None:
    try:
        return int(float(value))  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return default


def _truthy(value: object) -> bool:
    return str(value).strip().lower() in {"1", "true", "yes", "y"}


def unwrap_micros(values: Sequence[int]) -> list[int]:
    """展开 Arduino micros() 的 uint32 回绕。"""
    if not values:
        return []
    output = [int(values[0])]
    wraps = 0
    previous = int(values[0])
    for raw_value in values[1:]:
        raw = int(raw_value)
        if raw < previous and previous - raw > 0x80000000:
            wraps += 1
        output.append(raw + wraps * 0x100000000)
        previous = raw
    return output


def _solve_3x3(matrix: list[list[float]], vector: list[float]) -> list[float]:
    augmented = [row[:] + [value] for row, value in zip(matrix, vector)]
    for column in range(3):
        pivot = max(range(column, 3), key=lambda row: abs(augmented[row][column]))
        if abs(augmented[pivot][column]) < 1e-12:
            raise ValueError("正弦拟合矩阵奇异")
        augmented[column], augmented[pivot] = augmented[pivot], augmented[column]
        scale = augmented[column][column]
        augmented[column] = [value / scale for value in augmented[column]]
        for row in range(3):
            if row == column:
                continue
            factor = augmented[row][column]
            augmented[row] = [
                current - factor * reference
                for current, reference in zip(augmented[row], augmented[column])
            ]
    return [augmented[row][3] for row in range(3)]


def fit_sine(times_s: Sequence[float], values: Sequence[float], frequency_hz: float) -> SineFit:
    """在已知频率下拟合 y=c+a*sin(wt)+b*cos(wt)。"""
    if len(times_s) != len(values) or len(times_s) < 6:
        raise ValueError("正弦拟合至少需要6个有效采样")
    if frequency_hz <= 0:
        raise ValueError("频率必须为正数")

    omega = 2.0 * math.pi * frequency_hz
    sin_values = [math.sin(omega * time_s) for time_s in times_s]
    cos_values = [math.cos(omega * time_s) for time_s in times_s]
    count = float(len(values))
    matrix = [
        [count, sum(sin_values), sum(cos_values)],
        [sum(sin_values), sum(value * value for value in sin_values),
         sum(a * b for a, b in zip(sin_values, cos_values))],
        [sum(cos_values), sum(a * b for a, b in zip(sin_values, cos_values)),
         sum(value * value for value in cos_values)],
    ]
    vector = [
        sum(values),
        sum(value * basis for value, basis in zip(values, sin_values)),
        sum(value * basis for value, basis in zip(values, cos_values)),
    ]
    offset, sin_coefficient, cos_coefficient = _solve_3x3(matrix, vector)
    amplitude = math.hypot(sin_coefficient, cos_coefficient)
    phase = math.atan2(cos_coefficient, sin_coefficient)
    return SineFit(offset, sin_coefficient, cos_coefficient, amplitude, phase)


def wrap_degrees(angle: float) -> float:
    while angle >= 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


def _dropout_pct(rows: Sequence[dict[str, object]]) -> float:
    sequences = [_as_int(row.get("q")) for row in rows]
    sequences = [value for value in sequences if value is not None]
    if not sequences:
        return 100.0
    missing = sum(max(0, current - previous - 1) for previous, current in zip(sequences, sequences[1:]))
    invalid = 0
    for row in rows:
        position = _as_int(row.get("ap"), -1)
        if position is None or position < 0:
            invalid += 1
    expected = len(rows) + missing
    return 100.0 if expected <= 0 else 100.0 * (missing + invalid) / expected


def _max_hold_drift(
    health_rows: Sequence[dict[str, object]], test_servo_id: int,
    neutral_centers: dict[str, int] | None,
) -> float:
    if not health_rows or not neutral_centers:
        return 0.0
    maximum = 0.0
    for servo_id in (1, 2, 3):
        if servo_id == test_servo_id:
            continue
        center = neutral_centers.get(str(servo_id))
        if center is None:
            continue
        for row in health_rows:
            state = _as_int(row.get("st"))
            if state is not None and state != RUNNING_STATE:
                continue
            position = _as_int(row.get(f"p{servo_id}"))
            if position is not None and position >= 0:
                maximum = max(maximum, abs(position - center))
    return maximum


def evaluate_segment(
    rows: Sequence[dict[str, object]],
    health_rows: Sequence[dict[str, object]] = (),
    *,
    frequency_hz: float,
    center_raw: int,
    test_servo_id: int,
    neutral_centers: dict[str, int] | None = None,
    criterion: str = TRACKING_CRITERION_LEGACY,
) -> dict[str, object]:
    """计算单段指标；旧数据默认沿用原始NRMSE/20°判据。"""
    if criterion not in {TRACKING_CRITERION_LEGACY, TRACKING_CRITERION_DELAY20}:
        raise ValueError(f"未知跟踪判据: {criterion}")
    running_rows = [row for row in rows if _as_int(row.get("st")) == RUNNING_STATE]
    if len(running_rows) < 10:
        return {
            "amplitude_ratio": math.nan,
            "phase_lag_deg": math.nan,
            "delay_ms": math.nan,
            "nrmse": math.nan,
            "phase_aligned_nrmse": math.nan,
            "dropout_pct": 100.0,
            "hold_drift_counts": math.nan,
            "samples": len(running_rows),
            "pass": False,
            "failure_reasons": "insufficient_samples",
        }

    raw_times = [_as_int(row.get("us"), 0) or 0 for row in running_rows]
    unwrapped = unwrap_micros(raw_times)
    start_us = unwrapped[0]
    transient_end_s = TRANSIENT_CYCLES / frequency_hz

    selected: list[tuple[float, float, float, dict[str, object]]] = []
    for row, time_us in zip(running_rows, unwrapped):
        elapsed_s = (time_us - start_us) / 1_000_000.0
        target = _as_float(row.get("tp"))
        actual = _as_float(row.get("ap"))
        if elapsed_s >= transient_end_s and target is not None and actual is not None and actual >= 0:
            selected.append((elapsed_s, target - center_raw, actual - center_raw, row))

    if len(selected) < max(10, int(ANALYSIS_CYCLES * 10)):
        return {
            "amplitude_ratio": math.nan,
            "phase_lag_deg": math.nan,
            "delay_ms": math.nan,
            "nrmse": math.nan,
            "phase_aligned_nrmse": math.nan,
            "dropout_pct": _dropout_pct(running_rows),
            "hold_drift_counts": _max_hold_drift(health_rows, test_servo_id, neutral_centers),
            "samples": len(selected),
            "pass": False,
            "failure_reasons": "insufficient_steady_samples",
        }

    times = [item[0] for item in selected]
    targets = [item[1] for item in selected]
    actuals = [item[2] for item in selected]
    target_fit = fit_sine(times, targets, frequency_hz)
    actual_fit = fit_sine(times, actuals, frequency_hz)

    amplitude_ratio = (
        math.nan if target_fit.amplitude <= 1e-9
        else actual_fit.amplitude / target_fit.amplitude
    )
    phase_lag = wrap_degrees(math.degrees(target_fit.phase_rad - actual_fit.phase_rad))
    delay_ms = phase_lag * 1000.0 / (360.0 * frequency_hz)
    rmse = math.sqrt(statistics.fmean((target - actual) ** 2 for target, actual in zip(targets, actuals)))
    nrmse = math.nan if target_fit.amplitude <= 1e-9 else rmse / (2.0 * target_fit.amplitude)
    aligned_targets = [
        target_fit.offset + target_fit.amplitude * math.sin(
            2.0 * math.pi * frequency_hz * time_s + actual_fit.phase_rad
        )
        for time_s in times
    ]
    aligned_rmse = math.sqrt(statistics.fmean(
        (target - actual) ** 2 for target, actual in zip(aligned_targets, actuals)
    ))
    phase_aligned_nrmse = (
        math.nan if target_fit.amplitude <= 1e-9
        else aligned_rmse / (2.0 * target_fit.amplitude)
    )
    dropout = _dropout_pct(running_rows)
    hold_drift = _max_hold_drift(health_rows, test_servo_id, neutral_centers)

    reasons: list[str] = []
    if not (AMPLITUDE_RATIO_MIN <= amplitude_ratio <= AMPLITUDE_RATIO_MAX):
        reasons.append("amplitude_ratio")
    if criterion == TRACKING_CRITERION_DELAY20:
        if not math.isfinite(delay_ms) or abs(delay_ms) > MAX_DELAY_MS:
            reasons.append("delay_ms")
        if not math.isfinite(phase_aligned_nrmse) or phase_aligned_nrmse > MAX_PHASE_ALIGNED_NRMSE:
            reasons.append("phase_aligned_nrmse")
    else:
        if abs(phase_lag) > MAX_PHASE_LAG_DEG:
            reasons.append("phase_lag")
        if nrmse > MAX_NRMSE:
            reasons.append("nrmse")
    if dropout > MAX_DROPOUT_PCT:
        reasons.append("dropout")
    if hold_drift > MAX_HOLD_DRIFT_COUNTS:
        reasons.append("hold_drift")
    if any((_as_int(row.get("e"), 0) or 0) != 0 for row in rows):
        reasons.append("firmware_fault")

    return {
        "amplitude_ratio": amplitude_ratio,
        "phase_lag_deg": phase_lag,
        "delay_ms": delay_ms,
        "nrmse": nrmse,
        "phase_aligned_nrmse": phase_aligned_nrmse,
        "dropout_pct": dropout,
        "hold_drift_counts": hold_drift,
        "samples": len(selected),
        "target_amplitude_raw": target_fit.amplitude,
        "actual_amplitude_raw": actual_fit.amplitude,
        "pass": not reasons,
        "failure_reasons": ";".join(reasons),
    }


def read_csv(path: Path) -> list[dict[str, str]]:
    if not path.is_file():
        return []
    with path.open("r", newline="", encoding="utf-8") as file:
        return list(csv.DictReader(file))


def _segment_key(row: dict[str, str]) -> tuple[str, int, str]:
    return (
        row.get("dof", ""),
        _as_int(row.get("repeat"), 0) or 0,
        row.get("segment", ""),
    )


def analyze_run(run_dir: Path, output_dir: Path) -> tuple[list[dict[str, object]], list[dict[str, object]]]:
    config = json.loads((run_dir / "test_config.json").read_text(encoding="utf-8"))
    criterion = str(config.get("tracking_criterion", TRACKING_CRITERION_LEGACY))
    if criterion not in {TRACKING_CRITERION_LEGACY, TRACKING_CRITERION_DELAY20}:
        raise ValueError(f"未知跟踪判据: {criterion}")
    telemetry = read_csv(run_dir / "telemetry.csv")
    health = read_csv(run_dir / "health.csv")
    segments = read_csv(run_dir / "segments.csv")

    telemetry_by_segment: dict[tuple[str, int, str], list[dict[str, str]]] = defaultdict(list)
    health_by_segment: dict[tuple[str, int, str], list[dict[str, str]]] = defaultdict(list)
    for row in telemetry:
        telemetry_by_segment[_segment_key(row)].append(row)
    for row in health:
        health_by_segment[_segment_key(row)].append(row)

    # 完整三轴配置可直接使用ROM中心；单轴/部分轴测试的未选轴
    # 中心由采集程序在启动时读取，并写入runtime_neutral_centers_raw。
    configured_dofs = config.get("dofs", {})
    runtime_centers = config.get("runtime_neutral_centers_raw", {})
    neutral_centers: dict[str, int] = {}
    for dof, servo_id in (("pip", 1), ("mcp", 2), ("side", 3)):
        if dof in configured_dofs:
            neutral_centers[str(servo_id)] = int(configured_dofs[dof]["center_raw"])
        elif isinstance(runtime_centers, dict) and str(servo_id) in runtime_centers:
            neutral_centers[str(servo_id)] = int(runtime_centers[str(servo_id)])
        else:
            raise ValueError(f"分析配置缺少ID {servo_id}的保持中心")

    metrics: list[dict[str, object]] = []
    for segment in segments:
        key = _segment_key(segment)
        dof, repetition, segment_name = key
        if not dof or not segment_name:
            continue
        frequency_hz = _as_float(segment.get("frequency_hz"), 0.0) or 0.0
        center_raw = _as_int(segment.get("center_raw"), 0) or 0
        dof_config = config["dofs"][dof]
        segment_telemetry = telemetry_by_segment.get(key, [])
        evaluated = evaluate_segment(
            segment_telemetry,
            health_by_segment.get(key, []),
            frequency_hz=frequency_hz,
            center_raw=center_raw,
            test_servo_id=int(dof_config["servo_id"]),
            neutral_centers=neutral_centers,
            criterion=criterion,
        )
        firmware_completed = _truthy(segment.get("firmware_completed", "0"))
        if not firmware_completed:
            evaluated["pass"] = False
            reasons = str(evaluated.get("failure_reasons", ""))
            evaluated["failure_reasons"] = ";".join(
                filter(None, [reasons, "firmware_incomplete"])
            )
        explicit_valid = segment.get("valid", "")
        valid = (
            _truthy(explicit_valid)
            if str(explicit_valid).strip()
            else firmware_completed or any(
                _as_int(row.get("st")) == RUNNING_STATE for row in segment_telemetry
            )
        )
        rom_fraction = config.get(
            "preflight_peak_to_peak_rom_fraction" if segment.get("kind") == "preflight"
            else "formal_peak_to_peak_rom_fraction",
            0.2 if segment.get("kind") == "preflight" else 0.8,
        )
        metrics.append({
            "dof": dof,
            "repeat": repetition,
            "segment": segment_name,
            "kind": segment.get("kind", "formal"),
            "frequency_hz": frequency_hz,
            "center_raw": center_raw,
            "amplitude_raw": _as_int(segment.get("amplitude_raw"), 0) or 0,
            "rom_percent": int(round(float(rom_fraction) * 100)),
            "range_basis": range_basis_for_dof(config, dof),
            "tracking_criterion": criterion,
            "firmware_completed": int(firmware_completed),
            "valid": int(valid),
            "decision_eligible": int(_truthy(segment.get("decision_eligible", "1"))),
            "decision_note": segment.get("decision_note", ""),
            "fault": segment.get("fault", ""),
            **evaluated,
        })

    decision_policy = config.get("decision_policy")
    summary = summarize_highest_frequencies(
        metrics,
        decision_policy=decision_policy if isinstance(decision_policy, dict) else None,
    )
    formal_rom_percent = int(round(float(config.get("formal_peak_to_peak_rom_fraction", 0.8)) * 100))
    for row in summary:
        row["rom_percent"] = formal_rom_percent
        row["range_basis"] = range_basis_for_dof(config, str(row["dof"]))
        row["tracking_criterion"] = criterion
    output_dir.mkdir(parents=True, exist_ok=True)
    _write_dict_csv(output_dir / "per_frequency_metrics.csv", metrics)
    _write_dict_csv(output_dir / "highest_stable_frequency.csv", summary)
    _write_markdown(output_dir / "summary.md", config, summary)
    _create_plots(output_dir, config, metrics, summary, telemetry_by_segment)
    return metrics, summary


def summarize_highest_frequencies(
    metrics: Sequence[dict[str, object]],
    decision_policy: dict[str, object] | None = None,
) -> list[dict[str, object]]:
    """汇总截止频率；无新策略的旧数据继续采用原3/3确认规则。"""
    confirmation_trials_required = int(
        (decision_policy or {}).get("confirmation_trials", 3)
    )
    confirmation_passes_required = int(
        (decision_policy or {}).get("confirmation_passes_required", 3)
    )
    summary: list[dict[str, object]] = []
    available_dofs = [
        dof for dof in ("pip", "mcp", "side")
        if any(row.get("dof") == dof for row in metrics)
    ]
    for dof in available_dofs:
        rows = [
            row for row in metrics
            if row.get("dof") == dof and row.get("kind") != "preflight"
        ]
        valid_rows = [row for row in rows if _truthy(row.get("valid", True))]
        valid_rows = [
            row for row in valid_rows
            if _truthy(row.get("decision_eligible", True))
        ]
        confirmations = [row for row in valid_rows if row.get("kind") == "confirmation"]
        confirmations_by_frequency: dict[float, dict[int, dict[str, object]]] = defaultdict(dict)
        for row in confirmations:
            confirmations_by_frequency[float(row["frequency_hz"])][int(row["repeat"])] = row
        confirmed: list[float] = []
        for frequency, repetition_rows in confirmations_by_frequency.items():
            if (
                len(repetition_rows) >= confirmation_trials_required
                and sum(bool(row.get("pass")) for row in repetition_rows.values())
                >= confirmation_passes_required
            ):
                confirmed.append(frequency)

        per_repeat: list[float | None] = []
        for repetition in (1, 2, 3):
            rep_rows = sorted(
                [
                    row for row in valid_rows
                    if int(row.get("repeat", 0)) == repetition and row.get("kind") == "formal"
                ],
                key=lambda row: float(row["frequency_hz"]),
            )
            highest: float | None = None
            for row in rep_rows:
                if not bool(row.get("pass")):
                    break
                highest = float(row["frequency_hz"])
            per_repeat.append(highest)

        highest_common: float | None = max(confirmed) if confirmed else None
        numeric_cutoffs = sorted(value for value in per_repeat if value is not None)
        mean_cutoff = (
            statistics.fmean(numeric_cutoffs) if len(numeric_cutoffs) == 3 else None
        )
        median_cutoff = numeric_cutoffs[-2] if len(numeric_cutoffs) >= 2 else None
        vote_frequency = (
            highest_common
            if highest_common is not None
            else min(confirmations_by_frequency) if confirmations_by_frequency else None
        )
        vote_rows = (
            confirmations_by_frequency.get(float(vote_frequency), {})
            if vote_frequency is not None else {}
        )
        confirmation_trials = len(vote_rows)
        confirmation_passes = sum(bool(row.get("pass")) for row in vote_rows.values())
        passed_frequencies = [
            float(row["frequency_hz"]) for row in valid_rows if bool(row.get("pass"))
        ]
        best_observed = max(passed_frequencies) if passed_frequencies else None
        summary.append({
            "dof": dof,
            "repeat_1_cutoff_hz": per_repeat[0] if len(per_repeat) > 0 else 0.0,
            "repeat_2_cutoff_hz": per_repeat[1] if len(per_repeat) > 1 else 0.0,
            "repeat_3_cutoff_hz": per_repeat[2] if len(per_repeat) > 2 else 0.0,
            "mean_cutoff_hz": mean_cutoff,
            "median_cutoff_hz": median_cutoff,
            "highest_stable_frequency_hz": highest_common,
            "best_observed_pass_hz": best_observed,
            "confirmation_frequency_hz": vote_frequency,
            "confirmation_passes": confirmation_passes,
            "confirmation_trials": confirmation_trials,
            "confirmation_rule": (
                f"{confirmation_passes_required}_of_{confirmation_trials_required}"
            ),
            "majority_confirmed": bool(confirmed),
            "confirmed_three_times": confirmation_passes >= 3,
        })
    return summary


def _write_dict_csv(path: Path, rows: Sequence[dict[str, object]]) -> None:
    if not rows:
        path.write_text("", encoding="utf-8")
        return
    fieldnames: list[str] = []
    for row in rows:
        for key in row:
            if key not in fieldnames:
                fieldnames.append(key)
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def _write_markdown(path: Path, config: dict[str, object], summary: Sequence[dict[str, object]]) -> None:
    def frequency_text(value: object) -> str:
        return "N/A" if value is None else f"{float(value):.2f} Hz"

    policy = config.get("decision_policy")
    passes_required = int(policy.get("confirmation_passes_required", 3)) if isinstance(policy, dict) else 3
    trials_required = int(policy.get("confirmation_trials", 3)) if isinstance(policy, dict) else 3
    reanchored = [
        dof for dof in ("pip", "mcp", "side")
        if range_basis_for_dof(config, dof) == "conservative_reanchored_servo_interval"
    ]
    range_name = "舵机保守测试区间" if reanchored else "安全ROM"
    delay20 = config.get("tracking_criterion") == TRACKING_CRITERION_DELAY20
    criterion_text = (
        "幅值比0.90–1.10、基波相位折算的|时间偏移|≤20 ms、"
        "事后相位对齐NRMSE≤10%、丢样≤1%、保持轴漂移≤25格；"
        "原始NRMSE仅报告，不参与PASS。相位对齐是分析指标，不代表实时提前控制"
        if delay20 else
        "幅值比0.90–1.10、相位滞后≤20°、原始NRMSE≤10%、丢样≤1%"
    )
    lines = [
        "# Mglove 舵机轴最高20 ms响应频率\n\n" if delay20 else
        "# Mglove 舵机轴最高稳定跟踪频率\n\n",
        "> 本结果仅代表完整手套台架中的舵机编码器轴响应，不代表手指关节或绳驱末端带宽。\n\n",
        f"- 参与者ROM来源：`{config.get('participant', '')}`\n",
        f"- 正式摆幅：各自由度{range_name}的 `{config.get('formal_peak_to_peak_rom_fraction', 0.8):.0%}` 峰峰值\n",
        f"- 预检摆幅：各自由度{range_name}的 `{config.get('preflight_peak_to_peak_rom_fraction', 0.2):.0%}` 峰峰值\n",
        f"- 供电设定值（未在舵机端独立实测）：`{config.get('supply_voltage_v', 7.4)} V`\n",
        f"- 判据：{criterion_text}\n\n",
        f"- 最终判定：候选频率固定测试{trials_required}次，至少{passes_required}次通过\n\n",
        "| DOF | 测试区间比例 | Repeat 1 | Repeat 2 | Repeat 3 | Mean cutoff | Median candidate | Best observed | "
        + ("Highest ≤20 ms" if delay20 else "Highest stable") + " | Confirmation |\n",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---|\n",
    ]
    for dof in reanchored:
        item = config["dofs"][dof]
        proof = item["manual_range_reanchor"]
        witnessed_by = (
            "固件受控运动的编码遥测到达"
            if proof.get("method") == "source_span_with_firmware_witnessed_subset"
            else "断扭矩手动移动的编码遥测到达"
        )
        lines.insert(
            2,
            f"> {dof.upper()} 本次不是重新测得的人体ROM：沿用旧ROM的{item['span_raw']}格舵机跨度，"
            f"以人工确认高端{proof['anchor_high_raw']}重新锚定为"
            f"{item['low_raw']}..{item['high_raw']}；{witnessed_by}{proof['witnessed_low_raw']}。\n\n",
        )
    for row in summary:
        lines.append(
            f"| {str(row['dof']).upper()} | {int(row['rom_percent'])}% | {frequency_text(row['repeat_1_cutoff_hz'])} | "
            f"{frequency_text(row['repeat_2_cutoff_hz'])} | {frequency_text(row['repeat_3_cutoff_hz'])} | "
            f"{frequency_text(row['mean_cutoff_hz'])} | {frequency_text(row['median_cutoff_hz'])} | "
            f"{frequency_text(row['best_observed_pass_hz'])} | "
            f"{frequency_text(row['highest_stable_frequency_hz'])} | "
            f"{int(row['confirmation_passes'])}/{int(row['confirmation_trials'])} PASS |\n"
        )
    path.write_text("".join(lines), encoding="utf-8")


def _create_plots(
    output_dir: Path,
    config: dict[str, object],
    metrics: Sequence[dict[str, object]],
    summary: Sequence[dict[str, object]],
    telemetry: dict[tuple[str, int, str], list[dict[str, str]]],
) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("WARN: 未安装matplotlib，已生成CSV/Markdown但跳过PNG/SVG图表", file=sys.stderr)
        return

    policy = config.get("decision_policy")
    confirmation_trials_required = (
        int(policy.get("confirmation_trials", 3)) if isinstance(policy, dict) else 3
    )
    confirmation_passes_required = (
        int(policy.get("confirmation_passes_required", 3)) if isinstance(policy, dict) else 3
    )
    colors = {"pip": "#1f77b4", "mcp": "#ff7f0e", "side": "#2ca02c"}
    fig, axes = plt.subplots(3, 1, figsize=(8, 9), sharex=True)
    delay20 = config.get("tracking_criterion") == TRACKING_CRITERION_DELAY20
    metric_specs = [
        ("amplitude_ratio", "Amplitude ratio", (AMPLITUDE_RATIO_MIN, AMPLITUDE_RATIO_MAX)),
        ("delay_ms", "Phase-derived offset (ms)", (-MAX_DELAY_MS, MAX_DELAY_MS)),
        ("phase_aligned_nrmse", "Phase-aligned NRMSE", (0.0, MAX_PHASE_ALIGNED_NRMSE)),
    ] if delay20 else [
        ("amplitude_ratio", "Amplitude ratio", (AMPLITUDE_RATIO_MIN, AMPLITUDE_RATIO_MAX)),
        ("phase_lag_deg", "Phase lag (deg)", (-MAX_PHASE_LAG_DEG, MAX_PHASE_LAG_DEG)),
        ("nrmse", "NRMSE", (0.0, MAX_NRMSE)),
    ]
    for dof in ("pip", "mcp", "side"):
        if dof not in config.get("dofs", {}):
            continue
        dof_rows = sorted(
            [
                row for row in metrics
                if row.get("dof") == dof and row.get("kind") == "formal"
                and _truthy(row.get("valid", True))
                and _truthy(row.get("decision_eligible", True))
            ],
            key=lambda row: float(row["frequency_hz"]),
        )
        for axis, (field, label, limits) in zip(axes, metric_specs):
            axis.scatter(
                [float(row["frequency_hz"]) for row in dof_rows],
                [float(row[field]) for row in dof_rows],
                s=24, alpha=0.75, color=colors[dof], label=dof.upper(),
            )
            axis.set_ylabel(label)
            axis.axhline(limits[0], color="#777777", linestyle="--", linewidth=0.8)
            axis.axhline(limits[1], color="#777777", linestyle="--", linewidth=0.8)
            axis.grid(alpha=0.25)
    axes[-1].set_xlabel("Command frequency (Hz)")
    axes[0].legend()
    rom_percent = int(round(float(config.get("formal_peak_to_peak_rom_fraction", 0.8)) * 100))
    range_label = "reanchored interval" if any(
        range_basis_for_dof(config, dof) == "conservative_reanchored_servo_interval"
        for dof in config.get("dofs", {})
    ) else "ROM"
    criterion_label = "delay ≤20 ms" if delay20 else "legacy tracking"
    fig.suptitle(f"Mglove servo-shaft response metrics — {rom_percent}% {range_label}, {criterion_label}")
    fig.tight_layout()
    for suffix in ("png", "svg"):
        fig.savefig(output_dir / f"response_metrics.{suffix}", dpi=180)
    plt.close(fig)

    fig, axis = plt.subplots(figsize=(7, 4.5))
    names = [str(row["dof"]).upper() for row in summary]
    confirmed_values = [row.get("highest_stable_frequency_hz") for row in summary]
    values = [0.0 if value is None else float(value) for value in confirmed_values]
    axis.bar(names, values, color=[colors[str(row["dof"])] for row in summary])
    axis.set_ylabel("Highest delay-limited frequency (Hz)" if delay20 else
                    "Highest stable tracking frequency (Hz)")
    axis.set_title(f"Mglove servo-shaft response — {rom_percent}% {range_label}, {criterion_label}")
    axis.grid(axis="y", alpha=0.25)
    for index, (value, confirmed_value) in enumerate(zip(values, confirmed_values)):
        label = "N/A" if confirmed_value is None else f"{value:.2f}"
        axis.text(index, value, label, ha="center", va="bottom")
    fig.tight_layout()
    for suffix in ("png", "svg"):
        fig.savefig(output_dir / f"highest_stable_frequency.{suffix}", dpi=180)
    plt.close(fig)

    for dof in ("pip", "mcp", "side"):
        if dof not in config.get("dofs", {}):
            continue
        dof_summary = next((row for row in summary if row["dof"] == dof), None)
        if not dof_summary:
            continue
        confirmed_frequency = dof_summary.get("highest_stable_frequency_hz")
        dof_metrics = [
            row for row in metrics
            if row.get("dof") == dof and row.get("kind") != "preflight"
            and _truthy(row.get("valid", True))
            and _truthy(row.get("decision_eligible", True))
        ]
        candidates: list[tuple[str, dict[str, object]]] = []
        passed = [row for row in dof_metrics if bool(row.get("pass"))]
        reference_frequency: float | None = None
        if confirmed_frequency is not None:
            reference_frequency = float(confirmed_frequency)
            critical_rows = [
                row for row in passed
                if abs(float(row["frequency_hz"]) - reference_frequency) < 1e-9
                and row.get("kind") == "confirmation"
            ]
            if not critical_rows:
                critical_rows = [
                    row for row in passed
                    if abs(float(row["frequency_hz"]) - reference_frequency) < 1e-9
                ]
            if critical_rows:
                candidates.append(("critical", critical_rows[0]))
        elif passed:
            best_valid = max(passed, key=lambda row: float(row["frequency_hz"]))
            reference_frequency = float(best_valid["frequency_hz"])
            candidates.append(("best_valid", best_valid))
        confirmation_groups: dict[float, dict[int, dict[str, object]]] = defaultdict(dict)
        for row in dof_metrics:
            if row.get("kind") == "confirmation":
                confirmation_groups[float(row["frequency_hz"])][int(row["repeat"])] = row
        majority_failed_frequencies = sorted(
            frequency for frequency, repetition_rows in confirmation_groups.items()
            if len(repetition_rows) >= confirmation_trials_required
            and sum(bool(row.get("pass")) for row in repetition_rows.values())
            < confirmation_passes_required
            and (reference_frequency is None or frequency > reference_frequency)
        )
        failed: list[dict[str, object]] = []
        if majority_failed_frequencies:
            failed_frequency = majority_failed_frequencies[0]
            failed = [
                row for row in confirmation_groups[failed_frequency].values()
                if not bool(row.get("pass"))
            ]
        else:
            # 候选频率确认通过时，高于它的多数失败往往只出现在三轮正式扫频。
            formal_groups: dict[float, dict[int, dict[str, object]]] = defaultdict(dict)
            for row in dof_metrics:
                if row.get("kind") == "formal":
                    formal_groups[float(row["frequency_hz"])][int(row["repeat"])] = row
            majority_formal_failures = sorted(
                frequency for frequency, repetition_rows in formal_groups.items()
                if sum(not bool(row.get("pass")) for row in repetition_rows.values())
                >= confirmation_passes_required
                and (reference_frequency is None or frequency > reference_frequency)
            )
            if majority_formal_failures:
                failed = [
                    row for row in formal_groups[majority_formal_failures[0]].values()
                    if not bool(row.get("pass"))
                ]
            elif not confirmation_groups:
                # 没有形成多数失败点时，仍保留首个正式失败段作为诊断图。
                failed = sorted(
                    [
                        row for row in dof_metrics
                        if row.get("kind") == "formal" and not bool(row.get("pass"))
                        and (reference_frequency is None or float(row["frequency_hz"]) > reference_frequency)
                    ],
                    key=lambda row: float(row["frequency_hz"]),
                )
        if failed:
            candidates.append(("first_fail", failed[0]))
        for label, metric in candidates:
            key = (dof, int(metric["repeat"]), str(metric["segment"]))
            rows = [row for row in telemetry.get(key, []) if _as_int(row.get("st")) == RUNNING_STATE]
            if not rows:
                continue
            raw_us = [_as_int(row.get("us"), 0) or 0 for row in rows]
            unwrapped = unwrap_micros(raw_us)
            start = unwrapped[0]
            center = int(metric["center_raw"])
            times = [(value - start) / 1_000_000.0 for value in unwrapped]
            target_deg = []
            for row in rows:
                value = _as_float(row.get("tp"), float(center))
                if value is None:
                    value = float(center)
                target_deg.append((value - center) * DEG_PER_COUNT)
            actual_deg = []
            for row in rows:
                value = _as_float(row.get("ap"), float(center))
                if value is None:
                    value = float(center)
                actual_deg.append((value - center) * DEG_PER_COUNT)
            fig, axis = plt.subplots(figsize=(9, 4.5))
            axis.plot(times, target_deg, label="Target", linewidth=1.5)
            axis.plot(times, actual_deg, label="Measured encoder", linewidth=1.2)
            axis.set_xlabel("Time (s)")
            axis.set_ylabel("Servo-shaft angle from test center (deg)")
            dof_range_label = (
                "reanchored interval"
                if range_basis_for_dof(config, dof) == "conservative_reanchored_servo_interval"
                else "ROM"
            )
            axis.set_title(
                f"{dof.upper()} {rom_percent}% {dof_range_label} "
                f"{float(metric['frequency_hz']):.2f} Hz — {label}"
            )
            axis.grid(alpha=0.25)
            axis.legend()
            fig.tight_layout()
            for suffix in ("png", "svg"):
                fig.savefig(output_dir / f"timeseries_{dof}_{label}.{suffix}", dpi=180)
            plt.close(fig)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="分析Mglove舵机轴响应频率数据")
    parser.add_argument("run_dir", type=Path, help="response_capture.py生成的单次运行目录")
    parser.add_argument("--output", type=Path, help="结果目录；默认写入本模块results/<run-name>")
    return parser


def main() -> None:
    args = build_parser().parse_args()
    run_dir = args.run_dir.resolve()
    if not run_dir.is_dir():
        raise SystemExit(f"运行目录不存在: {run_dir}")
    output = args.output.resolve() if args.output else Path(__file__).resolve().parent / "results" / run_dir.name
    _, summary = analyze_run(run_dir, output)
    print(f"分析完成: {output}")
    for row in summary:
        value = row.get("highest_stable_frequency_hz")
        if value is None:
            best = row.get("best_observed_pass_hz")
            best_text = "N/A" if best is None else f"{float(best):.2f} Hz（未完成多数确认）"
            print(f"  {str(row['dof']).upper()}: N/A；最高有效通过 {best_text}")
        else:
            print(f"  {str(row['dof']).upper()}: {float(value):.2f} Hz")


if __name__ == "__main__":
    main()
