#!/usr/bin/env python3
"""分析 Mglove 人体 ROM 数据并生成论文 CSV、Markdown 和图表。"""

from __future__ import annotations

import argparse
import bisect
import csv
import itertools
import json
import math
import statistics
import sys
from pathlib import Path
from typing import Any, Iterable


DEFAULT_VISUAL_ENDPOINT_MAX_SD_DEG = 2.0
DEFAULT_SIDE_ENDPOINT_MAX_SD_DEG = 0.5
ACTIVE_CONDITION = "worn-isolated"
MIN_SCHEMA_VERSION = 5
ENCODER_COUNTS_PER_REV = 4096
MAX_ALIGNMENT_GAP_NS = 60_000_000
MIN_CALIBRATION_SPAN_DEG = {"mcp": 30.0, "pip": 30.0, "side": 10.0}
MIN_CALIBRATION_POINT_SEPARATION_DEG = 2.0
TRIAL1_CALIBRATION_METHOD = "trial1_two_endpoint_linear"
LEGACY_CALIBRATION_METHOD = "three_pose_linear"
SUPPORTED_CALIBRATION_METHODS = {
    TRIAL1_CALIBRATION_METHOD,
    LEGACY_CALIBRATION_METHOD,
}
DOF_SERVO = {
    "pip": {"id": 1, "field": "pip_p"},
    "mcp": {"id": 2, "field": "mcp_p"},
    "side": {"id": 3, "field": "side_p"},
}
DOF_ISOLATION_POLICY = {
    "pip": {"free_servo_ids": [1, 2], "held_servo_ids": [3]},
    "mcp": {"free_servo_ids": [1, 2], "held_servo_ids": [3]},
    "side": {"free_servo_ids": [3], "held_servo_ids": [1, 2]},
}
CURRENT_ISOLATION_SCHEMA_VERSION = 11
CURRENT_SAFETY_MODE = "dof_specific_hold_policy_v2"
LEGACY_SAFETY_MODE = "tested_dof_free_other_two_position_hold"


def servo_id_mask(servo_ids: list[int]) -> int:
    """返回与采集固件一致的ID 1..3保持位掩码。"""
    mask = 0
    for servo_id in servo_ids:
        mask |= 1 << (int(servo_id) - 1)
    return mask


def isolation_config_matches(metadata: dict[str, Any], dof: str) -> bool:
    """兼容旧数据，同时严格验证schema 11后的自由/保持电机集合。"""
    isolation = metadata.get("isolation")
    if not isinstance(isolation, dict) or dof not in DOF_SERVO:
        return False
    expected_tested_id = int(DOF_SERVO[dof]["id"])
    if (
        isolation.get("free_dof") != dof
        or isolation.get("free_servo_id") != expected_tested_id
    ):
        return False

    schema_version = int(metadata.get("schema_version", 0))
    if schema_version < CURRENT_ISOLATION_SCHEMA_VERSION:
        return metadata.get("safety_mode") == LEGACY_SAFETY_MODE

    policy = DOF_ISOLATION_POLICY[dof]
    return (
        metadata.get("safety_mode") == CURRENT_SAFETY_MODE
        and isolation.get("tested_servo_id") == expected_tested_id
        and isolation.get("free_servo_ids") == policy["free_servo_ids"]
        and isolation.get("held_servo_ids") == policy["held_servo_ids"]
        and isolation.get("hold_mask") == servo_id_mask(policy["held_servo_ids"])
    )


def endpoint_sd_limit(dof: str, args) -> float:
    """返回当前自由度的端点标准差阈值；显式命令行参数优先。"""
    override = getattr(args, "max_endpoint_sd", None)
    if override is not None:
        return float(override)
    if dof == "side":
        return DEFAULT_SIDE_ENDPOINT_MAX_SD_DEG
    return DEFAULT_VISUAL_ENDPOINT_MAX_SD_DEG


def as_float(value: str | None) -> float | None:
    if value is None or value == "":
        return None
    try:
        number = float(value)
    except ValueError:
        return None
    return number if math.isfinite(number) else None


def as_int(value: str | None) -> int | None:
    number = as_float(value)
    return None if number is None else int(number)


def incomplete_run_reason(metadata: dict[str, Any]) -> str | None:
    """返回因失败、中断或循环未完成而应排除的采集状态。"""
    if metadata.get("isolation_fault") is True:
        return "isolation_fault=true"
    status = metadata.get("capture_status")
    if status in {"failed", "interrupted", "stopped"}:
        return f"capture_status={status}"
    completed = as_int(str(metadata.get("completed_cycles", "")))
    target = as_int(str(metadata.get("target_cycles", "")))
    if completed is not None and target is not None and completed < target:
        return f"incomplete_cycles={completed}/{target}"
    return None


def read_csv(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open("r", newline="", encoding="utf-8-sig") as file:
        return list(csv.DictReader(file))


def write_csv(path: Path, rows: list[dict[str, Any]], fieldnames: list[str]) -> None:
    with path.open("w", newline="", encoding="utf-8-sig") as file:
        writer = csv.DictWriter(file, fieldnames=fieldnames, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


TRIAL_FIELDS = [
    "run", "participant", "condition", "dof", "trial",
    "q_min_deg", "q_max_deg", "rom_deg", "min_sd_deg", "max_sd_deg",
    "duration_s", "samples", "valid_pct", "dropout_pct", "valid_endpoints",
    "quality_ok", "quality_reason",
]

ENDPOINT_FIELDS = [
    "run", "participant", "condition", "dof", "trial", "endpoint",
    "request_time_ns", "window_start_ns", "window_end_ns",
    "angle_deg", "sd_deg", "drift_deg_s", "samples", "total_samples",
    "valid_pct", "dropout_pct", "quality_ok", "quality_reason",
]


def trial_intervals(events: list[dict[str, str]]) -> dict[int, tuple[int, int]]:
    starts: dict[int, int] = {}
    intervals: dict[int, tuple[int, int]] = {}
    for row in events:
        trial = as_int(row.get("trial"))
        timestamp = as_int(row.get("host_time_ns"))
        if trial is None or timestamp is None:
            continue
        if row.get("event") == "trial_start":
            starts[trial] = timestamp
        elif row.get("event") == "trial_finish" and trial in starts:
            intervals[trial] = (starts[trial], timestamp)
    return intervals


def endpoint_requests(events: list[dict[str, str]]) -> dict[int, list[tuple[int, int]]]:
    """按trial返回未被u撤销的 ``(endpoint编号, e键时间戳)``。"""
    output: dict[int, list[tuple[int, int]]] = {}
    for row in events:
        trial = as_int(row.get("trial"))
        if trial is None:
            continue
        if row.get("event") == "endpoint":
            timestamp = as_int(row.get("host_time_ns"))
            if timestamp is None:
                continue
            detail = row.get("detail", "")
            number = as_int(detail.rsplit("_", 1)[-1])
            if number is None:
                number = len(output.get(trial, [])) + 1
            output.setdefault(trial, []).append((number, timestamp))
        elif row.get("event") == "endpoint_undo":
            try:
                detail_data = json.loads(row.get("detail", ""))
            except (TypeError, json.JSONDecodeError):
                detail_data = {}
            number = as_int(str(detail_data.get("endpoint", "")))
            request_ns = as_int(str(detail_data.get("request_time_ns", "")))
            candidates = output.get(trial, [])
            for index in range(len(candidates) - 1, -1, -1):
                candidate_number, candidate_ns = candidates[index]
                if request_ns is not None and candidate_ns != request_ns:
                    continue
                if number is not None and candidate_number != number:
                    continue
                candidates.pop(index)
                break
    return output


def linear_drift_deg_s(times_s: list[float], values: list[float]) -> float:
    """用最小二乘斜率量化端点窗口是否仍在缓慢移动。"""
    if len(values) < 2:
        return math.inf
    mean_time = statistics.mean(times_s)
    mean_value = statistics.mean(values)
    denominator = sum((value - mean_time) ** 2 for value in times_s)
    if denominator <= 0.0:
        return math.inf
    return sum(
        (sample_time - mean_time) * (value - mean_value)
        for sample_time, value in zip(times_s, values)
    ) / denominator


def extract_visual_endpoint(
    frame_rows: list[dict[str, str]], dof: str, start_ns: int, end_ns: int
) -> tuple[list[float], list[float], int, float]:
    angle_field = "mcp_deg" if dof == "mcp" else "pip_deg"
    selected = []
    for row in frame_rows:
        timestamp = as_int(row.get("host_time_ns"))
        if timestamp is not None and start_ns <= timestamp <= end_ns:
            selected.append(row)
    valid: list[tuple[float, float]] = []
    for row in selected:
        timestamp = as_int(row.get("host_time_ns"))
        angle = as_float(row.get(angle_field))
        if timestamp is not None and angle is not None:
            valid.append((timestamp / 1e9, angle))
    valid.sort()
    return (
        [item[0] for item in valid],
        [item[1] for item in valid],
        len(selected),
        0.0,
    )


def extract_side_endpoint(
    telemetry: list[dict[str, str]], start_ns: int, end_ns: int
) -> tuple[list[float], list[float], int, float]:
    selected = []
    for row in telemetry:
        timestamp = as_int(row.get("host_time_ns"))
        if timestamp is not None and start_ns <= timestamp <= end_ns:
            selected.append(row)

    valid: list[tuple[float, float]] = []
    sequences: list[int] = []
    for row in selected:
        timestamp = as_int(row.get("host_time_ns"))
        angle = as_float(row.get("side_deg"))
        sequence = as_int(row.get("seq"))
        if sequence is not None:
            sequences.append(sequence)
        if timestamp is not None and angle is not None:
            valid.append((timestamp / 1e9, angle))

    missing = 0
    if len(sequences) >= 2:
        missing = max(0, sequences[-1] - sequences[0] + 1 - len(sequences))
    denominator = len(selected) + missing
    dropout_pct = 0.0 if denominator == 0 else 100.0 * missing / denominator
    valid.sort()
    return (
        [item[0] for item in valid],
        [item[1] for item in valid],
        len(selected),
        dropout_pct,
    )


def analyze_triggered_endpoint(
    run_name: str,
    participant: str,
    condition: str,
    dof: str,
    trial: int,
    endpoint: int,
    request_ns: int,
    start_ns: int,
    end_ns: int,
    times_s: list[float],
    values: list[float],
    total_samples: int,
    dropout_pct: float,
    args,
) -> dict[str, Any]:
    """从一个e键窗口计算可追溯端点；中位数抵抗单帧视觉跳点。"""
    valid_pct = (
        0.0 if total_samples == 0 else 100.0 * len(values) / total_samples
    )
    angle = statistics.median(values) if values else None
    sd = statistics.stdev(values) if len(values) >= 2 else None
    drift = linear_drift_deg_s(times_s, values)
    reasons: list[str] = []
    if len(values) < 2:
        reasons.append("insufficient_valid_samples")
    if valid_pct < args.min_valid_pct:
        reasons.append("valid_samples_below_threshold")
    if dropout_pct > args.max_dropout_pct:
        reasons.append("serial_dropout_above_threshold")
    if sd is None or sd > endpoint_sd_limit(dof, args):
        reasons.append("endpoint_sd_above_threshold")
    if not math.isfinite(drift) or abs(drift) > args.max_endpoint_drift:
        reasons.append("endpoint_drift_above_threshold")
    return {
        "run": run_name,
        "participant": participant,
        "condition": condition,
        "dof": dof,
        "trial": trial,
        "endpoint": endpoint,
        "request_time_ns": request_ns,
        "window_start_ns": start_ns,
        "window_end_ns": end_ns,
        "angle_deg": "" if angle is None else round(angle, 4),
        "sd_deg": "" if sd is None else round(sd, 4),
        "drift_deg_s": "" if not math.isfinite(drift) else round(drift, 4),
        "samples": len(values),
        "total_samples": total_samples,
        "valid_pct": round(valid_pct, 2),
        "dropout_pct": round(dropout_pct, 2),
        "quality_ok": int(not reasons),
        "quality_reason": ";".join(reasons),
    }


def analyze_triggered_trial(
    run_name: str,
    participant: str,
    condition: str,
    dof: str,
    trial: int,
    interval: tuple[int, int],
    endpoints: list[dict[str, Any]],
) -> dict[str, Any]:
    """使用一次trial中所有有效e窗口的最小/最大端点计算ROM。"""
    valid = [row for row in endpoints if row["quality_ok"] == 1]
    start_ns, finish_ns = interval
    total_samples = sum(int(row["total_samples"]) for row in endpoints)
    samples = sum(int(row["samples"]) for row in endpoints)
    valid_pct = 0.0 if total_samples == 0 else 100.0 * samples / total_samples
    dropout_pct = max((float(row["dropout_pct"]) for row in endpoints), default=0.0)
    result: dict[str, Any] = {
        "run": run_name,
        "participant": participant,
        "condition": condition,
        "dof": dof,
        "trial": trial,
        "duration_s": round((finish_ns - start_ns) / 1e9, 3),
        "samples": samples,
        "valid_pct": round(valid_pct, 2),
        "dropout_pct": round(dropout_pct, 2),
        "valid_endpoints": len(valid),
        "quality_ok": 0,
        "quality_reason": "",
    }
    if len(valid) < 2:
        failed = [
            f"endpoint_{row['endpoint']}:{row['quality_reason']}"
            for row in endpoints
            if row["quality_ok"] != 1
        ]
        result["quality_reason"] = ";".join(
            ["fewer_than_two_valid_triggered_endpoints", *failed]
        )
        return result

    min_row = min(valid, key=lambda row: float(row["angle_deg"]))
    max_row = max(valid, key=lambda row: float(row["angle_deg"]))
    q_min = float(min_row["angle_deg"])
    q_max = float(max_row["angle_deg"])
    reasons = [] if q_max > q_min else ["non_positive_rom"]
    result.update(
        {
            "q_min_deg": round(q_min, 4),
            "q_max_deg": round(q_max, 4),
            "rom_deg": round(q_max - q_min, 4),
            "min_sd_deg": min_row["sd_deg"],
            "max_sd_deg": max_row["sd_deg"],
            "quality_ok": int(not reasons),
            "quality_reason": ";".join(reasons),
        }
    )
    return result


def analyze_run(
    run_dir: Path, args
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], dict[str, Any]]:
    metadata = json.loads((run_dir / "metadata.json").read_text(encoding="utf-8"))
    participant = metadata["participant"]
    condition = metadata["condition"]
    dof = metadata["dof"]
    events = read_csv(run_dir / "events.csv")
    intervals = trial_intervals(events)
    rows: list[dict[str, Any]] = []
    endpoint_rows: list[dict[str, Any]] = []

    endpoint_config = metadata.get("endpoint_sampling")
    if not isinstance(endpoint_config, dict) or endpoint_config.get("method") != "triggered_median":
        raise ValueError("缺少triggered_median端点配置；请使用当前rom_capture.py重新采集")
    try:
        delay_s = float(endpoint_config["delay_s"])
        window_s = float(endpoint_config["window_s"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("endpoint_sampling缺少有效的delay_s/window_s") from exc
    if delay_s < 0.0 or window_s <= 0.0:
        raise ValueError("endpoint_sampling的delay_s/window_s范围无效")

    requests = endpoint_requests(events)
    source_rows = read_csv(
        run_dir / ("telemetry.csv" if dof == "side" else "frames.csv")
    )
    for trial, interval in sorted(intervals.items()):
        trial_endpoints: list[dict[str, Any]] = []
        for endpoint, request_ns in requests.get(trial, []):
            start_ns = request_ns + int(delay_s * 1e9)
            end_ns = start_ns + int(window_s * 1e9)
            if dof == "side":
                times_s, values, total, dropout = extract_side_endpoint(
                    source_rows, start_ns, end_ns
                )
            else:
                times_s, values, total, dropout = extract_visual_endpoint(
                    source_rows, dof, start_ns, end_ns
                )
            endpoint_row = analyze_triggered_endpoint(
                run_dir.name,
                participant,
                condition,
                dof,
                trial,
                endpoint,
                request_ns,
                start_ns,
                end_ns,
                times_s,
                values,
                total,
                dropout,
                args,
            )
            endpoint_rows.append(endpoint_row)
            trial_endpoints.append(endpoint_row)
        rows.append(
            analyze_triggered_trial(
                run_dir.name,
                participant,
                condition,
                dof,
                trial,
                interval,
                trial_endpoints,
            )
        )
    return rows, endpoint_rows, metadata


# ---------------------------------------------------------------------
# 电机编码器角度参考与独立验证
# ---------------------------------------------------------------------

MOTOR_CALIBRATION_FIELDS = [
    "run", "participant", "dof", "method", "servo_id", "point", "request_time_ns",
    "reference_deg", "reference_sd_deg", "motor_raw_median",
    "motor_shaft_deg", "motor_relative_deg", "motor_valid_pct",
    "serial_dropout_pct", "point_quality_ok", "point_quality_reason",
    "selected_for_fit",
    "origin_motor_shaft_deg", "slope", "intercept_deg", "fit_r2",
    "fit_mae_deg", "fit_rmse_deg", "calibration_reference_min_deg",
    "calibration_reference_max_deg", "calibration_span_deg",
    "calibration_quality_ok", "calibration_quality_reason",
]

MOTOR_ENDPOINT_FIELDS = [
    "run", "participant", "dof", "trial", "endpoint", "reference_deg",
    "motor_raw_median", "motor_relative_deg", "motor_estimate_deg",
    "error_deg", "absolute_error_deg", "motor_valid_pct",
    "serial_dropout_pct", "quality_ok", "quality_reason",
]

MOTOR_TRIAL_FIELDS = [
    "run", "participant", "dof", "trial", "samples", "total_samples",
    "valid_pct", "serial_dropout_pct", "bias_deg", "mae_deg", "rmse_deg",
    "max_abs_error_deg", "reference_rom_deg", "motor_rom_deg",
    "rom_error_deg", "rom_abs_error_deg", "rom_pct_error",
    "extrapolated_pct", "quality_ok", "quality_reason",
]

MOTOR_PARTICIPANT_FIELDS = [
    "participant", "dof", "valid_trials", "bias_deg", "mae_deg",
    "rmse_deg", "max_abs_error_deg", "rom_abs_error_deg",
    "rom_pct_error", "extrapolated_pct",
]

MOTOR_PAIRED_FIELDS = [
    "run", "participant", "dof", "trial", "time_s", "reference_deg",
    "motor_shaft_deg", "motor_relative_deg", "motor_estimate_deg",
    "error_deg", "extrapolated", "trial_quality_ok",
]


def calibration_requests(events: list[dict[str, str]]) -> list[tuple[int, int]]:
    """返回未被u撤销的三姿势标定 ``(请求序号, e键时间戳)``。"""
    requests: list[tuple[int, int]] = []
    for row in events:
        if row.get("event") == "calibration_endpoint":
            timestamp = as_int(row.get("host_time_ns"))
            number = as_int(row.get("detail", "").rsplit("_", 1)[-1])
            if timestamp is not None:
                requests.append((number or len(requests) + 1, timestamp))
        elif row.get("event") == "calibration_endpoint_undo":
            try:
                detail_data = json.loads(row.get("detail", ""))
            except (TypeError, json.JSONDecodeError):
                detail_data = {}
            number = as_int(str(detail_data.get("endpoint", "")))
            request_ns = as_int(str(detail_data.get("request_time_ns", "")))
            for index in range(len(requests) - 1, -1, -1):
                candidate_number, candidate_ns = requests[index]
                if request_ns is not None and candidate_ns != request_ns:
                    continue
                if number is not None and candidate_number != number:
                    continue
                requests.pop(index)
                break
    return requests


def unwrap_encoder_rows(
    telemetry: list[dict[str, str]], field: str
) -> list[tuple[int, int, float]]:
    """把0..4095编码器序列展开为连续电机轴角。"""
    samples: list[tuple[int, int, float]] = []
    previous_raw: int | None = None
    unwrapped_count = 0
    for row in sorted(telemetry, key=lambda item: as_int(item.get("host_time_ns")) or -1):
        timestamp = as_int(row.get("host_time_ns"))
        raw = as_int(row.get(field))
        if timestamp is None or raw is None or not 0 <= raw < ENCODER_COUNTS_PER_REV:
            continue
        if previous_raw is None:
            unwrapped_count = raw
        else:
            delta = (
                (raw - previous_raw + ENCODER_COUNTS_PER_REV // 2)
                % ENCODER_COUNTS_PER_REV
                - ENCODER_COUNTS_PER_REV // 2
            )
            unwrapped_count += delta
        samples.append(
            (timestamp, raw, unwrapped_count * 360.0 / ENCODER_COUNTS_PER_REV)
        )
        previous_raw = raw
    return samples


def telemetry_dropout_pct(
    telemetry: list[dict[str, str]], start_ns: int, end_ns: int
) -> float:
    sequences = [
        sequence
        for row in telemetry
        if (timestamp := as_int(row.get("host_time_ns"))) is not None
        and start_ns <= timestamp <= end_ns
        and (sequence := as_int(row.get("seq"))) is not None
    ]
    if len(sequences) < 2:
        return 0.0
    missing = max(0, sequences[-1] - sequences[0] + 1 - len(sequences))
    denominator = len(sequences) + missing
    return 0.0 if denominator == 0 else 100.0 * missing / denominator


def motor_window_stats(
    motor_samples: list[tuple[int, int, float]],
    telemetry: list[dict[str, str]],
    start_ns: int,
    end_ns: int,
) -> tuple[float | None, float | None, float, float]:
    selected = [sample for sample in motor_samples if start_ns <= sample[0] <= end_ns]
    telemetry_total = sum(
        1
        for row in telemetry
        if (timestamp := as_int(row.get("host_time_ns"))) is not None
        and start_ns <= timestamp <= end_ns
    )
    valid_pct = 0.0 if telemetry_total == 0 else 100.0 * len(selected) / telemetry_total
    shaft_median = statistics.median(sample[2] for sample in selected) if selected else None
    raw_median = (
        None
        if shaft_median is None
        else min(selected, key=lambda sample: abs(sample[2] - shaft_median))[1]
    )
    return (
        raw_median,
        shaft_median,
        valid_pct,
        telemetry_dropout_pct(telemetry, start_ns, end_ns),
    )


def fit_affine(points: list[tuple[float, float]]) -> dict[str, float]:
    """等权拟合 y=a*x+b，并返回可追溯的拟合残差。"""
    if len(points) < 2:
        raise ValueError("线性标定至少需要两个不同点")
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    x_mean = statistics.mean(xs)
    y_mean = statistics.mean(ys)
    denominator = sum((value - x_mean) ** 2 for value in xs)
    if denominator <= 0.0:
        raise ValueError("标定点的电机角没有有效跨度")
    slope = sum((x - x_mean) * (y - y_mean) for x, y in points) / denominator
    intercept = y_mean - slope * x_mean
    predictions = [slope * x + intercept for x in xs]
    errors = [prediction - actual for prediction, actual in zip(predictions, ys)]
    ss_total = sum((value - y_mean) ** 2 for value in ys)
    ss_residual = sum(error * error for error in errors)
    return {
        "slope": slope,
        "intercept": intercept,
        "r2": 1.0 if ss_total == 0.0 else 1.0 - ss_residual / ss_total,
        "mae": statistics.mean(abs(error) for error in errors),
        "rmse": math.sqrt(statistics.mean(error * error for error in errors)),
    }


def select_calibration_triplet(
    points: list[dict[str, Any]], dof: str
) -> tuple[list[dict[str, Any]], list[str]]:
    """从包含重试的标定窗口中选择跨度最大且彼此分离的三个姿势。"""
    best: tuple[tuple[float, float], list[dict[str, Any]]] | None = None
    for combination in itertools.combinations(points, 3):
        references = sorted(float(row["reference_deg"]) for row in combination)
        span = references[-1] - references[0]
        separation = min(
            references[index + 1] - references[index] for index in range(2)
        )
        score = (span, separation)
        if best is None or score > best[0]:
            best = (score, list(combination))
    if best is None:
        return [], ["fewer_than_three_valid_calibration_points"]
    span, separation = best[0]
    reasons: list[str] = []
    if span < MIN_CALIBRATION_SPAN_DEG[dof]:
        reasons.append(
            f"calibration_span_{span:.2f}_below_{MIN_CALIBRATION_SPAN_DEG[dof]:g}_deg"
        )
    if separation < MIN_CALIBRATION_POINT_SEPARATION_DEG:
        reasons.append("calibration_points_not_distinct")
    return best[1], reasons


def interpolate_motor_deg(
    motor_samples: list[tuple[int, int, float]], timestamp_ns: int,
    max_gap_ns: int = MAX_ALIGNMENT_GAP_NS,
) -> float | None:
    """用包围视觉帧的两条舵机遥测线性插值，不跨越长丢帧间隔。"""
    timestamps = [sample[0] for sample in motor_samples]
    index = bisect.bisect_left(timestamps, timestamp_ns)
    if index < len(motor_samples) and motor_samples[index][0] == timestamp_ns:
        return motor_samples[index][2]
    if index == 0 or index >= len(motor_samples):
        return None
    before = motor_samples[index - 1]
    after = motor_samples[index]
    if timestamp_ns - before[0] > max_gap_ns or after[0] - timestamp_ns > max_gap_ns:
        return None
    interval = after[0] - before[0]
    if interval <= 0:
        return None
    weight = (timestamp_ns - before[0]) / interval
    return before[2] + weight * (after[2] - before[2])


def build_motor_calibration(
    run_dir: Path,
    metadata: dict[str, Any],
    events: list[dict[str, str]],
    telemetry: list[dict[str, str]],
    frame_rows: list[dict[str, str]],
    args,
) -> tuple[dict[str, float], list[dict[str, Any]], list[tuple[int, int, float]]]:
    dof = str(metadata["dof"])
    participant = str(metadata["participant"])
    requests = calibration_requests(events)
    if not any(row.get("event") == "calibration_finish" for row in events):
        raise ValueError("三姿势标定未完成")
    if len(requests) < 3:
        raise ValueError("三姿势标定缺少3个e采样窗口")
    field = str(DOF_SERVO[dof]["field"])
    motor_samples = unwrap_encoder_rows(telemetry, field)
    if not motor_samples:
        raise ValueError(f"对应舵机字段 {field} 没有有效读数")
    config = metadata["endpoint_sampling"]
    delay_s = float(config["delay_s"])
    window_s = float(config["window_s"])
    point_rows: list[dict[str, Any]] = []
    valid_points: list[dict[str, Any]] = []
    source_rows = telemetry if dof == "side" else frame_rows

    for number, request_ns in requests:
        start_ns = request_ns + int(delay_s * 1e9)
        end_ns = start_ns + int(window_s * 1e9)
        if dof == "side":
            times, values, total, dropout = extract_side_endpoint(
                source_rows, start_ns, end_ns
            )
        else:
            times, values, total, dropout = extract_visual_endpoint(
                source_rows, dof, start_ns, end_ns
            )
        reference = analyze_triggered_endpoint(
            run_dir.name, participant, ACTIVE_CONDITION, dof, 0, number,
            request_ns, start_ns, end_ns, times, values, total, dropout, args,
        )
        raw_median, shaft_median, motor_valid_pct, serial_dropout = motor_window_stats(
            motor_samples, telemetry, start_ns, end_ns
        )
        reasons: list[str] = []
        if reference["quality_ok"] != 1:
            reasons.append(str(reference["quality_reason"]))
        if shaft_median is None:
            reasons.append("missing_motor_samples")
        if motor_valid_pct < args.min_valid_pct:
            reasons.append("motor_valid_samples_below_threshold")
        if serial_dropout > args.max_dropout_pct:
            reasons.append("serial_dropout_above_threshold")
        row = {
            "run": run_dir.name,
            "participant": participant,
            "dof": dof,
            "method": LEGACY_CALIBRATION_METHOD,
            "servo_id": DOF_SERVO[dof]["id"],
            "point": number,
            "request_time_ns": request_ns,
            "reference_deg": reference["angle_deg"],
            "reference_sd_deg": reference["sd_deg"],
            "motor_raw_median": "" if raw_median is None else round(raw_median, 4),
            "motor_shaft_deg": "" if shaft_median is None else round(shaft_median, 6),
            "motor_valid_pct": round(motor_valid_pct, 2),
            "serial_dropout_pct": round(serial_dropout, 2),
            "point_quality_ok": int(not reasons),
            "point_quality_reason": ";".join(reasons),
            "selected_for_fit": 0,
        }
        point_rows.append(row)
        if not reasons:
            valid_points.append(row)

    if len(valid_points) < 3:
        raise ValueError("少于3个有效标定姿势")
    valid_points, calibration_reasons = select_calibration_triplet(valid_points, dof)
    for row in valid_points:
        row["selected_for_fit"] = 1
    references = sorted(float(row["reference_deg"]) for row in valid_points)
    span = references[-1] - references[0]

    origin_row = min(valid_points, key=lambda row: abs(float(row["reference_deg"])))
    origin = float(origin_row["motor_shaft_deg"])
    fit_points = [
        (float(row["motor_shaft_deg"]) - origin, float(row["reference_deg"]))
        for row in valid_points
    ]
    fit = fit_affine(fit_points)
    model = {
        "origin": origin,
        "slope": fit["slope"],
        "intercept": fit["intercept"],
        "reference_min": references[0],
        "reference_max": references[-1],
        "reference_span": span,
    }
    for row in point_rows:
        shaft = as_float(str(row.get("motor_shaft_deg", "")))
        row.update(
            {
                "motor_relative_deg": "" if shaft is None else round(shaft - origin, 6),
                "origin_motor_shaft_deg": round(origin, 6),
                "slope": round(fit["slope"], 8),
                "intercept_deg": round(fit["intercept"], 6),
                "fit_r2": round(fit["r2"], 6),
                "fit_mae_deg": round(fit["mae"], 6),
                "fit_rmse_deg": round(fit["rmse"], 6),
                "calibration_reference_min_deg": round(references[0], 6),
                "calibration_reference_max_deg": round(references[-1], 6),
                "calibration_span_deg": round(span, 6),
                "calibration_quality_ok": int(not calibration_reasons),
                "calibration_quality_reason": ";".join(calibration_reasons),
            }
        )
    if calibration_reasons:
        raise ValueError(";".join(calibration_reasons))
    return model, point_rows, motor_samples


def build_trial1_endpoint_calibration(
    run_dir: Path,
    metadata: dict[str, Any],
    events: list[dict[str, str]],
    telemetry: list[dict[str, str]],
    endpoint_rows: list[dict[str, Any]],
    args,
) -> tuple[dict[str, float], list[dict[str, Any]], list[tuple[int, int, float]]]:
    """用Trial 1的两个ROM极限端点建立编码器到关节角的线性映射。

    两点恰好确定一条直线，因此拟合残差必然接近零；真正的误差指标只从
    Trial 2及之后的独立验证循环计算。
    """
    dof = str(metadata["dof"])
    participant = str(metadata["participant"])
    source_trial = int(metadata["motor_calibration"].get("source_trial", 1))
    if not any(
        row.get("event") == "calibration_finish"
        and as_int(row.get("trial")) == source_trial
        for row in events
    ):
        raise ValueError("Trial 1两端点电机标定未完成")

    valid_endpoints = [
        row for row in endpoint_rows
        if int(row.get("trial", -1)) == source_trial
        and row.get("quality_ok") == 1
        and as_float(str(row.get("angle_deg", ""))) is not None
    ]
    if len(valid_endpoints) < 2:
        raise ValueError("Trial 1缺少两个有效极限端点")
    low = min(valid_endpoints, key=lambda row: float(row["angle_deg"]))
    high = max(valid_endpoints, key=lambda row: float(row["angle_deg"]))
    references = [float(low["angle_deg"]), float(high["angle_deg"])]
    span = references[1] - references[0]
    if span < MIN_CALIBRATION_SPAN_DEG[dof]:
        raise ValueError(
            f"calibration_span_{span:.2f}_below_"
            f"{MIN_CALIBRATION_SPAN_DEG[dof]:g}_deg"
        )

    field = str(DOF_SERVO[dof]["field"])
    motor_samples = unwrap_encoder_rows(telemetry, field)
    if not motor_samples:
        raise ValueError(f"对应舵机字段 {field} 没有有效读数")

    point_rows: list[dict[str, Any]] = []
    for point, endpoint in enumerate((low, high), start=1):
        start_ns = int(endpoint["window_start_ns"])
        end_ns = int(endpoint["window_end_ns"])
        raw_median, shaft_median, motor_valid_pct, serial_dropout = motor_window_stats(
            motor_samples, telemetry, start_ns, end_ns
        )
        reasons: list[str] = []
        if shaft_median is None:
            reasons.append("missing_motor_samples")
        if motor_valid_pct < args.min_valid_pct:
            reasons.append("motor_valid_samples_below_threshold")
        if serial_dropout > args.max_dropout_pct:
            reasons.append("serial_dropout_above_threshold")
        point_rows.append(
            {
                "run": run_dir.name,
                "participant": participant,
                "dof": dof,
                "method": TRIAL1_CALIBRATION_METHOD,
                "servo_id": DOF_SERVO[dof]["id"],
                "point": point,
                "request_time_ns": endpoint["request_time_ns"],
                "reference_deg": endpoint["angle_deg"],
                "reference_sd_deg": endpoint["sd_deg"],
                "motor_raw_median": "" if raw_median is None else round(raw_median, 4),
                "motor_shaft_deg": "" if shaft_median is None else round(shaft_median, 6),
                "motor_valid_pct": round(motor_valid_pct, 2),
                "serial_dropout_pct": round(serial_dropout, 2),
                "point_quality_ok": int(not reasons),
                "point_quality_reason": ";".join(reasons),
                "selected_for_fit": 1,
            }
        )
    invalid = [row for row in point_rows if row["point_quality_ok"] != 1]
    if invalid:
        raise ValueError(
            "Trial 1标定端点的电机数据无效: "
            + ";".join(str(row["point_quality_reason"]) for row in invalid)
        )

    origin_row = min(point_rows, key=lambda row: abs(float(row["reference_deg"])))
    origin = float(origin_row["motor_shaft_deg"])
    fit_points = [
        (float(row["motor_shaft_deg"]) - origin, float(row["reference_deg"]))
        for row in point_rows
    ]
    fit = fit_affine(fit_points)
    model = {
        "origin": origin,
        "slope": fit["slope"],
        "intercept": fit["intercept"],
        "reference_min": references[0],
        "reference_max": references[1],
        "reference_span": span,
    }
    for row in point_rows:
        shaft = float(row["motor_shaft_deg"])
        row.update(
            {
                "motor_relative_deg": round(shaft - origin, 6),
                "origin_motor_shaft_deg": round(origin, 6),
                "slope": round(fit["slope"], 8),
                "intercept_deg": round(fit["intercept"], 6),
                "fit_r2": round(fit["r2"], 6),
                "fit_mae_deg": round(fit["mae"], 6),
                "fit_rmse_deg": round(fit["rmse"], 6),
                "calibration_reference_min_deg": round(references[0], 6),
                "calibration_reference_max_deg": round(references[1], 6),
                "calibration_span_deg": round(span, 6),
                "calibration_quality_ok": 1,
                "calibration_quality_reason": "",
            }
        )
    return model, point_rows, motor_samples


def paired_validation_samples(
    run_dir: Path,
    metadata: dict[str, Any],
    interval: tuple[int, int],
    trial: int,
    telemetry: list[dict[str, str]],
    frame_rows: list[dict[str, str]],
    motor_samples: list[tuple[int, int, float]],
    model: dict[str, float],
) -> tuple[list[dict[str, Any]], int, float]:
    dof = str(metadata["dof"])
    participant = str(metadata["participant"])
    start_ns, end_ns = interval
    pairs: list[dict[str, Any]] = []
    if dof == "side":
        motor_by_time = {sample[0]: sample[2] for sample in motor_samples}
        candidates = [
            row for row in telemetry
            if (timestamp := as_int(row.get("host_time_ns"))) is not None
            and start_ns <= timestamp <= end_ns
        ]
        source = [
            (as_int(row.get("host_time_ns")), as_float(row.get("side_deg")))
            for row in candidates
        ]
        source_with_motor = [
            (timestamp, reference, motor_by_time.get(timestamp))
            for timestamp, reference in source
        ]
    else:
        candidates = [
            row for row in frame_rows
            if (timestamp := as_int(row.get("host_time_ns"))) is not None
            and start_ns <= timestamp <= end_ns
        ]
        source_with_motor = []
        for row in candidates:
            timestamp = as_int(row.get("host_time_ns"))
            reference = as_float(row.get(f"{dof}_deg"))
            motor = (
                None if timestamp is None
                else interpolate_motor_deg(motor_samples, timestamp)
            )
            source_with_motor.append((timestamp, reference, motor))

    for timestamp, reference, motor_shaft in source_with_motor:
        if timestamp is None or reference is None or motor_shaft is None:
            continue
        relative = motor_shaft - model["origin"]
        estimate = model["slope"] * relative + model["intercept"]
        error = estimate - reference
        pairs.append(
            {
                "run": run_dir.name,
                "participant": participant,
                "dof": dof,
                "trial": trial,
                "time_s": round((timestamp - start_ns) / 1e9, 6),
                "reference_deg": round(reference, 6),
                "motor_shaft_deg": round(motor_shaft, 6),
                "motor_relative_deg": round(relative, 6),
                "motor_estimate_deg": round(estimate, 6),
                "error_deg": round(error, 6),
                "extrapolated": int(
                    reference < model["reference_min"]
                    or reference > model["reference_max"]
                ),
                "trial_quality_ok": 0,
            }
        )
    dropout = telemetry_dropout_pct(telemetry, start_ns, end_ns)
    return pairs, len(candidates), dropout


def motor_endpoint_rows(
    run_dir: Path,
    metadata: dict[str, Any],
    endpoints: list[dict[str, Any]],
    telemetry: list[dict[str, str]],
    motor_samples: list[tuple[int, int, float]],
    model: dict[str, float],
    args,
) -> list[dict[str, Any]]:
    output: list[dict[str, Any]] = []
    for endpoint in endpoints:
        start_ns = int(endpoint["window_start_ns"])
        end_ns = int(endpoint["window_end_ns"])
        raw, shaft, valid_pct, dropout = motor_window_stats(
            motor_samples, telemetry, start_ns, end_ns
        )
        reasons: list[str] = []
        if endpoint.get("quality_ok") != 1:
            reasons.append(str(endpoint.get("quality_reason", "invalid_reference_endpoint")))
        if shaft is None:
            reasons.append("missing_motor_samples")
        if valid_pct < args.min_valid_pct:
            reasons.append("motor_valid_samples_below_threshold")
        if dropout > args.max_dropout_pct:
            reasons.append("serial_dropout_above_threshold")
        reference = as_float(str(endpoint.get("angle_deg", "")))
        relative = None if shaft is None else shaft - model["origin"]
        estimate = (
            None if relative is None
            else model["slope"] * relative + model["intercept"]
        )
        error = None if reference is None or estimate is None else estimate - reference
        output.append(
            {
                "run": run_dir.name,
                "participant": metadata["participant"],
                "dof": metadata["dof"],
                "trial": endpoint["trial"],
                "endpoint": endpoint["endpoint"],
                "reference_deg": "" if reference is None else round(reference, 6),
                "motor_raw_median": "" if raw is None else round(raw, 4),
                "motor_relative_deg": "" if relative is None else round(relative, 6),
                "motor_estimate_deg": "" if estimate is None else round(estimate, 6),
                "error_deg": "" if error is None else round(error, 6),
                "absolute_error_deg": "" if error is None else round(abs(error), 6),
                "motor_valid_pct": round(valid_pct, 2),
                "serial_dropout_pct": round(dropout, 2),
                "quality_ok": int(not reasons and error is not None),
                "quality_reason": ";".join(reasons),
            }
        )
    return output


def analyze_motor_run(
    run_dir: Path,
    metadata: dict[str, Any],
    trial_rows: list[dict[str, Any]],
    endpoint_rows: list[dict[str, Any]],
    args,
) -> tuple[
    list[dict[str, Any]], list[dict[str, Any]],
    list[dict[str, Any]], list[dict[str, Any]],
]:
    if int(metadata.get("schema_version", 0)) < MIN_SCHEMA_VERSION:
        raise ValueError("需要schema_version 5以上的隔离策略与电机标定数据")
    expected_mapping = metadata.get("servo_mapping")
    if expected_mapping != DOF_SERVO:
        raise ValueError("servo_mapping与ID1=PIP、ID2=MCP、ID3=侧摆不一致")
    calibration_config = metadata.get("motor_calibration")
    if (
        not isinstance(calibration_config, dict)
        or calibration_config.get("method") not in SUPPORTED_CALIBRATION_METHODS
    ):
        raise ValueError("缺少受支持的电机标定配置")
    calibration_method = str(calibration_config["method"])

    events = read_csv(run_dir / "events.csv")
    telemetry = read_csv(run_dir / "telemetry.csv")
    frame_rows = read_csv(run_dir / "frames.csv") if metadata["dof"] != "side" else []
    if calibration_method == TRIAL1_CALIBRATION_METHOD:
        model, calibration_rows, motor_samples = build_trial1_endpoint_calibration(
            run_dir, metadata, events, telemetry, endpoint_rows, args
        )
        source_trial = int(calibration_config.get("source_trial", 1))
        validation_endpoint_rows = [
            row for row in endpoint_rows if int(row["trial"]) != source_trial
        ]
    else:
        model, calibration_rows, motor_samples = build_motor_calibration(
            run_dir, metadata, events, telemetry, frame_rows, args
        )
        source_trial = None
        validation_endpoint_rows = endpoint_rows
    intervals = trial_intervals(events)
    endpoint_comparisons = motor_endpoint_rows(
        run_dir, metadata, validation_endpoint_rows, telemetry, motor_samples, model, args
    )
    rom_quality = {
        int(row["trial"]): row.get("quality_ok") == 1 for row in trial_rows
    }
    comparisons_by_trial: dict[int, list[dict[str, Any]]] = {}
    for row in endpoint_comparisons:
        comparisons_by_trial.setdefault(int(row["trial"]), []).append(row)

    motor_trials: list[dict[str, Any]] = []
    all_pairs: list[dict[str, Any]] = []
    for trial, interval in sorted(intervals.items()):
        if source_trial is not None and trial == source_trial:
            continue
        pairs, total_samples, serial_dropout = paired_validation_samples(
            run_dir, metadata, interval, trial, telemetry, frame_rows,
            motor_samples, model,
        )
        valid_pct = 0.0 if total_samples == 0 else 100.0 * len(pairs) / total_samples
        errors = [float(row["error_deg"]) for row in pairs]
        extrapolated_pct = (
            0.0 if not pairs
            else 100.0 * sum(int(row["extrapolated"]) for row in pairs) / len(pairs)
        )
        reasons: list[str] = []
        if not rom_quality.get(trial, False):
            reasons.append("reference_trial_invalid")
        if len(errors) < 2:
            reasons.append("insufficient_paired_samples")
        if valid_pct < args.min_valid_pct:
            reasons.append("paired_samples_below_threshold")
        if serial_dropout > args.max_dropout_pct:
            reasons.append("serial_dropout_above_threshold")

        endpoint_group = [
            row for row in comparisons_by_trial.get(trial, [])
            if row.get("quality_ok") == 1
        ]
        reference_rom = motor_rom = rom_error = rom_abs_error = rom_pct_error = None
        if len(endpoint_group) >= 2:
            low = min(endpoint_group, key=lambda row: float(row["reference_deg"]))
            high = max(endpoint_group, key=lambda row: float(row["reference_deg"]))
            reference_rom = float(high["reference_deg"]) - float(low["reference_deg"])
            motor_rom = float(high["motor_estimate_deg"]) - float(low["motor_estimate_deg"])
            rom_error = motor_rom - reference_rom
            rom_abs_error = abs(rom_error)
            if reference_rom > 0.0:
                rom_pct_error = 100.0 * rom_abs_error / reference_rom
        else:
            reasons.append("fewer_than_two_valid_motor_endpoints")

        quality_ok = int(not reasons)
        for row in pairs:
            row["trial_quality_ok"] = quality_ok
        all_pairs.extend(pairs)
        motor_trials.append(
            {
                "run": run_dir.name,
                "participant": metadata["participant"],
                "dof": metadata["dof"],
                "trial": trial,
                "samples": len(pairs),
                "total_samples": total_samples,
                "valid_pct": round(valid_pct, 2),
                "serial_dropout_pct": round(serial_dropout, 2),
                "bias_deg": "" if not errors else round(statistics.mean(errors), 6),
                "mae_deg": "" if not errors else round(statistics.mean(abs(value) for value in errors), 6),
                "rmse_deg": "" if not errors else round(math.sqrt(statistics.mean(value * value for value in errors)), 6),
                "max_abs_error_deg": "" if not errors else round(max(abs(value) for value in errors), 6),
                "reference_rom_deg": "" if reference_rom is None else round(reference_rom, 6),
                "motor_rom_deg": "" if motor_rom is None else round(motor_rom, 6),
                "rom_error_deg": "" if rom_error is None else round(rom_error, 6),
                "rom_abs_error_deg": "" if rom_abs_error is None else round(rom_abs_error, 6),
                "rom_pct_error": "" if rom_pct_error is None else round(rom_pct_error, 6),
                "extrapolated_pct": round(extrapolated_pct, 2),
                "quality_ok": quality_ok,
                "quality_reason": ";".join(reasons),
            }
        )
    return calibration_rows, endpoint_comparisons, motor_trials, all_pairs


def motor_participant_summaries(
    trial_rows: list[dict[str, Any]]
) -> list[dict[str, Any]]:
    groups: dict[tuple[str, str], list[dict[str, Any]]] = {}
    for row in trial_rows:
        if row.get("quality_ok") == 1:
            groups.setdefault((str(row["participant"]), str(row["dof"])), []).append(row)
    output: list[dict[str, Any]] = []
    for (participant, dof), rows in sorted(groups.items()):
        def mean_field(name: str) -> float:
            return statistics.mean(float(row[name]) for row in rows)

        output.append(
            {
                "participant": participant,
                "dof": dof,
                "valid_trials": len(rows),
                "bias_deg": round(mean_field("bias_deg"), 6),
                "mae_deg": round(mean_field("mae_deg"), 6),
                "rmse_deg": round(mean_field("rmse_deg"), 6),
                "max_abs_error_deg": round(max(float(row["max_abs_error_deg"]) for row in rows), 6),
                "rom_abs_error_deg": round(mean_field("rom_abs_error_deg"), 6),
                "rom_pct_error": round(mean_field("rom_pct_error"), 6),
                "extrapolated_pct": round(mean_field("extrapolated_pct"), 2),
            }
        )
    return output


def motor_descriptive_rows(
    participant_rows: list[dict[str, Any]]
) -> list[dict[str, Any]]:
    """以参与者而非连续帧为统计单位生成论文描述性统计。"""
    output: list[dict[str, Any]] = []
    for dof in ("mcp", "pip", "side"):
        dof_rows = [row for row in participant_rows if row["dof"] == dof]
        for metric in (
            "bias_deg", "mae_deg", "rmse_deg", "max_abs_error_deg",
            "rom_abs_error_deg", "rom_pct_error",
        ):
            values = [float(row[metric]) for row in dof_rows]
            if not values:
                continue
            output.append(
                {
                    "dof": dof,
                    "metric": metric,
                    "n": len(values),
                    "mean": round(statistics.mean(values), 6),
                    "sd": round(statistics.stdev(values), 6) if len(values) > 1 else 0.0,
                    "median": round(statistics.median(values), 6),
                    "q1": round(percentile(values, 25), 6),
                    "q3": round(percentile(values, 75), 6),
                    "min": round(min(values), 6),
                    "max": round(max(values), 6),
                }
            )
    return output


PARTICIPANT_SUMMARY_FIELDS = [
    "participant", "condition", "dof", "valid_trials",
    "q_min_deg", "q_max_deg", "rom_deg", "rom_sd_deg",
]


def participant_summaries(trials: list[dict[str, Any]]) -> list[dict[str, Any]]:
    groups: dict[tuple[str, str, str], list[dict[str, Any]]] = {}
    for row in trials:
        if row.get("quality_ok") != 1:
            continue
        key = (row["participant"], row["condition"], row["dof"])
        groups.setdefault(key, []).append(row)

    output: list[dict[str, Any]] = []
    for (participant, condition, dof), rows in sorted(groups.items()):
        rom_values = [float(row["rom_deg"]) for row in rows]
        output.append(
            {
                "participant": participant,
                "condition": condition,
                "dof": dof,
                "valid_trials": len(rows),
                "q_min_deg": round(statistics.mean(float(row["q_min_deg"]) for row in rows), 4),
                "q_max_deg": round(statistics.mean(float(row["q_max_deg"]) for row in rows), 4),
                "rom_deg": round(statistics.mean(rom_values), 4),
                "rom_sd_deg": round(statistics.stdev(rom_values), 4) if len(rom_values) > 1 else 0.0,
            }
        )
    return output


FLEXION_FIELDS = [
    "participant",
    "mcp_q_min_deg", "mcp_q_max_deg", "mcp_rom_deg",
    "pip_q_min_deg", "pip_q_max_deg", "pip_rom_deg",
]


def worn_flexion(summary: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """整理每名参与者按自由度隔离策略佩戴外骨骼时的 MCP/PIP 结果。"""
    lookup = {
        (row["participant"], row["dof"]): row
        for row in summary
        if row["condition"] == ACTIVE_CONDITION and row["dof"] in ("mcp", "pip")
    }
    participants = sorted({participant for participant, _ in lookup})
    output: list[dict[str, Any]] = []
    for participant in participants:
        output_row: dict[str, Any] = {"participant": participant}
        for dof in ("mcp", "pip"):
            source = lookup.get((participant, dof))
            for metric in ("q_min_deg", "q_max_deg", "rom_deg"):
                output_row[f"{dof}_{metric}"] = "" if source is None else source[metric]
        output.append(output_row)
    return output


SIDE_FIELDS = ["participant", "negative_endpoint_deg", "positive_endpoint_deg", "worn_side_rom_deg"]


def side_summary(summary: list[dict[str, Any]]) -> list[dict[str, Any]]:
    output = []
    for row in summary:
        if row["condition"] == ACTIVE_CONDITION and row["dof"] == "side":
            output.append(
                {
                    "participant": row["participant"],
                    "negative_endpoint_deg": row["q_min_deg"],
                    "positive_endpoint_deg": row["q_max_deg"],
                    "worn_side_rom_deg": row["rom_deg"],
                }
            )
    return sorted(output, key=lambda item: item["participant"])


def percentile(values: list[float], percent: float) -> float:
    ordered = sorted(values)
    if not ordered:
        return math.nan
    position = (len(ordered) - 1) * percent / 100.0
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def descriptive_rows(flexion: list[dict[str, Any]], side: list[dict[str, Any]]) -> list[dict[str, Any]]:
    metrics = [
        ("mcp_rom_deg", flexion),
        ("pip_rom_deg", flexion),
        ("worn_side_rom_deg", side),
    ]
    output = []
    for metric, source in metrics:
        values = [float(row[metric]) for row in source if row.get(metric) not in (None, "")]
        if not values:
            continue
        output.append(
            {
                "metric": metric,
                "n": len(values),
                "mean": round(statistics.mean(values), 4),
                "sd": round(statistics.stdev(values), 4) if len(values) > 1 else 0.0,
                "median": round(statistics.median(values), 4),
                "q1": round(percentile(values, 25), 4),
                "q3": round(percentile(values, 75), 4),
                "min": round(min(values), 4),
                "max": round(max(values), 4),
            }
        )
    return output


def markdown_table(headers: list[str], rows: Iterable[Iterable[Any]]) -> str:
    lines = ["| " + " | ".join(headers) + " |", "|" + "|".join(["---"] * len(headers)) + "|"]
    for row in rows:
        lines.append("| " + " | ".join("" if value is None else str(value) for value in row) + " |")
    return "\n".join(lines)


def write_report(
    path: Path, flexion, side, descriptive, invalid_count: int,
    motor_participants: list[dict[str, Any]] | None = None,
    motor_descriptive: list[dict[str, Any]] | None = None,
) -> None:
    lines = [
        "# Mglove 佩戴状态人体 ROM 初步结果\n",
        "> 本报告按参与者汇总；每名参与者的重复循环先取平均。",
        "> 隔离策略以各采集目录metadata.json为准；当前协议在MCP/PIP屈伸时释放ID 1/2并仅保持侧摆ID 3，侧摆时释放ID 3并保持ID 1/2。",
        "> 样本为小样本初步验证，不作一般人群统计推断。\n",
        "## 佩戴状态 MCP/PIP 屈伸\n",
        markdown_table(
            ["Participant", "MCP negative endpoint", "MCP positive endpoint", "MCP ROM",
             "PIP negative endpoint", "PIP positive endpoint", "PIP ROM"],
            [
                [row[field] for field in FLEXION_FIELDS]
                for row in flexion
            ],
        ),
        "\n## 佩戴状态 MCP 侧摆\n",
        markdown_table(
            ["Participant", "Negative endpoint", "Positive endpoint", "ROM"],
            [[row[field] for field in SIDE_FIELDS] for row in side],
        ),
        "\n## 描述性统计\n",
        markdown_table(
            ["Metric", "n", "Mean", "SD", "Median", "Q1", "Q3", "Min", "Max"],
            [[row[key] for key in ("metric", "n", "mean", "sd", "median", "q1", "q3", "min", "max")] for row in descriptive],
        ),
        f"\n质量检查未通过的循环数：**{invalid_count}**。这些循环未进入参与者汇总。\n",
    ]
    if motor_participants:
        lines.extend(
            [
                "\n## 电机编码器关节角估计误差\n",
                "> 当前流程使用Trial 1的两个极限端点建立电机线性映射，Trial 2--5作为4个独立验证循环；旧数据仍兼容独立三姿势标定。侧摆虽然旋转轴重合，但仍通过拟合估计ID 3到人手关节的实际传动比。",
                "> 两点标定必然得到近零拟合残差，不能把标定R2、MAE或RMSE作为精度证据；精度结论仅来自Trial 2--5。",
                "> 该结果是按自由度隔离策略佩戴状态下的编码器估计误差，不是主动控制误差。\n",
                markdown_table(
                    [
                        "Participant", "DOF", "Valid trials", "Bias (deg)",
                        "MAE (deg)", "RMSE (deg)", "Max abs. (deg)",
                        "ROM abs. error (deg)", "ROM error (%)",
                    ],
                    [
                        [
                            row["participant"], row["dof"], row["valid_trials"],
                            row["bias_deg"], row["mae_deg"], row["rmse_deg"],
                            row["max_abs_error_deg"], row["rom_abs_error_deg"],
                            row["rom_pct_error"],
                        ]
                        for row in motor_participants
                    ],
                ),
            ]
        )
    if motor_descriptive:
        lines.extend(
            [
                "\n### 电机误差描述性统计（参与者为统计单位）\n",
                markdown_table(
                    ["DOF", "Metric", "n", "Mean", "SD", "Median", "Q1", "Q3", "Min", "Max"],
                    [
                        [row[key] for key in (
                            "dof", "metric", "n", "mean", "sd", "median",
                            "q1", "q3", "min", "max",
                        )]
                        for row in motor_descriptive
                    ],
                ),
            ]
        )
    path.write_text("\n".join(lines), encoding="utf-8")


def create_plots(
    data_dir: Path,
    output_dir: Path,
    flexion,
    side,
    participants_path: Path | None,
) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("WARN: 未安装 matplotlib，跳过 SVG/PNG；CSV和Markdown已生成", file=sys.stderr)
        return

    flexion_points = []
    for row in flexion:
        for dof in ("mcp", "pip"):
            value = row.get(f"{dof}_rom_deg")
            if value not in (None, ""):
                flexion_points.append((row["participant"], dof.upper(), float(value)))
    if flexion_points:
        fig, ax = plt.subplots(figsize=(6, 5))
        x_map = {"MCP": 0, "PIP": 1}
        participant_ids = sorted({point[0] for point in flexion_points})
        center = (len(participant_ids) - 1) / 2.0
        offsets = {
            participant: (index - center) * 0.035
            for index, participant in enumerate(participant_ids)
        }
        for participant, dof, value in flexion_points:
            ax.scatter(
                x_map[dof] + offsets[participant], value,
                label=participant if dof == "MCP" else None,
            )
        ax.set_xticks([0, 1], ["MCP", "PIP"])
        ax.set_ylabel("ROM (deg)")
        ax.set_title("Worn-isolated MCP/PIP flexion ROM")
        ax.grid(True, axis="y", alpha=0.3)
        ax.legend(fontsize=8)
        fig.tight_layout()
        for suffix in ("png", "svg"):
            fig.savefig(output_dir / f"flexion_rom.{suffix}", dpi=300)
        plt.close(fig)
    create_motor_plots(
        output_dir, [], [], data_dir=data_dir, flexion=flexion,
        side=side, participants_path=participants_path,
    )


def create_motor_plots(
    output_dir: Path,
    paired_rows: list[dict[str, Any]],
    participant_rows: list[dict[str, Any]],
    data_dir: Path | None = None,
    flexion=None,
    side=None,
    participants_path: Path | None = None,
) -> None:
    """生成电机估计角一致性、个体误差和代表性时间曲线。"""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return

    valid_pairs = [row for row in paired_rows if row.get("trial_quality_ok") == 1]
    dofs = [dof for dof in ("mcp", "pip", "side") if any(row["dof"] == dof for row in valid_pairs)]
    if dofs:
        fig, axes = plt.subplots(1, len(dofs), figsize=(5 * len(dofs), 4.5), squeeze=False)
        for axis, dof in zip(axes[0], dofs):
            rows = [row for row in valid_pairs if row["dof"] == dof]
            reference = [float(row["reference_deg"]) for row in rows]
            estimate = [float(row["motor_estimate_deg"]) for row in rows]
            axis.scatter(reference, estimate, s=8, alpha=0.35)
            lo = min(reference + estimate)
            hi = max(reference + estimate)
            axis.plot([lo, hi], [lo, hi], "k--", linewidth=1)
            axis.set_xlabel("Reference angle (deg)")
            axis.set_ylabel("Motor-estimated angle (deg)")
            axis.set_title(dof.upper())
            axis.grid(True, alpha=0.3)
        fig.suptitle("Motor encoder estimate vs reference")
        fig.tight_layout()
        for suffix in ("png", "svg"):
            fig.savefig(output_dir / f"motor_reference_agreement.{suffix}", dpi=300)
        plt.close(fig)

    if participant_rows:
        fig, ax = plt.subplots(figsize=(8, 5))
        dof_x = {"mcp": 0, "pip": 1, "side": 2}
        participants = sorted({str(row["participant"]) for row in participant_rows})
        center = (len(participants) - 1) / 2.0
        offsets = {
            participant: (index - center) * 0.035
            for index, participant in enumerate(participants)
        }
        for row in participant_rows:
            ax.scatter(
                dof_x[str(row["dof"])] + offsets[str(row["participant"])],
                float(row["mae_deg"]),
                label=row["participant"] if row["dof"] == "mcp" else None,
            )
        ax.set_xticks([0, 1, 2], ["MCP flexion", "PIP flexion", "MCP side"])
        ax.set_ylabel("MAE (deg)")
        ax.set_title("Participant-level motor encoder estimation error")
        ax.grid(True, axis="y", alpha=0.3)
        if participants:
            ax.legend(fontsize=8)
        fig.tight_layout()
        for suffix in ("png", "svg"):
            fig.savefig(output_dir / f"motor_error_individual.{suffix}", dpi=300)
        plt.close(fig)

    representatives: list[tuple[str, list[dict[str, Any]]]] = []
    for dof in ("mcp", "pip", "side"):
        rows = [row for row in valid_pairs if row["dof"] == dof]
        if not rows:
            continue
        first_key = (rows[0]["participant"], rows[0]["trial"], rows[0]["run"])
        selected = [
            row for row in rows
            if (row["participant"], row["trial"], row["run"]) == first_key
        ]
        representatives.append((dof, selected))
    if representatives:
        fig, axes = plt.subplots(
            len(representatives), 1,
            figsize=(9, 2.6 * len(representatives)), squeeze=False,
        )
        for axis, (dof, rows) in zip(axes[:, 0], representatives):
            times = [float(row["time_s"]) for row in rows]
            axis.plot(times, [float(row["reference_deg"]) for row in rows], label="Reference")
            axis.plot(times, [float(row["motor_estimate_deg"]) for row in rows], label="Motor estimate", alpha=0.85)
            axis.set_ylabel("Angle (deg)")
            axis.set_title(dof.upper(), loc="left")
            axis.grid(True, alpha=0.3)
            axis.legend(fontsize=8)
        axes[-1, 0].set_xlabel("Time within trial (s)")
        fig.suptitle("Representative reference and motor-estimated angles")
        fig.tight_layout()
        for suffix in ("png", "svg"):
            fig.savefig(output_dir / f"motor_representative_timeseries.{suffix}", dpi=300)
        plt.close(fig)

    # 不提供data_dir时仅生成电机误差图；create_plots会传入这些参数生成原ROM图。
    if data_dir is None:
        return
    flexion = [] if flexion is None else flexion
    side = [] if side is None else side

    # 每类选择首个有效采集，作为论文方法/结果中的代表性时间曲线。
    representative: dict[tuple[str, str], tuple[list[float], list[float]]] = {}
    for metadata_path in sorted(data_dir.rglob("metadata.json")):
        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        condition = metadata.get("condition")
        if condition != ACTIVE_CONDITION or incomplete_run_reason(metadata) is not None:
            continue
        dof = metadata.get("dof")
        key = (condition, dof)
        if key in representative:
            continue
        run_dir = metadata_path.parent
        source_rows = read_csv(
            run_dir / ("telemetry.csv" if dof == "side" else "frames.csv")
        )
        points: list[tuple[float, float]] = []
        for row in source_rows:
            timestamp = as_int(row.get("host_time_ns"))
            if dof == "side":
                value = as_float(row.get("side_deg"))
            else:
                value = as_float(row.get(f"{dof}_deg"))
            if timestamp is not None and value is not None:
                points.append((timestamp / 1e9, value))
        if points:
            origin = points[0][0]
            representative[key] = (
                [point[0] - origin for point in points],
                [point[1] for point in points],
            )

    if representative:
        ordered_keys = [
            key for key in (
                (ACTIVE_CONDITION, "mcp"),
                (ACTIVE_CONDITION, "pip"),
                (ACTIVE_CONDITION, "side"),
            ) if key in representative
        ]
        fig, axes = plt.subplots(len(ordered_keys), 1, figsize=(9, 2.3 * len(ordered_keys)), squeeze=False)
        for axis, key in zip(axes[:, 0], ordered_keys):
            times, values = representative[key]
            axis.plot(times, values, linewidth=1.1)
            axis.set_ylabel("Angle (deg)")
            axis.set_title(f"{key[0]} / {key[1]}", loc="left", fontsize=10)
            axis.grid(True, alpha=0.3)
        axes[-1, 0].set_xlabel("Time (s)")
        fig.suptitle("Representative ROM time series")
        fig.tight_layout()
        for suffix in ("png", "svg"):
            fig.savefig(output_dir / f"representative_timeseries.{suffix}", dpi=300)
        plt.close(fig)

    if side:
        fig, ax = plt.subplots(figsize=(7, 4.5))
        for index, row in enumerate(side):
            lo = float(row["negative_endpoint_deg"])
            hi = float(row["positive_endpoint_deg"])
            ax.plot([lo, hi], [index, index], "o-", linewidth=2)
        ax.axvline(0, color="black", linestyle="--", linewidth=1)
        ax.set_yticks(range(len(side)), [row["participant"] for row in side])
        ax.set_xlabel("AS5600 side-swing angle (deg)")
        ax.set_title("Worn-isolated MCP side-swing range")
        ax.grid(True, axis="x", alpha=0.3)
        fig.tight_layout()
        for suffix in ("png", "svg"):
            fig.savefig(output_dir / f"side_swing_ranges.{suffix}", dpi=300)
        plt.close(fig)

    if participants_path and participants_path.exists():
        participant_rows = read_csv(participants_path)
        hand_length = {
            row.get("participant", ""): as_float(row.get("hand_length_mm"))
            for row in participant_rows
        }
        fig, ax = plt.subplots(figsize=(7, 5))
        plotted = False
        for dof, marker in (("mcp", "o"), ("pip", "s")):
            x_values, y_values = [], []
            for row in flexion:
                x = hand_length.get(row["participant"])
                y = as_float(str(row.get(f"{dof}_rom_deg", "")))
                if x is not None and y is not None:
                    x_values.append(x)
                    y_values.append(y)
            if x_values:
                ax.scatter(x_values, y_values, marker=marker, label=dof.upper())
                plotted = True
        if plotted:
            ax.set_xlabel("Hand length (mm)")
            ax.set_ylabel("Worn-isolated ROM (deg)")
            ax.set_title("Exploratory hand-size and ROM relationship")
            ax.grid(True, alpha=0.3)
            ax.legend()
            fig.tight_layout()
            for suffix in ("png", "svg"):
                fig.savefig(output_dir / f"hand_size_rom.{suffix}", dpi=300)
        plt.close(fig)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="分析 Mglove 人体 ROM 数据")
    parser.add_argument("--data", type=Path, required=True, help="rom_capture.py 的 data 目录")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--participants", type=Path, help="participants.csv")
    parser.add_argument("--max-endpoint-drift", type=float, default=1.0)
    parser.add_argument(
        "--max-endpoint-sd",
        type=float,
        help="覆盖全部自由度的端点标准差阈值；默认视觉2°、侧摆0.5°",
    )
    parser.add_argument("--min-valid-pct", type=float, default=95.0)
    parser.add_argument("--max-dropout-pct", type=float, default=5.0)
    parser.add_argument("--no-plots", action="store_true")
    return parser


def main() -> None:
    args = build_parser().parse_args()
    discovered_run_dirs = sorted(path.parent for path in args.data.rglob("metadata.json"))
    run_dirs: list[Path] = []
    excluded_runs: list[str] = []
    for run_dir in discovered_run_dirs:
        try:
            metadata = json.loads((run_dir / "metadata.json").read_text(encoding="utf-8"))
        except Exception as exc:
            excluded_runs.append(f"{run_dir}: metadata_error: {exc}")
            continue
        if metadata.get("condition") != ACTIVE_CONDITION:
            excluded_runs.append(f"{run_dir}: excluded_condition={metadata.get('condition')}")
            continue
        incomplete_reason = incomplete_run_reason(metadata)
        if incomplete_reason is not None:
            excluded_runs.append(f"{run_dir}: {incomplete_reason}")
            continue
        endpoint_config = metadata.get("endpoint_sampling")
        if (
            not isinstance(endpoint_config, dict)
            or endpoint_config.get("method") != "triggered_median"
        ):
            excluded_runs.append(
                f"{run_dir}: unsupported_endpoint_sampling; "
                "请使用当前rom_capture.py重新采集"
            )
            continue
        if int(metadata.get("schema_version", 0)) < MIN_SCHEMA_VERSION:
            excluded_runs.append(
                f"{run_dir}: schema_version<5; 需要当前隔离策略编码器验证数据"
            )
            continue
        dof = metadata.get("dof")
        if (
            not isinstance(dof, str)
            or not isolation_config_matches(metadata, dof)
        ):
            excluded_runs.append(f"{run_dir}: 自由度释放/保持配置缺失或不匹配")
            continue
        if metadata.get("servo_mapping") != DOF_SERVO:
            excluded_runs.append(
                f"{run_dir}: servo_mapping不匹配ID1=PIP、ID2=MCP、ID3=侧摆"
            )
            continue
        calibration_config = metadata.get("motor_calibration")
        if (
            not isinstance(calibration_config, dict)
            or calibration_config.get("method") not in SUPPORTED_CALIBRATION_METHODS
            or metadata.get("calibration_completed") is not True
        ):
            excluded_runs.append(f"{run_dir}: 电机标定未完成或方法不受支持")
            continue
        run_dirs.append(run_dir)
    if not run_dirs:
        raise SystemExit(f"在 {args.data} 下未找到 {ACTIVE_CONDITION} 条件的有效 metadata.json")
    args.output.mkdir(parents=True, exist_ok=True)
    analysis_config = {
        "included_condition": ACTIVE_CONDITION,
        "endpoint_method": "triggered_median",
        "max_endpoint_drift_deg_s": args.max_endpoint_drift,
        "max_endpoint_sd_deg": {
            "mcp": endpoint_sd_limit("mcp", args),
            "pip": endpoint_sd_limit("pip", args),
            "side": endpoint_sd_limit("side", args),
        },
        "min_valid_pct": args.min_valid_pct,
        "max_dropout_pct": args.max_dropout_pct,
        "servo_mapping": DOF_SERVO,
        "current_isolation_policy": DOF_ISOLATION_POLICY,
        "motor_calibration": sorted(SUPPORTED_CALIBRATION_METHODS),
        "encoder_counts_per_rev": ENCODER_COUNTS_PER_REV,
        "max_motor_alignment_gap_ms": MAX_ALIGNMENT_GAP_NS / 1e6,
        "minimum_calibration_span_deg": MIN_CALIBRATION_SPAN_DEG,
        "data_directory": str(args.data.resolve()),
        "participants_file": None if args.participants is None else str(args.participants.resolve()),
    }
    (args.output / "analysis_config.json").write_text(
        json.dumps(analysis_config, indent=2, ensure_ascii=False), encoding="utf-8"
    )

    trial_rows: list[dict[str, Any]] = []
    endpoint_rows: list[dict[str, Any]] = []
    motor_calibration_rows: list[dict[str, Any]] = []
    motor_endpoint_comparisons: list[dict[str, Any]] = []
    motor_trial_rows: list[dict[str, Any]] = []
    motor_paired_rows: list[dict[str, Any]] = []
    failed_runs: list[str] = []
    for run_dir in run_dirs:
        try:
            rows, run_endpoint_rows, metadata = analyze_run(run_dir, args)
            (
                run_calibration_rows,
                run_motor_endpoints,
                run_motor_trials,
                run_motor_pairs,
            ) = analyze_motor_run(
                run_dir, metadata, rows, run_endpoint_rows, args
            )
            trial_rows.extend(rows)
            endpoint_rows.extend(run_endpoint_rows)
            motor_calibration_rows.extend(run_calibration_rows)
            motor_endpoint_comparisons.extend(run_motor_endpoints)
            motor_trial_rows.extend(run_motor_trials)
            motor_paired_rows.extend(run_motor_pairs)
        except Exception as exc:
            failed_runs.append(f"{run_dir}: {exc}")

    write_csv(args.output / "rom_endpoints.csv", endpoint_rows, ENDPOINT_FIELDS)
    write_csv(args.output / "rom_trials.csv", trial_rows, TRIAL_FIELDS)
    write_csv(
        args.output / "motor_calibration.csv",
        motor_calibration_rows,
        MOTOR_CALIBRATION_FIELDS,
    )
    write_csv(
        args.output / "motor_endpoint_comparison.csv",
        motor_endpoint_comparisons,
        MOTOR_ENDPOINT_FIELDS,
    )
    write_csv(
        args.output / "motor_error_trials.csv",
        motor_trial_rows,
        MOTOR_TRIAL_FIELDS,
    )
    write_csv(
        args.output / "motor_paired_samples.csv",
        motor_paired_rows,
        MOTOR_PAIRED_FIELDS,
    )
    motor_participants = motor_participant_summaries(motor_trial_rows)
    write_csv(
        args.output / "motor_error_participants.csv",
        motor_participants,
        MOTOR_PARTICIPANT_FIELDS,
    )
    motor_descriptive = motor_descriptive_rows(motor_participants)
    motor_descriptive_fields = [
        "dof", "metric", "n", "mean", "sd", "median", "q1", "q3", "min", "max",
    ]
    write_csv(
        args.output / "motor_error_descriptive.csv",
        motor_descriptive,
        motor_descriptive_fields,
    )
    participant_rows = participant_summaries(trial_rows)
    write_csv(
        args.output / "participant_summary.csv",
        participant_rows,
        PARTICIPANT_SUMMARY_FIELDS,
    )
    flexion = worn_flexion(participant_rows)
    write_csv(args.output / "flexion_summary.csv", flexion, FLEXION_FIELDS)
    side = side_summary(participant_rows)
    write_csv(args.output / "side_summary.csv", side, SIDE_FIELDS)
    descriptive = descriptive_rows(flexion, side)
    descriptive_fields = ["metric", "n", "mean", "sd", "median", "q1", "q3", "min", "max"]
    write_csv(args.output / "descriptive_statistics.csv", descriptive, descriptive_fields)

    invalid_count = sum(row.get("quality_ok") != 1 for row in trial_rows)
    write_report(
        args.output / "paper_summary.md", flexion, side, descriptive,
        invalid_count, motor_participants, motor_descriptive,
    )
    if failed_runs:
        (args.output / "analysis_errors.txt").write_text("\n".join(failed_runs), encoding="utf-8")
    if excluded_runs:
        (args.output / "excluded_runs.txt").write_text("\n".join(excluded_runs), encoding="utf-8")
    if not args.no_plots:
        create_plots(args.data, args.output, flexion, side, args.participants)
        create_motor_plots(args.output, motor_paired_rows, motor_participants)

    motor_invalid_count = sum(row.get("quality_ok") != 1 for row in motor_trial_rows)
    print(
        f"分析完成: runs={len(run_dirs)} trials={len(trial_rows)} "
        f"invalid={invalid_count} motor_invalid={motor_invalid_count}"
    )
    if failed_runs:
        print(f"WARN: {len(failed_runs)} 个采集目录分析失败，见 analysis_errors.txt")
    if excluded_runs:
        print(f"WARN: {len(excluded_runs)} 个非 {ACTIVE_CONDITION} 或无效目录已排除，见 excluded_runs.txt")
    print(f"结果目录: {args.output}")


if __name__ == "__main__":
    main()
