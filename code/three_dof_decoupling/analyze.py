#!/usr/bin/env python3
"""三轴统一测试位置末端角差分析；不访问硬件，不以编码器冒充关节角。"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from collections import Counter
from pathlib import Path
from typing import Any

from common import (
    CONDITIONS, CONTROL_REPEATS, DOFS, FORMAL_BLOCKS, HOLD_DRIFT_LIMIT,
    OTHER_AXES, POSITION_TOLERANCE, DataInvalid,
)


def _finite_angle(record: dict, side: str, dof: str) -> float:
    try:
        angle = float(record[side]["angle_deg"])
        count = int(record[side]["reference_count"])
        source = record[side]["reference_source"]
    except (KeyError, TypeError, ValueError) as exc:
        raise DataInvalid("缺少独立关节参考角；禁止使用电机编码器回退") from exc
    if not math.isfinite(angle) or count < 19:
        raise DataInvalid("参考角无效或采样不足；禁止使用电机编码器回退")
    expected_source = "as5600" if dof == "side" else "camera_markers_2d"
    if source != expected_source:
        raise DataInvalid("参考角来源错误；禁止使用电机编码器回退")
    return angle


def _position(record: dict, side: str, axis: str) -> int:
    try:
        return int(record[side]["positions"][axis])
    except (KeyError, TypeError, ValueError) as exc:
        raise DataInvalid(f"缺少 {axis} 舵机位置记录") from exc


def _angle_or_none(record: dict, side: str, axis: str) -> float | None:
    try:
        value = record[side]["angles_deg"][axis]
        if value is None:
            return None
        number = float(value)
        return number if math.isfinite(number) else None
    except (KeyError, TypeError, ValueError):
        return None


def _condition_label(a: int, b: int) -> str:
    return f"{'T' if a else '0'},{'T' if b else '0'}"


def normalize_calibration(value: dict) -> dict[str, dict]:
    """读取 schema 2 calibration.json，或把旧 rom.json 映射到新字段。"""
    axes = value.get("axes") if isinstance(value, dict) and "axes" in value else value
    if not isinstance(axes, dict) or set(axes) != set(DOFS):
        raise DataInvalid("三轴零位和测试位置标定不完整")
    result: dict[str, dict] = {}
    for axis in DOFS:
        item = axes.get(axis)
        if not isinstance(item, dict):
            raise DataInvalid(f"{axis} 标定记录无效")
        try:
            q0 = int(item["q0"])
            q_test = int(item["q_test"] if "q_test" in item else item["q50"])
            q_limit = int(item["q_limit"] if "q_limit" in item else item["q1"])
        except (KeyError, TypeError, ValueError) as exc:
            raise DataInvalid(f"{axis} 缺少 q0/q_test/q_limit") from exc
        low, high = sorted((q0, q_limit))
        if (not all(0 <= number <= 4095 for number in (q0, q_test, q_limit)) or
                q0 == q_limit or abs(q_limit - q0) >= 2048 or
                not low < q_test < high):
            raise DataInvalid(f"{axis} 的 q0/q_test/q_limit 安全关系无效")
        result[axis] = {**item, "q0": q0, "q_test": q_test, "q_limit": q_limit}
    return result


def _trial_level(item: dict, axis: str) -> int:
    new_key = f"{axis}_target"
    legacy_key = f"{axis}_half"
    value = item.get(new_key, item.get(legacy_key))
    if value not in (0, 1):
        raise DataInvalid("保持轴姿态只能是 0 或 T")
    return int(value)


def _trial_position(item: dict, new_key: str, legacy_key: str) -> int:
    try:
        return int(item[new_key] if new_key in item else item[legacy_key])
    except (KeyError, TypeError, ValueError) as exc:
        raise DataInvalid(f"实验段缺少 {new_key}") from exc


def _analysis_axes(metadata: dict) -> tuple[str, ...]:
    """新数据按逐轴检查点分析；旧的完整数据仍默认分析三轴。"""
    requested = metadata.get("completed_axes")
    if requested is None:
        if metadata.get("capture_status") != "complete":
            raise DataInvalid("采集未完成且没有已完成自由度，不能生成解耦报告")
        return DOFS
    if (not isinstance(requested, list) or not requested or
            any(axis not in DOFS for axis in requested) or len(set(requested)) != len(requested)):
        raise DataInvalid("completed_axes 必须包含至少一个不重复的有效自由度")
    axis_status = metadata.get("axis_status")
    if isinstance(axis_status, dict) and any(axis_status.get(axis) != "complete"
                                              for axis in requested):
        raise DataInvalid("completed_axes 中存在未标记为 complete 的自由度")
    return tuple(requested)


def analyze_data(metadata: dict, calibration_value: dict,
                 trials: list[dict]) -> tuple[list[dict], list[dict], dict]:
    analysis_axes = _analysis_axes(metadata)
    calibration = normalize_calibration(calibration_value)
    valid = [item for item in trials if item.get("valid") is True]
    errors: list[dict] = []
    summaries: list[dict] = []
    effects: dict[str, dict] = {}
    for dof in analysis_axes:
        controls = [item for item in valid if item.get("dof") == dof
                    and item.get("kind") == "control"]
        formal = [item for item in valid if item.get("dof") == dof
                  and item.get("kind") == "formal"]
        if len(controls) != CONTROL_REPEATS or len(formal) != 4 * FORMAL_BLOCKS:
            raise DataInvalid(f"{dof} 需要 3 次独立对照和 20 次有效正式运动")
        if sorted(item.get("repeat") for item in controls) != [1, 2, 3]:
            raise DataInvalid(f"{dof} 独立对照编号不完整或重复")
        if sorted(item.get("repeat") for item in formal) != list(range(1, 21)):
            raise DataInvalid(f"{dof} 正式段编号不完整或重复")
        control_angles = [_finite_angle(item, "end", dof) for item in controls]
        control_mean = statistics.mean(control_angles)
        for item in controls + formal:
            a_target = _trial_level(item, "a")
            b_target = _trial_level(item, "b")
            q_test = _trial_position(item, "q_test", "q50")
            q_limit = _trial_position(item, "q_limit", "q1")
            if (int(item.get("q0", -1)) != int(calibration[dof]["q0"]) or
                q_test != int(calibration[dof]["q_test"]) or
                q_limit != int(calibration[dof]["q_limit"])):
                raise DataInvalid("同轴各条件未使用同一组零位、测试位置和安全边界")
            if item["kind"] == "control" and (a_target, b_target) != (0, 0):
                raise DataInvalid("独立对照必须在 (0,0) 姿态")
            start = _finite_angle(item, "start", dof)
            end = _finite_angle(item, "end", dof)
            if abs(int(item["end"]["motor_raw"]) - q_test) > POSITION_TOLERANCE:
                raise DataInvalid("主动轴未到共同 q_test；不能比较姿态")
            other_a, other_b = OTHER_AXES[dof]
            held_drift = {
                axis: _position(item, "end", axis) - _position(item, "start", axis)
                for axis in (other_a, other_b)
            }
            held_angle_drift = {}
            for axis in (other_a, other_b):
                start_held = _angle_or_none(item, "start", axis)
                end_held = _angle_or_none(item, "end", axis)
                held_angle_drift[axis] = (end_held - start_held
                                          if start_held is not None and end_held is not None
                                          else None)
            if any(abs(drift) > HOLD_DRIFT_LIMIT for drift in held_drift.values()):
                raise DataInvalid(
                    f"有效段中保持轴漂移超过 {HOLD_DRIFT_LIMIT} counts")
            if item.get("kind") == "formal":
                errors.append({
                    "dof": dof, "repeat": item["repeat"], "block": item["block"],
                    "a_axis": other_a, "b_axis": other_b,
                    "a_target": a_target, "b_target": b_target,
                    "condition": _condition_label(a_target, b_target),
                    "reference_source": item["end"]["reference_source"],
                    "control_mean_deg": control_mean,
                    "start_angle_deg": start, "end_angle_deg": end,
                    "error_vs_control_deg": end - control_mean,
                    "active_angle_change_deg": end - start,
                    "active_motor_end_error_raw": int(item["end"]["motor_raw"]) - q_test,
                    "held_a_drift_raw": held_drift[other_a],
                    "held_b_drift_raw": held_drift[other_b],
                    "held_a_angle_drift_deg": held_angle_drift[other_a],
                    "held_b_angle_drift_deg": held_angle_drift[other_b],
                    "active_current_rms_raw": item["movement_current_rms_raw"][dof],
                    "held_a_current_rms_raw": item["movement_current_rms_raw"][other_a],
                    "held_b_current_rms_raw": item["movement_current_rms_raw"][other_b],
                })
        counts = Counter((item["block"], _trial_level(item, "a"),
                          _trial_level(item, "b")) for item in formal)
        if set(counts) != {(block, a, b) for block in range(1, FORMAL_BLOCKS + 1)
                           for a, b in CONDITIONS} or any(count != 1 for count in counts.values()):
            raise DataInvalid(f"{dof} 五次条件重复并非各含完整 2×2 条件")
        means: dict[tuple[int, int], float] = {}
        for a, b in CONDITIONS:
            rows = [row for row in errors if row["dof"] == dof
                    and row["a_target"] == a and row["b_target"] == b]
            values = [row["error_vs_control_deg"] for row in rows]
            mean = statistics.mean(values)
            means[a, b] = mean
            summaries.append({
                "dof": dof, "a_axis": other_a, "b_axis": other_b,
                "a_target": a, "b_target": b, "condition": _condition_label(a, b),
                "n": len(values), "control_mean_deg": control_mean,
                "control_sd_deg": statistics.stdev(control_angles),
                "mean_error_vs_control_deg": mean,
                "sd_error_deg": statistics.stdev(values),
                "min_error_deg": min(values), "max_error_deg": max(values),
                "mean_active_angle_change_deg": statistics.mean(
                    row["active_angle_change_deg"] for row in rows),
                "mean_active_current_rms_raw": statistics.mean(
                    row["active_current_rms_raw"] for row in rows),
                "mean_abs_held_a_drift_raw": statistics.mean(
                    abs(row["held_a_drift_raw"]) for row in rows),
                "mean_abs_held_b_drift_raw": statistics.mean(
                    abs(row["held_b_drift_raw"]) for row in rows),
            })
        effects[dof] = {
            "a_main_deg": ((means[1, 0] + means[1, 1]) -
                           (means[0, 0] + means[0, 1])) / 2,
            "b_main_deg": ((means[0, 1] + means[1, 1]) -
                           (means[0, 0] + means[1, 0])) / 2,
            "interaction_deg": (means[1, 1] - means[1, 0]) -
                               (means[0, 1] - means[0, 0]),
            "formal_zero_zero_drift_deg": means[0, 0],
            "control_mean_deg": control_mean,
        }
    expected_errors = 20 * len(analysis_axes)
    if len(errors) != expected_errors:
        raise DataInvalid(f"已完成自由度的正式角差总数不是 {expected_errors}")
    return errors, summaries, effects


def _write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8-sig") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _load_trials(run_dir: Path, metadata: dict,
                 analysis_axes: tuple[str, ...]) -> tuple[list[dict], bool]:
    """优先读取逐轴目录；旧运行仍可从根目录的 trials.json 读取。"""
    separated = metadata.get("data_layout") == "axis_subdirectories_v1"
    axis_paths = {axis: run_dir / axis / "trials.json" for axis in analysis_axes}
    if separated or all(path.exists() for path in axis_paths.values()):
        trials: list[dict] = []
        for axis, path in axis_paths.items():
            if not path.exists():
                raise DataInvalid(f"{axis} 独立数据目录缺少 trials.json")
            value = json.loads(path.read_text(encoding="utf-8"))
            if not isinstance(value, list) or any(item.get("dof") != axis for item in value):
                raise DataInvalid(f"{axis}/trials.json 混入其它自由度或格式无效")
            trials.extend(value)
        return trials, True
    legacy = run_dir / "trials.json"
    if not legacy.exists():
        raise DataInvalid("找不到逐轴 trials.json 或旧版根目录 trials.json")
    value = json.loads(legacy.read_text(encoding="utf-8"))
    if not isinstance(value, list):
        raise DataInvalid("旧版 trials.json 格式无效")
    return value, False


def _plots(run_dir: Path, errors: list[dict], summaries: list[dict],
           analysis_axes: tuple[str, ...]) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    for dof in analysis_axes:
        fig, ax = plt.subplots(1, 1, figsize=(6.8, 4.6))
        rows = [row for row in errors if row["dof"] == dof]
        conditions = [_condition_label(*pair) for pair in CONDITIONS]
        for x, condition in enumerate(conditions):
            sample = [row for row in rows if row["condition"] == condition]
            ax.scatter([x] * len(sample),
                       [row["error_vs_control_deg"] for row in sample],
                       color="#2878b5", alpha=0.8)
            ax.plot(x, statistics.mean(row["error_vs_control_deg"] for row in sample),
                    "ko", markersize=6)
        ax.axhline(0, color="gray", linewidth=1)
        ax.set_ylabel("End-angle difference vs 3 controls (deg)")
        ax.set_xticks(range(4), conditions)
        ax.set_xlabel("Held-axis posture (A,B): 0 or T")
        ax.grid(axis="y", alpha=0.25)
        fig.suptitle(f"{dof.upper()} | all 5 repeats per condition")
        fig.tight_layout()
        axis_dir = run_dir / dof
        axis_dir.mkdir(parents=True, exist_ok=True)
        fig.savefig(axis_dir / "conditions.png", dpi=180)
        fig.savefig(axis_dir / "conditions.svg")
        plt.close(fig)


def analyze_run(run_dir: Path) -> dict:
    for axis in DOFS:
        (run_dir / axis).mkdir(parents=True, exist_ok=True)
    metadata = json.loads((run_dir / "metadata.json").read_text(encoding="utf-8"))
    calibration_path = run_dir / "calibration.json"
    if calibration_path.exists():
        calibration_value = json.loads(calibration_path.read_text(encoding="utf-8"))
    else:
        calibration_value = json.loads((run_dir / "rom.json").read_text(encoding="utf-8"))
    analysis_axes = _analysis_axes(metadata)
    trials, separated_input = _load_trials(run_dir, metadata, analysis_axes)
    errors, summaries, effects = analyze_data(metadata, calibration_value, trials)
    _plots(run_dir, errors, summaries, analysis_axes)
    for dof in analysis_axes:
        axis_dir = run_dir / dof
        axis_dir.mkdir(parents=True, exist_ok=True)
        axis_trials = [item for item in trials if item.get("dof") == dof]
        # 旧版混合文件重新分析时只复制拆分结果，不删除原始文件。
        (axis_dir / "trials.json").write_text(
            json.dumps(axis_trials, ensure_ascii=False, indent=2), encoding="utf-8")
        legacy_schedule = run_dir / f"schedule_{dof}.json"
        axis_schedule = axis_dir / "schedule.json"
        if not axis_schedule.exists() and legacy_schedule.exists():
            axis_schedule.write_text(legacy_schedule.read_text(encoding="utf-8"),
                                     encoding="utf-8")
        axis_errors = [row for row in errors if row["dof"] == dof]
        axis_summaries = [row for row in summaries if row["dof"] == dof]
        _write_csv(axis_dir / "errors.csv", axis_errors)
        _write_csv(axis_dir / "summary.csv", axis_summaries)
        a, b = OTHER_AXES[dof]
        lines = [f"# {dof.upper()} 解耦工程验证", "",
                 f"- 参与者：{metadata.get('participant', '未知')}；模式：{metadata.get('mode', '未知')}",
                 "- 本目录只包含该主动自由度的数据：3次独立对照和20次正式段。",
                 f"- 保持轴定义：A={a}，B={b}。",
                 "- MCP/PIP 为固定侧视相机二维投影角，侧摆为 AS5600 角；电机编码仅定义目标。",
                 "- 单人重复测量仅作工程展示；未设置等效/通过阈值，不作人群推断。", ""]
        if metadata.get("mode") == "simulation":
            lines.extend(["**以下全部为合成数据，不是人体实验结果。**", ""])
        lines.extend([f"对照末端角均值：{effects[dof]['control_mean_deg']:.3f}°；"
                      f"正式 (0,0) 相对对照的漂移：{effects[dof]['formal_zero_zero_drift_deg']:+.3f}°。",
                      "", "| A,B | 5次角差均值±SD (°) | 范围 (°) | A/B平均绝对漂移 (raw) | 主动轴RMS电流 (raw) |",
                      "|---|---:|---:|---:|---:|"])
        for row in axis_summaries:
            lines.append(f"| {row['condition']} | {row['mean_error_vs_control_deg']:+.3f} "
                         f"± {row['sd_error_deg']:.3f} | "
                         f"{row['min_error_deg']:+.3f} 至 {row['max_error_deg']:+.3f} | "
                         f"{row['mean_abs_held_a_drift_raw']:.2f}/"
                         f"{row['mean_abs_held_b_drift_raw']:.2f} | "
                         f"{row['mean_active_current_rms_raw']:.1f} |")
        lines.extend(["", f"探索性 2×2 主效应：A={effects[dof]['a_main_deg']:+.3f}°，"
                      f"B={effects[dof]['b_main_deg']:+.3f}°，"
                      f"交互={effects[dof]['interaction_deg']:+.3f}°。", ""])
        (axis_dir / "summary.md").write_text("\n".join(lines), encoding="utf-8")
    (run_dir / "analysis_index.json").write_text(json.dumps({
        "schema": 1,
        "data_layout": "axis_subdirectories_v1",
        "analysis_axes": list(analysis_axes),
        "axis_directories": {axis: axis for axis in DOFS},
        "source_layout": "axis_subdirectories_v1" if separated_input else "legacy_root_files",
    }, ensure_ascii=False, indent=2), encoding="utf-8")
    return {"errors": errors, "summaries": summaries, "effects": effects,
            "analysis_axes": analysis_axes}


def main() -> None:
    parser = argparse.ArgumentParser(description="离线分析三自由度统一测试位置解耦实验")
    parser.add_argument("run_dir", type=Path)
    args = parser.parse_args()
    result = analyze_run(args.run_dir)
    print(f"已分析 {len(result['errors'])} 个正式角差：{args.run_dir}")


if __name__ == "__main__":
    main()
