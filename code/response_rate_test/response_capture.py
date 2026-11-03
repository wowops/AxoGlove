#!/usr/bin/env python3
"""准备并采集 Mglove 一个或多个自由度的舵机轴响应频率测试。"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
import sys
import threading
import time
from collections import defaultdict, deque
from datetime import datetime
from pathlib import Path
from typing import Callable, Sequence

from response_analyze import (
    TRACKING_CRITERION_DELAY20, TRACKING_CRITERION_LEGACY,
    analyze_run, evaluate_segment,
)


BASE_DIR = Path(__file__).resolve().parent
EXPECTED_MAPPING = {
    "pip": {"id": 1, "field": "pip_p"},
    "mcp": {"id": 2, "field": "mcp_p"},
    "side": {"id": 3, "field": "side_p"},
}
DOF_ORDER = ("pip", "mcp", "side")
DOF_LABELS = {"pip": "PIP屈伸", "mcp": "MCP屈伸", "side": "MCP侧摆"}
ENCODER_HALF_RANGE = 2048
ENCODER_COUNTS_PER_REV = 4096

FORMAL_PEAK_TO_PEAK_ROM_FRACTION = 0.80
PREFLIGHT_PEAK_TO_PEAK_ROM_FRACTION = 0.20
PREFLIGHT_FREQUENCY_HZ = 0.50
FORMAL_START_FREQUENCY_HZ = 1.00
DELAY20_FORMAL_START_FREQUENCY_HZ = 2.00
COARSE_FACTOR = 1.25
FREQUENCY_STEP_HZ = 0.05
MAX_FREQUENCY_HZ = 5.0
EXTENDED_MAX_FREQUENCY_HZ = 8.0
EXTENDED_FIRMWARE_BANNER = "Mglove response_rate_test v4.1"
EXTENDED_PEAK_SPEED_PRODUCT_LIMIT = 619000
SEVEN_HZ_FIRMWARE_BANNER = "Mglove response_rate_test v4.2"
SEVEN_HZ_PEAK_SPEED_PRODUCT_LIMIT = 644000
MAX_TARGET_SPEED_FRACTION = 0.95
SEVEN_HZ_TARGET_SPEED_FRACTION = 0.99
TRANSIENT_CYCLES = 2
ANALYSIS_CYCLES = 5
TOTAL_CYCLES = TRANSIENT_CYCLES + ANALYSIS_CYCLES
MAX_INVALID_RETRIES = 1
SEGMENT_COMPLETION_MARGIN_S = 20.0
CONFIG_SCHEMA_VERSION = 2
CONFIRMATION_TRIALS = 3
CONFIRMATION_PASSES_REQUIRED = 2

EXPECTED_DECISION_POLICY = {
    "sweep_response_retries": 0,
    "candidate_statistic": "median_of_three_cutoffs",
    "confirmation_trials": CONFIRMATION_TRIALS,
    "confirmation_passes_required": CONFIRMATION_PASSES_REQUIRED,
    "invalid_retries": MAX_INVALID_RETRIES,
}

EXPECTED_FIRMWARE_PROFILE = {
    "expected_banner": "Mglove response_rate_test v4",
    "debug_baud": 115200,
    "servo_baud": 1000000,
    "speed_unit": "encoder_counts_per_second",
    "test_speed_raw": 4095,
    "center_speed_raw": 300,
    "test_acc_raw": 0,
    "center_acc_raw": 5,
    "test_torque_limit": 1000,
    "hold_torque_limit": 300,
    "heartbeat_timeout_ms": 500,
}

FRAME_HEAD = re.compile(r"^F\s+(.*)$")
HEALTH_HEAD = re.compile(r"^H\s+(.*)$")
KEY_VALUE = re.compile(r"([a-z][a-z0-9_]*)=(-?\d+)")
FRAME_KEYS = ("us", "q", "st", "j", "f", "tp", "ap", "e")
HEALTH_KEYS = ("us", "st", "p1", "p2", "p3", "sp", "c", "v", "tm")
CONTEXT_FIELDS = (
    "host_time_ns", "dof", "repeat", "segment", "kind",
    "frequency_hz", "center_raw", "amplitude_raw",
)


def _truthy(value: object) -> bool:
    return str(value).strip().lower() in {"1", "true", "yes", "y"}


def confirmed_yes(value: str) -> bool:
    """交互安全确认仅接受单个y（大小写均可）；其余输入均视为拒绝。"""
    return value.strip().lower() == "y"


def run_directory_name(
    participant: str, dofs: Sequence[str], timestamp: str, rom_percent: int | None = None,
    reanchored: bool = False, criterion: str = TRACKING_CRITERION_LEGACY,
    maximum_hz: float = MAX_FREQUENCY_HZ,
) -> str:
    """单次采集和分析共用的目录名，明确标识参与者及被测自由度。"""
    if not re.fullmatch(r"[A-Za-z0-9_-]+", participant):
        raise ValueError("参与者编号不能用于结果目录名")
    selected = set(dofs)
    if not selected or len(selected) != len(dofs) or not selected.issubset(DOF_ORDER):
        raise ValueError("被测自由度不能用于结果目录名")
    if rom_percent is not None and rom_percent not in (50, 80):
        raise ValueError("ROM百分比只允许50或80")
    if criterion not in {TRACKING_CRITERION_LEGACY, TRACKING_CRITERION_DELAY20}:
        raise ValueError("未知跟踪判据")
    suffix = "" if rom_percent is None else f"_rom{rom_percent}"
    if reanchored:
        suffix += "_reanchored"
    if criterion == TRACKING_CRITERION_DELAY20:
        suffix += "_delay20ms"
    if maximum_hz > MAX_FREQUENCY_HZ:
        cap_label = f"{maximum_hz:.2f}".rstrip("0").rstrip(".").replace(".", "p")
        suffix += f"_max{cap_label}hz"
    return f"response_{participant}_{'_'.join(dof for dof in DOF_ORDER if dof in selected)}{suffix}_{timestamp}"


def prompt_rom_percent(range_label: str = "ROM") -> int:
    """在连接设备前选择本次唯一的运动摆幅；q取消。"""
    while True:
        answer = input(
            f"本次测试使用多少{range_label}峰峰值？输入50或80，q取消 [50/80/q]: "
        ).strip().lower()
        if answer in ("50", "80"):
            return int(answer)
        if answer == "q":
            raise SystemExit("操作者取消，未打开串口或创建结果目录")
        print("请输入50或80；输入q取消。")


def selected_amplitude_raw(item: dict[str, object], rom_percent: int) -> int:
    """根据合格ROM端点计算半幅，拒绝跨越来源ROM或单圈位置范围。"""
    if rom_percent not in (50, 80):
        raise ValueError("ROM百分比只允许50或80")
    low = int(item["low_raw"])
    high = int(item["high_raw"])
    center = int(item["center_raw"])
    amplitude = (high - low) * rom_percent // 200
    if not (0 <= low < high <= 4095 and high - low < ENCODER_HALF_RANGE):
        raise ValueError("来源ROM不满足单圈安全范围")
    if amplitude < 1 or center - amplitude < low or center + amplitude > high:
        raise ValueError("所选ROM摆幅越过来源端点或不足1个编码器计数")
    return amplitude


def apply_selected_rom_percent(config: dict[str, object], rom_percent: int) -> None:
    """仅修改本次运行的配置快照，预检与正式测试使用同一摆幅。"""
    configured_dofs = config["dofs"]
    amplitudes = {
        dof: selected_amplitude_raw(item, rom_percent)
        for dof, item in configured_dofs.items()
    }
    for dof, amplitude in amplitudes.items():
        configured_dofs[dof]["formal_amplitude_raw"] = amplitude
        configured_dofs[dof]["preflight_amplitude_raw"] = amplitude
        validate_dof_motion_config(dof, configured_dofs[dof])
    config["selected_rom_percent"] = rom_percent
    config["formal_peak_to_peak_rom_fraction"] = rom_percent / 100
    config["preflight_peak_to_peak_rom_fraction"] = rom_percent / 100


class EmergencyStopError(RuntimeError):
    """操作者通过控制台单键触发的软件急停。"""


def emergency_stop_key_pressed() -> bool:
    """Windows控制台中检测空格或Esc；无需按回车。"""
    if sys.platform != "win32":
        return False
    import msvcrt

    pressed = False
    while msvcrt.kbhit():
        key = msvcrt.getwch()
        if key in {" ", "\x1b"}:
            pressed = True
    return pressed


def _read_csv(path: Path) -> list[dict[str, str]]:
    if not path.is_file():
        raise ValueError(f"缺少文件: {path}")
    with path.open("r", newline="", encoding="utf-8") as file:
        return list(csv.DictReader(file))


def _parse_numeric_line(line: str, head: re.Pattern[str], required: Sequence[str]) -> dict[str, int] | None:
    match = head.match(line.strip())
    if not match:
        return None
    tokens = match.group(1).split()
    if len(tokens) != len(required):
        return None
    values: dict[str, int] = {}
    for token in tokens:
        pair = KEY_VALUE.fullmatch(token)
        if pair is None or pair.group(1) in values:
            return None
        values[pair.group(1)] = int(pair.group(2))
    if set(values) != set(required):
        return None
    return values


def parse_frame_line(line: str) -> dict[str, int] | None:
    return _parse_numeric_line(line, FRAME_HEAD, FRAME_KEYS)


def parse_health_line(line: str) -> dict[str, int] | None:
    return _parse_numeric_line(line, HEALTH_HEAD, HEALTH_KEYS)


def firmware_banner_compatible(line: str, expected_banner: str) -> bool:
    """v4.2保留v4.1的命令与遥测格式，旧扩展配置可继续握手。"""
    if expected_banner == EXTENDED_FIRMWARE_BANNER:
        return EXTENDED_FIRMWARE_BANNER in line or SEVEN_HZ_FIRMWARE_BANNER in line
    return expected_banner in line


def firmware_startup_diagnostic(
    lines: Sequence[str], port: str, baud: int, expected_banner: str,
) -> str:
    """把固件握手失败转换为可直接操作的诊断信息。"""
    visible = [line.strip() for line in lines if line.strip()]
    if not visible:
        return (
            f"{port}在{baud} baud下没有收到任何串口数据。请确认COM口属于Mega、"
            "USB线可传数据，并重新上传response_rate_test.ino；不要打开串口监视器。"
        )
    joined = "\n".join(visible)
    if "human_rom_test" in joined or any(line.startswith("R ") for line in visible):
        return "检测到human_rom_test固件，而不是响应频率测试固件；请重新上传response_rate_test.ino。"
    if "finger_main" in joined or any(line.startswith("T ") for line in visible):
        return "检测到finger_main固件，而不是响应频率测试固件；请重新上传response_rate_test.ino。"
    if "Mglove response_rate_test v" in joined and not any(
        firmware_banner_compatible(line, expected_banner) for line in visible
    ):
        return (
            f"检测到旧版响应测试固件，但配置要求{expected_banner}；"
            "请重新上传本目录中的当前response_rate_test.ino。"
        )
    has_control_bytes = any(
        any(ord(char) < 32 and char != "\t" for char in line)
        for line in visible
    )
    if "\ufffd" in joined or has_control_bytes:
        return (
            f"{port}有数据但内容乱码，通常表示调试波特率不是{baud}或选错设备。"
            "本测试固件的USB调试串口固定为115200 baud。"
        )
    if any(firmware_banner_compatible(line, expected_banner) for line in visible):
        return "已看到正确固件标题，但没有收到合法F遥测；请复位Mega并检查固件loop是否持续运行。"
    preview = " | ".join(visible[-3:])
    return (
        f"收到串口文本，但不是{expected_banner}协议。最近输出: {preview!r}。"
        "请确认上传的是本目录中的response_rate_test.ino。"
    )


def round_frequency(value: float) -> float:
    return round(round(value / FREQUENCY_STEP_HZ) * FREQUENCY_STEP_HZ, 2)


def next_coarse_frequency(current: float, maximum_hz: float = MAX_FREQUENCY_HZ) -> float:
    candidate = math.ceil((current * COARSE_FACTOR - 1e-12) / FREQUENCY_STEP_HZ) * FREQUENCY_STEP_HZ
    if candidate <= current:
        candidate = current + FREQUENCY_STEP_HZ
    return min(maximum_hz, round(candidate, 2))


def majority_cutoff_candidate(cutoffs: Sequence[float | None]) -> float | None:
    """返回三轮截止频率的多数中位候选；少于两轮通过正式起点时返回None。"""
    if len(cutoffs) != 3:
        raise ValueError("多数截止频率固定要求三轮扫频")
    numeric = sorted(float(value) for value in cutoffs if value is not None)
    if len(numeric) < 2:
        return None
    # 一个None代表该轮在正式起点即失败，按低于正式范围处理；
    # 三轮的中间值因此是两个有效截止中的较低值。
    return round_frequency(numeric[-2])


def load_rom_result(result_dir: Path, expected_dof: str) -> dict[str, object]:
    """读取ROM结果；只接受不跨越0/4095的单圈编码器端点。"""
    result_dir = result_dir.resolve()
    if not result_dir.is_dir():
        raise ValueError(f"ROM结果目录不存在: {result_dir}")

    analysis_config_path = result_dir / "analysis_config.json"
    if not analysis_config_path.is_file():
        raise ValueError(f"缺少ROM分析配置: {analysis_config_path}")
    analysis_config = json.loads(analysis_config_path.read_text(encoding="utf-8"))
    if analysis_config.get("included_condition") != "worn-isolated":
        raise ValueError(f"{expected_dof}: 只接受worn-isolated ROM结果")
    if analysis_config.get("servo_mapping") != EXPECTED_MAPPING:
        raise ValueError(f"{expected_dof}: 舵机映射与ID1=PIP、ID2=MCP、ID3=侧摆不一致")

    trial_rows = [
        row for row in _read_csv(result_dir / "rom_trials.csv")
        if row.get("dof") == expected_dof and row.get("condition") == "worn-isolated"
    ]
    valid_trials = [row for row in trial_rows if _truthy(row.get("quality_ok"))]
    if not trial_rows or not valid_trials or len(valid_trials) != len(trial_rows):
        raise ValueError(f"{expected_dof}: ROM循环缺失或存在未通过质量检查的循环")

    participants = {row.get("participant", "") for row in valid_trials}
    if len(participants) != 1 or not next(iter(participants)):
        raise ValueError(f"{expected_dof}: 参与者标识不唯一")
    participant = next(iter(participants))
    valid_trial_ids = {str(row.get("trial", "")).strip() for row in valid_trials}

    if len(valid_trial_ids) != len(valid_trials):
        raise ValueError(f"{expected_dof}: ROM循环编号重复")
    comparison_rows = _read_csv(result_dir / "motor_endpoint_comparison.csv")
    calibration_path = result_dir / "motor_calibration.csv"
    calibration_rows = _read_csv(calibration_path) if calibration_path.is_file() else []
    joint_min_values: list[float] = []
    joint_max_values: list[float] = []
    for trial in valid_trials:
        trial_id = str(trial["trial"]).strip()
        rows = [
            row for row in comparison_rows
            if row.get("dof") == expected_dof
            and row.get("participant") == participant
            and str(row.get("trial", "")).strip() == trial_id
        ]
        from_calibration = not rows and trial_id == "1"
        if from_calibration:
            rows = [
                row for row in calibration_rows
                if row.get("dof") == expected_dof
                and row.get("participant") == participant
                and row.get("method") == "trial1_two_endpoint_linear"
            ]
        valid_points: list[tuple[float, float]] = []
        for row in rows:
            quality_field = "point_quality_ok" if from_calibration else "quality_ok"
            if not _truthy(row.get(quality_field)):
                continue
            if from_calibration and (
                not _truthy(row.get("selected_for_fit"))
                or not _truthy(row.get("calibration_quality_ok"))
            ):
                continue
            try:
                reference = float(row["reference_deg"])
                motor_raw = float(row["motor_raw_median"])
            except (KeyError, ValueError, TypeError):
                raise ValueError(f"{expected_dof}: trial {trial_id} 电机端点字段无效") from None
            if not math.isfinite(reference) or not math.isfinite(motor_raw):
                raise ValueError(f"{expected_dof}: trial {trial_id} 电机端点不是有限数值")
            if not 0 <= motor_raw < ENCODER_COUNTS_PER_REV:
                raise ValueError(f"{expected_dof}: 电机端点超出0..4095: {motor_raw}")
            valid_points.append((reference, motor_raw))
        if len(valid_points) != 2 or valid_points[0][0] == valid_points[1][0]:
            raise ValueError(f"{expected_dof}: trial {trial_id} 必须恰好有两个不同的合格极限位置")
        valid_points.sort(key=lambda point: point[0])
        try:
            q_min = float(trial["q_min_deg"])
            q_max = float(trial["q_max_deg"])
        except (KeyError, ValueError, TypeError):
            q_min = q_max = math.nan
        if math.isfinite(q_min) and math.isfinite(q_max) and (
            abs(valid_points[0][0] - q_min) > 0.02
            or abs(valid_points[1][0] - q_max) > 0.02
        ):
            raise ValueError(f"{expected_dof}: trial {trial_id} 电机端点与合格ROM极限不一致")
        if abs(valid_points[1][1] - valid_points[0][1]) >= ENCODER_HALF_RANGE:
            raise ValueError(f"{expected_dof}: trial {trial_id} endpoint跨越0/4095，单圈安全模式拒绝该ROM")
        joint_min_values.append(valid_points[0][1])
        joint_max_values.append(valid_points[1][1])

    endpoint_1 = int(round(statistics.median(joint_min_values)))
    endpoint_2 = int(round(statistics.median(joint_max_values)))
    low_raw = min(endpoint_1, endpoint_2)
    high_raw = max(endpoint_1, endpoint_2)
    span = high_raw - low_raw
    if span < 20:
        raise ValueError(f"{expected_dof}: 编码器ROM跨度过小: {span}")
    if span >= ENCODER_HALF_RANGE:
        raise ValueError(
            f"{expected_dof}: endpoint跨越0/4095，单圈安全模式拒绝该ROM；"
            "请重新采集不跨零的ROM，不能把最大位置限制改为0后继续测试"
        )

    data_directory = Path(str(analysis_config.get("data_directory", "")))
    metadata: dict[str, object] = {}
    if data_directory.is_dir() and (data_directory / "metadata.json").is_file():
        metadata = json.loads((data_directory / "metadata.json").read_text(encoding="utf-8"))
        if metadata.get("capture_status") != "completed" or metadata.get("dof") != expected_dof:
            raise ValueError(f"{expected_dof}: ROM原始采集未正常完成")

    center_raw = int(round((low_raw + high_raw) / 2.0))
    formal_amplitude = int(math.floor(span * FORMAL_PEAK_TO_PEAK_ROM_FRACTION / 2.0))
    preflight_amplitude = int(math.floor(span * PREFLIGHT_PEAK_TO_PEAK_ROM_FRACTION / 2.0))
    if formal_amplitude <= 0 or center_raw - formal_amplitude < low_raw or center_raw + formal_amplitude > high_raw:
        raise ValueError(f"{expected_dof}: 无法在ROM中生成80%峰峰值轨迹")

    return {
        "dof": expected_dof,
        "servo_id": EXPECTED_MAPPING[expected_dof]["id"],
        "participant": participant,
        "low_raw": low_raw,
        "high_raw": high_raw,
        "center_raw": center_raw,
        "span_raw": span,
        "formal_amplitude_raw": formal_amplitude,
        "preflight_amplitude_raw": max(1, preflight_amplitude),
        "joint_min_median_raw": endpoint_1,
        "joint_max_median_raw": endpoint_2,
        "valid_trials": len(valid_trials),
        "source_result_dir": str(result_dir),
        "source_data_dir": str(data_directory) if data_directory else "",
    }


def prepare_config(rom_dirs: dict[str, Path]) -> dict[str, object]:
    """由一个或多个ROM结果生成配置；未提供的自由度不会被主动测试。"""
    unknown = set(rom_dirs) - set(DOF_ORDER)
    if unknown:
        raise ValueError(f"未知自由度: {sorted(unknown)}")
    selected = {dof: rom_dirs[dof] for dof in DOF_ORDER if dof in rom_dirs}
    if not selected:
        raise ValueError("至少需要提供一个ROM结果目录")
    dofs = {dof: load_rom_result(path, dof) for dof, path in selected.items()}
    participants = {str(item["participant"]) for item in dofs.values()}
    if len(participants) != 1:
        raise ValueError(f"所选ROM结果必须来自同一参与者，当前为: {sorted(participants)}")
    return {
        "schema_version": CONFIG_SCHEMA_VERSION,
        "test_name": "Mglove servo-shaft highest stable tracking frequency",
        "participant": next(iter(participants)),
        "condition": "assembled-bench-unworn",
        "supply_voltage_v": 7.4,
        "formal_peak_to_peak_rom_fraction": FORMAL_PEAK_TO_PEAK_ROM_FRACTION,
        "preflight_peak_to_peak_rom_fraction": PREFLIGHT_PEAK_TO_PEAK_ROM_FRACTION,
        "preflight_frequency_hz": PREFLIGHT_FREQUENCY_HZ,
        "formal_start_frequency_hz": FORMAL_START_FREQUENCY_HZ,
        "coarse_factor": COARSE_FACTOR,
        "frequency_resolution_hz": FREQUENCY_STEP_HZ,
        "maximum_frequency_hz": MAX_FREQUENCY_HZ,
        "transient_cycles": TRANSIENT_CYCLES,
        "analysis_cycles": ANALYSIS_CYCLES,
        "repeats": 3,
        "decision_policy": dict(EXPECTED_DECISION_POLICY),
        "pass_criteria": {
            "amplitude_ratio_min": 0.90,
            "amplitude_ratio_max": 1.10,
            "max_phase_lag_deg": 20.0,
            "max_nrmse_of_peak_to_peak": 0.10,
            "max_dropout_pct": 1.0,
            "max_hold_drift_counts": 25,
        },
        "firmware": dict(EXPECTED_FIRMWARE_PROFILE),
        "dofs": dofs,
        "selected_dofs": list(dofs),
        "prepared_at": datetime.now().astimezone().isoformat(),
    }


def reanchor_servo_config(
    source_config: dict[str, object], dof: str,
    anchor_high_raw: int, witnessed_low_raw: int,
    witness_mode: str = "manual",
) -> dict[str, object]:
    """以实测可达区间保守平移旧舵机跨度；不声称重测人体ROM。"""
    if source_config.get("schema_version") != CONFIG_SCHEMA_VERSION:
        raise ValueError("源配置格式无效")
    dofs = source_config.get("dofs")
    if dof not in {"mcp", "side"} or not isinstance(dofs, dict) or set(dofs) != {dof}:
        raise ValueError("重新锚定只接受单独的MCP屈伸或侧摆配置")
    if witness_mode not in {"manual", "controlled"}:
        raise ValueError("见证方式必须是manual或controlled")
    original = dofs[dof]
    if not isinstance(original, dict):
        raise ValueError(f"{dof}配置格式无效")
    validate_dof_motion_config(dof, original)
    validate_source_rom_config(dof, original, str(source_config.get("participant", "")))
    source_span = int(original["span_raw"])
    if (
        not 0 <= witnessed_low_raw < anchor_high_raw <= 4095
        or anchor_high_raw - source_span < 0
        or witnessed_low_raw > anchor_high_raw - source_span
    ):
        raise ValueError("锚点/手动见证读数不能证明原ROM跨度的保守区间可达")
    config = json.loads(json.dumps(source_config))
    item = config["dofs"][dof]
    low = anchor_high_raw - source_span
    item.update({
        "low_raw": low,
        "high_raw": anchor_high_raw,
        "center_raw": round((low + anchor_high_raw) / 2),
        "span_raw": source_span,
        "source_rom_joint_min_median_raw": item.pop("joint_min_median_raw", None),
        "source_rom_joint_max_median_raw": item.pop("joint_max_median_raw", None),
        "manual_range_reanchor": {
            "method": (
                "source_span_with_manually_witnessed_subset"
                if witness_mode == "manual" else "source_span_with_firmware_witnessed_subset"
            ),
            "anchor_high_raw": anchor_high_raw,
            "witnessed_low_raw": witnessed_low_raw,
            "source_rom_low_raw": int(original["low_raw"]),
            "source_rom_high_raw": int(original["high_raw"]),
            "source_rom_span_raw": source_span,
            "measured_via": (
                f"response_rate_test v4 H p{EXPECTED_MAPPING[dof]['id']}, torque-off manual movement"
                if witness_mode == "manual" else
                f"response_rate_test v4 F ap for ID {EXPECTED_MAPPING[dof]['id']}, controlled firmware motion"
            ),
            "meaning": "conservative_servo_test_interval_not_new_human_rom",
        },
    })
    config["reanchored_at"] = datetime.now().astimezone().isoformat()
    validate_dof_motion_config(dof, item)
    validate_source_rom_config(dof, item, str(config["participant"]))
    return config


def reanchor_mcp_config(
    source_config: dict[str, object], anchor_high_raw: int, witnessed_low_raw: int,
) -> dict[str, object]:
    """保留现有MCP重新锚定接口。"""
    return reanchor_servo_config(source_config, "mcp", anchor_high_raw, witnessed_low_raw)


def validate_firmware_profile(config: dict[str, object]) -> dict[str, object]:
    """拒绝仍引用v1人工限速参数的旧配置。"""
    firmware = config.get("firmware")
    if not isinstance(firmware, dict):
        raise ValueError("测试配置缺少firmware参数，请重新运行prepare")
    expected_profile = dict(EXPECTED_FIRMWARE_PROFILE)
    try:
        maximum_hz = float(config.get("maximum_frequency_hz", MAX_FREQUENCY_HZ))
    except (TypeError, ValueError):
        raise ValueError("最高频率配置无效") from None
    if maximum_hz > MAX_FREQUENCY_HZ:
        selected_banner = firmware.get("expected_banner")
        if selected_banner not in (EXTENDED_FIRMWARE_BANNER, SEVEN_HZ_FIRMWARE_BANNER):
            raise ValueError("5 Hz以上配置必须要求v4.1或v4.2固件")
        expected_profile["expected_banner"] = selected_banner
    mismatches = [
        key for key, expected in expected_profile.items()
        if firmware.get(key) != expected
    ]
    if mismatches:
        raise ValueError(
            "测试配置的固件运动参数已过期（"
            + "、".join(mismatches)
            + "），请使用当前response_capture.py重新运行prepare"
        )
    return firmware


def validate_decision_policy(config: dict[str, object]) -> dict[str, object]:
    """拒绝仍使用条件复测或0.50 Hz正式起点的旧采集配置。"""
    policy = config.get("decision_policy")
    if not isinstance(policy, dict):
        raise ValueError("测试配置缺少decision_policy，请重新运行prepare")
    mismatches = [
        key for key, expected in EXPECTED_DECISION_POLICY.items()
        if policy.get(key) != expected
    ]
    if mismatches:
        raise ValueError(
            "测试配置的多数判定策略已过期（"
            + "、".join(mismatches)
            + "），请使用当前response_capture.py重新运行prepare"
        )
    if float(config.get("preflight_frequency_hz", -1.0)) != PREFLIGHT_FREQUENCY_HZ:
        raise ValueError("预检频率配置已过期，请重新运行prepare")
    expected_start = (
        DELAY20_FORMAL_START_FREQUENCY_HZ
        if config.get("tracking_criterion") == TRACKING_CRITERION_DELAY20
        else FORMAL_START_FREQUENCY_HZ
    )
    if float(config.get("formal_start_frequency_hz", -1.0)) != expected_start:
        raise ValueError(f"正式起始频率与当前判据不符，应为{expected_start:.2f} Hz")
    try:
        maximum_hz = float(config.get("maximum_frequency_hz", MAX_FREQUENCY_HZ))
    except (TypeError, ValueError):
        raise ValueError("最高频率配置无效") from None
    if not math.isfinite(maximum_hz):
        raise ValueError("最高频率配置无效")
    on_grid = abs(maximum_hz / FREQUENCY_STEP_HZ - round(maximum_hz / FREQUENCY_STEP_HZ)) < 1e-9
    if not (expected_start <= maximum_hz <= EXTENDED_MAX_FREQUENCY_HZ and on_grid):
        raise ValueError("最高频率必须在正式起点与8 Hz之间、落在0.05 Hz网格")
    if maximum_hz < MAX_FREQUENCY_HZ:
        required_percent = config.get("required_rom_percent")
        dofs = config.get("dofs")
        if required_percent not in (50, 80) or not isinstance(dofs, dict) or not dofs:
            raise ValueError("低于5 Hz的安全上限配置必须固定ROM百分比与自由度")
        for item in dofs.values():
            amplitude = selected_amplitude_raw(item, required_percent)
            peak_speed = 2.0 * math.pi * maximum_hz * amplitude
            if peak_speed > MAX_TARGET_SPEED_FRACTION * int(EXPECTED_FIRMWARE_PROFILE["test_speed_raw"]):
                raise ValueError("所设频率上限的正弦目标峰值速度超过预留速度余量")
    if maximum_hz > MAX_FREQUENCY_HZ:
        dofs = config.get("dofs")
        if (
            config.get("tracking_criterion") != TRACKING_CRITERION_DELAY20
            or not isinstance(dofs, dict)
            or len(dofs) != 1
        ):
            raise ValueError("5 Hz以上扩展仅用于PIP或MCP屈伸的20 ms单轴测试")
        tested_dof = next(iter(dofs))
        required_percent = config.get("required_rom_percent")
        firmware = config.get("firmware", {})
        seven_hz_firmware = firmware.get("expected_banner") == SEVEN_HZ_FIRMWARE_BANNER
        if required_percent is None:
            if tested_dof != "pip" or not seven_hz_firmware:
                raise ValueError("5 Hz以上同时选择50/80%仅用于PIP的v4.2配置")
            percents = (50, 80)
        elif type(required_percent) is int:
            percents = (required_percent,)
        else:
            raise ValueError("5 Hz以上扩展的ROM百分比必须为50、80或PIP双选")
        allowed_caps = {
            ("pip", 50): 8.0,
            ("pip", 80): 7.0 if seven_hz_firmware else 6.70,
            ("mcp", 50): 8.0,
        }
        speed_fraction = (
            SEVEN_HZ_TARGET_SPEED_FRACTION if seven_hz_firmware else MAX_TARGET_SPEED_FRACTION
        )
        product_limit = (
            SEVEN_HZ_PEAK_SPEED_PRODUCT_LIMIT if seven_hz_firmware
            else EXTENDED_PEAK_SPEED_PRODUCT_LIMIT
        )
        for percent in percents:
            allowed_cap = allowed_caps.get((tested_dof, percent))
            if allowed_cap is None or maximum_hz > allowed_cap:
                raise ValueError("5 Hz以上扩展仅用于PIP或MCP屈伸的已验证百分比与频率上限")
            amplitude = selected_amplitude_raw(dofs[tested_dof], percent)
            peak_speed = 2.0 * math.pi * maximum_hz * amplitude
            if peak_speed > speed_fraction * int(EXPECTED_FIRMWARE_PROFILE["test_speed_raw"]):
                raise ValueError("扩展频率的正弦目标峰值速度超过预留速度余量")
            if int(round(maximum_hz * 1000)) * amplitude > product_limit:
                raise ValueError("扩展频率与摆幅超过所需固件版本限制")
    return policy


def validate_dof_motion_config(dof: str, item: dict[str, object]) -> None:
    """验证prepare生成的单圈ROM字段，防止手工改JSON绕过运动边界。"""
    try:
        low = int(item["low_raw"])
        high = int(item["high_raw"])
        center = int(item["center_raw"])
        formal_amplitude = int(item["formal_amplitude_raw"])
        preflight_amplitude = int(item["preflight_amplitude_raw"])
    except (KeyError, TypeError, ValueError):
        raise ValueError(f"{dof}: 单圈ROM配置字段缺失或无效，请重新运行prepare") from None
    valid = (
        0 <= low < high <= 4095
        and high - low < ENCODER_HALF_RANGE
        and low <= center <= high
        and formal_amplitude > 0
        and preflight_amplitude > 0
        and center - formal_amplitude >= low
        and center + formal_amplitude <= high
        and center - preflight_amplitude >= low
        and center + preflight_amplitude <= high
    )
    if not valid:
        raise ValueError(f"{dof}: 单圈ROM配置不一致或跨越0/4095，请重新运行prepare")


def validate_source_rom_config(dof: str, item: dict[str, object], participant: str) -> None:
    """运行前只读复核配置边界不超出已通过质量检查的ROM结果。"""
    source = str(item.get("source_result_dir", ""))
    if not source:
        raise ValueError(f"{dof}: 缺少来源ROM结果目录，请重新运行prepare")
    reference = load_rom_result(Path(source), dof)
    for key in ("servo_id",):
        if int(item.get(key, -1)) != int(reference[key]):
            raise ValueError(f"{dof}: 配置{key}与来源ROM结果不一致，请重新运行prepare")
    low = int(item["low_raw"])
    high = int(item["high_raw"])
    center = int(item["center_raw"])
    reanchor = item.get("manual_range_reanchor")
    if reanchor is None:
        if not (
            int(reference["low_raw"]) <= low < high <= int(reference["high_raw"])
            and int(item.get("span_raw", -1)) == high - low
            and center == round((low + high) / 2)
        ):
            raise ValueError(f"{dof}: 配置边界越过来源ROM或中点/跨度不一致，请重新运行prepare")
    else:
        if dof not in {"mcp", "side"} or not isinstance(reanchor, dict):
            raise ValueError(f"{dof}: 只支持MCP屈伸或侧摆手动见证的保守重新锚定")
        try:
            anchor = int(reanchor["anchor_high_raw"])
            witnessed_low = int(reanchor["witnessed_low_raw"])
            source_span = int(reanchor["source_rom_span_raw"])
            source_low = int(reanchor["source_rom_low_raw"])
            source_high = int(reanchor["source_rom_high_raw"])
        except (KeyError, TypeError, ValueError):
            raise ValueError(f"{dof}: 重新锚定证据字段无效") from None
        valid_reanchor = (
            reanchor.get("method") in {
                "source_span_with_manually_witnessed_subset",
                "source_span_with_firmware_witnessed_subset",
            }
            and reanchor.get("meaning") == "conservative_servo_test_interval_not_new_human_rom"
            and int(reference["low_raw"]) <= source_low < source_high <= int(reference["high_raw"])
            and source_span == source_high - source_low
            and 0 <= witnessed_low <= low < high == anchor <= 4095
            and high - low == source_span == int(item.get("span_raw", -1))
            and center == round((low + high) / 2)
        )
        if not valid_reanchor:
            raise ValueError(f"{dof}: 重新锚定区间与来源跨度或手动见证读数不一致")
    if str(item.get("participant")) != participant or str(reference["participant"]) != participant:
        raise ValueError(f"{dof}: 配置参与者与来源ROM结果不一致，请重新运行prepare")


def runtime_neutral_centers(
    config: dict[str, object], health: dict[str, int],
) -> dict[str, int]:
    """为三个舵机生成台架中心。

    被测自由度使用ROM中心；没有ROM的自由度使用启动时固件
    实测位置，使单轴测试不需要伪造另外两轴的ROM。
    """
    configured = config.get("dofs", {})
    if not isinstance(configured, dict):
        raise ValueError("测试配置dofs无效")
    centers: dict[str, int] = {}
    for dof in DOF_ORDER:
        servo_id = int(EXPECTED_MAPPING[dof]["id"])
        if dof in configured:
            value = int(configured[dof]["center_raw"])
        else:
            key = f"p{servo_id}"
            if key not in health:
                raise ValueError(f"启动遥测缺少ID {servo_id}位置")
            value = int(health[key])
        if not 0 <= value <= 4095:
            raise ValueError(f"ID {servo_id}中心位置无效: {value}")
        centers[str(servo_id)] = value
    return centers


class SerialCapture:
    def __init__(self, ser: object, output_dir: Path):
        self.ser = ser
        self.output_dir = output_dir
        self.write_lock = threading.Lock()
        self.context_lock = threading.Lock()
        self.message_condition = threading.Condition()
        self.stop_event = threading.Event()
        self.context: dict[str, object] | None = None
        self.messages: list[str] = []
        self.reader_error: str | None = None
        self.recent_lines: deque[str] = deque(maxlen=20)
        self.latest_frame: dict[str, int] | None = None
        self.latest_health: dict[str, int] | None = None
        self.heartbeat_started = False
        self.frames: dict[tuple[str, int, str], list[dict[str, object]]] = defaultdict(list)
        self.health: dict[tuple[str, int, str], list[dict[str, object]]] = defaultdict(list)

        self.raw_file = (output_dir / "serial_raw.log").open("w", encoding="utf-8", buffering=1)
        self.telemetry_file = (output_dir / "telemetry.csv").open("w", newline="", encoding="utf-8", buffering=1)
        self.health_file = (output_dir / "health.csv").open("w", newline="", encoding="utf-8", buffering=1)
        self.telemetry_writer = csv.DictWriter(self.telemetry_file, fieldnames=[*CONTEXT_FIELDS, *FRAME_KEYS])
        self.health_writer = csv.DictWriter(self.health_file, fieldnames=[*CONTEXT_FIELDS, *HEALTH_KEYS])
        self.telemetry_writer.writeheader()
        self.health_writer.writeheader()

        self.reader_thread = threading.Thread(target=self._reader_loop, name="response-serial-reader", daemon=True)
        self.heartbeat_thread = threading.Thread(target=self._heartbeat_loop, name="response-heartbeat", daemon=True)

    def start(self) -> None:
        self.reader_thread.start()

    def start_heartbeat(self) -> None:
        if not self.heartbeat_started:
            self.heartbeat_thread.start()
            self.heartbeat_started = True

    def _reader_loop(self) -> None:
        while not self.stop_event.is_set():
            try:
                raw = self.ser.readline()  # type: ignore[attr-defined]
                if raw:
                    self._process_serial_line(raw)
            except Exception as exc:
                self._reader_failed(exc)
                return

    def _reader_failed(self, exc: Exception) -> None:
        # 串口或本地写盘异常时不能让后台线程静默退出，尽力立即断扭矩。
        try:
            self.send("x")
        except Exception:
            pass
        with self.message_condition:
            self.reader_error = f"SERIAL_ERROR {type(exc).__name__}: {exc}"
            self.messages.append(self.reader_error)
            self.message_condition.notify_all()

    def _process_serial_line(self, raw: bytes) -> None:
        host_time_ns = time.perf_counter_ns()
        line = raw.decode("utf-8", errors="replace").strip()
        if not line:
            return
        self.raw_file.write(f"{host_time_ns}\t{line}\n")
        frame = parse_frame_line(line)
        health = parse_health_line(line)
        with self.message_condition:
            self.recent_lines.append(line)
            if frame is not None:
                self.latest_frame = dict(frame)
            if health is not None:
                # 即使此时还没有segment上下文，也要保留最新三轴位置，
                # 以便单轴测试将未选轴保持在启动时的实测位置。
                self.latest_health = dict(health)
            if frame is None and health is None:
                self.messages.append(line)
            self.message_condition.notify_all()

        with self.context_lock:
            context = None if self.context is None else dict(self.context)
        if context is None:
            return
        key = (str(context["dof"]), int(context["repeat"]), str(context["segment"]))
        if frame is not None:
            record: dict[str, object] = {"host_time_ns": host_time_ns, **context, **frame}
            self.frames[key].append(record)
            self.telemetry_writer.writerow(record)
            self.telemetry_file.flush()
        if health is not None:
            record = {"host_time_ns": host_time_ns, **context, **health}
            self.health[key].append(record)
            self.health_writer.writerow(record)
            self.health_file.flush()

    def _heartbeat_loop(self) -> None:
        while not self.stop_event.wait(0.1):
            try:
                self.send("k")
            except Exception:
                return

    def send(self, command: str) -> None:
        with self.write_lock:
            self.ser.write((command.strip() + "\n").encode("ascii"))  # type: ignore[attr-defined]
            self.ser.flush()  # type: ignore[attr-defined]

    def cursor(self) -> int:
        with self.message_condition:
            return len(self.messages)

    def wait_message(
        self, after: int, predicate: Callable[[str], bool], timeout_s: float,
    ) -> tuple[int, str]:
        deadline = time.monotonic() + timeout_s
        while True:
            if emergency_stop_key_pressed():
                try:
                    self.send("x")
                finally:
                    raise EmergencyStopError("操作者按下空格或Esc，软件急停已发送")
            with self.message_condition:
                if self.reader_error is not None:
                    raise RuntimeError(self.reader_error)
                for index in range(after, len(self.messages)):
                    if predicate(self.messages[index]):
                        return index + 1, self.messages[index]
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("等待固件响应超时")
                self.message_condition.wait(min(remaining, 0.05))

    def send_wait(self, command: str, prefix: str, timeout_s: float = 3.0) -> str:
        cursor = self.cursor()
        self.send(command)
        try:
            _, message = self.wait_message(
                cursor, lambda line: line.startswith(prefix) or line.startswith("FAULT"), timeout_s,
            )
        except TimeoutError:
            raise TimeoutError(
                f"固件已连通，但发送{command!r}后{timeout_s:g}秒内未收到{prefix!r}"
            ) from None
        if message.startswith("FAULT"):
            raise RuntimeError(message)
        return message

    def wait_firmware_ready(
        self, expected_banner: str, port: str, baud: int, timeout_s: float = 5.0,
    ) -> dict[str, int]:
        """等待指定版本标题和一条合法F遥测；不会发送运动或扭矩命令。"""
        deadline = time.monotonic() + timeout_s
        with self.message_condition:
            while True:
                if self.reader_error is not None:
                    raise RuntimeError(self.reader_error)
                banner_seen = any(
                    firmware_banner_compatible(line, expected_banner) for line in self.messages
                )
                if banner_seen and self.latest_frame is not None:
                    break
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError(
                        firmware_startup_diagnostic(
                            [*self.messages, *self.recent_lines], port, baud, expected_banner,
                        )
                    )
                self.message_condition.wait(min(remaining, 0.2))
            frame = dict(self.latest_frame)
        if frame.get("st") not in range(6) or frame.get("j") not in range(4):
            raise RuntimeError("收到F格式数据，但状态或舵机ID非法；请重新上传当前测试固件。")
        return frame

    def wait_health(self, timeout_s: float = 3.0) -> dict[str, int]:
        """等待固件的一条完整H健康遥测，不发送任何运动命令。"""
        deadline = time.monotonic() + timeout_s
        with self.message_condition:
            while self.latest_health is None:
                if self.reader_error is not None:
                    raise RuntimeError(self.reader_error)
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(
                        "已连接响应测试固件，但没有收到三轴H健康遥测。"
                        "请重新上传当前版本response_rate_test.ino；旧版本在空闲状态不会输出H。"
                    )
                self.message_condition.wait(min(remaining, 0.2))
            return dict(self.latest_health)

    def set_context(self, context: dict[str, object] | None) -> None:
        with self.context_lock:
            self.context = None if context is None else dict(context)

    def rows_for(self, dof: str, repetition: int, segment: str) -> tuple[list[dict[str, object]], list[dict[str, object]]]:
        key = (dof, repetition, segment)
        return list(self.frames.get(key, [])), list(self.health.get(key, []))

    def close(self) -> None:
        self.stop_event.set()
        try:
            self.send("x")
        except Exception:
            pass
        self.reader_thread.join(timeout=1.0)
        if self.heartbeat_started:
            self.heartbeat_thread.join(timeout=1.0)
        self.raw_file.close()
        self.telemetry_file.close()
        self.health_file.close()


class ExperimentRunner:
    def __init__(self, capture: SerialCapture, config: dict[str, object], output_dir: Path):
        self.capture = capture
        self.config = config
        self.output_dir = output_dir
        self.segment_counter = 0
        self.segment_rows: list[dict[str, object]] = []
        centers = config.get("runtime_neutral_centers_raw")
        if not isinstance(centers, dict) or set(centers) != {"1", "2", "3"}:
            raise ValueError("运行时三轴中心未完整建立")
        self.neutral_centers = {str(key): int(value) for key, value in centers.items()}

    def _segment_name(self, repetition: int, frequency_hz: float, kind: str) -> str:
        self.segment_counter += 1
        return f"{self.segment_counter:03d}_{kind}_r{repetition}_{int(round(frequency_hz * 1000)):04d}mHz"

    def run_segment(
        self, dof: str, repetition: int, frequency_hz: float, amplitude_raw: int, kind: str,
    ) -> dict[str, object]:
        dof_config = self.config["dofs"][dof]
        segment = self._segment_name(repetition, frequency_hz, kind)
        context = {
            "dof": dof,
            "repeat": repetition,
            "segment": segment,
            "kind": kind,
            "frequency_hz": f"{frequency_hz:.2f}",
            "center_raw": int(dof_config["center_raw"]),
            "amplitude_raw": amplitude_raw,
        }
        started_at = datetime.now().astimezone().isoformat()
        firmware_completed = False
        emergency_stopped = False
        fault = ""

        rom_percent = int(self.config["selected_rom_percent"])
        range_label = "保守舵机区间" if dof_config.get("manual_range_reanchor") else "ROM"
        kind_label = {
            "preflight": f"{rom_percent}% {range_label}预检",
            "formal": f"{rom_percent}% {range_label}正式测试",
            "confirmation": f"{rom_percent}% {range_label}最高频率确认",
        }.get(kind, kind)
        sine_duration_s = TOTAL_CYCLES / frequency_hz
        print(
            f"\n  即将开始：{DOF_LABELS[dof]} / {kind_label} / repeat={repetition} / "
            f"{frequency_hz:.2f} Hz；正弦运动约{sine_duration_s:.1f}秒（{TOTAL_CYCLES}周期）。\n"
            "  紧急停止：按空格键或Esc（无需回车）。",
            flush=True,
        )

        self.capture.send_wait("x", "OK torque_off")
        neutral_command = "n " + " ".join(
            str(self.neutral_centers[str(servo_id)]) for servo_id in (1, 2, 3)
        )
        self.capture.send_wait(neutral_command, "OK neutral")
        config_command = (
            f"c {int(dof_config['servo_id'])} {int(dof_config['low_raw'])} {int(dof_config['high_raw'])} "
            f"{int(dof_config['center_raw'])} {amplitude_raw} {int(round(frequency_hz * 1000))} {TOTAL_CYCLES}"
        )
        self.capture.send_wait(config_command, "OK configured")
        self.capture.set_context(context)
        try:
            cursor = self.capture.cursor()
            self.capture.send("a")
            cursor, message = self.capture.wait_message(
                cursor, lambda line: line.startswith("OK centering") or line.startswith("FAULT"), 3.0,
            )
            if message.startswith("FAULT"):
                raise RuntimeError(message)
            cursor, message = self.capture.wait_message(
                cursor, lambda line: line.startswith("OK ready") or line.startswith("FAULT"), 18.0,
            )
            if message.startswith("FAULT"):
                raise RuntimeError(message)

            cursor = self.capture.cursor()
            self.capture.send("g")
            cursor, message = self.capture.wait_message(
                cursor, lambda line: line.startswith("OK running") or line.startswith("FAULT"), 3.0,
            )
            if message.startswith("FAULT"):
                raise RuntimeError(message)
            print(
                f"  正在测试：{DOF_LABELS[dof]} repeat={repetition} "
                f"{frequency_hz:.2f} Hz（预计{sine_duration_s:.1f}秒）。",
                flush=True,
            )
            _, message = self.capture.wait_message(
                cursor, lambda line: line.startswith("OK done") or line.startswith("FAULT"),
                sine_duration_s + SEGMENT_COMPLETION_MARGIN_S,
            )
            if message.startswith("FAULT"):
                fault = message
            else:
                firmware_completed = True
        except EmergencyStopError:
            emergency_stopped = True
            raise
        except Exception as exc:
            fault = str(exc)
        finally:
            try:
                if emergency_stopped:
                    self.capture.send("x")
                else:
                    self.capture.send_wait("x", "OK torque_off", 2.0)
            finally:
                time.sleep(0.15)
                self.capture.set_context(None)

        frames, health = self.capture.rows_for(dof, repetition, segment)
        metrics = evaluate_segment(
            frames,
            health,
            frequency_hz=frequency_hz,
            center_raw=int(dof_config["center_raw"]),
            test_servo_id=int(dof_config["servo_id"]),
            neutral_centers=self.neutral_centers,
            criterion=str(self.config.get("tracking_criterion", TRACKING_CRITERION_LEGACY)),
        )
        had_running_samples = any(int(row.get("st", -1)) == 4 for row in frames)
        segment_valid = firmware_completed or had_running_samples
        if not firmware_completed:
            metrics["pass"] = False
            reasons = str(metrics.get("failure_reasons", ""))
            metrics["failure_reasons"] = ";".join(filter(None, [reasons, "firmware_incomplete"]))

        record = {
            **context,
            "started_at": started_at,
            "ended_at": datetime.now().astimezone().isoformat(),
            "firmware_completed": int(firmware_completed),
            "valid": int(segment_valid),
            "decision_eligible": 1,
            "decision_note": "",
            "fault": fault,
            **metrics,
        }
        self.segment_rows.append(record)
        self._write_segments()
        if not segment_valid:
            status = f"INVALID ({fault or record['failure_reasons']})"
        else:
            status = "PASS" if record["pass"] else f"FAIL ({record['failure_reasons']})"
        message = (
            f"  {DOF_LABELS[dof]} repeat={repetition} {frequency_hz:.2f} Hz: {status}; "
            f"ratio={float(record['amplitude_ratio']):.3f}, phase={float(record['phase_lag_deg']):.2f}°, "
            f"NRMSE={float(record['nrmse']):.3f}"
        )
        if self.config.get("tracking_criterion") == TRACKING_CRITERION_DELAY20:
            message += (
                f", delay={float(record['delay_ms']):.1f} ms, "
                f"aligned_NRMSE={float(record['phase_aligned_nrmse']):.3f}"
            )
        print(message)
        return record

    def run_valid_segment(
        self, dof: str, repetition: int, frequency_hz: float, amplitude_raw: int, kind: str,
    ) -> dict[str, object]:
        """回中等运行前故障不参与频率判定；自动重试一次，仍无效则安全终止。"""
        last_result: dict[str, object] | None = None
        for attempt in range(MAX_INVALID_RETRIES + 1):
            last_result = self.run_segment(dof, repetition, frequency_hz, amplitude_raw, kind)
            if bool(last_result.get("valid")):
                return last_result
            if attempt < MAX_INVALID_RETRIES:
                print(
                    f"  {DOF_LABELS[dof]} {frequency_hz:.2f} Hz 本段未开始，"
                    "断扭矩后自动重试一次。"
                )
                time.sleep(0.5)
        assert last_result is not None
        raise RuntimeError(
            f"{dof} {frequency_hz:.2f} Hz 连续{MAX_INVALID_RETRIES + 1}次未形成有效运动段；"
            f"最后故障: {last_result.get('fault') or last_result.get('failure_reasons')}。"
            "已停止测试，请检查绳路和回中位置。"
        )

    def _write_segments(self) -> None:
        if not self.segment_rows:
            return
        fieldnames: list[str] = []
        for row in self.segment_rows:
            for key in row:
                if key not in fieldnames:
                    fieldnames.append(key)
        with (self.output_dir / "segments.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(self.segment_rows)

    def run_sweep(self, dof: str, repetition: int) -> float | None:
        amplitude = int(self.config["dofs"][dof]["formal_amplitude_raw"])
        frequency = float(self.config.get("formal_start_frequency_hz", FORMAL_START_FREQUENCY_HZ))
        maximum_hz = float(self.config.get("maximum_frequency_hz", MAX_FREQUENCY_HZ))
        last_pass: float | None = None
        first_fail: float | None = None

        while True:
            result = self.run_valid_segment(dof, repetition, frequency, amplitude, "formal")
            if bool(result["pass"]):
                last_pass = frequency
                if frequency >= maximum_hz:
                    return maximum_hz
                frequency = next_coarse_frequency(frequency, maximum_hz)
            else:
                first_fail = frequency
                break

        if last_pass is None or first_fail is None:
            return None

        low_index = int(round(last_pass / FREQUENCY_STEP_HZ))
        high_index = int(round(first_fail / FREQUENCY_STEP_HZ))
        while high_index - low_index > 1:
            middle_index = (low_index + high_index) // 2
            middle = round(middle_index * FREQUENCY_STEP_HZ, 2)
            result = self.run_valid_segment(dof, repetition, middle, amplitude, "formal")
            if bool(result["pass"]):
                low_index = middle_index
            else:
                high_index = middle_index
        return round(low_index * FREQUENCY_STEP_HZ, 2)

    def run_axis(self, dof: str) -> float | None:
        config = self.config["dofs"][dof]
        formal_start = float(self.config.get("formal_start_frequency_hz", FORMAL_START_FREQUENCY_HZ))
        rom_percent = int(self.config["selected_rom_percent"])
        range_label = "保守舵机区间" if config.get("manual_range_reanchor") else "ROM"
        print(f"\n=== {DOF_LABELS[dof]} / ID {config['servo_id']} ===")
        answer = input(
            f"确认整机台架无人佩戴、周围无障碍物，开始{rom_percent}% {range_label}、0.50 Hz预检？[y/n]: "
        )
        if not confirmed_yes(answer):
            raise RuntimeError("操作者未确认预检，测试已取消")
        preflight = self.run_valid_segment(
            dof, 0, PREFLIGHT_FREQUENCY_HZ,
            int(config["preflight_amplitude_raw"]), "preflight",
        )
        if not bool(preflight["pass"]):
            raise RuntimeError(f"{dof} {rom_percent}% {range_label}预检未通过: {preflight['failure_reasons']}")

        answer = input(
            f"确认预检运动方向、绳路和限位正常，开始{rom_percent}% {range_label}正式测试？[y/n]: "
        )
        if not confirmed_yes(answer):
            raise RuntimeError("操作者未确认正式测试，测试已取消")

        cutoffs = [self.run_sweep(dof, repetition) for repetition in (1, 2, 3)]
        cutoff_text = ", ".join("N/A" if value is None else f"{value:.2f} Hz" for value in cutoffs)
        print(f"  三轮扫频截止频率: {cutoff_text}")
        candidate = majority_cutoff_candidate(cutoffs)
        if candidate is None:
            print(f"  少于两轮在{formal_start:.2f} Hz正式摆幅下通过，无法形成多数候选频率。")
            return None
        amplitude = int(config["formal_amplitude_raw"])
        while candidate >= formal_start:
            print(
                f"  多数确认候选频率: {candidate:.2f} Hz；"
                f"固定测试{CONFIRMATION_TRIALS}次，至少{CONFIRMATION_PASSES_REQUIRED}次通过。"
            )
            confirmations = [
                self.run_valid_segment(dof, repetition, candidate, amplitude, "confirmation")
                for repetition in (1, 2, 3)
            ]
            pass_count = sum(bool(result["pass"]) for result in confirmations)
            print(
                f"  {DOF_LABELS[dof]} {candidate:.2f} Hz 多数确认: "
                f"{pass_count}/{CONFIRMATION_TRIALS} PASS。"
            )
            if pass_count >= CONFIRMATION_PASSES_REQUIRED:
                return candidate
            candidate = round(candidate - FREQUENCY_STEP_HZ, 2)
        return None


def _load_serial_module():
    try:
        import serial  # type: ignore
    except ImportError:
        raise SystemExit("缺少pyserial；请使用项目环境安装requirements.txt") from None
    return serial


def run_experiment(args: argparse.Namespace) -> Path:
    config_path = args.config.resolve()
    config = json.loads(config_path.read_text(encoding="utf-8"))
    configured_dofs = config.get("dofs", {})
    if (
        config.get("schema_version") != CONFIG_SCHEMA_VERSION
        or not isinstance(configured_dofs, dict)
        or not configured_dofs
        or not set(configured_dofs).issubset(DOF_ORDER)
    ):
        raise SystemExit("测试配置格式无效，请重新运行prepare")
    dofs_to_test = [dof for dof in DOF_ORDER if dof in configured_dofs]
    for dof in dofs_to_test:
        if int(configured_dofs[dof].get("servo_id", -1)) != int(EXPECTED_MAPPING[dof]["id"]):
            raise SystemExit(f"测试配置{dof}的舵机ID映射无效")
        try:
            validate_dof_motion_config(dof, configured_dofs[dof])
            validate_source_rom_config(dof, configured_dofs[dof], str(config["participant"]))
        except ValueError as exc:
            raise SystemExit(str(exc)) from None
    if int(config.get("repeats", 0)) != 3:
        raise SystemExit("正式方案固定要求3次重复")
    try:
        firmware_config = validate_firmware_profile(config)
        validate_decision_policy(config)
    except ValueError as exc:
        raise SystemExit(str(exc)) from None
    run_blocked_reason = config.get("run_blocked_reason")
    if run_blocked_reason:
        raise SystemExit(
            f"此配置仅供离线准备，禁止启动运动：{run_blocked_reason}；"
            "未打开串口或创建结果目录"
        )
    range_witness_required = config.get("operator_range_witness_required", False)
    if type(range_witness_required) is not bool:
        raise SystemExit("operator_range_witness_required必须为布尔值；未打开串口或创建结果目录")

    has_reanchored_range = any(
        isinstance(configured_dofs[dof], dict)
        and configured_dofs[dof].get("manual_range_reanchor")
        for dof in dofs_to_test
    )
    required_rom_percent = config.get("required_rom_percent")
    if required_rom_percent is not None and (
        type(required_rom_percent) is not int or required_rom_percent not in (50, 80)
    ):
        raise SystemExit("配置中的required_rom_percent必须为50或80")
    rom_percent = prompt_rom_percent("保守舵机测试区间" if has_reanchored_range else "ROM")
    if required_rom_percent is not None and rom_percent != required_rom_percent:
        raise SystemExit(
            f"此配置仅用于{required_rom_percent}%测试；未打开串口或创建结果目录"
        )
    try:
        apply_selected_rom_percent(config, rom_percent)
    except ValueError as exc:
        raise SystemExit(str(exc)) from None
    criterion = str(
        getattr(args, "criterion", None)
        or config.get("tracking_criterion", TRACKING_CRITERION_LEGACY)
    )
    if criterion not in {TRACKING_CRITERION_LEGACY, TRACKING_CRITERION_DELAY20}:
        raise SystemExit("未知跟踪判据")
    if (
        float(config.get("maximum_frequency_hz", MAX_FREQUENCY_HZ)) > MAX_FREQUENCY_HZ
        and criterion != TRACKING_CRITERION_DELAY20
    ):
        raise SystemExit("5 Hz以上扩展配置固定使用20 ms判据；未打开串口或创建结果目录")
    config["tracking_criterion"] = criterion
    config["formal_start_frequency_hz"] = (
        DELAY20_FORMAL_START_FREQUENCY_HZ
        if criterion == TRACKING_CRITERION_DELAY20 else FORMAL_START_FREQUENCY_HZ
    )
    if criterion == TRACKING_CRITERION_DELAY20:
        config["test_name"] = "Mglove servo-shaft highest 20 ms phase-derived response frequency"
        config["pass_criteria"] = {
            "amplitude_ratio_min": 0.90,
            "amplitude_ratio_max": 1.10,
            "max_abs_phase_derived_delay_ms": 20.0,
            "max_phase_aligned_nrmse_of_peak_to_peak": 0.10,
            "max_dropout_pct": 1.0,
            "max_hold_drift_counts": 25,
        }
    else:
        config["test_name"] = "Mglove servo-shaft highest stable tracking frequency"
        config["pass_criteria"] = {
            "amplitude_ratio_min": 0.90,
            "amplitude_ratio_max": 1.10,
            "max_phase_lag_deg": 20.0,
            "max_nrmse_of_peak_to_peak": 0.10,
            "max_dropout_pct": 1.0,
            "max_hold_drift_counts": 25,
        }
    selected_text = "、".join(f"{DOF_LABELS[dof]}(ID {EXPECTED_MAPPING[dof]['id']})" for dof in dofs_to_test)
    print(
        f"警告：run命令会以{rom_percent}% "
        f"{'保守舵机区间' if has_reanchored_range else 'ROM'}摆幅主动驱动{selected_text}；"
        "其他舵机保持启动位置。测试期间禁止人体佩戴。"
    )
    if criterion == TRACKING_CRITERION_DELAY20:
        print(
            "本次采用20 ms判据：原始NRMSE只记录，不作为PASS门槛；"
            "要求相位折算的绝对时间偏移≤20 ms、事后相位对齐NRMSE≤10%，"
            "并保留幅值、丢样、保持轴和固件安全检查。正式扫频从2.00 Hz开始。"
        )
    print(f"本次扫频硬上限：{float(config.get('maximum_frequency_hz', MAX_FREQUENCY_HZ)):.2f} Hz。")
    if rom_percent == 80:
        print("注意：本版80% ROM预检摆幅大于旧版20%预检；请确认台架、绳路和限位安全。")
    reanchored_dofs = [
        dof for dof in dofs_to_test if configured_dofs[dof].get("manual_range_reanchor")
    ]
    if reanchored_dofs:
        print(
            "注意：本次是旧ROM舵机跨度的保守重新锚定，不是重新采集的人体ROM；"
            "结果只能解释为该舵机测试区间内的跟踪频率。"
        )
    if config.get("supply_voltage_basis"):
        print(
            f"注意：{config.get('supply_voltage_v')} V是操作者选择的供电设定；"
            "已报告的STS3032具体版本和现有固件保护适配性未独立核实。"
        )
    for dof in dofs_to_test:
        item = configured_dofs[dof]
        print(f"  {DOF_LABELS[dof]} 测试区间: {item['low_raw']}..{item['high_raw']}, "
              f"中心 {item['center_raw']}, 峰值半幅 ±{item['formal_amplitude_raw']} raw")
    if range_witness_required:
        for dof in dofs_to_test:
            item = configured_dofs[dof]
            center = int(item["center_raw"])
            amplitude = int(item["formal_amplitude_raw"])
            target_low, target_high = center - amplitude, center + amplitude
            answer = input(
                f"当前装配和绳张力下，已在断扭矩、无人佩戴状态手动验证"
                f"{DOF_LABELS[dof]}(ID {item['servo_id']})编码{target_low}与{target_high}"
                "均可顺畅到达、没有碰到机械限位？[y/n]: "
            )
            if not confirmed_yes(answer):
                raise SystemExit("未确认当前目标区间；未打开串口或创建结果目录")
        config["operator_range_witness"] = {
            "confirmed_at": datetime.now().astimezone().isoformat(),
            "basis": "operator-confirmed torque-off manual reachability; not independently measured",
            "target_raw_by_dof": {
                dof: [
                    int(configured_dofs[dof]["center_raw"]) - int(configured_dofs[dof]["formal_amplitude_raw"]),
                    int(configured_dofs[dof]["center_raw"]) + int(configured_dofs[dof]["formal_amplitude_raw"]),
                ] for dof in dofs_to_test
            },
        }
    answer = input("确认7.4 V稳压、ID1/2/3正确、急停可用并允许打开串口？[y/n]: ")
    if not confirmed_yes(answer):
        raise SystemExit("操作者未确认，未打开串口")

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_name = run_directory_name(
        str(config["participant"]), dofs_to_test, timestamp, rom_percent,
        reanchored=bool(reanchored_dofs), criterion=criterion,
        maximum_hz=float(config.get("maximum_frequency_hz", MAX_FREQUENCY_HZ)),
    )
    output_dir = args.output.resolve() if args.output else BASE_DIR / "data" / str(config["participant"]) / run_name
    output_dir.mkdir(parents=True, exist_ok=False)
    (output_dir / "test_config.json").write_text(
        json.dumps(config, ensure_ascii=False, indent=2), encoding="utf-8",
    )
    metadata = {
        "schema_version": CONFIG_SCHEMA_VERSION,
        "participant": config["participant"],
        "condition": "assembled-bench-unworn",
        "port": args.port,
        "baud": args.baud,
        "started_at": datetime.now().astimezone().isoformat(),
        "capture_status": "running",
        "physical_action": True,
        "supply_voltage_v": config.get("supply_voltage_v"),
        "hardware_model_reported": config.get("hardware_model_reported"),
        "selected_rom_percent": rom_percent,
        "tracking_criterion": criterion,
        "prepared_config_path": str(config_path),
        "amplitude_raw_by_dof": {
            dof: int(configured_dofs[dof]["formal_amplitude_raw"]) for dof in dofs_to_test
        },
        "operator_range_witness": config.get("operator_range_witness"),
        "range_basis_by_dof": {
            dof: (
                "conservative_reanchored_servo_interval"
                if dof in reanchored_dofs else "quality_checked_human_rom_servo_endpoints"
            ) for dof in dofs_to_test
        },
        "warning": "servo-shaft result only; no participant may wear the glove",
    }
    metadata_path = output_dir / "metadata.json"
    metadata_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")

    serial = _load_serial_module()
    ser = None
    capture = None
    status = "failed"
    results: dict[str, float | None] = {}
    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.05)
        capture = SerialCapture(ser, output_dir)
        capture.start()
        time.sleep(args.reset_wait)
        expected_banner = str(firmware_config["expected_banner"])
        capture.wait_firmware_ready(expected_banner, args.port, args.baud, 5.0)
        capture.send_wait("x", "OK torque_off", 5.0)
        health = capture.wait_health(3.0)
        for dof in dofs_to_test:
            item = configured_dofs[dof]
            present = int(health[f"p{item['servo_id']}"])
            if not int(item["low_raw"]) <= present <= int(item["high_raw"]):
                range_basis = "重新锚定的" if dof in reanchored_dofs else "来源ROM的"
                raise RuntimeError(
                    f"{dof}: 当前读数{present}不在{range_basis}"
                    f"{item['low_raw']}..{item['high_raw']}内，扭矩保持关闭"
                )
        centers = runtime_neutral_centers(config, health)
        config["runtime_neutral_centers_raw"] = centers
        config["tested_dofs"] = dofs_to_test
        # 输出目录中的配置保留未选轴的实测保持中心，供离线分析复现。
        (output_dir / "test_config.json").write_text(
            json.dumps(config, ensure_ascii=False, indent=2), encoding="utf-8",
        )
        metadata["tested_dofs"] = dofs_to_test
        metadata["runtime_neutral_centers_raw"] = centers
        metadata_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
        capture.start_heartbeat()
        runner = ExperimentRunner(capture, config, output_dir)
        result_label = "舵机轴最高20 ms相位折算响应频率" if criterion == TRACKING_CRITERION_DELAY20 else "最高稳定频率"
        for dof in dofs_to_test:
            results[dof] = runner.run_axis(dof)
            if results[dof] is None:
                print(f"{DOF_LABELS[dof]} 2/3多数确认{result_label}: N/A（未完成有效确认）")
            else:
                print(f"{DOF_LABELS[dof]} 2/3多数确认{result_label}: {results[dof]:.2f} Hz")
        status = "completed"
    except EmergencyStopError as exc:
        status = "aborted"
        metadata["failure_reason"] = str(exc)
        print(f"\n{exc}；全部扭矩正在关闭，测试已中止。")
    except KeyboardInterrupt:
        status = "aborted"
        print("\n收到Ctrl+C，正在关闭全部扭矩。")
        raise
    except Exception as exc:
        metadata["failure_reason"] = str(exc)
        raise
    finally:
        if capture is not None:
            capture.close()
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        metadata.update({
            "ended_at": datetime.now().astimezone().isoformat(),
            "capture_status": status,
            "highest_stable_frequency_hz": results,
        })
        if criterion == TRACKING_CRITERION_DELAY20:
            metadata["highest_delay20_frequency_hz"] = results
        metadata_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")

    if status == "completed" and not args.no_analyze:
        result_dir = BASE_DIR / "results" / output_dir.name
        analyze_run(output_dir, result_dir)
        print(f"图表与分析结果: {result_dir}")
    return output_dir


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Mglove舵机轴响应频率测试")
    subparsers = parser.add_subparsers(dest="command", required=True)

    prepare = subparsers.add_parser("prepare", help="离线读取一个或多个ROM结果并生成测试配置")
    prepare.add_argument("--pip-rom", type=Path)
    prepare.add_argument("--mcp-rom", type=Path)
    prepare.add_argument("--side-rom", type=Path)
    prepare.add_argument("--output", type=Path, required=True)

    for dof, label in (("mcp", "MCP屈伸"), ("side", "MCP侧摆")):
        reanchor = subparsers.add_parser(
            f"reanchor-{dof}", help=f"离线将旧{label}舵机跨度锚定到手动见证过的新安全区间",
        )
        reanchor.add_argument("config", type=Path, help="原始prepare配置，不修改")
        reanchor.add_argument("--anchor-high", type=int, required=True, help="当前读数较大的一侧极限")
        reanchor.add_argument("--witness-low", type=int, required=True, help="实际到达的低侧编码读数")
        reanchor.add_argument(
            "--witness-mode", choices=("manual", "controlled"), default="manual",
            help="低侧读数的见证方式：断扭矩手动或固件受控运动",
        )
        reanchor.add_argument("--output", type=Path, required=True)

    run = subparsers.add_parser("run", help="连接Mega并执行有实际运动的台架实验")
    run.add_argument("config", type=Path)
    run.add_argument("--port", required=True, help="Mega USB串口，例如COM7")
    run.add_argument("--baud", type=int, default=115200)
    run.add_argument("--reset-wait", type=float, default=2.0)
    run.add_argument("--output", type=Path)
    run.add_argument("--no-analyze", action="store_true")
    run.add_argument(
        "--criterion", choices=(TRACKING_CRITERION_LEGACY, TRACKING_CRITERION_DELAY20),
        default=None,
        help="默认使用配置中的判据（旧配置为legacy）；可指定legacy或delay20覆盖",
    )
    return parser


def main() -> None:
    args = build_parser().parse_args()
    if args.command == "prepare":
        rom_dirs = {
            dof: path for dof, path in (
                ("pip", args.pip_rom), ("mcp", args.mcp_rom), ("side", args.side_rom)
            ) if path is not None
        }
        try:
            config = prepare_config(rom_dirs)
        except ValueError as exc:
            raise SystemExit(str(exc)) from None
        output = args.output.resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(config, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"配置已生成: {output}")
        for dof in DOF_ORDER:
            if dof not in config["dofs"]:
                continue
            item = config["dofs"][dof]
            print(
                f"  {DOF_LABELS[dof]} ID{item['servo_id']}: ROM={item['low_raw']}..{item['high_raw']}, "
                f"center={item['center_raw']}, 80%参考半幅=±{item['formal_amplitude_raw']} raw；"
                "实际摆幅在run时选择"
            )
    elif args.command in {"reanchor-mcp", "reanchor-side"}:
        dof = args.command.removeprefix("reanchor-")
        try:
            source = json.loads(args.config.resolve().read_text(encoding="utf-8"))
            config = reanchor_servo_config(
                source, dof, args.anchor_high, args.witness_low, args.witness_mode,
            )
        except (OSError, ValueError, TypeError, KeyError) as exc:
            raise SystemExit(f"{DOF_LABELS[dof]}重新锚定失败: {exc}") from None
        output = args.output.resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(config, ensure_ascii=False, indent=2), encoding="utf-8")
        item = config["dofs"][dof]
        print(f"保守测试区间配置已生成: {output}")
        print(
            f"  {DOF_LABELS[dof]} ID{item['servo_id']}: {item['low_raw']}..{item['high_raw']}, "
            f"center={item['center_raw']}; 不是重新测得的人体ROM"
        )
    else:
        try:
            output = run_experiment(args)
        except (RuntimeError, TimeoutError, ValueError, OSError) as exc:
            raise SystemExit(f"测试未启动或已安全停止: {exc}") from None
        print(f"原始数据: {output}")


if __name__ == "__main__":
    main()
