"""三自由度佩戴解耦实验的纯计算和协议定义；不访问硬件。"""

from __future__ import annotations

import math
import random
import statistics
from dataclasses import dataclass
from typing import Iterable


DOFS = ("mcp", "pip", "side")
SERVO_ID = {"pip": 1, "mcp": 2, "side": 3}
SERVO_MODEL = "STS3032"
SUPPLY_VOLTAGE_V = 7.4
VOLTAGE_FEEDBACK_MIN_V = 5.5
VOLTAGE_FEEDBACK_MAX_V = 7.5
OTHER_AXES = {
    "mcp": ("side", "pip"),
    "pip": ("side", "mcp"),
    "side": ("mcp", "pip"),
}
CONDITIONS = ((0, 0), (0, 1), (1, 0), (1, 1))
CONTROL_REPEATS = 3
FORMAL_BLOCKS = 5
POSITION_TOLERANCE = 20
MANUAL_POSE_TOLERANCE = 20
HOLD_DRIFT_LIMIT = 20
ANGLE_TOLERANCE_DEG = {"mcp": 2.0, "pip": 2.0, "side": 1.0}


class DataInvalid(ValueError):
    """数据不足或质量不达标时，不能悄悄生成有效结果。"""


def side_relative_deg(raw: int, zero_raw: int, sign: int = 1) -> float:
    """AS5600 相对零侧角，跨 4095/0 时仍连续；仅支持 <180° ROM。"""
    if not (0 <= raw <= 4095 and 0 <= zero_raw <= 4095 and sign in (-1, 1)):
        raise DataInvalid("AS5600 原始值或方向无效")
    delta = (raw - zero_raw + 2048) % 4096 - 2048
    return sign * delta * 360.0 / 4096.0


def movement_duration_ms(q0: int, q_test: int, speed_limit: float = 60.0) -> int:
    """余弦缓入缓出，峰值速度不超过已验证上限，且总时长至少 5 秒。"""
    if not (0 <= q0 <= 4095 and 0 <= q_test <= 4095 and 0 < speed_limit <= 60):
        raise DataInvalid("测试位置编码或安全速度无效")
    seconds = max(5.0, math.pi * abs(q_test - q0) / (2.0 * speed_limit))
    if seconds > 60.0:
        raise DataInvalid("所需运动时间超过固件上限；不能提高佩戴运动速度")
    return math.ceil(seconds * 1000)


def reposition_duration_ms(current: dict[str, int], targets: dict[str, int],
                           speed_limit: float = 60.0) -> int:
    """三轴同步自动设姿时，按最大位移计算余弦轨迹时长。

    自动设姿可以从 q0 或 q_test 出发；2 秒下限只用于很小的修正。较大位移
    仍由 ``speed_limit`` 决定，峰值速度不会超过该上限。
    """
    if (set(current) != set(DOFS) or set(targets) != set(DOFS) or
            not 0 < speed_limit <= 60):
        raise DataInvalid("自动设姿位置或安全速度无效")
    values = tuple(current.values()) + tuple(targets.values())
    if any(isinstance(value, bool) or not isinstance(value, int) or
           not 0 <= value <= 4095 for value in values):
        raise DataInvalid("自动设姿编码必须位于 0..4095")
    largest_delta = max(abs(targets[axis] - current[axis]) for axis in DOFS)
    seconds = max(2.0, math.pi * largest_delta / (2.0 * speed_limit))
    if seconds > 60.0:
        raise DataInvalid("自动设姿所需时间超过固件上限；不能提高佩戴运动速度")
    return math.ceil(seconds * 1000)


def formal_schedule(seed: int) -> list[dict[str, int]]:
    """随机四种条件的组顺序，每种条件随后连续执行五次。"""
    rng = random.Random(seed)
    result = []
    condition_order = list(CONDITIONS)
    rng.shuffle(condition_order)
    for condition_group, (a, b) in enumerate(condition_order, start=1):
        for condition_repeat in range(1, FORMAL_BLOCKS + 1):
            # block 保留为1..5，使旧分析仍能把同一重复编号下的四条件配对；
            # condition_group/condition_repeat明确记录真实执行顺序。
            result.append({
                "block": condition_repeat,
                "condition_group": condition_group,
                "condition_repeat": condition_repeat,
                "a_target": a,
                "b_target": b,
            })
    return result


def parse_telemetry(line: str) -> dict[str, int] | None:
    """共用固件的 T 帧，任何必需字段缺失都不接纳为样本。"""
    if not line.startswith("T "):
        return None
    values: dict[str, int] = {}
    try:
        for token in line.split()[1:]:
            key, value = token.split("=", 1)
            values[key] = int(value)
    except (ValueError, TypeError):
        return None
    required = ("ms", "seq", "st", "aid", "p1", "p2", "p3", "c1", "c2", "c3",
                "v1", "v2", "v3", "t1", "t2", "t3", "as", "ast", "tgt",
                "mask", "fault")
    return values if all(key in values for key in required) else None


@dataclass(frozen=True)
class Endpoint:
    angle_deg: float
    motor_raw: int
    reference_sd_deg: float
    reference_count: int
    expected_count: int
    drift_deg_s: float
    target_angle_deg: float | None = None
    angle_error_deg: float | None = None


def endpoint_summary(
    reference: Iterable[tuple[float, float]],
    motor: Iterable[int],
    *,
    dof: str,
    expected_count: int,
    motor_expected_count: int | None = None,
) -> Endpoint:
    """窗口中的参考角和编码位置分别取中位数，不以编码角代替参考角。"""
    angles = []
    for timestamp, angle in reference:
        try:
            moment, value = float(timestamp), float(angle)
        except (TypeError, ValueError):
            continue
        if math.isfinite(moment) and math.isfinite(value):
            angles.append((moment, value))
    motors = []
    for raw in motor:
        try:
            value = int(raw)
        except (TypeError, ValueError):
            continue
        if 0 <= value <= 4095:
            motors.append(value)
    if dof not in DOFS or expected_count <= 0:
        raise DataInvalid("窗口参数无效")
    minimum = math.ceil(0.95 * expected_count)
    expected_motor = expected_count if motor_expected_count is None else motor_expected_count
    if len(angles) < minimum or len(motors) < math.ceil(0.9 * expected_motor):
        raise DataInvalid("端点参考角或编码器丢样超限")
    angle_values = [a for _, a in angles]
    sd = statistics.pstdev(angle_values)
    limit = 0.5 if dof == "side" else 2.0
    if sd > limit:
        raise DataInvalid(f"端点参考角波动 {sd:.2f}° 超过 {limit}°")
    t0, t1 = angles[0][0], angles[-1][0]
    drift = abs((angles[-1][1] - angles[0][1]) / (t1 - t0)) if t1 > t0 else math.inf
    if drift > 1.0:
        raise DataInvalid("端点参考角仍在漂移")
    return Endpoint(
        angle_deg=statistics.median(angle_values),
        motor_raw=int(statistics.median(motors)),
        reference_sd_deg=sd,
        reference_count=len(angles),
        expected_count=expected_count,
        drift_deg_s=drift,
    )


def build_axis_calibration(*, q0: int, zero_angle_deg: float, direction: int,
                           target_amplitude_counts: int,
                           previous_rom_span_counts: int) -> dict[str, float | int | str]:
    """按当前零位、配置方向和固定幅度建立解耦测试位置。"""
    if not 0 <= q0 <= 4095 or not math.isfinite(float(zero_angle_deg)):
        raise DataInvalid("零位编码或真实角无效")
    if direction not in (-1, 1):
        raise DataInvalid("编码方向必须为 +1 或 -1")
    if (isinstance(target_amplitude_counts, bool) or
            not isinstance(target_amplitude_counts, int) or
            isinstance(previous_rom_span_counts, bool) or
            not isinstance(previous_rom_span_counts, int) or
            target_amplitude_counts <= 0 or
            previous_rom_span_counts <= target_amplitude_counts or
            previous_rom_span_counts >= 2048):
        raise DataInvalid("测试幅度必须为正数、小于既往 ROM 编码跨度，且跨度小于 2048")
    target_offset = direction * target_amplitude_counts
    q_test = q0 + target_offset
    q_limit = q0 + direction * previous_rom_span_counts
    if not all(0 <= value <= 4095 for value in (q_test, q_limit)):
        raise DataInvalid("按当前零位计算的测试位置或安全边界超出 0..4095")
    low, high = sorted((q0, q_limit))
    if not low < q_test < high:
        raise DataInvalid("测试位置必须严格位于零位和安全边界之间")
    return {
        "q0": q0,
        "zero_angle_deg": float(zero_angle_deg),
        "direction": direction,
        "direction_source": "bench_config_confirmed",
        "target_amplitude_counts": target_amplitude_counts,
        "target_offset_counts": target_offset,
        "q_test": q_test,
        "previous_rom_span_counts": previous_rom_span_counts,
        "q_limit": q_limit,
        "definition": "current_zero_plus_configured_direction_and_fixed_amplitude",
    }


def pose_targets(active: str, calibration: dict[str, dict],
                 a_target: int, b_target: int) -> dict[str, int]:
    if (active not in DOFS or (a_target, b_target) not in CONDITIONS or
            set(calibration) != set(DOFS)):
        raise DataInvalid("自由度、姿态或测试位置配置不完整")
    a, b = OTHER_AXES[active]
    return {active: int(calibration[active]["q0"]),
            a: int(calibration[a]["q_test" if a_target else "q0"]),
            b: int(calibration[b]["q_test" if b_target else "q0"])}


def validate_bench_config(config: dict) -> None:
    """没有台架确认和具体限值时，实物入口必须拒绝打开串口。"""
    if config.get("bench_verified") is not True or config.get("board") != "Mega2560":
        raise DataInvalid("需要明确的 Mega2560 无人佩戴台架验证")
    servo_family = config.get("servo_family")
    if servo_family != SERVO_MODEL:
        raise DataInvalid(
            f"servo_family={servo_family!r}，但当前固件安全参数只按 {SERVO_MODEL!r} 验证；"
            "不能只改型号字符串绕过检查"
        )
    servo_ids = config.get("servo_ids")
    if servo_ids != SERVO_ID:
        raise DataInvalid(
            f"servo_ids={servo_ids!r}，但当前固件要求 {SERVO_ID!r}"
        )
    supply = config.get("supply_voltage_v")
    if (isinstance(supply, bool) or not isinstance(supply, (int, float)) or
            abs(float(supply) - SUPPLY_VOLTAGE_V) > 1e-6):
        raise DataInvalid(
            f"supply_voltage_v 必须明确设为 {SUPPLY_VOLTAGE_V}；"
            "该值表示稳压电源实测值，不是电池标称电压"
        )
    limits = config.get("torque_limits")
    if not isinstance(limits, dict) or set(limits) != set(DOFS):
        raise DataInvalid("缺少三轴台架扭矩上限")
    invalid_fields: list[str] = []
    for dof in DOFS:
        item = limits[dof]
        for key in ("active", "hold"):
            value = item.get(key) if isinstance(item, dict) else None
            if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= 1000:
                invalid_fields.append(f"torque_limits.{dof}.{key}={value!r}")
    speed = config.get("speed_limit_counts_s")
    if isinstance(speed, bool) or not isinstance(speed, int) or not 1 <= speed <= 60:
        invalid_fields.append(f"speed_limit_counts_s={speed!r}")
    positions = config.get("decoupling_positions")
    if not isinstance(positions, dict) or set(positions) != set(DOFS):
        invalid_fields.append("decoupling_positions=缺少三轴配置")
    else:
        for dof in DOFS:
            item = positions[dof]
            direction = item.get("direction") if isinstance(item, dict) else None
            amplitude = item.get("target_amplitude_counts") if isinstance(item, dict) else None
            span = item.get("previous_rom_span_counts") if isinstance(item, dict) else None
            if (direction not in (-1, 1) or
                    isinstance(direction, bool) or
                    isinstance(amplitude, bool) or not isinstance(amplitude, int) or
                    isinstance(span, bool) or not isinstance(span, int) or
                    amplitude <= 0 or span <= amplitude or span >= 2048):
                invalid_fields.append(
                    f"decoupling_positions.{dof}="
                    f"{{direction:{direction!r},target_amplitude_counts:{amplitude!r},"
                    f"previous_rom_span_counts:{span!r}}}")
    if invalid_fields:
        raise DataInvalid(
            "以下台架实测参数未填写或超出允许范围：" + "，".join(invalid_fields) +
            "。扭矩值须为 1..1000 的整数，速度须为 1..60 counts/s；"
            "测试幅度须为正整数并小于既往 ROM 编码跨度；"
            "不得用未经无人佩戴台架验证的猜测值"
        )
