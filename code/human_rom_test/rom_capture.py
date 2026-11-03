#!/usr/bin/env python3
"""同步采集 Mglove 人体 ROM 的视觉角度与舵机编码器遥测。

程序只用于佩戴外骨骼的按自由度隔离（Worn-isolated）条件。整体数据流如下：

1. 打开 Mega 串口可能触发开发板复位，因此先启动后台读取线程，保留全部启动信息；
2. 等待固件启动后先发送 ``x``（全部断扭矩），确认舵机 ID 1--3 均能读取；
3. 发送 ``l <dof> <limit>``：MCP/PIP屈伸时释放ID 1/2、只保持侧摆ID 3；
   侧摆时释放ID 3、保持ID 1/2；
4. MCP/PIP 模式在摄像头主循环中计算角度，侧摆模式直接记录 AS5600；
5. 视频帧、串口遥测和人工按键事件都使用 ``time.monotonic_ns()`` 时间戳，
   之后由 rom_analyze.py 对齐并计算稳定端点和 ROM。

本文件不提供任意舵机运动或力反馈命令。采集期间后台发送看门狗心跳；正常退出、
异常退出或心跳超时都会要求固件关闭 ID 1--3 的扭矩。

建议按以下顺序阅读：

* ``TrialController``：理解 z/c/s/e/u/f 对实验状态的影响；
* ``SerialRecorder``：理解固件遥测、舵机隔离和安全心跳；
* ``JointMarkerTracker``：理解四个同色圆片如何保持 H/MCP/PIP/DIP 身份；
* ``camera_capture`` / ``side_console``：理解两种人机交互入口；
* ``main``：理解一次采集如何创建目录、启动设备并在退出时收尾。
"""

from __future__ import annotations

import argparse
import csv
import itertools
import json
import math
import re
import statistics
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any


# ---------------------------------------------------------------------------
# 实验协议、默认参数和硬件映射
# ---------------------------------------------------------------------------

# 当前研究方案只接受这五个匿名编号，避免把姓名写入实验文件。
PARTICIPANT_RE = re.compile(r"^P0[1-5]$")

# 固件有效遥测以 "R " 开头，其余 INFO/OK/启动乱码只写入原始日志。
TELEMETRY_HEAD = re.compile(r"^R\s+(.*)$")
KEY_VALUE = re.compile(r"([a-z_]+)=([^\s]+)")

# telemetry.csv 的固定列顺序；host_time_ns 由电脑接收时补上。
TELEMETRY_FIELDS = [
    "host_time_ns",
    "ms",
    "seq",
    "side_p",
    "mcp_p",
    "pip_p",
    "as_raw",
    "side_deg",
    "hold",
    "free_id",
    "hold_mask",
]

# 四个关节圆片使用同一种红色。OpenCV HSV色相范围为0..179，红色跨越
# 色相环的0点，因此同时使用低色相和高色相两个区间。
DEFAULT_HSV = {
    "marker": [
        [[0, 80, 60], [12, 255, 255]],
        [[170, 80, 60], [179, 255, 255]],
    ],
}

# 默认复用项目已有的 MediaPipe 模型，不复制模型文件。
DEFAULT_HAND_MODEL = (
    Path(__file__).resolve().parents[1]
    / "tests"
    / "finger_angle"
    / "Hand-Tracking-main"
    / "hand_landmarker.task"
)

DEFAULT_SERIAL_RESET_WAIT_S = 2.0
DEFAULT_SERIAL_READY_TIMEOUT_S = 10.0
DEFAULT_HOLD_TORQUE_LIMIT = 300
HOLD_KEEPALIVE_PERIOD_S = 0.5
DEFAULT_ENDPOINT_DELAY_S = 0.2
DEFAULT_ENDPOINT_WINDOW_S = 1.0
DEFAULT_ENDPOINT_MIN_VALID_PCT = 95.0
DEFAULT_VISUAL_ENDPOINT_MAX_SD_DEG = 2.0
DEFAULT_SIDE_ENDPOINT_MAX_SD_DEG = 0.5
DEFAULT_ENDPOINT_MAX_DRIFT_DEG_S = 1.0
DEFAULT_ENDPOINT_MAX_DROPOUT_PCT = 5.0
DEFAULT_MIN_MARKER_AREA = 30.0
DEFAULT_MAX_MARKER_AREA = 2000.0
# 圆片贴在弯曲手指和织物手套上时会因透视、褶皱呈椭圆或轻微缺口。
# 动态搜索框已经负责排除背景，因此这里允许较低圆度，但仍过滤明显细长的红色线段。
DEFAULT_MIN_MARKER_CIRCULARITY = 0.30
DEFAULT_MAX_MARKER_JUMP_PX = 80.0
MARKER_ASSIGNMENT_MARGIN_PX = 5.0
MARKER_NAMES = ("h", "mcp", "pip", "dip")
DEFAULT_ROI_PADDING_PX = 80
DEFAULT_ROI_HOLD_LOST_FRAMES = 5
DEFAULT_ROI_EXPAND_STEP_PX = 20
DEFAULT_ROI_EDGE_MARGIN_PX = 20
SKELETON_LINE_THICKNESS = 2

# 实物确认的唯一映射。遥测字段保持关节语义，不跟随ID顺序改变。
DOF_SERVO = {
    "pip": {"id": 1, "field": "pip_p"},
    "mcp": {"id": 2, "field": "mcp_p"},
    "side": {"id": 3, "field": "side_p"},
}

# 屈伸测试需要 MCP 与 PIP 相互配合，因此 ID 1/2 同时释放，仅锁定侧摆。
# 侧摆测试则维持原隔离方式：释放 ID 3，锁定两个屈伸电机。
DOF_ISOLATION_POLICY = {
    "pip": {"free_servo_ids": [1, 2], "held_servo_ids": [3]},
    "mcp": {"free_servo_ids": [1, 2], "held_servo_ids": [3]},
    "side": {"free_servo_ids": [3], "held_servo_ids": [1, 2]},
}


def servo_id_mask(servo_ids: list[int]) -> int:
    """把ID 1..3转换为固件hold_mask：bit0/1/2分别代表ID 1/2/3。"""
    mask = 0
    for servo_id in servo_ids:
        mask |= 1 << (int(servo_id) - 1)
    return mask


ENCODER_COUNTS_PER_REV = 4096
CALIBRATION_MIN_SPAN_DEG = {"mcp": 30.0, "pip": 30.0, "side": 10.0}
CAPTURE_SCHEMA_VERSION = 12

# MediaPipe 21点手部模型中，本实验计算食指两关节所需的四个点。
HAND_LANDMARK_IDS = {
    "wrist": 0,
    "mcp": 5,
    "pip": 6,
    "dip": 7,
}


# ---------------------------------------------------------------------------
# 可选依赖和串口文本解析
# ---------------------------------------------------------------------------

def require_capture_dependencies():
    """延迟导入摄像头依赖，使纯串口侧摆模式无需加载 OpenCV。"""
    try:
        import cv2  # type: ignore
        import numpy as np  # type: ignore
    except ImportError as exc:
        raise SystemExit(
            "摄像头模式需要 numpy 和 opencv-python。请运行: "
            "python -m pip install -r requirements.txt"
        ) from exc
    return cv2, np


def require_mediapipe():
    """只在无标记视觉模式下加载 MediaPipe Tasks API。"""
    try:
        import mediapipe as mp  # type: ignore
        from mediapipe.tasks import python as mp_python  # type: ignore
        from mediapipe.tasks.python import vision as mp_vision  # type: ignore
    except ImportError as exc:
        raise SystemExit(
            "无标记手部识别需要 mediapipe。请运行: "
            "python -m pip install -r requirements.txt"
        ) from exc
    return mp, mp_python, mp_vision


def require_serial():
    """只在真正开始采集时加载 pyserial。"""
    try:
        import serial  # type: ignore
    except ImportError as exc:
        raise SystemExit(
            "串口模式需要 pyserial。请运行: "
            "python -m pip install -r requirements.txt"
        ) from exc
    return serial


def parse_number(value: str) -> int | float | str:
    """把遥测文本尽量还原为数字；未知内容保留为字符串便于诊断。"""
    if value.lower() == "nan":
        return math.nan
    try:
        if any(ch in value for ch in ".eE"):
            return float(value)
        return int(value)
    except ValueError:
        return value


def parse_telemetry(line: str) -> dict[str, int | float | str] | None:
    """解析一条完整 ``R key=value`` 遥测；字段不全时返回 None。
    严格检查字段是为了防止固件版本不匹配时生成看似正常、实际缺列的数据。

    例如 ``R ms=20 seq=1 ...`` 会转成字典；``INFO``、``OK`` 和
    开发板启动文本会返回 None，但仍会保留在 serial_raw.log。
    """
    match = TELEMETRY_HEAD.match(line.strip())
    if not match:
        return None
    values = {key: parse_number(value) for key, value in KEY_VALUE.findall(match.group(1))}
    required = set(TELEMETRY_FIELDS) - {"host_time_ns"}
    return values if required.issubset(values) else None


# ---------------------------------------------------------------------------
# 离散操作事件与实验状态机
# ---------------------------------------------------------------------------

class EventLogger:
    """记录操作者按键事件，用时间戳把 trial/端点与连续数据对齐。"""

    def __init__(self, path: Path):
        self.path = path
        self.last_timestamp_ns = -1
        self.rows: list[dict[str, Any]] = []
        self.file = path.open("w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(
            self.file, fieldnames=["host_time_ns", "event", "trial", "detail"]
        )
        self.writer.writeheader()

    def write(
        self,
        event: str,
        trial: int | None,
        detail: str = "",
        host_time_ns: int | None = None,
    ) -> int:
        """立即写盘，意外中断时也尽量保留已经发生的事件。"""
        candidate_ns = time.monotonic_ns() if host_time_ns is None else host_time_ns
        # Windows单调时钟在极短间隔内可能返回相同值；事件时间戳同时作为撤销目标ID，
        # 因此强制每条事件至少递增1 ns，避免重测同编号端点时误删新窗口。
        timestamp_ns = max(candidate_ns, self.last_timestamp_ns + 1)
        self.last_timestamp_ns = timestamp_ns
        row = {
            "host_time_ns": timestamp_ns,
            "event": event,
            "trial": "" if trial is None else trial,
            "detail": detail,
        }
        self.rows.append(row)
        self.writer.writerow(row)
        self.file.flush()
        return timestamp_ns

    def delete_endpoint(self, request: "EndpointRequest") -> None:
        """从events.csv彻底删除一次e请求及其结果，不保留撤销事件。"""
        request_event = (
            "calibration_endpoint"
            if request.phase == "calibration"
            else "endpoint"
        )
        result_event = (
            "calibration_endpoint_result"
            if request.phase == "calibration"
            else "endpoint_result"
        )

        def to_int(value: Any) -> int | None:
            try:
                return int(value)
            except (TypeError, ValueError):
                return None

        def should_delete(row: dict[str, Any]) -> bool:
            event = str(row.get("event", ""))
            timestamp = to_int(row.get("host_time_ns"))
            if event == request_event and timestamp == request.requested_ns:
                return True
            if event == result_event:
                try:
                    detail = json.loads(str(row.get("detail", "")))
                except (TypeError, json.JSONDecodeError):
                    return False
                return to_int(detail.get("request_time_ns")) == request.requested_ns
            if (
                request.phase == "calibration"
                and event == "calibration_finish"
                and timestamp is not None
                and timestamp > request.requested_ns
            ):
                return True
            return False

        self.rows = [row for row in self.rows if not should_delete(row)]
        self.file.seek(0)
        self.file.truncate()
        self.writer.writeheader()
        self.writer.writerows(self.rows)
        self.file.flush()

    def close(self) -> None:
        self.file.close()


class TrialController:
    """管理归零以及 ``s/e/u/f`` 五循环状态。

    Trial 1的两个有效极限端点自动作为电机两点标定，Trial 2--5用于
    独立误差验证。所有循环都保留为ROM重复测量，不再需要单独按 ``c``。
    """

    def __init__(
        self, events: EventLogger, target_cycles: int,
        calibration_required: bool = False,
        dof: str = "mcp",
    ):
        self.events = events
        self.target_cycles = target_cycles
        self.active_trial: int | None = None
        self.completed = 0
        self.endpoint_count = 0
        self.valid_endpoint_values: list[float] = []
        self.valid_endpoint_requests: list[EndpointRequest] = []
        self.calibration_required = calibration_required
        self.zero_ready = False
        self.calibration_completed = not calibration_required
        self.dof = dof

    def can_zero(self) -> bool:
        return self.active_trial is None and self.completed == 0

    def mark_zero(self, source: str, motor_raw: int | None = None) -> str:
        """记录参考角和电机读数采用同一基准时刻。"""
        if not self.can_zero():
            return "归零被拒绝：循环已经开始，请重新启动本次采集"
        self.zero_ready = True
        detail = {"source": source, "motor_raw": motor_raw}
        self.events.write("zero", None, json.dumps(detail, separators=(",", ":")))
        return "参考角度和电机基准已归零"

    def start(self) -> str:
        if not self.zero_ready:
            return "请先在基准姿势按 z 归零"
        if self.active_trial is not None:
            return f"trial {self.active_trial} 已经开始"
        if self.completed >= self.target_cycles:
            return "计划循环已全部完成"
        self.active_trial = self.completed + 1
        self.endpoint_count = 0
        self.valid_endpoint_values = []
        self.valid_endpoint_requests = []
        self.events.write("trial_start", self.active_trial)
        if self.calibration_required and self.active_trial == 1:
            self.events.write(
                "calibration_start",
                1,
                json.dumps(
                    {"method": "trial1_two_endpoint_linear", "source_trial": 1},
                    separators=(",", ":"),
                ),
            )
            return "开始 trial 1（该循环的两个极限端点将自动用于电机标定）"
        return f"开始 trial {self.active_trial}"

    def endpoint(self) -> tuple[str, "EndpointRequest | None"]:
        """把一次 e 键转成带唯一时间戳的采样请求。

        此处只记录“何时按了 e”，真正的角度样本由视频主循环
        或串口历史缓冲区在稍后收集。
        """
        if self.active_trial is None:
            return "当前没有正在记录的trial", None
        self.endpoint_count += 1
        requested_ns = self.events.write(
            "endpoint", self.active_trial, f"endpoint_{self.endpoint_count}"
        )
        request = EndpointRequest(
            trial=self.active_trial,
            number=self.endpoint_count,
            requested_ns=requested_ns,
        )
        return f"trial {self.active_trial} 触发端点 {self.endpoint_count}", request

    def endpoint_result(self, request: "EndpointRequest", result: dict[str, Any]) -> str:
        """保存一次端点窗口质量结果，并更新当前trial的实时ROM。"""
        detail = {
            "endpoint": request.number,
            "request_time_ns": request.requested_ns,
            **result,
        }
        self.events.write(
            "endpoint_result",
            request.trial,
            json.dumps(detail, ensure_ascii=False, separators=(",", ":")),
        )
        if result["quality_ok"] == 1:
            self.valid_endpoint_values.append(float(result["angle_deg"]))
            self.valid_endpoint_requests.append(request)
            q_min = min(self.valid_endpoint_values)
            q_max = max(self.valid_endpoint_values)
            return (
                f"端点 {request.number} 有效: {result['angle_deg']:.2f}° "
                f"(SD={result['sd_deg']:.2f}°, drift={result['drift_deg_s']:.2f}°/s); "
                f"当前ROM={q_max - q_min:.2f}°"
            )
        return (
            f"端点 {request.number} 无效: {result['quality_reason']}；"
            "请保持稳定后重新按 e"
        )

    def cancel_pending_endpoint(self, request: "EndpointRequest") -> str:
        """取消尚未完成的e采样窗，并直接删除对应事件记录。"""
        self.events.delete_endpoint(request)
        if request.number == self.endpoint_count:
            self.endpoint_count -= 1
        return f"已取消 trial {request.trial} 端点 {request.number} 的采样；稳定后重新按 e"

    def undo(self) -> str:
        """撤销当前阶段最近一个有效端点；已按f结束的trial不跨界回退。"""
        if self.active_trial is not None:
            if not self.valid_endpoint_requests:
                return f"trial {self.active_trial} 还没有可撤销的有效端点"
            request = self.valid_endpoint_requests.pop()
            angle = self.valid_endpoint_values.pop()
            self.events.delete_endpoint(request)
            if request.number == self.endpoint_count:
                self.endpoint_count -= 1
            return (
                f"已撤销 trial {self.active_trial} 端点 {request.number} "
                f"({angle:.2f}°)；请重新到达端点并按 e"
            )

        if self.completed > 0:
            return "上一trial已经按 f 结束，不能撤销其中端点；请在按 f 前使用 u"
        return "当前没有可撤销的端点"

    def finish(self) -> str:
        if self.active_trial is None:
            return "当前没有正在记录的 trial"
        if len(self.valid_endpoint_values) < 2:
            return (
                f"trial {self.active_trial} 只有 {len(self.valid_endpoint_values)} 个有效端点；"
                "至少需要2个，请继续采样"
            )
        trial = self.active_trial
        q_min = min(self.valid_endpoint_values)
        q_max = max(self.valid_endpoint_values)
        rom = q_max - q_min
        if self.calibration_required and trial == 1:
            required_span = CALIBRATION_MIN_SPAN_DEG[self.dof]
            if rom < required_span:
                return (
                    f"trial 1端点跨度{rom:.2f}°小于标定所需{required_span:g}°；"
                    "请撤销并重新测量较小的端点，或继续采样更远端点"
                )
        self.events.write(
            "trial_finish",
            trial,
            json.dumps(
                {"q_min_deg": q_min, "q_max_deg": q_max, "rom_deg": rom},
                separators=(",", ":"),
            ),
        )
        if self.calibration_required and trial == 1:
            self.calibration_completed = True
            self.events.write(
                "calibration_finish",
                1,
                json.dumps(
                    {
                        "method": "trial1_two_endpoint_linear",
                        "source_trial": 1,
                        "reference_angles_deg": [q_min, q_max],
                    },
                    separators=(",", ":"),
                ),
            )
        self.completed += 1
        self.active_trial = None
        if self.calibration_required and trial == 1:
            return (
                f"完成 trial 1 ({self.completed}/{self.target_cycles})；"
                "两端点电机标定已建立，Trial 2开始进入独立误差验证"
            )
        return f"完成 trial {trial} ({self.completed}/{self.target_cycles})"

    def current_range(self) -> tuple[float, float, float] | None:
        if not self.valid_endpoint_values:
            return None
        q_min = min(self.valid_endpoint_values)
        q_max = max(self.valid_endpoint_values)
        return q_min, q_max, q_max - q_min


@dataclass(frozen=True)
class EndpointRequest:
    """一次 e 键触发事件；正式采样窗从 requested_ns + delay 开始。"""

    trial: int | None
    number: int
    requested_ns: int
    phase: str = "trial"


@dataclass
class EndpointSampler:
    """非阻塞收集 e 键之后的端点角度窗口。

    时间线为 ``按e -- delay_s稳定等待 -- window_s正式采样``。
    ``samples`` 只收有效角度，``total_samples`` 包含窗口内的无效帧，
    两者的比值用来计算视觉有效率。
    """

    request: EndpointRequest
    delay_s: float
    window_s: float
    samples: list[tuple[int, float]]
    total_samples: int = 0
    dropout_pct: float = 0.0

    @property
    def start_ns(self) -> int:
        return self.request.requested_ns + int(self.delay_s * 1e9)

    @property
    def end_ns(self) -> int:
        return self.start_ns + int(self.window_s * 1e9)

    def observe(self, host_time_ns: int, value: float | None) -> None:
        if not self.start_ns <= host_time_ns <= self.end_ns:
            return
        self.total_samples += 1
        if value is not None and math.isfinite(value):
            self.samples.append((host_time_ns, value))

    def finished(self, host_time_ns: int) -> bool:
        return host_time_ns > self.end_ns


def endpoint_drift_deg_s(samples: list[tuple[int, float]]) -> float:
    """用最小二乘直线斜率估计1秒窗口中的整体角度漂移。"""
    if len(samples) < 2:
        return math.inf
    origin = samples[0][0]
    times = [(timestamp - origin) / 1e9 for timestamp, _ in samples]
    values = [value for _, value in samples]
    mean_time = statistics.mean(times)
    mean_value = statistics.mean(values)
    denominator = sum((value - mean_time) ** 2 for value in times)
    if denominator <= 0.0:
        return math.inf
    return sum(
        (sample_time - mean_time) * (value - mean_value)
        for sample_time, value in zip(times, values)
    ) / denominator


def summarize_endpoint(
    sampler: EndpointSampler,
    min_valid_pct: float,
    max_sd_deg: float,
    max_drift_deg_s: float,
    max_dropout_pct: float,
) -> dict[str, Any]:
    """计算端点中位数和质量指标；结果也会写入 endpoint_result 事件。"""
    valid_pct = (
        0.0
        if sampler.total_samples == 0
        else 100.0 * len(sampler.samples) / sampler.total_samples
    )
    values = [value for _, value in sampler.samples]
    angle = statistics.median(values) if values else math.nan
    sd = statistics.stdev(values) if len(values) >= 2 else math.inf
    drift = endpoint_drift_deg_s(sampler.samples)
    reasons: list[str] = []
    if len(values) < 2:
        reasons.append("有效样本不足")
    if valid_pct < min_valid_pct:
        reasons.append(f"有效率{valid_pct:.1f}%<{min_valid_pct:g}%")
    if sampler.dropout_pct > max_dropout_pct:
        reasons.append(f"丢帧率{sampler.dropout_pct:.1f}%>{max_dropout_pct:g}%")
    if sd > max_sd_deg:
        reasons.append(f"SD {sd:.2f}°>{max_sd_deg:g}°")
    if abs(drift) > max_drift_deg_s:
        reasons.append(f"漂移 {drift:.2f}°/s>{max_drift_deg_s:g}°/s")
    return {
        "window_start_ns": sampler.start_ns,
        "window_end_ns": sampler.end_ns,
        "angle_deg": round(angle, 4) if math.isfinite(angle) else None,
        "sd_deg": round(sd, 4) if math.isfinite(sd) else None,
        "drift_deg_s": round(drift, 4) if math.isfinite(drift) else None,
        "samples": len(values),
        "total_samples": sampler.total_samples,
        "valid_pct": round(valid_pct, 2),
        "dropout_pct": round(sampler.dropout_pct, 2),
        "quality_ok": int(not reasons),
        "quality_reason": ";".join(reasons),
    }


class CaptureSetupError(RuntimeError):
    """采集设备无法按预期初始化。"""


# ---------------------------------------------------------------------------
# 固件串口记录和按自由度隔离安全
# ---------------------------------------------------------------------------

class SerialRecorder:
    """后台读取 Mega，把有效遥测和全部原始串口文本分别保存。

    ``telemetry.csv`` 供分析使用；``serial_raw.log`` 保留启动横幅、状态与乱码，
    用于排查固件、波特率或接线问题。后台线程避免摄像头推理阻塞串口接收。
    """

    def __init__(
        self, port: str, baud: int, output_dir: Path,
        reset_wait_s: float = DEFAULT_SERIAL_RESET_WAIT_S,
    ):
        serial = require_serial()
        try:
            self.ser = serial.Serial(port, baud, timeout=0.1)
        except serial.SerialException as exc:
            raise CaptureSetupError(
                f"无法打开串口 {port}。如果看到“拒绝访问”，请关闭 Arduino 串口监视器/"
                "串口绘图器以及其他正在使用该端口的程序，然后重新插拔 Mega 并重试。"
            ) from exc
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.telemetry_path = output_dir / "telemetry.csv"
        self.raw_path = output_dir / "serial_raw.log"
        self.reset_wait_s = reset_wait_s
        self.rows = 0
        self.raw_lines = 0
        self.last_raw_line = ""
        self.last_sequence: int | None = None
        self.sequence_gaps = 0
        self.last_record: dict[str, int | float | str] | None = None
        # history 是最近遥测的内存环形缓冲，主要供侧摆 e 键回看
        # “按键后0.2--1.2秒”窗口。telemetry.csv 仍保存全部长期数据。
        self.history: deque[tuple[int, dict[str, int | float | str]]] = deque(
            maxlen=10000
        )
        # 串口线程和主线程会同时读取 history，因此需要互斥锁；
        # send 也可能被心跳和按键同时调用，write_lock 防止两条命令粘在一起。
        self.history_lock = threading.Lock()
        self.write_lock = threading.Lock()
        self.isolation_enabled = False
        self.isolation_confirmed = False
        self.expected_free_id: int | None = None
        self.expected_hold_mask: int | None = None
        self.isolation_fault = threading.Event()
        self.last_keepalive_sent = 0.0

    def start(self) -> None:
        # 打开 COM 口可能复位 Mega；立即记录启动输出，不能 reset_input_buffer()，
        # 否则较慢开发板刚发出的首批有效遥测可能被误删。
        self.thread.start()
        time.sleep(self.reset_wait_s)
        # 等 bootloader 和 setup 完成后先明确释放全部舵机；按自由度保持要等
        # assert_ready 确认三个位置都有效后才会启用保持策略。
        self.send("x")
        self.send("T 20")
        self.send("?")

    def assert_ready(
        self, require_side_angle: bool, timeout_s: float = DEFAULT_SERIAL_READY_TIMEOUT_S
    ) -> None:
        """确认三舵机均可读；侧摆模式还要求 AS5600 输出有效角度。

        舵机位置为负数表示对应 ID 没有回复。侧摆预检只检查 ``side_deg`` 是否
        为有限数值，不再根据 AS5600 磁铁状态位拒绝采集。
        """
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            record = self.last_record
            if record is not None:
                positions = [record.get(key) for key in ("side_p", "mcp_p", "pip_p")]
                servos_ok = all(isinstance(value, int) and value >= 0 for value in positions)
                side_angle = record.get("side_deg")
                side_angle_ok = (
                    isinstance(side_angle, (int, float)) and math.isfinite(side_angle)
                )
                if servos_ok and (side_angle_ok or not require_side_angle):
                    return
            time.sleep(0.05)
        if self.last_record is None:
            if self.raw_lines:
                raise SystemExit(
                    f"收到{self.raw_lines}行串口文本，但没有符合R遥测格式的数据；"
                    f"最后一行={self.last_raw_line!r}。确认固件为human_rom_test v3。"
                )
            raise SystemExit(
                f"{timeout_s:g}秒内COM口没有收到任何ROM输出；"
                "确认已关闭串口监视器、Mega会在Reset后持续输出R行，并检查USB线/COM口"
            )
        positions = [self.last_record.get(key) for key in ("side_p", "mcp_p", "pip_p")]
        if not all(isinstance(value, int) and value >= 0 for value in positions):
            raise SystemExit(f"三个舵机未全部在线，拒绝开始人体测试: positions={positions}")
        raise SystemExit("AS5600 未输出有效 side_deg，拒绝开始侧摆人体测试")

    def enable_isolation(
        self, dof: str, torque_limit: int,
        timeout_s: float = DEFAULT_SERIAL_READY_TIMEOUT_S,
    ) -> None:
        """按自由度策略释放/保持电机，并确认固件报告的保持掩码。"""
        expected_free_id = int(DOF_SERVO[dof]["id"])
        expected_hold_mask = servo_id_mask(
            DOF_ISOLATION_POLICY[dof]["held_servo_ids"]
        )
        self.expected_free_id = expected_free_id
        self.expected_hold_mask = expected_hold_mask
        self.isolation_confirmed = False
        self.isolation_fault.clear()
        self.isolation_enabled = True
        self.last_keepalive_sent = 0.0
        self.send(f"l {dof} {torque_limit}")
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            record = self.last_record
            if record is not None:
                if (
                    record.get("hold") == 1
                    and record.get("free_id") == expected_free_id
                    and record.get("hold_mask") == expected_hold_mask
                ):
                    self.isolation_confirmed = True
                    return
            time.sleep(0.05)
        self.isolation_enabled = False
        self.send("x")
        raise CaptureSetupError(
            "固件未确认当前自由度的释放/保持策略；已要求三个舵机全部断扭矩。"
            "确认已上传human_rom_test v3且保持电机没有通信错误。"
        )

    def assert_isolation_healthy(self) -> None:
        if self.isolation_fault.is_set():
            raise CaptureSetupError(
                "采集中隔离保持状态丢失；固件已释放三个舵机，本次数据无效。"
            )

    def send(self, command: str) -> None:
        """向人体 ROM 固件发送一条 ASCII 命令，并避免心跳与主线程写入交叉。"""
        with self.write_lock:
            self.ser.write((command.strip() + "\n").encode("ascii"))
            self.ser.flush()

    def _run(self) -> None:
        """串口线程主体：原始行全部留档，完整 R 行另存为结构化 CSV。"""
        with self.telemetry_path.open("w", newline="", encoding="utf-8") as csv_file, \
                self.raw_path.open("w", encoding="utf-8") as raw_file:
            writer = csv.DictWriter(csv_file, fieldnames=TELEMETRY_FIELDS)
            writer.writeheader()
            while not self.stop_event.is_set():
                now = time.monotonic()
                # 保持模式只在持续收到 k 时有效。若电脑死机或程序卡住，
                # 固件看门狗会在1.5秒后断扭矩，不会无限期锁住保持电机。
                if (
                    self.isolation_enabled
                    and now - self.last_keepalive_sent >= HOLD_KEEPALIVE_PERIOD_S
                ):
                    self.send("k")
                    self.last_keepalive_sent = now
                raw = self.ser.readline()
                if not raw:
                    continue
                host_time_ns = time.monotonic_ns()
                line = raw.decode("utf-8", errors="replace").strip()
                raw_file.write(f"{host_time_ns}\t{line}\n")
                raw_file.flush()
                self.raw_lines += 1
                self.last_raw_line = line
                record = parse_telemetry(line)
                if record is None:
                    # INFO/OK/固件帮助仍打印到终端并留在 serial_raw.log，但不进入分析。
                    if line:
                        print(f"< {line}")
                    continue
                row = {field: record.get(field, "") for field in TELEMETRY_FIELDS}
                row["host_time_ns"] = host_time_ns
                writer.writerow(row)
                csv_file.flush()
                self.rows += 1
                self.last_record = record
                if (
                    self.isolation_enabled
                    and self.isolation_confirmed
                    and (
                        record.get("hold") != 1
                        or record.get("free_id") != self.expected_free_id
                        or record.get("hold_mask") != self.expected_hold_mask
                    )
                ):
                    self.isolation_fault.set()
                    self.isolation_enabled = False
                    print("< ERR isolation state lost; firmware released all torque")
                with self.history_lock:
                    self.history.append((host_time_ns, record.copy()))
                seq = record.get("seq")
                if isinstance(seq, int):
                    # 序号跳变用于估算串口丢帧；固件复位导致序号倒退不计为丢帧。
                    if self.last_sequence is not None and seq > self.last_sequence + 1:
                        self.sequence_gaps += seq - self.last_sequence - 1
                    self.last_sequence = seq

    def side_endpoint_sampler(self, request: EndpointRequest, args) -> EndpointSampler:
        """等待侧摆端点窗口结束，再从后台串口历史中提取有效AS5600角度。"""
        sampler = EndpointSampler(
            request=request,
            delay_s=args.endpoint_delay,
            window_s=args.endpoint_window,
            samples=[],
        )
        remaining_s = max(0.0, (sampler.end_ns - time.monotonic_ns()) / 1e9)
        if remaining_s:
            time.sleep(remaining_s)
        # 给后台读取线程一个串口周期的余量，把窗口末尾已到达的数据放入history。
        time.sleep(0.05)
        with self.history_lock:
            selected = [
                (timestamp, record)
                for timestamp, record in self.history
                if sampler.start_ns <= timestamp <= sampler.end_ns
            ]
        sampler.total_samples = len(selected)
        sequences = [
            int(record["seq"])
            for _, record in selected
            if isinstance(record.get("seq"), int)
        ]
        missing = 0
        if len(sequences) >= 2:
            missing = max(0, sequences[-1] - sequences[0] + 1 - len(sequences))
        denominator = len(selected) + missing
        sampler.dropout_pct = (
            0.0 if denominator == 0 else 100.0 * missing / denominator
        )
        for timestamp, record in selected:
            angle = record.get("side_deg")
            if isinstance(angle, (int, float)) and math.isfinite(angle):
                sampler.samples.append((timestamp, float(angle)))
        return sampler

    def close(self) -> None:
        """停止记录并在关闭端口前再次要求固件断开三个舵机扭矩。"""
        self.isolation_enabled = False
        self.isolation_confirmed = False
        if self.ser.is_open:
            try:
                self.send("x")
            except Exception:
                # 串口已经失效时由固件1.5秒看门狗释放保持电机。
                pass
        self.stop_event.set()
        self.thread.join(timeout=2.0)
        if self.ser.is_open:
            self.ser.close()


def wrap_signed(angle_deg: float) -> float:
    """把有方向角归一化到 [-180, 180)，避免跨越 0/360 度时突跳。"""
    return (angle_deg + 180.0) % 360.0 - 180.0


def target_motor_raw(
    serial_recorder: SerialRecorder | None, dof: str
) -> int | None:
    """返回当前自由度对应舵机的最新只读位置。"""
    if serial_recorder is None or serial_recorder.last_record is None:
        return None
    value = serial_recorder.last_record.get(str(DOF_SERVO[dof]["field"]))
    return value if isinstance(value, int) and 0 <= value < ENCODER_COUNTS_PER_REV else None


def relative_encoder_deg(current_raw: int | None, zero_raw: int | None) -> float | None:
    """生成实时显示用的最短路径相对轴角；正式分析使用完整连续展开。"""
    if current_raw is None or zero_raw is None:
        return None
    delta = (
        (current_raw - zero_raw + ENCODER_COUNTS_PER_REV // 2)
        % ENCODER_COUNTS_PER_REV
        - ENCODER_COUNTS_PER_REV // 2
    )
    return delta * 360.0 / ENCODER_COUNTS_PER_REV


def load_hsv_config(path: Path | None) -> dict[str, Any]:
    """读取红色圆片 HSV 阈值；未指定文件时使用文件顶部的默认值。"""
    if path is None:
        return DEFAULT_HSV
    data = json.loads(path.read_text(encoding="utf-8"))
    if "marker" not in data or not data["marker"]:
        raise SystemExit("HSV 配置缺少 marker")
    return data


# ---------------------------------------------------------------------------
# 单色圆片检测、身份追踪和二维关节角
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class MarkerCandidate:
    """一个通过面积和圆度筛选的红色圆片候选。"""

    center: tuple[float, float]
    area: float
    circularity: float


def detect_marker_candidates(
    frame,
    ranges,
    min_area: float,
    max_area: float,
    min_circularity: float,
    cv2,
    np,
    roi: tuple[int, int, int, int] | None = None,
):
    """返回全部合格红色圆片候选和调试掩膜。

    开运算去除小噪点，闭运算填补色块空洞；面积上、下限排除碎屑和大片
    红色物体，圆度过滤细长电线等非圆形区域。
    """
    frame_height, frame_width = frame.shape[:2]
    if roi is None:
        roi_x, roi_y, roi_width, roi_height = 0, 0, frame_width, frame_height
    else:
        roi_x, roi_y, roi_width, roi_height = clamp_roi(
            roi, frame_width, frame_height
        )
    cropped = frame[
        roi_y:roi_y + roi_height,
        roi_x:roi_x + roi_width,
    ]
    hsv = cv2.cvtColor(cropped, cv2.COLOR_BGR2HSV)
    cropped_mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lower, upper in ranges:
        cropped_mask |= cv2.inRange(
            hsv, np.array(lower, dtype=np.uint8), np.array(upper, dtype=np.uint8)
        )
    kernel = np.ones((3, 3), dtype=np.uint8)
    cropped_mask = cv2.morphologyEx(cropped_mask, cv2.MORPH_OPEN, kernel)
    cropped_mask = cv2.morphologyEx(cropped_mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(
        cropped_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )
    candidates: list[MarkerCandidate] = []
    for contour in contours:
        area = float(cv2.contourArea(contour))
        if not min_area <= area <= max_area:
            continue
        perimeter = float(cv2.arcLength(contour, True))
        if perimeter <= 0.0:
            continue
        circularity = 4.0 * math.pi * area / (perimeter * perimeter)
        if circularity < min_circularity:
            continue
        moments = cv2.moments(contour)
        if moments["m00"] == 0:
            continue
        center = (
            float(moments["m10"] / moments["m00"] + roi_x),
            float(moments["m01"] / moments["m00"] + roi_y),
        )
        candidates.append(MarkerCandidate(center, area, circularity))
    candidates.sort(key=lambda item: item.area, reverse=True)
    mask = np.zeros((frame_height, frame_width), dtype=np.uint8)
    mask[
        roi_y:roi_y + roi_height,
        roi_x:roi_x + roi_width,
    ] = cropped_mask
    return candidates, mask


def point_distance(
    first: tuple[float, float], second: tuple[float, float]
) -> float:
    """计算两个像素坐标之间的欧氏距离。"""
    return math.hypot(first[0] - second[0], first[1] - second[1])


def clamp_roi(
    roi: tuple[int, int, int, int], frame_width: int, frame_height: int
) -> tuple[int, int, int, int]:
    """把 ``x,y,width,height`` ROI限制在完整画面内。"""
    x, y, width, height = (int(round(value)) for value in roi)
    x = min(max(0, x), max(0, frame_width - 1))
    y = min(max(0, y), max(0, frame_height - 1))
    right = min(frame_width, max(x + 1, x + width))
    bottom = min(frame_height, max(y + 1, y + height))
    return x, y, right - x, bottom - y


def padded_points_roi(
    points: dict[str, tuple[float, float]],
    padding_px: int,
    outer_roi: tuple[int, int, int, int],
) -> tuple[int, int, int, int]:
    """以四点外接框加余量生成动态ROI，并限制在手动固定大框内。"""
    outer_x, outer_y, outer_width, outer_height = outer_roi
    outer_right = outer_x + outer_width
    outer_bottom = outer_y + outer_height
    left = max(outer_x, int(math.floor(min(p[0] for p in points.values()))) - padding_px)
    top = max(outer_y, int(math.floor(min(p[1] for p in points.values()))) - padding_px)
    right = min(outer_right, int(math.ceil(max(p[0] for p in points.values()))) + padding_px)
    bottom = min(outer_bottom, int(math.ceil(max(p[1] for p in points.values()))) + padding_px)
    return left, top, max(1, right - left), max(1, bottom - top)


def expand_roi_toward_outer(
    roi: tuple[int, int, int, int],
    outer_roi: tuple[int, int, int, int],
    step_px: int,
) -> tuple[int, int, int, int]:
    """追踪丢失时把动态框逐帧扩展，最大不超过固定大框。"""
    x, y, width, height = roi
    outer_x, outer_y, outer_width, outer_height = outer_roi
    right = x + width
    bottom = y + height
    outer_right = outer_x + outer_width
    outer_bottom = outer_y + outer_height
    new_left = max(outer_x, x - step_px)
    new_top = max(outer_y, y - step_px)
    new_right = min(outer_right, right + step_px)
    new_bottom = min(outer_bottom, bottom + step_px)
    return new_left, new_top, new_right - new_left, new_bottom - new_top


def roi_edge_clearance(
    points: dict[str, tuple[float, float]],
    roi: tuple[int, int, int, int],
) -> float:
    """返回全部点中心到外层搜索边界最近边缘的像素距离。"""
    x, y, width, height = roi
    right = x + width
    bottom = y + height
    return min(
        min(
            point[0] - x,
            right - point[0],
            point[1] - y,
            bottom - point[1],
        )
        for point in points.values()
    )


@dataclass
class MarkerROIController:
    """管理完整画面边界和跟随圆片的动态搜索框。"""

    padding_px: int = DEFAULT_ROI_PADDING_PX
    hold_lost_frames: int = DEFAULT_ROI_HOLD_LOST_FRAMES
    expand_step_px: int = DEFAULT_ROI_EXPAND_STEP_PX
    edge_margin_px: int = DEFAULT_ROI_EDGE_MARGIN_PX
    fixed_roi: tuple[int, int, int, int] | None = None
    dynamic_roi: tuple[int, int, int, int] | None = None
    loss_frames: int = 0
    state: str = "select_required"

    @property
    def ready(self) -> bool:
        return self.fixed_roi is not None

    @property
    def search_roi(self) -> tuple[int, int, int, int] | None:
        return self.dynamic_roi if self.dynamic_roi is not None else self.fixed_roi

    def select(
        self,
        roi: tuple[int, int, int, int],
        frame_width: int,
        frame_height: int,
    ) -> tuple[int, int, int, int]:
        self.fixed_roi = clamp_roi(roi, frame_width, frame_height)
        self.dynamic_roi = self.fixed_roi
        self.loss_frames = 0
        self.state = "fixed_waiting_init"
        return self.fixed_roi

    def use_full_frame(
        self, frame_width: int, frame_height: int
    ) -> tuple[int, int, int, int]:
        """自动把完整画面设为外层边界，无需操作者框选。"""
        full_frame = self.select(
            (0, 0, frame_width, frame_height), frame_width, frame_height
        )
        self.state = "full_frame_waiting_init"
        return full_frame

    def tracking_success(
        self, points: dict[str, tuple[float, float]]
    ) -> tuple[int, int, int, int]:
        if self.fixed_roi is None:
            raise RuntimeError("必须先设置外层搜索边界")
        self.dynamic_roi = padded_points_roi(
            points, self.padding_px, self.fixed_roi
        )
        self.loss_frames = 0
        self.state = (
            "dynamic_tracking"
            if roi_edge_clearance(points, self.fixed_roi) >= self.edge_margin_px
            else "dynamic_tracking_edge_warning"
        )
        return self.dynamic_roi

    def tracking_failure(self) -> tuple[int, int, int, int] | None:
        if self.fixed_roi is None:
            return None
        self.loss_frames += 1
        if self.dynamic_roi is None:
            self.dynamic_roi = self.fixed_roi
        if self.loss_frames <= self.hold_lost_frames:
            self.state = "dynamic_hold"
            return self.dynamic_roi
        self.dynamic_roi = expand_roi_toward_outer(
            self.dynamic_roi, self.fixed_roi, self.expand_step_px
        )
        self.state = (
            "fixed_reacquire"
            if self.dynamic_roi == self.fixed_roi
            else "dynamic_expanding"
        )
        return self.dynamic_roi

    def reset_to_fixed(self) -> None:
        self.dynamic_roi = self.fixed_roi
        self.loss_frames = 0
        self.state = "fixed_waiting_init" if self.fixed_roi else "select_required"


@dataclass
class JointMarkerTracker:
    """初始化并持续保持 H/MCP/PIP/DIP 四个同色圆片的身份。"""

    order: str = "left-to-right"
    max_jump_px: float = DEFAULT_MAX_MARKER_JUMP_PX
    points: dict[str, tuple[float, float]] | None = None
    state: str = "uninitialized"

    @property
    def initialized(self) -> bool:
        return self.points is not None

    def reset(self) -> None:
        """清除旧身份，要求操作者重新按i初始化。"""
        self.points = None
        self.state = "uninitialized"

    def initialize(self, candidates: list[MarkerCandidate]) -> tuple[bool, str]:
        """在接近伸展位按图像横坐标为四点分配固定语义。"""
        if len(candidates) != len(MARKER_NAMES):
            self.state = f"init_requires_4_found_{len(candidates)}"
            return False, f"初始化失败：需要恰好4个红色圆片，当前识别到{len(candidates)}个"
        reverse = self.order == "right-to-left"
        ordered = sorted(
            (candidate.center for candidate in candidates),
            key=lambda point: (point[0], point[1]),
            reverse=reverse,
        )
        self.points = dict(zip(MARKER_NAMES, ordered))
        self.state = "tracking"
        return True, "圆片身份已初始化：H、MCP、PIP、DIP"

    def update(
        self, candidates: list[MarkerCandidate]
    ) -> dict[str, tuple[float, float]] | None:
        """按最小总位移匹配当前帧；异常帧不改变上一组可靠位置。"""
        if self.points is None:
            self.state = "uninitialized"
            return None
        if len(candidates) < len(MARKER_NAMES):
            self.state = f"invalid_count_{len(candidates)}"
            return None

        previous = [self.points[name] for name in MARKER_NAMES]
        assignments: list[
            tuple[float, float, tuple[MarkerCandidate, ...]]
        ] = []
        # 四个圆片同色，单帧不知道谁是谁。枚举4!=24种对应关系，
        # 选择相对上一帧总位移最小的一种，所以屈曲后 x 坐标交叉也不会重排身份。
        for permutation in itertools.permutations(candidates, len(MARKER_NAMES)):
            distances = [
                point_distance(old, candidate.center)
                for old, candidate in zip(previous, permutation)
            ]
            assignments.append((sum(distances), max(distances), permutation))
        assignments.sort(key=lambda item: item[0])
        best_cost, largest_jump, best = assignments[0]
        second_cost = assignments[1][0]
        # “最佳”和“次佳”差得太小时说明身份不唯一；宁可将该帧
        # 标为无效，也不用错误结果污染下一帧的追踪起点。
        if largest_jump > self.max_jump_px:
            self.state = "jump_too_large"
            return None
        if second_cost - best_cost < MARKER_ASSIGNMENT_MARGIN_PX:
            self.state = "ambiguous_assignment"
            return None

        self.points = {
            name: candidate.center for name, candidate in zip(MARKER_NAMES, best)
        }
        extra_count = len(candidates) - len(MARKER_NAMES)
        self.state = (
            "tracking"
            if extra_count == 0
            else f"tracking_ignored_{extra_count}_extra"
        )
        return dict(self.points)


def points_angle(points: list[tuple[float, float]]) -> float:
    """计算两点连线相对图像 x 轴的角度（图像 y 轴向下）。"""
    (x1, y1), (x2, y2) = points
    return math.degrees(math.atan2(y2 - y1, x2 - x1))


def landmark_flexion_angles(
    points: dict[str, tuple[float, float]]
) -> dict[str, float]:
    """由侧视手部关键点计算三段方向和 MCP/PIP 有符号方向差。

    base       = wrist -> MCP，作为掌骨参考方向
    proximal   = MCP -> PIP，作为食指近节方向
    middle     = PIP -> DIP，作为食指中节方向
    MCP屈伸角  = proximal - base
    PIP屈伸角  = middle - proximal

    这是侧视图的二维投影角，因此正式实验必须固定相机并尽量避免手掌绕视轴旋转。
    """
    base = points_angle([points["wrist"], points["mcp"]])
    proximal = points_angle([points["mcp"], points["pip"]])
    middle = points_angle([points["pip"], points["dip"]])
    return {
        "base_deg": base,
        "proximal_deg": proximal,
        "middle_deg": middle,
        "mcp_raw_deg": wrap_signed(proximal - base),
        "pip_raw_deg": wrap_signed(middle - proximal),
    }


def create_hand_landmarker(args):
    """按命令行置信度参数创建单手、视频时序模式的 MediaPipe 识别器。"""
    if not args.hand_model.is_file():
        raise SystemExit(f"找不到 MediaPipe 手部模型: {args.hand_model}")
    mp, mp_python, mp_vision = require_mediapipe()
    base_options = mp_python.BaseOptions(model_asset_path=str(args.hand_model))
    options = mp_vision.HandLandmarkerOptions(
        base_options=base_options,
        running_mode=mp_vision.RunningMode.VIDEO,
        num_hands=1,
        min_hand_detection_confidence=args.hand_detection_confidence,
        min_hand_presence_confidence=args.hand_presence_confidence,
        min_tracking_confidence=args.hand_tracking_confidence,
    )
    return mp, mp_vision.HandLandmarker.create_from_options(options)


def detect_hand_landmarks(frame, timestamp_ms: int, mp, landmarker, cv2):
    """识别一帧并提取腕点及食指 MCP/PIP/DIP 的归一化坐标。

    返回的二维点用于实时角度；xyz 坐标全部保存，便于之后检查识别质量。
    hand_score 是 MediaPipe handedness 分类置信度，不是角度测量误差。
    """
    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
    result = landmarker.detect_for_video(mp_image, timestamp_ms)
    if not result.hand_landmarks:
        return None, None, None
    landmarks = result.hand_landmarks[0]
    points = {
        name: (float(landmarks[index].x), float(landmarks[index].y))
        for name, index in HAND_LANDMARK_IDS.items()
    }
    xyz = {
        name: (
            float(landmarks[index].x),
            float(landmarks[index].y),
            float(landmarks[index].z),
        )
        for name, index in HAND_LANDMARK_IDS.items()
    }
    score = None
    if result.handedness and result.handedness[0]:
        score = float(result.handedness[0][0].score)
    return points, xyz, score


def draw_hand_segments(frame, points, cv2) -> None:
    """在预览画面叠加实际参与角度计算的三条骨段。"""
    if points is None:
        return
    height, width = frame.shape[:2]
    pixel_points = {
        name: (int(round(point[0] * width)), int(round(point[1] * height)))
        for name, point in points.items()
    }
    for start, end in (("wrist", "mcp"), ("mcp", "pip"), ("pip", "dip")):
        cv2.line(
            frame, pixel_points[start], pixel_points[end], (0, 255, 255),
            SKELETON_LINE_THICKNESS,
        )
    for name, point in pixel_points.items():
        cv2.circle(frame, point, 5, (0, 0, 255), -1)
        cv2.putText(
            frame, name, (point[0] + 6, point[1] - 6),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1,
        )


def draw_marker_skeleton(frame, points, cv2) -> None:
    """在预览中画出四个圆片的语义名称和实际测角骨段。"""
    if points is None:
        return
    pixel_points = {
        name: tuple(int(round(value)) for value in point)
        for name, point in points.items()
    }
    for start, end in (("h", "mcp"), ("mcp", "pip"), ("pip", "dip")):
        cv2.line(
            frame, pixel_points[start], pixel_points[end], (0, 255, 255),
            SKELETON_LINE_THICKNESS,
        )
    for name, point in pixel_points.items():
        cv2.circle(frame, point, 7, (0, 0, 255), 2)
        cv2.putText(
            frame, name.upper(), (point[0] + 8, point[1] - 8),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2,
        )


def marker_point_columns(points) -> dict[str, float | str]:
    """把四个语义圆片展开成 CSV 列；无效帧写空值。"""
    result: dict[str, float | str] = {}
    prefixes = {"h": "h", "mcp": "mcp_marker", "pip": "pip_marker", "dip": "dip_marker"}
    for name in MARKER_NAMES:
        point = None if points is None else points.get(name)
        prefix = prefixes[name]
        result[f"{prefix}_x"] = "" if point is None else point[0]
        result[f"{prefix}_y"] = "" if point is None else point[1]
    return result


ANGLE_VALID_COLOR = (0, 255, 0)
ANGLE_WAIT_COLOR = (0, 255, 255)
ANGLE_LOST_COLOR = (0, 0, 255)


@dataclass(frozen=True)
class AngleOverlay:
    """主预览窗口的一组角度文字；颜色使用OpenCV的BGR顺序。"""

    primary_text: str
    primary_color: tuple[int, int, int]
    raw_text: str
    secondary_text: str


def build_angle_overlay(
    dof: str,
    tracking_initialized: bool,
    mcp_raw: float | None,
    pip_raw: float | None,
    mcp_relative: float | None,
    pip_relative: float | None,
) -> AngleOverlay:
    """生成不含历史值的实时角度显示。

    raw是当前帧骨段方向差；relative是按z后相对软件零点的实验角。只要当前帧
    追踪失败，即使调用者仍持有旧数值，也优先显示TRACK LOST，避免误读陈旧角度。
    """
    primary_name = dof.upper()
    secondary_dof = "pip" if dof == "mcp" else "mcp"
    secondary_name = secondary_dof.upper()
    raw_angles = {"mcp": mcp_raw, "pip": pip_raw}
    relative_angles = {"mcp": mcp_relative, "pip": pip_relative}
    primary_raw = raw_angles[dof]
    primary_relative = relative_angles[dof]
    secondary_raw = raw_angles[secondary_dof]
    secondary_relative = relative_angles[secondary_dof]

    if not tracking_initialized:
        primary_text = f"{primary_name} NO TRACK"
        primary_color = ANGLE_LOST_COLOR
    elif primary_raw is None:
        primary_text = f"{primary_name} TRACK LOST"
        primary_color = ANGLE_LOST_COLOR
    elif primary_relative is None:
        primary_text = f"{primary_name} WAIT ZERO"
        primary_color = ANGLE_WAIT_COLOR
    else:
        primary_text = f"{primary_name} {primary_relative:.1f} deg"
        primary_color = ANGLE_VALID_COLOR

    raw_text = (
        f"raw {primary_name}=--"
        if primary_raw is None
        else f"raw {primary_name}={primary_raw:.1f} deg"
    )
    if secondary_raw is None:
        secondary_text = f"{secondary_name}=--"
    elif secondary_relative is None:
        secondary_text = f"{secondary_name} raw={secondary_raw:.1f} deg"
    else:
        secondary_text = f"{secondary_name} {secondary_relative:.1f} deg"

    return AngleOverlay(
        primary_text=primary_text,
        primary_color=primary_color,
        raw_text=raw_text,
        secondary_text=secondary_text,
    )


# frames.csv 同时兼容单色圆片和无标记备用模式；不适用的列留空。
# 分析程序使用 host_time_ns 与 telemetry.csv 对齐，camera_time_ms 只用于诊断驱动时间轴。
FRAME_FIELDS = [
    "frame", "host_time_ns", "camera_time_ms", "trial",
    "vision_mode", "hand_ok", "hand_score",
    "marker_ok", "marker_count", "tracking_state",
    "roi_state", "roi_loss_frames",
    "fixed_roi_x", "fixed_roi_y", "fixed_roi_width", "fixed_roi_height",
    "search_roi_x", "search_roi_y", "search_roi_width", "search_roi_height",
    "base_deg", "proximal_deg", "middle_deg", "mcp_deg", "pip_deg",
    "h_x", "h_y", "mcp_marker_x", "mcp_marker_y",
    "pip_marker_x", "pip_marker_y", "dip_marker_x", "dip_marker_y",
    "wrist_x", "wrist_y", "wrist_z",
    "mcp_x", "mcp_y", "mcp_z",
    "pip_x", "pip_y", "pip_z",
    "dip_x", "dip_y", "dip_z",
]


def camera_capture(
    args, output_dir: Path, trials: TrialController, serial_recorder
) -> dict[str, Any]:
    """执行 MCP/PIP 摄像头采集主循环。

    raw_video.mp4不叠加识别结果，方便日后用新算法重算；annotated_video.mp4
    从首帧开始记录与OpenCV主预览相同的关节点、动态搜索框、角度和trial
    状态。键盘由 ``cv2.waitKey`` 接收，所以必须先点击标题为
    ``Mglove human ROM`` 的摄像头窗口，不能在PowerShell中输入。
    """
    cv2, np = require_capture_dependencies()
    hsv_config = (
        load_hsv_config(args.hsv_config) if args.vision_mode == "markers" else None
    )
    mp = None
    landmarker = None
    if args.vision_mode == "hand":
        mp, landmarker = create_hand_landmarker(args)

    # width/height/fps 是请求值，摄像头驱动可能采用其他值，所以下面重新读取实际值。
    # 默认 ``auto`` 保持旧行为；Windows 下显式选择 dshow 后，用户可以随时按 o
    # 打开驱动自带的曝光/增益/白平衡属性面板。若此时正在采样端点，主循环会先
    # 取消该采样窗，避免属性面板阻塞读帧后把大量丢帧写成一个无效端点。
    camera_backends = {
        "msmf": cv2.CAP_MSMF,
        "dshow": cv2.CAP_DSHOW,
    }
    if args.camera_backend == "auto":
        cap = cv2.VideoCapture(args.camera)
    else:
        cap = cv2.VideoCapture(args.camera, camera_backends[args.camera_backend])
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_FPS, args.fps)
    if not cap.isOpened():
        if landmarker is not None:
            landmarker.close()
        raise SystemExit(f"无法打开摄像头 {args.camera}")

    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = float(cap.get(cv2.CAP_PROP_FPS)) or float(args.fps)

    def camera_snapshot() -> dict[str, Any]:
        """读取驱动报告值，供 metadata.json 追溯拍摄条件。"""
        controls = {
            "brightness": cv2.CAP_PROP_BRIGHTNESS,
            "contrast": cv2.CAP_PROP_CONTRAST,
            "saturation": cv2.CAP_PROP_SATURATION,
            "gain": cv2.CAP_PROP_GAIN,
            "exposure": cv2.CAP_PROP_EXPOSURE,
            "auto_exposure": cv2.CAP_PROP_AUTO_EXPOSURE,
            "white_balance_blue_u": cv2.CAP_PROP_WHITE_BALANCE_BLUE_U,
            "white_balance_red_v": cv2.CAP_PROP_WHITE_BALANCE_RED_V,
            "auto_white_balance": cv2.CAP_PROP_AUTO_WB,
        }
        return {
            "backend": cap.getBackendName() if cap.isOpened() else "unavailable",
            "width": int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
            "height": int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
            "fps": float(cap.get(cv2.CAP_PROP_FPS)),
            "controls_reported_by_driver": {
                name: float(cap.get(prop)) for name, prop in controls.items()
            },
        }

    actual_camera_metadata = camera_snapshot()
    # 保存无叠加的原始视频；关键点和角度另存 frames.csv，避免污染论文复核素材。
    writer = cv2.VideoWriter(
        str(output_dir / "raw_video.mp4"),
        cv2.VideoWriter_fourcc(*"mp4v"),
        fps,
        (width, height),
    )
    if not writer.isOpened():
        cap.release()
        if landmarker is not None:
            landmarker.close()
        raise SystemExit("无法创建 raw_video.mp4")

    # 第二路视频保存用户实际看到的预览。人工框选步骤已取消，因此从首帧开始写入；
    # raw_video.mp4仍保持完全无叠加，方便之后重新分析。
    annotated_writer = None

    marker_tracker = (
        JointMarkerTracker(args.marker_order, args.max_marker_jump_px)
        if args.vision_mode == "markers"
        else None
    )
    roi_controller = (
        MarkerROIController(
            padding_px=args.roi_padding_px,
            hold_lost_frames=args.roi_hold_lost_frames,
            expand_step_px=args.roi_expand_step_px,
        )
        if args.vision_mode == "markers"
        else None
    )
    if roi_controller is not None:
        # 人工框选已取消。初始化前扫描完整画面；圆片身份建立后，动态框仍会
        # 自动跟随四点，并在短暂丢失时逐步扩回完整画面以重新捕获。
        roi_controller.use_full_frame(width, height)
    # z 键只设置本次运行的内存零点，不写传感器或舵机的永久配置。
    zero_mcp: float | None = None
    zero_pip: float | None = None
    motor_zero_raw: int | None = None
    latest_mcp_raw: float | None = None
    latest_pip_raw: float | None = None
    last_model_timestamp_ms = -1
    pending_endpoint: EndpointSampler | None = None
    last_endpoint_status = "尚未采集端点"

    mode_name = "无标记手部关键点（备用）" if args.vision_mode == "hand" else "单色红色关节圆片"
    print(f"视觉模式: {mode_name}")
    print("请先点击摄像头窗口，再按键操作（终端不接收这些按键）")
    if args.vision_mode == "markers":
        print("完整画面将自动用于圆片搜索；让手指接近伸展并按 i 初始化")
    print("按键: o=摄像头设置, i=初始化圆片, z=归零, s=开始循环, e=采样端点, u=撤销上一步, f=结束循环, q=退出")
    print("Trial 1的两个极限端点自动用于电机标定；Trial 2起用于独立误差验证")
    with (output_dir / "frames.csv").open("w", newline="", encoding="utf-8") as file:
        csv_writer = csv.DictWriter(file, fieldnames=FRAME_FIELDS)
        csv_writer.writeheader()
        frame_index = 0
        try:
            # 每轮循环对应一帧，顺序固定为：
            # 安全检查 -> 读取/保存原帧 -> 视觉识别 -> 角度归零 ->
            # 端点采样 -> CSV落盘 -> 预览绘制 -> 处理一个键盘事件。
            while True:
                if serial_recorder is not None:
                    serial_recorder.assert_isolation_healthy()
                ok, frame = cap.read()
                if not ok:
                    print("摄像头读取失败")
                    break
                # 单调时钟不会受系统时间校准影响，可与串口线程的时间戳可靠对齐。
                host_time_ns = time.monotonic_ns()
                writer.write(frame)
                display = frame.copy()

                marker_candidates: list[MarkerCandidate] = []
                marker_mask = None
                marker_points = None
                detection_roi = None
                hand_points = None
                hand_xyz = None
                hand_score = None
                base_deg = proximal_deg = middle_deg = None
                latest_mcp_raw = None
                latest_pip_raw = None

                if args.vision_mode == "markers":
                    # 四个同色圆片贴在 H/MCP/PIP/DIP；初始化后按时间连续性保持身份。
                    assert hsv_config is not None
                    assert marker_tracker is not None
                    assert roi_controller is not None
                    detection_roi = roi_controller.search_roi
                    marker_candidates, marker_mask = detect_marker_candidates(
                        frame,
                        hsv_config["marker"],
                        args.min_marker_area,
                        args.max_marker_area,
                        args.min_marker_circularity,
                        cv2,
                        np,
                        detection_roi,
                    )
                    if marker_tracker.initialized:
                        marker_points = marker_tracker.update(marker_candidates)
                        if marker_points is None:
                            roi_controller.tracking_failure()
                        else:
                            roi_controller.tracking_success(marker_points)
                    if marker_points is not None:
                        angles = landmark_flexion_angles({
                            "wrist": marker_points["h"],
                            "mcp": marker_points["mcp"],
                            "pip": marker_points["pip"],
                            "dip": marker_points["dip"],
                        })
                        base_deg = angles["base_deg"]
                        proximal_deg = angles["proximal_deg"]
                        middle_deg = angles["middle_deg"]
                        latest_mcp_raw = angles["mcp_raw_deg"]
                        latest_pip_raw = angles["pip_raw_deg"]
                else:
                    # 备用方案：直接使用 MediaPipe 的腕点和食指关键点。
                    assert mp is not None and landmarker is not None
                    # VIDEO 模式要求时间戳严格递增；max 处理同一毫秒内读到多帧的情况。
                    model_timestamp_ms = max(
                        last_model_timestamp_ms + 1, host_time_ns // 1_000_000
                    )
                    last_model_timestamp_ms = model_timestamp_ms
                    hand_points, hand_xyz, hand_score = detect_hand_landmarks(
                        frame, model_timestamp_ms, mp, landmarker, cv2
                    )
                    if hand_points is not None:
                        angles = landmark_flexion_angles(hand_points)
                        base_deg = angles["base_deg"]
                        proximal_deg = angles["proximal_deg"]
                        middle_deg = angles["middle_deg"]
                        latest_mcp_raw = angles["mcp_raw_deg"]
                        latest_pip_raw = angles["pip_raw_deg"]

                # 只有按 z 建立零点后才输出可分析角度；之前保持空值，防止误用。
                # raw 是画面中的有符号方向差，deg 则是减去 z 时刻基准后的实验角。
                mcp_deg = ""
                pip_deg = ""
                if latest_mcp_raw is not None and zero_mcp is not None:
                    mcp_deg = args.mcp_sign * wrap_signed(latest_mcp_raw - zero_mcp)
                if latest_pip_raw is not None and zero_pip is not None:
                    pip_deg = args.pip_sign * wrap_signed(latest_pip_raw - zero_pip)

                # e 键后的0.2秒为缓冲期，之后非阻塞地收集1秒角度；窗口结束即反馈质量。
                if pending_endpoint is not None:
                    relevant_angle = mcp_deg if args.dof == "mcp" else pip_deg
                    pending_endpoint.observe(
                        host_time_ns,
                        float(relevant_angle) if relevant_angle != "" else None,
                    )
                    if pending_endpoint.finished(host_time_ns):
                        result = summarize_endpoint(
                            pending_endpoint,
                            args.endpoint_min_valid_pct,
                            args.endpoint_max_sd,
                            args.endpoint_max_drift,
                            args.endpoint_max_dropout_pct,
                        )
                        last_endpoint_status = trials.endpoint_result(
                            pending_endpoint.request, result
                        )
                        print(last_endpoint_status)
                        pending_endpoint = None

                # 每一帧都写一行。识别失败也保留该帧和时间戳，分析时据此计算有效率。
                row: dict[str, Any] = {field: "" for field in FRAME_FIELDS}
                row.update({
                    "frame": frame_index,
                    "host_time_ns": host_time_ns,
                    "camera_time_ms": cap.get(cv2.CAP_PROP_POS_MSEC),
                    "trial": "" if trials.active_trial is None else trials.active_trial,
                    "vision_mode": args.vision_mode,
                    "hand_ok": int(hand_points is not None),
                    "hand_score": "" if hand_score is None else hand_score,
                    "marker_ok": int(marker_points is not None),
                    "marker_count": len(marker_candidates),
                    "tracking_state": (
                        "not_applicable" if marker_tracker is None else marker_tracker.state
                    ),
                    "roi_state": (
                        "not_applicable" if roi_controller is None else roi_controller.state
                    ),
                    "roi_loss_frames": (
                        "" if roi_controller is None else roi_controller.loss_frames
                    ),
                    "base_deg": "" if base_deg is None else base_deg,
                    "proximal_deg": "" if proximal_deg is None else proximal_deg,
                    "middle_deg": "" if middle_deg is None else middle_deg,
                    "mcp_deg": mcp_deg,
                    "pip_deg": pip_deg,
                })
                if roi_controller is not None:
                    fixed_roi = roi_controller.fixed_roi
                    if fixed_roi is not None:
                        for field, value in zip(
                            ("fixed_roi_x", "fixed_roi_y", "fixed_roi_width", "fixed_roi_height"),
                            fixed_roi,
                        ):
                            row[field] = value
                    if detection_roi is not None:
                        for field, value in zip(
                            ("search_roi_x", "search_roi_y", "search_roi_width", "search_roi_height"),
                            detection_roi,
                        ):
                            row[field] = value
                row.update(marker_point_columns(marker_points))
                if hand_xyz is not None:
                    for name, xyz in hand_xyz.items():
                        row[f"{name}_x"] = xyz[0]
                        row[f"{name}_y"] = xyz[1]
                        row[f"{name}_z"] = xyz[2]
                csv_writer.writerow(row)
                file.flush()

                if args.vision_mode == "markers":
                    draw_marker_skeleton(display, marker_points, cv2)
                    for candidate in marker_candidates:
                        center = tuple(int(round(value)) for value in candidate.center)
                        cv2.circle(display, center, 10, (255, 255, 0), 1)
                    assert roi_controller is not None
                    if marker_tracker.initialized and roi_controller.search_roi is not None:
                        x, y, roi_width, roi_height = roi_controller.search_roi
                        cv2.rectangle(
                            display, (x, y), (x + roi_width, y + roi_height),
                            (0, 255, 0), 2,
                        )
                else:
                    draw_hand_segments(display, hand_points, cv2)
                calibration_status = (
                    "done" if trials.calibration_completed else "trial1"
                )
                status = (
                    f"cal={calibration_status} trial={trials.active_trial or '-'} "
                    f"done={trials.completed}/{trials.target_cycles}"
                )
                motor_raw = target_motor_raw(serial_recorder, args.dof)
                motor_relative = relative_encoder_deg(motor_raw, motor_zero_raw)
                motor_info = DOF_SERVO[args.dof]
                motor_text = (
                    f"motor ID={motor_info['id']} raw={motor_raw if motor_raw is not None else '-'} "
                    f"relative={motor_relative:.2f} deg"
                    if motor_relative is not None
                    else f"motor ID={motor_info['id']} raw={motor_raw if motor_raw is not None else '-'} relative=-"
                )
                if pending_endpoint is not None:
                    if host_time_ns < pending_endpoint.start_ns:
                        remaining = (pending_endpoint.start_ns - host_time_ns) / 1e9
                        endpoint_display = f"endpoint: settle {remaining:.1f}s"
                    else:
                        remaining = max(0.0, (pending_endpoint.end_ns - host_time_ns) / 1e9)
                        endpoint_display = f"endpoint: sampling {remaining:.1f}s"
                else:
                    current_range = trials.current_range()
                    endpoint_display = (
                        "endpoint: none"
                        if current_range is None
                        else (
                            f"endpoint: min={current_range[0]:.1f} max={current_range[1]:.1f} "
                            f"ROM={current_range[2]:.1f}"
                        )
                    )
                tracking_initialized = (
                    True if marker_tracker is None else marker_tracker.initialized
                )
                angle_overlay = build_angle_overlay(
                    args.dof,
                    tracking_initialized,
                    latest_mcp_raw,
                    latest_pip_raw,
                    None if mcp_deg == "" else float(mcp_deg),
                    None if pip_deg == "" else float(pip_deg),
                )
                if marker_tracker is not None:
                    marker_text = (
                        f"markers={len(marker_candidates)} state={marker_tracker.state}"
                    )
                else:
                    marker_text = ""
                roi_text = "" if roi_controller is None else (
                    f"search={roi_controller.state} lost={roi_controller.loss_frames}"
                    + (
                        " | press i near extension to reinit"
                        if marker_tracker is not None
                        and marker_tracker.initialized
                        and marker_points is None
                        else ""
                    )
                )

                # 半透明底板让白手套、黑手套和复杂背景下的状态文字都保持可读。
                panel_bottom = 230 if marker_text else 178
                panel = display.copy()
                cv2.rectangle(panel, (0, 0), (min(display.shape[1], 635), panel_bottom), (0, 0, 0), -1)
                cv2.addWeighted(panel, 0.55, display, 0.45, 0.0, display)
                cv2.putText(display, status, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
                cv2.putText(display, angle_overlay.primary_text, (10, 63), cv2.FONT_HERSHEY_SIMPLEX, 1.05, angle_overlay.primary_color, 3)
                cv2.putText(display, angle_overlay.raw_text, (10, 91), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
                cv2.putText(display, angle_overlay.secondary_text, (10, 117), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
                cv2.putText(display, motor_text, (10, 143), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 2)
                cv2.putText(display, endpoint_display, (10, 169), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 2)
                if marker_text:
                    cv2.putText(display, marker_text, (10, 195), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 2)
                    cv2.putText(display, roi_text, (10, 221), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 2)

                # display此时已经包含黄色骨段、圆片名称、动态搜索框和状态文字。
                # 人工ROI已取消，所以从首帧开始把它原样保存为第二路预览视频。
                if roi_controller is not None and roi_controller.ready:
                    if annotated_writer is None:
                        annotated_writer = cv2.VideoWriter(
                            str(output_dir / "annotated_video.mp4"),
                            cv2.VideoWriter_fourcc(*"mp4v"),
                            fps,
                            (width, height),
                        )
                        if not annotated_writer.isOpened():
                            raise SystemExit("无法创建 annotated_video.mp4")
                    annotated_writer.write(display)
                cv2.imshow("Mglove human ROM", display)
                if args.show_masks and args.vision_mode == "markers":
                    cv2.imshow("marker mask", marker_mask)

                # 注意：waitKey 读取的是当前 OpenCV 窗口键盘事件，不是终端 stdin。
                # if/elif 保证一帧最多执行一个操作；实际是上面 TrialController
                # 状态机的图形窗口适配层。
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                if key == ord("o"):
                    if cap.getBackendName().upper() != "DSHOW":
                        print(
                            "摄像头设置不可用：请在命令中加入 "
                            "--camera-backend dshow 后重新运行"
                        )
                    else:
                        if pending_endpoint is not None:
                            print(trials.cancel_pending_endpoint(pending_endpoint.request))
                            pending_endpoint = None
                            print("打开摄像头设置前已取消当前端点采样，请调整后重新按 e")
                        before_settings = camera_snapshot()
                        print(
                            "正在打开Windows摄像头属性；建议关闭自动曝光/自动白平衡，"
                            "略降曝光和增益，确认后关闭属性窗口"
                        )
                        cap.set(cv2.CAP_PROP_SETTINGS, 1)
                        actual_camera_metadata = camera_snapshot()
                        trials.events.write(
                            "camera_settings",
                            trials.active_trial,
                            json.dumps(
                                {
                                    "before": before_settings,
                                    "after": actual_camera_metadata,
                                    "calibration_source_trial_active": (
                                        trials.active_trial == 1
                                        and not trials.calibration_completed
                                    ),
                                    "zero_preserved": trials.zero_ready,
                                },
                                separators=(",", ":"),
                            ),
                        )
                        reported = actual_camera_metadata[
                            "controls_reported_by_driver"
                        ]
                        print(
                            "当前驱动报告: "
                            f"exposure={reported['exposure']:g} "
                            f"gain={reported['gain']:g} "
                            f"brightness={reported['brightness']:g} "
                            f"saturation={reported['saturation']:g}"
                        )
                elif key == ord("i"):
                    if marker_tracker is None:
                        print("i 只适用于单色圆片模式")
                    else:
                        assert roi_controller is not None
                        if pending_endpoint is not None:
                            print(trials.cancel_pending_endpoint(pending_endpoint.request))
                            pending_endpoint = None
                            print("重新初始化前已取消当前端点采样，请初始化后重新按 e")

                        # 正常追踪只在动态搜索框内找圆片；严重丢失时，目标可能已经
                        # 离开该框。按 i 属于人工恢复操作，因此用当前帧在完整画面
                        # 重新检测一次，使动态框和80 px跳动限制不会形成无法恢复的死局。
                        reinit_candidates, _ = detect_marker_candidates(
                            frame,
                            hsv_config["marker"],
                            args.min_marker_area,
                            args.max_marker_area,
                            args.min_marker_circularity,
                            cv2,
                            np,
                            roi_controller.fixed_roi,
                        )
                        candidate_points = {
                            str(index): candidate.center
                            for index, candidate in enumerate(reinit_candidates)
                        }
                        if (
                            len(reinit_candidates) == len(MARKER_NAMES)
                            and roi_edge_clearance(
                                candidate_points, roi_controller.fixed_roi
                            ) < roi_controller.edge_margin_px
                        ):
                            print(
                                "圆片初始化被拒绝：圆片距离画面边缘不足"
                                f"{roi_controller.edge_margin_px}px；请移动手或相机，"
                                "使四点及完整屈伸轨迹保持在画面内"
                            )
                        else:
                            was_initialized = marker_tracker.initialized
                            initialized, message = marker_tracker.initialize(
                                reinit_candidates
                            )
                            if initialized and marker_tracker.points is not None:
                                roi_controller.tracking_success(marker_tracker.points)
                                phase = (
                                    "trial" if trials.active_trial is not None else "setup"
                                )
                                trials.events.write(
                                    (
                                        "marker_reinitialize"
                                        if was_initialized
                                        else "marker_initialize"
                                    ),
                                    trials.active_trial,
                                    json.dumps(
                                        {
                                            "phase": phase,
                                            "order": marker_tracker.order,
                                            "zero_preserved": trials.zero_ready,
                                            "points": marker_tracker.points,
                                        },
                                        separators=(",", ":"),
                                    ),
                                )
                                if was_initialized and trials.zero_ready:
                                    message += "；原视觉零点、标定结果和已完成循环均已保留"
                            print(message)
                elif key == ord("z"):
                    if not trials.can_zero():
                        print("归零被拒绝：循环已经开始，请重新启动本次采集")
                        continue
                    # 对当前画面同时保存 MCP/PIP 视觉零点，但本次实验只分析 args.dof。
                    relevant_value = latest_mcp_raw if args.dof == "mcp" else latest_pip_raw
                    if relevant_value is None:
                        if marker_tracker is None:
                            print("归零失败：当前没有识别到所需的食指骨段")
                        elif not marker_tracker.initialized:
                            print("归零失败：请先在伸展位按 i 初始化四个圆片")
                        else:
                            print("归零失败：当前四个圆片没有全部有效识别")
                    else:
                        if latest_mcp_raw is not None:
                            zero_mcp = latest_mcp_raw
                        if latest_pip_raw is not None:
                            zero_pip = latest_pip_raw
                        motor_zero_raw = target_motor_raw(serial_recorder, args.dof)
                        if serial_recorder is not None:
                            # 同步归零 AS5600 仅影响 side_deg，仍然只是固件 RAM 零点。
                            serial_recorder.send("z")
                        print(trials.mark_zero("vision", motor_zero_raw))
                elif key == ord("s"):
                    print(trials.start())
                elif key == ord("e"):
                    if pending_endpoint is not None:
                        print("上一端点仍在采集中，请等待窗口结束")
                    else:
                        message, request = trials.endpoint()
                        print(message)
                        if request is not None:
                            pending_endpoint = EndpointSampler(
                                request=request,
                                delay_s=args.endpoint_delay,
                                window_s=args.endpoint_window,
                                samples=[],
                            )
                            print(
                                f"请保持不动：{args.endpoint_delay:g}秒后开始采集，"
                                f"连续记录{args.endpoint_window:g}秒"
                            )
                elif key == ord("u"):
                    if pending_endpoint is not None:
                        print(trials.cancel_pending_endpoint(pending_endpoint.request))
                        pending_endpoint = None
                    else:
                        print(trials.undo())
                elif key == ord("f"):
                    if pending_endpoint is not None:
                        print("端点仍在采集中，请等待完成后再按 f")
                    else:
                        print(trials.finish())

                frame_index += 1
        finally:
            # 无论正常按 q、摄像头失败还是 Ctrl+C，都释放模型、相机、视频和窗口。
            actual_camera_metadata = camera_snapshot()
            if landmarker is not None:
                landmarker.close()
            cap.release()
            writer.release()
            if annotated_writer is not None:
                annotated_writer.release()
            cv2.destroyAllWindows()
    marker_roi_metadata = None
    if roi_controller is not None and roi_controller.fixed_roi is not None:
        marker_roi_metadata = {
            "mode": "automatic_full_frame",
            "fixed_roi": dict(zip(
                ("x", "y", "width", "height"), roi_controller.fixed_roi
            )),
            "padding_px": roi_controller.padding_px,
            "hold_lost_frames": roi_controller.hold_lost_frames,
            "expand_step_px": roi_controller.expand_step_px,
            "edge_margin_px": roi_controller.edge_margin_px,
            "final_state": roi_controller.state,
        }
    return {
        "marker_roi": marker_roi_metadata,
        "actual_camera": actual_camera_metadata,
    }


def side_console(trials: TrialController, serial_recorder: SerialRecorder, args) -> None:
    """侧摆实验不使用摄像头，因此在终端逐行接收 ``z/s/e/u/f/q``。

    与屈伸模式的区别只在于参考角来源：侧摆用 telemetry.csv
    中的 AS5600 ``side_deg``，屈伸用 frames.csv 中的视觉角。
    归零、五个 trial 和撤销规则都复用同一个 TrialController。Trial 1的
    两个极限端点自动用于电机标定，Trial 2--5用于独立误差验证。
    """
    print("侧摆无摄像头模式。命令需按 Enter。")
    print("z=AS5600归零, s=开始循环, e=采样端点, u=撤销上一步, f=结束循环, q=退出")
    print("Trial 1的两个极限端点自动用于电机标定；Trial 2起用于独立误差验证")
    while True:
        serial_recorder.assert_isolation_healthy()
        command = input("> ").strip().lower()
        serial_recorder.assert_isolation_healthy()
        if command == "q":
            break
        if command == "z":
            if not trials.can_zero():
                print("归零被拒绝：循环已经开始，请重新启动本次采集")
                continue
            serial_recorder.send("z")
            motor_raw = target_motor_raw(serial_recorder, "side")
            print(trials.mark_zero("as5600", motor_raw))
            print(f"已发送AS5600软件归零；MCP侧摆电机ID=3 raw={motor_raw}")
        elif command == "s":
            print(trials.start())
        elif command == "e":
            message, request = trials.endpoint()
            print(message)
            if request is not None:
                print(
                    f"请保持不动：{args.endpoint_delay:g}秒后开始采集，"
                    f"连续记录{args.endpoint_window:g}秒"
                )
                sampler = serial_recorder.side_endpoint_sampler(request, args)
                result = summarize_endpoint(
                    sampler,
                    args.endpoint_min_valid_pct,
                    args.endpoint_max_sd,
                    args.endpoint_max_drift,
                    args.endpoint_max_dropout_pct,
                )
                print(trials.endpoint_result(request, result))
        elif command == "u":
            print(trials.undo())
        elif command == "f":
            print(trials.finish())
        else:
            print("未知命令")


# ---------------------------------------------------------------------------
# 命令行参数与一次采集的总入口
# ---------------------------------------------------------------------------

def validate_args(args) -> None:
    """在打开串口或摄像头之前拒绝不安全/不完整的参数组合。"""
    if args.endpoint_max_sd is None:
        args.endpoint_max_sd = (
            DEFAULT_SIDE_ENDPOINT_MAX_SD_DEG
            if args.dof == "side"
            else DEFAULT_VISUAL_ENDPOINT_MAX_SD_DEG
        )
    if not PARTICIPANT_RE.fullmatch(args.participant):
        raise SystemExit("participant 必须是 P01..P05")
    if args.cycles < 1:
        raise SystemExit("--cycles 必须至少为1")
    if args.serial_reset_wait < 0.0:
        raise SystemExit("--serial-reset-wait 不能为负数")
    if args.serial_ready_timeout <= 0.0:
        raise SystemExit("--serial-ready-timeout 必须大于0")
    if not 1 <= args.hold_torque_limit <= 1000:
        raise SystemExit("--hold-torque-limit 必须在1到1000之间")
    if args.endpoint_delay < 0.0:
        raise SystemExit("--endpoint-delay 不能为负数")
    if args.endpoint_window <= 0.0:
        raise SystemExit("--endpoint-window 必须大于0")
    if not 0.0 <= args.endpoint_min_valid_pct <= 100.0:
        raise SystemExit("--endpoint-min-valid-pct 必须在0到100之间")
    if args.endpoint_max_sd < 0.0:
        raise SystemExit("--endpoint-max-sd 不能为负数")
    if args.endpoint_max_drift < 0.0:
        raise SystemExit("--endpoint-max-drift 不能为负数")
    if not 0.0 <= args.endpoint_max_dropout_pct <= 100.0:
        raise SystemExit("--endpoint-max-dropout-pct 必须在0到100之间")
    if not args.port:
        raise SystemExit("佩戴隔离测试必须提供 --port，以确认三个舵机在线并配置保持状态")
    if args.dof in ("mcp", "pip") and args.no_camera:
        raise SystemExit("MCP/PIP 屈伸必须使用摄像头")
    if args.vision_mode == "hand" and args.show_masks:
        raise SystemExit("--show-masks 只适用于 --vision-mode markers")
    if args.min_marker_area <= 0.0:
        raise SystemExit("--min-marker-area 必须大于0")
    if args.max_marker_area <= args.min_marker_area:
        raise SystemExit("--max-marker-area 必须大于 --min-marker-area")
    if not 0.0 <= args.min_marker_circularity <= 1.0:
        raise SystemExit("--min-marker-circularity 必须在0到1之间")
    if args.max_marker_jump_px <= 0.0:
        raise SystemExit("--max-marker-jump-px 必须大于0")
    if args.roi_padding_px < 1:
        raise SystemExit("--roi-padding-px 必须至少为1")
    if args.roi_hold_lost_frames < 0:
        raise SystemExit("--roi-hold-lost-frames 不能为负数")
    if args.roi_expand_step_px < 1:
        raise SystemExit("--roi-expand-step-px 必须至少为1")
    for value, name in (
        (args.hand_detection_confidence, "--hand-detection-confidence"),
        (args.hand_presence_confidence, "--hand-presence-confidence"),
        (args.hand_tracking_confidence, "--hand-tracking-confidence"),
    ):
        if not 0.0 <= value <= 1.0:
            raise SystemExit(f"{name} 必须在0到1之间")


def build_parser() -> argparse.ArgumentParser:
    """定义采集命令行；硬件、相机和符号约定都可显式覆盖。

    这里的 default 会被原样写入 metadata.json，所以将来即使忘记了
    当时的命令行，仍能知道使用的阈值、帧率、符号和舵机保持上限。
    """
    parser = argparse.ArgumentParser(description="Mglove 佩戴外骨骼按自由度隔离 ROM 同步采集")
    parser.add_argument("--participant", required=True, help="匿名编号 P01..P05")
    parser.add_argument("--dof", required=True, choices=["mcp", "pip", "side"])
    parser.add_argument("--cycles", type=int, default=5)
    parser.add_argument("--port", help="Mega 串口，如 COM6")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument(
        "--hold-torque-limit", type=int, default=DEFAULT_HOLD_TORQUE_LIMIT,
        help="按当前自由度策略保持电机的扭矩上限，1..1000，默认300",
    )
    parser.add_argument(
        "--serial-reset-wait", type=float, default=DEFAULT_SERIAL_RESET_WAIT_S,
        help="打开COM口后等待Mega完成复位的秒数",
    )
    parser.add_argument(
        "--serial-ready-timeout", type=float,
        default=DEFAULT_SERIAL_READY_TIMEOUT_S,
        help="等待首条有效ROM遥测的秒数",
    )
    parser.add_argument("--camera", type=int, default=0)
    parser.add_argument(
        "--camera-backend",
        choices=["auto", "msmf", "dshow"],
        default="dshow" if sys.platform == "win32" else "auto",
        help="摄像头后端；Windows默认dshow，以便按o打开驱动属性",
    )
    parser.add_argument("--no-camera", action="store_true")
    parser.add_argument("--width", type=int, default=1920)
    parser.add_argument("--height", type=int, default=1080)
    parser.add_argument("--fps", type=int, default=60)
    parser.add_argument(
        "--vision-mode", choices=["markers", "hand"], default="markers",
        help="MCP/PIP视觉方法；默认markers为四个同色红色圆片",
    )
    parser.add_argument("--hand-model", type=Path, default=DEFAULT_HAND_MODEL)
    parser.add_argument("--hand-detection-confidence", type=float, default=0.5)
    parser.add_argument("--hand-presence-confidence", type=float, default=0.5)
    parser.add_argument("--hand-tracking-confidence", type=float, default=0.5)
    parser.add_argument(
        "--min-marker-area", type=float, default=DEFAULT_MIN_MARKER_AREA,
        help="红色圆片轮廓最小面积（像素平方）",
    )
    parser.add_argument(
        "--max-marker-area", type=float, default=DEFAULT_MAX_MARKER_AREA,
        help="红色圆片轮廓最大面积（像素平方）",
    )
    parser.add_argument(
        "--min-marker-circularity", type=float,
        default=DEFAULT_MIN_MARKER_CIRCULARITY,
        help="红色圆片最小圆度，0..1",
    )
    parser.add_argument(
        "--max-marker-jump-px", type=float, default=DEFAULT_MAX_MARKER_JUMP_PX,
        help="相邻有效帧中单个圆片允许的最大位移（像素）",
    )
    parser.add_argument(
        "--marker-order", choices=["left-to-right", "right-to-left"],
        default="right-to-left",
        help="伸展位初始化时H到DIP在画面中的水平顺序",
    )
    parser.add_argument(
        "--roi-padding-px", type=int, default=DEFAULT_ROI_PADDING_PX,
        help="动态圆片搜索框在四点外侧保留的像素余量，默认80",
    )
    parser.add_argument(
        "--roi-hold-lost-frames", type=int,
        default=DEFAULT_ROI_HOLD_LOST_FRAMES,
        help="追踪丢失后保持动态框不动的帧数，默认5",
    )
    parser.add_argument(
        "--roi-expand-step-px", type=int,
        default=DEFAULT_ROI_EXPAND_STEP_PX,
        help="持续丢失时动态框每帧向固定框扩展的像素数，默认20",
    )
    parser.add_argument("--hsv-config", type=Path)
    parser.add_argument("--show-masks", action="store_true")
    parser.add_argument("--mcp-sign", type=int, choices=[-1, 1], default=1)
    parser.add_argument("--pip-sign", type=int, choices=[-1, 1], default=1)
    parser.add_argument(
        "--endpoint-delay", type=float, default=DEFAULT_ENDPOINT_DELAY_S,
        help="按e后开始端点采样前的缓冲秒数",
    )
    parser.add_argument(
        "--endpoint-window", type=float, default=DEFAULT_ENDPOINT_WINDOW_S,
        help="每次端点连续采样秒数",
    )
    parser.add_argument(
        "--endpoint-min-valid-pct", type=float,
        default=DEFAULT_ENDPOINT_MIN_VALID_PCT,
        help="端点窗口最小有效采样百分比",
    )
    parser.add_argument(
        "--endpoint-max-sd", type=float,
        help="端点窗口允许的最大角度标准差（度）；默认视觉2°、侧摆0.5°",
    )
    parser.add_argument(
        "--endpoint-max-drift", type=float,
        default=DEFAULT_ENDPOINT_MAX_DRIFT_DEG_S,
        help="端点窗口允许的最大线性漂移绝对值（度/秒）",
    )
    parser.add_argument(
        "--endpoint-max-dropout-pct", type=float,
        default=DEFAULT_ENDPOINT_MAX_DROPOUT_PCT,
        help="侧摆端点窗口允许的最大串口丢帧百分比",
    )
    parser.add_argument("--output", type=Path, default=Path(__file__).with_name("data"))
    parser.add_argument("--notes", default="")
    return parser


def main() -> None:
    """组织一次完整采集，并保证任何退出路径都会关闭串口扭矩和补写元数据。

    main 本身不做视觉或角度计算，只负责“编排”：解析参数、建立
    独立输出目录、创建事件状态机、启动串口安全模式、选择摄像头
    或终端交互，最后在 finally 中统一收尾。
    """
    args = build_parser().parse_args()
    # side 固定使用 AS5600，无需用户重复输入 --no-camera。
    if args.dof == "side":
        args.no_camera = True
    validate_args(args)

    # 每次运行使用独立目录，exist_ok=False 可防止覆盖以前的参与者原始数据。
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    condition = "worn-isolated"
    output_dir = args.output / args.participant / f"{condition}_{args.dof}_{timestamp}"
    output_dir.mkdir(parents=True, exist_ok=False)

    # metadata.json 记录重现实验所需的配置。采集结束时还会补充状态与质量计数。
    metadata = {
        "schema_version": CAPTURE_SCHEMA_VERSION,
        "participant": args.participant,
        "condition": condition,
        "dof": args.dof,
        "target_cycles": args.cycles,
        "started_at": datetime.now().astimezone().isoformat(),
        "port": args.port,
        "baud": args.baud,
        "serial_reset_wait_s": args.serial_reset_wait,
        "serial_ready_timeout_s": args.serial_ready_timeout,
        "camera": None if args.no_camera else args.camera,
        "camera_backend_requested": None if args.no_camera else args.camera_backend,
        "requested_camera": {"width": args.width, "height": args.height, "fps": args.fps},
        "vision_mode": None if args.no_camera else args.vision_mode,
        "hand_model": (
            str(args.hand_model.resolve())
            if not args.no_camera and args.vision_mode == "hand"
            else None
        ),
        "hand_confidence": (
            {
                "detection": args.hand_detection_confidence,
                "presence": args.hand_presence_confidence,
                "tracking": args.hand_tracking_confidence,
            }
            if not args.no_camera and args.vision_mode == "hand"
            else None
        ),
        "mcp_sign": args.mcp_sign,
        "pip_sign": args.pip_sign,
        "endpoint_sampling": {
            "method": "triggered_median",
            "delay_s": args.endpoint_delay,
            "window_s": args.endpoint_window,
            "min_valid_pct": args.endpoint_min_valid_pct,
            "max_sd_deg": args.endpoint_max_sd,
            "max_drift_deg_s": args.endpoint_max_drift,
            "max_dropout_pct": args.endpoint_max_dropout_pct,
        },
        "motor_calibration": {
            "method": "trial1_two_endpoint_linear",
            "source_trial": 1,
            "points": 2,
            "validation_trials": list(range(2, args.cycles + 1)),
            "encoder_counts_per_rev": ENCODER_COUNTS_PER_REV,
            "max_alignment_gap_ms": 60,
        },
        "isolation": {
            "free_dof": args.dof,
            "free_servo_id": int(DOF_SERVO[args.dof]["id"]),
            "tested_servo_id": int(DOF_SERVO[args.dof]["id"]),
            "free_servo_ids": DOF_ISOLATION_POLICY[args.dof]["free_servo_ids"],
            "held_servo_ids": DOF_ISOLATION_POLICY[args.dof]["held_servo_ids"],
            "hold_mask": servo_id_mask(
                DOF_ISOLATION_POLICY[args.dof]["held_servo_ids"]
            ),
            "hold_torque_limit": args.hold_torque_limit,
            "firmware_watchdog_timeout_ms": 1500,
        },
        "servo_mapping": DOF_SERVO,
        "hsv_config": (
            load_hsv_config(args.hsv_config)
            if not args.no_camera and args.vision_mode == "markers"
            else None
        ),
        "marker_tracking": (
            {
                "layout": ["h", "mcp", "pip", "dip"],
                "diameter_mm": 6,
                "order": args.marker_order,
                "min_area_px2": args.min_marker_area,
                "max_area_px2": args.max_marker_area,
                "min_circularity": args.min_marker_circularity,
                "max_jump_px": args.max_marker_jump_px,
                "assignment_margin_px": MARKER_ASSIGNMENT_MARGIN_PX,
                "roi_padding_px": args.roi_padding_px,
                "roi_hold_lost_frames": args.roi_hold_lost_frames,
                "roi_expand_step_px": args.roi_expand_step_px,
                "roi_edge_margin_px": DEFAULT_ROI_EDGE_MARGIN_PX,
            }
            if not args.no_camera and args.vision_mode == "markers"
            else None
        ),
        "marker_placement": (
            {
                "method": "manual_palpation_and_motion_verification",
                "landmarks": {
                    "h": "second_metacarpal_25_to_35_mm_proximal_to_mcp",
                    "mcp": "lateral_bony_prominence_of_index_mcp_joint",
                    "pip": "lateral_bony_prominence_of_index_pip_joint",
                    "dip": "lateral_bony_prominence_of_index_dip_joint",
                },
                "verification": "palpate_then_check_with_3_to_5_small_flexion_cycles",
            }
            if not args.no_camera and args.vision_mode == "markers"
            else None
        ),
        "marker_roi": None,
        "notes": args.notes,
        "safety_mode": "dof_specific_hold_policy_v2",
        "expected_firmware": "Mglove human_rom_test v3",
    }
    metadata_path = output_dir / "metadata.json"
    metadata_path.write_text(json.dumps(metadata, indent=2, ensure_ascii=False), encoding="utf-8")

    # 三类连续/离散数据分别写文件：
    # events.csv=人工操作，telemetry.csv=硬件，frames.csv/raw_video.mp4=视觉。
    events = EventLogger(output_dir / "events.csv")
    trials = TrialController(
        events, args.cycles, calibration_required=True, dof=args.dof
    )
    serial_recorder: SerialRecorder | None = None
    marker_roi_metadata: dict[str, Any] | None = None
    actual_camera_metadata: dict[str, Any] | None = None
    capture_status = "failed"
    failure_message: str | None = None

    # 运行阶段只负责设备启动和交互；所有资源释放都放在 finally，
    # 这样无论 q、Ctrl+C、串口错误还是摄像头失败都走同一条安全退出路径。
    try:
        if args.port:
            # start 会等待 Mega 复位并发送断扭矩；assert_ready 通过后才允许人体采集。
            serial_recorder = SerialRecorder(
                args.port, args.baud, output_dir, args.serial_reset_wait
            )
            serial_recorder.start()
            serial_recorder.assert_ready(
                require_side_angle=args.dof == "side",
                timeout_s=args.serial_ready_timeout,
            )
            serial_recorder.enable_isolation(
                args.dof, args.hold_torque_limit,
                timeout_s=args.serial_ready_timeout,
            )
            free_id = int(DOF_SERVO[args.dof]["id"])
            free_ids = DOF_ISOLATION_POLICY[args.dof]["free_servo_ids"]
            held_ids = DOF_ISOLATION_POLICY[args.dof]["held_servo_ids"]
            print(
                f"串口已连接: {args.port} @ {args.baud}; "
                f"被测{args.dof}对应ID={free_id}; "
                f"ID {'/'.join(map(str, free_ids))}已释放，"
                f"ID {'/'.join(map(str, held_ids))}保持当前位置，"
                f"扭矩上限={args.hold_torque_limit}"
            )

        # 侧摆使用终端命令；MCP/PIP 使用带实时叠加信息的 OpenCV 窗口。
        if args.no_camera:
            assert serial_recorder is not None
            side_console(trials, serial_recorder, args)
        else:
            camera_metadata = camera_capture(
                args, output_dir, trials, serial_recorder
            )
            marker_roi_metadata = camera_metadata["marker_roi"]
            actual_camera_metadata = camera_metadata["actual_camera"]
        # 用户按 q 提前退出不会伪装为完成；分析脚本会排除 stopped/failed 数据。
        capture_status = (
            "completed" if trials.completed >= args.cycles else "stopped"
        )
    except KeyboardInterrupt:
        capture_status = "interrupted"
        print("\n采集被用户中断")
    except (CaptureSetupError, SystemExit) as exc:
        capture_status = "failed"
        failure_message = str(exc)
    finally:
        # finally 是安全关键路径：无论成功、错误或 Ctrl+C 都关闭文件和串口，
        # SerialRecorder.close() 会在关闭端口前再次发送 x 断扭矩。
        events.write("capture_end", trials.active_trial)
        events.close()
        if serial_recorder is not None:
            serial_recorder.close()
        # 写入实际完成数和串口丢帧统计，让分析结果能够追溯原始采集质量。
        metadata.update(
            {
                "ended_at": datetime.now().astimezone().isoformat(),
                "capture_status": capture_status,
                "completed_cycles": trials.completed,
                "calibration_completed": trials.calibration_completed,
                "telemetry_rows": 0 if serial_recorder is None else serial_recorder.rows,
                "serial_raw_lines": 0 if serial_recorder is None else serial_recorder.raw_lines,
                "telemetry_sequence_gaps": 0 if serial_recorder is None else serial_recorder.sequence_gaps,
                "isolation_fault": (
                    False
                    if serial_recorder is None
                    else serial_recorder.isolation_fault.is_set()
                ),
                "marker_roi": marker_roi_metadata,
                "actual_camera": actual_camera_metadata,
            }
        )
        metadata_path.write_text(
            json.dumps(metadata, indent=2, ensure_ascii=False), encoding="utf-8"
        )
        if capture_status == "completed":
            print(f"数据采集完成: {output_dir}")
        elif capture_status == "stopped":
            print(f"数据已保存，但计划循环未全部完成: {output_dir}")
        else:
            print(f"采集未完成，诊断记录保存在: {output_dir}")

    if failure_message is not None:
        raise SystemExit(failure_message)


if __name__ == "__main__":
    main()
