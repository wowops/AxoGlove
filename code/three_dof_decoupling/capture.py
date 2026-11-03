#!/usr/bin/env python3
"""佩戴状态三轴解耦采集；live 入口有显式台架配置和人工确认。"""

from __future__ import annotations

import argparse
import csv
import json
import math
import queue
import random
import re
import statistics
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Any, Callable

from common import (
    ANGLE_TOLERANCE_DEG, CONDITIONS, CONTROL_REPEATS, DOFS, FORMAL_BLOCKS, OTHER_AXES,
    HOLD_DRIFT_LIMIT, MANUAL_POSE_TOLERANCE, POSITION_TOLERANCE, SERVO_ID,
    DataInvalid,
    VOLTAGE_FEEDBACK_MAX_V, VOLTAGE_FEEDBACK_MIN_V,
    build_axis_calibration, endpoint_summary, formal_schedule,
    movement_duration_ms, parse_telemetry, pose_targets, reposition_duration_ms,
    side_relative_deg,
    validate_bench_config,
)


HERE = Path(__file__).resolve().parent
ROM_CODE = HERE.parent / "human_rom_test"
PARTICIPANT = re.compile(r"^P\d{2}$")
SERIAL_FIELDS = ("host_time_ns", "ms", "seq", "st", "aid", "p1", "p2", "p3",
                 "c1", "c2", "c3", "v1", "v2", "v3", "t1", "t2", "t3",
                 "as", "ast", "tgt", "mask", "fault")
FRAME_FIELDS = ("host_time_ns", "frame", "tracker", "candidates", "mcp_deg",
                "pip_deg", "h_x", "h_y", "mcp_x", "mcp_y", "pip_x", "pip_y",
                "dip_x", "dip_y")
AXIS_LABELS = {"mcp": "MCP 屈曲", "pip": "PIP 屈曲", "side": "MCP 侧摆"}


class AbortExperiment(RuntimeError):
    pass


def write_json(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding="utf-8")
    temporary.replace(path)


def prepare_axis_directories(run_dir: Path) -> None:
    """为三个主动自由度建立互不混合的数据目录。"""
    for axis in DOFS:
        (run_dir / axis).mkdir(parents=True, exist_ok=True)


def write_axis_trials(run_dir: Path, trials: list[dict], axis: str) -> None:
    """仅把指定主动轴的有效/无效试次写入其独立目录。"""
    if axis not in DOFS:
        raise DataInvalid(f"未知主动自由度：{axis}")
    write_json(run_dir / axis / "trials.json",
               [item for item in trials if item.get("dof") == axis])


def ask_yes_no(prompt: str, input_fn=input) -> bool:
    while True:
        answer = input_fn(f"{prompt} [y/n]：").strip().lower()
        if answer == "y":
            return True
        if answer == "n":
            return False
        print("请输入 y 或 n。")


def load_bench_config(path: Path) -> dict[str, Any]:
    """在打开串口前读取台架配置，并把常见文件错误转为可操作的中文提示。"""
    try:
        text = path.read_text(encoding="utf-8")
    except FileNotFoundError as exc:
        raise DataInvalid(
            f"找不到台架配置文件：{path}\n"
            "请先在实验目录执行：\n"
            "  Copy-Item .\\bench_config.example.json .\\bench_config.local.json\n"
            "然后填写真实台架验证结果；不要直接使用模板值进行佩戴实验。"
        ) from exc
    except OSError as exc:
        raise DataInvalid(f"无法读取台架配置文件 {path}：{exc}") from exc
    try:
        config = json.loads(text)
    except json.JSONDecodeError as exc:
        raise DataInvalid(
            f"台架配置不是有效 JSON：{path}（第 {exc.lineno} 行，第 {exc.colno} 列）"
        ) from exc
    if not isinstance(config, dict):
        raise DataInvalid(f"台架配置顶层必须是 JSON 对象：{path}")
    return config


def validate_startup_voltage(frame: dict[str, int]) -> None:
    """扭矩仍关闭时核对三轴电压反馈是否处于预设容差范围。"""
    minimum_raw = round(VOLTAGE_FEEDBACK_MIN_V * 10)
    maximum_raw = round(VOLTAGE_FEEDBACK_MAX_V * 10)
    for servo_id in SERVO_ID.values():
        raw = frame.get(f"v{servo_id}")
        if raw is None or raw < minimum_raw or raw > maximum_raw:
            shown = "缺失" if raw is None else f"{raw / 10:.1f} V"
            raise DataInvalid(
                f"ID{servo_id} 电压反馈为 {shown}；允许范围为 "
                f"{VOLTAGE_FEEDBACK_MIN_V:.1f}–{VOLTAGE_FEEDBACK_MAX_V:.1f} V"
            )


def draw_marker_overlay(frame, points, candidates, search_roi, rom, cv2):
    """复制一帧并叠加与 human_rom_test 一致的圆片、骨段和搜索框。"""
    display = frame.copy()
    rom.draw_marker_skeleton(display, points, cv2)
    for candidate in candidates:
        center = tuple(int(round(value)) for value in candidate.center)
        cv2.circle(display, center, 10, (255, 255, 0), 1)
    if search_roi is not None:
        x, y, width, height = search_roi
        cv2.rectangle(display, (x, y), (x + width, y + height), (0, 255, 0), 2)
    return display


def draw_angle_overlay(frame, angles: dict[str, float | None],
                       guide: dict[str, Any], cv2):
    """把真实关节角及舵机编码角写入实时画面和标注录像。"""
    display = frame.copy()
    targets = guide.get("targets", {})
    tolerances = guide.get("tolerances", ANGLE_TOLERANCE_DEG)
    motor_targets = guide.get("motor_targets_raw", {})
    motor_actual = guide.get("motor_actual_raw", {})
    motor_tolerance = int(guide.get("motor_tolerance_counts", POSITION_TOLERANCE))
    active = guide.get("active")
    phase = str(guide.get("phase", "MONITOR"))
    height, width = display.shape[:2]
    panel_top = max(0, height - 196)
    cv2.rectangle(display, (0, panel_top), (width - 1, height - 1),
                  (20, 20, 20), -1)
    cv2.putText(display, phase[:62], (12, panel_top + 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1)
    cv2.putText(display, "JOINT ANGLES: actual / target deg",
                (12, panel_top + 42), cv2.FONT_HERSHEY_SIMPLEX,
                0.44, (255, 255, 255), 1)
    labels = {"mcp": "MCP", "pip": "PIP", "side": "SIDE"}
    for index, axis in enumerate(DOFS):
        actual = angles.get(axis)
        target = targets.get(axis)
        tolerance = tolerances.get(axis, ANGLE_TOLERANCE_DEG[axis])
        prefix = ">" if axis == active else " "
        if actual is None:
            text_value = f"{prefix}{labels[axis]} actual=--"
            color = (0, 0, 255)
        elif target is None:
            text_value = f"{prefix}{labels[axis]} actual={actual:+.2f} deg"
            color = (0, 220, 255) if axis == active else (230, 230, 230)
        else:
            error = actual - float(target)
            within = abs(error) <= float(tolerance) + 1e-9
            text_value = (f"{prefix}{labels[axis]} actual={actual:+.2f}  "
                          f"target={float(target):+.2f}  err={error:+.2f}  "
                          f"tol=+/-{float(tolerance):.1f}")
            color = (40, 220, 40) if within else (0, 0, 255)
        cv2.putText(display, text_value[:86], (12, panel_top + 61 + index * 19),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.47, color, 1)
    cv2.putText(display, "SERVO ENCODER: raw counts / absolute encoder deg",
                (12, panel_top + 121), cv2.FONT_HERSHEY_SIMPLEX,
                0.44, (255, 255, 255), 1)
    for index, axis in enumerate(DOFS):
        actual_raw = motor_actual.get(axis)
        target_raw = motor_targets.get(axis)
        prefix = ">" if axis == active else " "
        if actual_raw is None:
            text_value = f"{prefix}{labels[axis]} MOTOR current=--"
            color = (0, 0, 255)
        elif target_raw is None:
            actual_deg = float(actual_raw) * 360.0 / 4096.0
            text_value = (f"{prefix}{labels[axis]} MOTOR current={int(actual_raw)} "
                          f"({actual_deg:.2f} deg)")
            color = (0, 220, 255) if axis == active else (230, 230, 230)
        else:
            actual_raw = int(actual_raw)
            target_raw = int(target_raw)
            error_raw = actual_raw - target_raw
            actual_deg = actual_raw * 360.0 / 4096.0
            target_deg = target_raw * 360.0 / 4096.0
            error_deg = error_raw * 360.0 / 4096.0
            within = abs(error_raw) <= motor_tolerance
            text_value = (
                f"{prefix}{labels[axis]} MOTOR cur={actual_raw}({actual_deg:.2f}) "
                f"tgt={target_raw}({target_deg:.2f}) "
                f"err={error_raw:+d}({error_deg:+.2f} deg) tol=+/-{motor_tolerance}"
            )
            color = (40, 220, 40) if within else (0, 0, 255)
        cv2.putText(display, text_value[:112], (12, panel_top + 143 + index * 19),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, color, 1)
    return display


def choose_next_axis(remaining: list[str], completed: list[str], input_fn=input) -> str | None:
    """三轴断扭矩时使用的终端菜单；返回 None 表示保存并正常结束。"""
    if not remaining:
        return None
    print("\n三轴零位与测试位置计算已完成，当前处于三轴断扭矩状态。")
    if completed:
        names = "、".join(AXIS_LABELS[axis] for axis in completed)
        print(f"已完成并保存：{names}")
        if not ask_yes_no("是否继续测试其他自由度？", input_fn):
            return None
        if len(remaining) == 1:
            print(f"将继续测试唯一剩余自由度：{AXIS_LABELS[remaining[0]]}")
            return remaining[0]
    else:
        print("请选择本次首先测试的解耦自由度：")
    for index, axis in enumerate(remaining, start=1):
        print(f"  {index}. {AXIS_LABELS[axis]} ({axis})")
    print("  0. 保存当前结果并结束")
    choices = {str(index): axis for index, axis in enumerate(remaining, start=1)}
    while True:
        answer = input_fn("请输入编号：").strip()
        if answer == "0":
            return None
        if answer in choices:
            return choices[answer]
        print("输入无效，请按当前菜单输入数字编号。")


def import_vision():
    if str(ROM_CODE) not in sys.path:
        sys.path.insert(0, str(ROM_CODE))
    import rom_capture  # type: ignore[import-not-found]
    import cv2  # type: ignore[import-not-found]
    import numpy as np  # type: ignore[import-not-found]
    return rom_capture, cv2, np


class SerialRecorder:
    """独立线程保持心跳，所有 T 帧用主机单调时钟标记并原样保存。"""

    def __init__(self, port_name: str, run_dir: Path, serial_factory=None):
        self.port_name = port_name
        self.run_dir = run_dir
        self.serial_factory = serial_factory
        self.port = None
        self.thread: threading.Thread | None = None
        self.running = threading.Event()
        self.active_expected = False
        self.error: str | None = None
        self.lock = threading.Lock()
        self.write_lock = threading.Lock()
        self.frames: deque[dict[str, int]] = deque(maxlen=6000)
        self.replies: queue.Queue[str] = queue.Queue()
        self.latest_ns = 0
        self.banner_seen = False
        self.detected: set[int] = set()
        self.sensor_check: Callable[[], str | None] | None = None
        self.telemetry_file = None
        self.raw_file = None

    def start(self) -> None:
        if self.serial_factory is None:
            import serial  # type: ignore[import-not-found]
            self.serial_factory = serial.Serial
        self.port = self.serial_factory(self.port_name, 115200, timeout=0.05)
        self.telemetry_file = (self.run_dir / "telemetry.csv").open("w", newline="", encoding="utf-8")
        self.raw_file = (self.run_dir / "serial_raw.log").open("w", encoding="utf-8")
        self.writer = csv.DictWriter(self.telemetry_file, fieldnames=SERIAL_FIELDS)
        self.writer.writeheader()
        self.running.set()
        self.thread = threading.Thread(target=self._read_loop, name="serial-recorder", daemon=True)
        self.thread.start()

    def _send_raw(self, command: str) -> None:
        if self.port is None:
            raise AbortExperiment("串口未打开")
        with self.write_lock:
            self.port.write((command + "\n").encode("ascii"))

    def send(self, command: str) -> None:
        self.raise_if_unsafe()
        self._send_raw(command)

    def emergency(self, reason: str) -> None:
        if self.error is None:
            self.error = reason
        try:
            self._send_raw("x")
        except Exception:
            pass
        self.active_expected = False

    def _read_loop(self) -> None:
        last_heartbeat = 0.0
        while self.running.is_set():
            try:
                now = time.monotonic()
                if (self.banner_seen and self.detected == {1, 2, 3} and
                    self.latest_ns and now - last_heartbeat >= 0.1):
                    self._send_raw("k")
                    last_heartbeat = now
                raw = self.port.readline() if self.port is not None else b""
                if raw:
                    received_ns = time.monotonic_ns()
                    line = raw.decode("utf-8", errors="replace").strip()
                    if line == "Mglove three_dof_decoupling v8":
                        self.banner_seen = True
                    if line.startswith("INFO servo id="):
                        match = re.fullmatch(r"INFO servo id=(\d+) detected=1", line)
                        if match:
                            self.detected.add(int(match.group(1)))
                    assert self.raw_file is not None
                    self.raw_file.write(f"{received_ns} {line}\n")
                    self.raw_file.flush()
                    parsed = parse_telemetry(line)
                    if parsed is not None:
                        parsed["host_time_ns"] = received_ns
                        with self.lock:
                            self.frames.append(parsed)
                            self.latest_ns = received_ns
                        self.writer.writerow(parsed)
                        assert self.telemetry_file is not None
                        self.telemetry_file.flush()
                        if parsed["fault"] != 0 or parsed["st"] == 7:
                            self.emergency(f"固件故障 fault={parsed['fault']}")
                        elif self.active_expected and parsed["st"] == 0:
                            self.emergency("保持/运动中固件意外回到断扭矩状态")
                    elif line.startswith(("OK ", "ERR ", "FAULT ")):
                        self.replies.put(line)
                        if line.startswith("FAULT "):
                            self.emergency(line)
                if self.active_expected and self.latest_ns and time.monotonic_ns() - self.latest_ns > 300_000_000:
                    self.emergency("运动/保持期间遥测超过 300 ms 未刷新")
                if self.active_expected and self.sensor_check is not None:
                    reason = self.sensor_check()
                    if reason:
                        self.emergency(reason)
            except Exception as exc:
                self.emergency(f"串口采集失败: {exc}")
                self.running.clear()

    def raise_if_unsafe(self) -> None:
        if self.error:
            raise AbortExperiment(self.error)

    def latest(self, *, max_age_s: float = 0.3) -> dict[str, int]:
        self.raise_if_unsafe()
        with self.lock:
            item = dict(self.frames[-1]) if self.frames else None
        if item is None or time.monotonic_ns() - item["host_time_ns"] > max_age_s * 1e9:
            raise AbortExperiment("缺少连续新鲜的三轴遥测")
        if item["fault"] != 0 or item["st"] == 7:
            self.emergency(f"固件故障 fault={item['fault']}")
            raise AbortExperiment(self.error or "固件故障")
        if any(item[f"p{i}"] < 0 for i in (1, 2, 3)) or item["as"] < 0:
            raise AbortExperiment("舵机或 AS5600 反馈缺失")
        return item

    def recent(self, start_ns: int, end_ns: int) -> list[dict[str, int]]:
        with self.lock:
            return [dict(item) for item in self.frames
                    if start_ns <= item["host_time_ns"] <= end_ns]

    def command(self, command: str, acknowledgement: str, timeout_s: float = 3.0,
                *, recoverable_rejection: bool = False) -> None:
        self.raise_if_unsafe()
        while not self.replies.empty():
            try:
                self.replies.get_nowait()
            except queue.Empty:
                break
        self._send_raw(command)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.raise_if_unsafe()
            try:
                response = self.replies.get(timeout=0.05)
            except queue.Empty:
                continue
            if response.startswith(acknowledgement):
                return
            if response.startswith("ERR ") and recoverable_rejection:
                # 固件拒绝配置时会自行回到 IDLE；再显式请求一次断扭矩，
                # 但不要把普通拒绝锁存成永久串口故障，以便重新核对姿态后重试。
                self.torque_off()
                raise DataInvalid(response)
            if response.startswith(("ERR ", "FAULT ")):
                self.emergency(response)
                raise AbortExperiment(response)
        self.emergency(f"命令 {command.split()[0]} 未获固件确认")
        raise AbortExperiment(self.error or "固件命令超时")

    def torque_off(self) -> None:
        self.active_expected = False
        try:
            self._send_raw("x")
        except Exception:
            pass

    def close(self) -> None:
        self.torque_off()
        self.running.clear()
        if self.thread is not None:
            self.thread.join(timeout=1.0)
        if self.port is not None:
            self.port.close()
        if self.telemetry_file is not None:
            self.telemetry_file.close()
        if self.raw_file is not None:
            self.raw_file.close()


class CameraRecorder:
    """沿用 human_rom_test 的同色圆片检测和 H/MCP/PIP/DIP 身份追踪。"""

    def __init__(self, run_dir: Path, args: argparse.Namespace):
        self.run_dir = run_dir
        self.args = args
        self.rom, self.cv2, self.np = import_vision()
        self.cap = None
        self.video = None
        self.annotated_video = None
        self.file = None
        self.thread: threading.Thread | None = None
        self.running = threading.Event()
        self.lock = threading.Lock()
        self.capture_lock = threading.Lock()
        self.samples: deque[dict[str, Any]] = deque(maxlen=6000)
        self.latest_frame = None
        self.latest_sample: dict[str, Any] | None = None
        self.latest_valid_ns = 0
        self.init_requested = False
        self.angle_guide: dict[str, Any] = {
            "phase": "INITIAL ZERO", "targets": {}, "motor_targets_raw": {}}
        self.error: str | None = None
        self.tracker = self.rom.JointMarkerTracker(order=args.marker_order)
        self.roi = self.rom.MarkerROIController()
        self.hsv = self.rom.load_hsv_config(args.hsv_config)

    def start(self) -> None:
        backend = self.cv2.CAP_DSHOW if self.args.camera_backend == "dshow" else self.cv2.CAP_ANY
        self.cap = self.cv2.VideoCapture(self.args.camera, backend)
        if not self.cap.isOpened():
            raise AbortExperiment("摄像头无法打开")
        self.cap.set(self.cv2.CAP_PROP_FRAME_WIDTH, self.args.width)
        self.cap.set(self.cv2.CAP_PROP_FRAME_HEIGHT, self.args.height)
        self.cap.set(self.cv2.CAP_PROP_FPS, self.args.fps)
        self.file = (self.run_dir / "frames.csv").open("w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self.file, fieldnames=FRAME_FIELDS)
        self.writer.writeheader()
        if self.args.record_video:
            actual_width = int(self.cap.get(self.cv2.CAP_PROP_FRAME_WIDTH))
            actual_height = int(self.cap.get(self.cv2.CAP_PROP_FRAME_HEIGHT))
            self.video = self.cv2.VideoWriter(
                str(self.run_dir / "raw_video.mp4"), self.cv2.VideoWriter_fourcc(*"mp4v"),
                self.args.fps, (actual_width, actual_height))
            if not self.video.isOpened():
                raise AbortExperiment("原始视频文件无法创建")
            self.annotated_video = self.cv2.VideoWriter(
                str(self.run_dir / "annotated_video.mp4"),
                self.cv2.VideoWriter_fourcc(*"mp4v"), self.args.fps,
                (actual_width, actual_height))
            if not self.annotated_video.isOpened():
                raise AbortExperiment("标注视频文件无法创建")
        self.running.set()
        self.thread = threading.Thread(target=self._read_loop, name="marker-camera", daemon=True)
        self.thread.start()

    def _read_loop(self) -> None:
        number = 0
        while self.running.is_set():
            try:
                with self.capture_lock:
                    ok, frame = self.cap.read()
                if not ok:
                    self.error = "相机帧读取失败"
                    self.running.clear()
                    return
                number += 1
                timestamp = time.monotonic_ns()
                if self.video is not None:
                    self.video.write(frame)
                if not self.roi.ready:
                    self.roi.use_full_frame(frame.shape[1], frame.shape[0])
                with self.lock:
                    reinitialize = self.init_requested
                detection_roi = self.roi.fixed_roi if reinitialize else self.roi.search_roi
                candidates, _ = self.rom.detect_marker_candidates(
                    frame, self.hsv["marker"], self.rom.DEFAULT_MIN_MARKER_AREA,
                    self.rom.DEFAULT_MAX_MARKER_AREA,
                    self.rom.DEFAULT_MIN_MARKER_CIRCULARITY,
                    self.cv2, self.np, detection_roi)
                if reinitialize:
                    with self.lock:
                        self.tracker.reset()
                        self.tracker.initialize(candidates)
                        self.roi.reset_to_fixed()
                        self.init_requested = False
                points = self.tracker.update(candidates) if self.tracker.initialized else None
                if points is None:
                    self.roi.tracking_failure()
                else:
                    self.roi.tracking_success(points)
                angle_mcp = angle_pip = None
                if points is not None:
                    angles = self.rom.landmark_flexion_angles({
                        "wrist": points["h"], "mcp": points["mcp"],
                        "pip": points["pip"], "dip": points["dip"]})
                    angle_mcp = self.args.mcp_sign * angles["mcp_raw_deg"]
                    angle_pip = self.args.pip_sign * angles["pip_raw_deg"]
                sample: dict[str, Any] = {
                    "host_time_ns": timestamp, "frame": number,
                    "tracker": self.tracker.state, "candidates": len(candidates),
                    "mcp_deg": angle_mcp, "pip_deg": angle_pip,
                }
                for name in ("h", "mcp", "pip", "dip"):
                    point = points.get(name) if points else None
                    sample[f"{name}_x"] = point[0] if point else ""
                    sample[f"{name}_y"] = point[1] if point else ""
                with self.lock:
                    angle_guide = dict(self.angle_guide)
                    angle_guide["targets"] = dict(self.angle_guide.get("targets", {}))
                    angle_guide["motor_targets_raw"] = dict(
                        self.angle_guide.get("motor_targets_raw", {}))
                    angle_guide["motor_actual_raw"] = dict(
                        self.angle_guide.get("motor_actual_raw", {}))
                display = draw_marker_overlay(
                    frame, points, candidates, self.roi.search_roi,
                    self.rom, self.cv2)
                display = draw_angle_overlay(
                    display,
                    {"mcp": angle_mcp, "pip": angle_pip,
                     "side": angle_guide.get("side_deg")},
                    angle_guide, self.cv2)
                if self.annotated_video is not None:
                    self.annotated_video.write(display)
                self.writer.writerow({key: "" if value is None else value
                                      for key, value in sample.items()})
                self.file.flush()
                with self.lock:
                    self.samples.append(sample)
                    self.latest_sample = sample
                    self.latest_frame = display
                    if points is not None:
                        self.latest_valid_ns = timestamp
            except Exception as exc:
                self.error = f"相机处理失败: {exc}"
                self.running.clear()
                return

    def initialize_markers(self) -> None:
        with self.lock:
            self.init_requested = True
            self.latest_valid_ns = 0

    def initialized(self) -> bool:
        with self.lock:
            return self.tracker.initialized

    def recent(self, start_ns: int, end_ns: int) -> list[dict[str, Any]]:
        with self.lock:
            return [dict(item) for item in self.samples
                    if start_ns <= item["host_time_ns"] <= end_ns]

    def latest(self) -> dict[str, Any] | None:
        with self.lock:
            return dict(self.latest_sample) if self.latest_sample is not None else None

    def set_angle_guide(self, guide: dict[str, Any]) -> None:
        with self.lock:
            self.angle_guide = dict(guide)
            self.angle_guide["targets"] = dict(guide.get("targets", {}))
            self.angle_guide["motor_targets_raw"] = dict(
                guide.get("motor_targets_raw", {}))
            self.angle_guide["motor_actual_raw"] = dict(
                guide.get("motor_actual_raw", {}))
            self.angle_guide["tolerances"] = dict(
                guide.get("tolerances", ANGLE_TOLERANCE_DEG))

    def open_settings(self) -> bool:
        """在采集线程暂停读帧时打开 DirectShow 驱动属性窗口。"""
        if self.cap is None:
            print("摄像头设置不可用：摄像头尚未打开")
            return False
        with self.capture_lock:
            backend = self.cap.getBackendName().upper()
            if backend != "DSHOW":
                print(
                    "摄像头设置不可用：请在命令中加入 "
                    "--camera-backend dshow 后重新运行"
                )
                return False
            print(
                "正在打开 Windows 摄像头属性；建议关闭自动曝光/自动白平衡，"
                "调整后确认并关闭属性窗口。"
            )
            self.cap.set(self.cv2.CAP_PROP_SETTINGS, 1)
        print("摄像头属性窗口已关闭；请等待圆片重新稳定追踪后再按 y。")
        return True

    def show(self, prompt: str) -> int:
        with self.lock:
            frame = self.latest_frame.copy() if self.latest_frame is not None else None
            sample = dict(self.latest_sample) if self.latest_sample else None
        if frame is None:
            return self.cv2.waitKey(20) & 0xFF
        color = (40, 220, 40) if sample and sample["mcp_deg"] is not None else (0, 0, 255)
        self.cv2.putText(frame, prompt[:80], (15, 35), self.cv2.FONT_HERSHEY_SIMPLEX,
                         0.6, (255, 255, 255), 2)
        if sample:
            status = f"markers={sample['tracker']}"
            self.cv2.putText(frame, status[:100], (15, 65),
                             self.cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        self.cv2.imshow("Mglove: o=settings i=init y=yes n/x/ESC=STOP", frame)
        return self.cv2.waitKey(20) & 0xFF

    def close(self) -> None:
        self.running.clear()
        if self.thread is not None:
            self.thread.join(timeout=2.0)
        if self.cap is not None:
            self.cap.release()
        if self.video is not None:
            self.video.release()
        if self.annotated_video is not None:
            self.annotated_video.release()
        if self.file is not None:
            self.file.close()
        self.cv2.destroyAllWindows()


class LiveSession:
    """一次连接完成零位采集/测试位置计算，并按指定主动轴运行解耦段。"""

    def __init__(self, serial: SerialRecorder, camera: CameraRecorder,
                 bench: dict, run_dir: Path, participant: str, seed: int):
        self.serial = serial
        self.camera = camera
        self.serial.sensor_check = self._camera_safety_reason
        self.bench = bench
        self.run_dir = run_dir
        self.participant = participant
        self.seed = seed
        self.side_zero_raw: int | None = None
        self.anchors: dict[str, int] = {}
        self.zero_angle_targets: dict[str, float] = {}
        self.angle_guide: dict[str, Any] = {
            "phase": "INITIAL ZERO", "active": None, "targets": {},
            "motor_targets_raw": {},
            "tolerances": ANGLE_TOLERANCE_DEG,
        }
        self.calibration: dict[str, dict] = {}
        self.trials: list[dict] = []
        self.events: list[dict] = []

    def _camera_safety_reason(self) -> str | None:
        """相机处理真正失败仍会停机；短暂追踪丢失交给人工重新识别。"""
        return self.camera.error

    def event(self, label: str, **fields: Any) -> None:
        item = {"host_time_ns": time.monotonic_ns(), "event": label, **fields}
        self.events.append(item)
        write_json(self.run_dir / "events.json", self.events)

    def set_angle_guide(self, phase: str, *, active: str | None = None,
                        targets: dict[str, float] | None = None,
                        motor_targets: dict[str, int] | None = None,
                        motor_tolerance_counts: int = POSITION_TOLERANCE) -> None:
        self.angle_guide = {
            "phase": phase, "active": active, "targets": dict(targets or {}),
            "motor_targets_raw": dict(motor_targets or {}),
            "motor_tolerance_counts": motor_tolerance_counts,
            "tolerances": ANGLE_TOLERANCE_DEG,
        }
        self._refresh_camera_guide()

    def _refresh_camera_guide(self) -> None:
        if not hasattr(self.camera, "set_angle_guide"):
            return
        guide = dict(self.angle_guide)
        guide["targets"] = dict(self.angle_guide.get("targets", {}))
        guide["motor_targets_raw"] = dict(
            self.angle_guide.get("motor_targets_raw", {}))
        try:
            frame = self.serial.latest(max_age_s=0.3)
            guide["motor_actual_raw"] = {
                axis: frame[f"p{SERVO_ID[axis]}"] for axis in DOFS}
        except (AbortExperiment, KeyError):
            frame = None
            guide["motor_actual_raw"] = {}
        if self.side_zero_raw is not None and frame is not None:
            try:
                guide["side_deg"] = side_relative_deg(
                    frame["as"], self.side_zero_raw, self.bench.get("side_sign", 1))
            except (DataInvalid, KeyError):
                guide["side_deg"] = None
        else:
            guide["side_deg"] = None
        self.camera.set_angle_guide(guide)

    def current_true_angles(self, axes: tuple[str, ...] = DOFS) -> tuple[dict[str, float], dict[str, int]]:
        """读取新鲜真实角；任何缺失都不能由舵机编码替代。"""
        frame = self.serial.latest(max_age_s=0.3)
        camera_sample = self.camera.latest()
        if camera_sample is None:
            raise DataInvalid("相机尚无角度帧；禁止使用舵机编码器替代")
        if time.monotonic_ns() - int(camera_sample["host_time_ns"]) > 300_000_000:
            raise DataInvalid("相机角度帧超过 300 ms；请恢复追踪后再确认")
        values: dict[str, float | None] = {
            "mcp": camera_sample.get("mcp_deg"),
            "pip": camera_sample.get("pip_deg"),
            "side": (None if self.side_zero_raw is None else side_relative_deg(
                frame["as"], self.side_zero_raw, self.bench.get("side_sign", 1))),
        }
        missing = [axis for axis in axes if values.get(axis) is None]
        if missing:
            raise DataInvalid(
                f"真实角缺失：{','.join(missing)}；请按 i 恢复圆片追踪，禁止编码器回退"
            )
        return {axis: float(values[axis]) for axis in axes}, frame

    def pump(self, prompt: str, *, require_markers: bool = True) -> int:
        self.serial.raise_if_unsafe()
        if self.camera.error:
            self.serial.emergency(self.camera.error)
            raise AbortExperiment(self.camera.error)
        self._refresh_camera_guide()
        key = self.camera.show(prompt)
        if key in (ord("n"), ord("N"), ord("x"), ord("X"), 27):
            self.serial.emergency("操作者急停")
            raise AbortExperiment("操作者急停；请使用物理断电确认安全")
        if key in (ord("i"), ord("I")):
            self.camera.initialize_markers()
            self.event("marker_reinitialize_requested")
            print("已请求重新识别四圆片；请核对 H/MCP/PIP/DIP 标签和黄线，稳定后再按 y。")
        if key in (ord("o"), ord("O")):
            if self.serial.active_expected:
                print("当前正在保持或运动，不能打开摄像头设置；请等三轴断扭矩后再按 o。")
            elif self.camera.open_settings():
                self.event("camera_settings_closed")
        return key

    def confirm(self, prompt: str, *, require_markers: bool = True) -> None:
        """等待人工确认，不限制操作者调整姿态或检查画面的时间。"""
        print(prompt)
        print("摄像头窗口：o 打开摄像头设置，i 初始化四圆片，y 确认，n/x/ESC 断扭矩并退出。")
        while True:
            key = self.pump(prompt, require_markers=require_markers)
            if key in (ord("y"), ord("Y")):
                if require_markers and (
                    not self.camera.initialized() or
                    time.monotonic_ns() - self.camera.latest_valid_ns > 300_000_000
                ):
                    print("四个圆片未稳定追踪，不能确认；请检查画面或按 i 重新初始化。")
                    continue
                self.serial.latest(max_age_s=0.3)
                self.event("operator_confirm", prompt=prompt)
                return

    def confirm_endpoint_capture(self, prompt: str) -> None:
        """到达 q_test 后不限时等待 e；等待期间继续保持安全监测。"""
        print(prompt)
        print("摄像头窗口：e 开始采集 1 秒末端窗口，i 重新识别四圆片，"
              "n/x/ESC 断扭矩并退出。")
        while True:
            key = self.pump(prompt)
            if key not in (ord("e"), ord("E")):
                if key in (ord("y"), ord("Y")):
                    print("此处请按 e 开始末端采集；y 不会启动采集。")
                continue
            if (not self.camera.initialized() or
                    time.monotonic_ns() - self.camera.latest_valid_ns > 300_000_000):
                print("四个圆片未稳定追踪，不能开始采集；请检查画面或按 i 重新初始化。")
                continue
            self.serial.latest(max_age_s=0.3)
            self.event("operator_endpoint_capture_start", prompt=prompt)
            return

    def wait_state(self, expected: int, timeout_s: float, prompt: str) -> dict[str, int]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.pump(prompt)
            frame = self.serial.latest()
            if frame["st"] == expected:
                return frame
        self.serial.emergency(f"等待固件状态 {expected} 超时")
        raise AbortExperiment(self.serial.error or "固件状态超时")

    def rest(self, seconds: float, prompt: str) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.pump(prompt)

    def sample_window(self, dof: str, label: str, delay_s: float = 0.2) -> dict:
        if self.side_zero_raw is None:
            raise AbortExperiment("缺少本次佩戴侧摆零侧 AS5600 读数")
        self.rest(delay_s, f"{label}: 端点缓冲")
        start_ns = time.monotonic_ns()
        self.rest(1.0, f"{label}: 采集 1 秒稳定窗口")
        end_ns = time.monotonic_ns()
        telemetry = self.serial.recent(start_ns, end_ns)
        frames = self.camera.recent(start_ns, end_ns)
        if len(telemetry) < 18 or len(frames) < 26:
            raise DataInvalid("端点 1 秒窗口遥测或摄像头帧率不足")
        valid_markers = sum(item["mcp_deg"] is not None and item["pip_deg"] is not None
                            for item in frames)
        if valid_markers < math.ceil(0.95 * len(frames)):
            raise DataInvalid("端点窗口四圆片有效帧不足 95%")
        if any(item["fault"] != 0 or item["as"] < 0 for item in telemetry):
            raise DataInvalid("端点窗口存在故障或 AS5600 无效帧")
        visual_mcp = [(item["host_time_ns"] / 1e9, item["mcp_deg"])
                      for item in frames if item["mcp_deg"] is not None]
        visual_pip = [(item["host_time_ns"] / 1e9, item["pip_deg"])
                      for item in frames if item["pip_deg"] is not None]
        side_values = [(item["host_time_ns"] / 1e9,
                        side_relative_deg(item["as"], self.side_zero_raw,
                                          self.bench.get("side_sign", 1)))
                       for item in telemetry]
        all_reference = {"mcp": visual_mcp, "pip": visual_pip, "side": side_values}
        reference = all_reference[dof]
        expected_reference = 26 if dof in ("mcp", "pip") else 19
        result = endpoint_summary(
            reference, [item[f"p{SERVO_ID[dof]}"] for item in telemetry],
            dof=dof, expected_count=expected_reference, motor_expected_count=20)
        positions = {axis: int(round(sum(item[f"p{SERVO_ID[axis]}"]
                                          for item in telemetry) / len(telemetry)))
                     for axis in DOFS}
        currents = {axis: math.sqrt(sum(item[f"c{SERVO_ID[axis]}"] ** 2
                                         for item in telemetry) / len(telemetry))
                    for axis in DOFS}
        angles = {axis: (sorted(value for _, value in pairs)[len(pairs) // 2]
                         if pairs else None)
                  for axis, pairs in all_reference.items()}
        return {"angle_deg": result.angle_deg, "motor_raw": result.motor_raw,
                "reference_source": "as5600" if dof == "side" else "camera_markers_2d",
                "sd_deg": result.reference_sd_deg,
                "drift_deg_s": result.drift_deg_s,
                "reference_count": result.reference_count,
                "positions": positions, "current_rms_raw": currents,
                "angles_deg": angles, "start_ns": start_ns, "end_ns": end_ns}

    def initialize(self) -> None:
        while True:
            self.set_angle_guide("INITIAL ZERO: PLACE ALL AXES AT ZERO SIDE")
            self.confirm(
                "上电默认断扭矩。请手动将三轴都放在各自选定的舒适 0 侧，"
                "检查急停、电源和四枚圆片；按 i 初始化后按 y 开始采集 1 秒零位窗口。")
            start_ns = time.monotonic_ns()
            self.rest(1.0, "断扭矩状态下采集三轴零位 1 秒窗口")
            end_ns = time.monotonic_ns()
            camera_frames = self.camera.recent(start_ns, end_ns)
            telemetry = self.serial.recent(start_ns, end_ns)
            try:
                if len(camera_frames) < 26 or sum(
                    item["mcp_deg"] is not None and item["pip_deg"] is not None
                    for item in camera_frames
                ) < math.ceil(0.95 * len(camera_frames)):
                    raise DataInvalid("相机未达到至少 26 fps 或四圆片追踪不稳定")
                if len(telemetry) < 18 or any(
                    item["as"] < 0 or item["fault"] != 0 or
                    item["st"] != 0 or item["mask"] != 0 for item in telemetry
                ):
                    raise DataInvalid("零位窗口遥测不足、传感器无效或未保持三轴断扭矩")
                as_values = [item["as"] for item in telemetry]
                as_base = as_values[0]
                as_unwrapped = [
                    as_base + ((value - as_base + 2048) % 4096 - 2048)
                    for value in as_values]
                candidate_side_zero = int(statistics.median(as_unwrapped)) % 4096
                initial_references = {
                    "mcp": [(item["host_time_ns"] / 1e9, item["mcp_deg"])
                            for item in camera_frames if item["mcp_deg"] is not None],
                    "pip": [(item["host_time_ns"] / 1e9, item["pip_deg"])
                            for item in camera_frames if item["pip_deg"] is not None],
                    "side": [(item["host_time_ns"] / 1e9,
                              side_relative_deg(item["as"], candidate_side_zero,
                                                self.bench.get("side_sign", 1)))
                             for item in telemetry],
                }
                summaries = {
                    dof: endpoint_summary(
                        initial_references[dof],
                        [item[f"p{SERVO_ID[dof]}"] for item in telemetry],
                        dof=dof,
                        expected_count=26 if dof in ("mcp", "pip") else len(telemetry),
                        motor_expected_count=len(telemetry))
                    for dof in DOFS
                }
            except DataInvalid as exc:
                print(f"三轴零位窗口无效：{exc}；请保持零位稳定后重新按 y，本次不终止会话。")
                self.event("zero_window_rejected", reason=str(exc))
                continue
            self.side_zero_raw = candidate_side_zero
            self.anchors = {dof: summaries[dof].motor_raw for dof in DOFS}
            self.zero_angle_targets = {
                "mcp": summaries["mcp"].angle_deg,
                "pip": summaries["pip"].angle_deg,
                "side": summaries["side"].angle_deg,
            }
            self.event("all_zero_anchor", anchors=self.anchors,
                       as_raw=self.side_zero_raw,
                       zero_angle_targets_deg=self.zero_angle_targets)
            print("三轴零位已保存：" + "，".join(
                f"{axis} q0={self.anchors[axis]}，真实角="
                f"{self.zero_angle_targets[axis]:+.2f}°" for axis in DOFS))
            return

    def other_by_id(self, active: str) -> tuple[str, str]:
        others = sorted((axis for axis in DOFS if axis != active), key=SERVO_ID.get)
        return others[0], others[1]

    def verify_pose(self, targets: dict[str, int], *, active: str | None = None) -> dict[str, int]:
        frame = self.serial.latest()
        if frame["st"] != 0 or frame["mask"] != 0:
            raise AbortExperiment("手动设姿时必须三轴断扭矩")
        actual = {axis: frame[f"p{SERVO_ID[axis]}"] for axis in DOFS}
        for axis, target in targets.items():
            if active == axis:
                continue
            if abs(actual[axis] - target) > MANUAL_POSE_TOLERANCE:
                difference = actual[axis] - target
                raise DataInvalid(
                    f"{axis} 手动设姿超差：目标={target}，当前={actual[axis]}，"
                    f"差值={difference:+d} counts（允许 ±{MANUAL_POSE_TOLERANCE}）")
        if active is not None and abs(actual[active] - targets[active]) > MANUAL_POSE_TOLERANCE:
            difference = actual[active] - targets[active]
            raise DataInvalid(
                f"{active} 起点超差：目标 q0={targets[active]}，"
                f"当前={actual[active]}，差值={difference:+d} counts"
                f"（允许 ±{MANUAL_POSE_TOLERANCE}）")
        return actual

    def confirm_motor_targets(self, prompt: str, targets: dict[str, int], *,
                              active: str, phase: str) -> dict[str, int]:
        """断扭矩设姿未到目标时继续等待，不消耗正式段的质量重测次数。"""
        self.set_angle_guide(
            phase, active=active, motor_targets=targets,
            motor_tolerance_counts=MANUAL_POSE_TOLERANCE)
        while True:
            self.confirm(prompt)
            try:
                actual = self.verify_pose(targets, active=active)
            except DataInvalid as exc:
                print(f"舵机设姿尚未完成：{exc}；请按画面继续调整，三轴均变绿后再按 y。"
                      "本次不计入质量重测。")
                self.event("motor_pose_rejected", active=active, phase=phase,
                           targets=targets, reason=str(exc))
                continue
            self.event("motor_pose_confirmed", active=active, phase=phase,
                       targets=targets, actual=actual)
            return actual

    def calibrate(self) -> None:
        self.initialize()
        for active in DOFS:
            config = self.bench["decoupling_positions"][active]
            self.calibration[active] = build_axis_calibration(
                q0=self.anchors[active],
                zero_angle_deg=self.zero_angle_targets[active],
                direction=config["direction"],
                target_amplitude_counts=config["target_amplitude_counts"],
                previous_rom_span_counts=config["previous_rom_span_counts"])
        write_json(self.run_dir / "calibration.json", {
            "schema": 2,
            "definition": "single_zero_plus_bench_config_direction",
            "side_zero_as_raw": self.side_zero_raw,
            "reference_sources": {
                "mcp": "camera_markers_2d", "pip": "camera_markers_2d",
                "side": "as5600_relative_to_side_zero_as_raw",
            },
            "axes": self.calibration,
        })
        print("\n三轴测试位置计算完成：")
        for axis in DOFS:
            item = self.calibration[axis]
            print(f"  {axis}: q0={item['q0']} / direction={item['direction']:+d} / "
                  f"q_test={item['q_test']} / q_limit={item['q_limit']}")
        if not ask_yes_no("确认上述三轴测试位置和安全边界，并继续实验？"):
            raise AbortExperiment("操作者未确认测试位置；已保持三轴断扭矩")
        self.event("calibration_complete", calibration=self.calibration)
        self.set_angle_guide("CALIBRATION COMPLETE: ALL AXES AT Q0",
                             motor_targets=self.anchors)

    def configure_trial_with_retry(self, command: str, targets: dict[str, int],
                                  active: str) -> None:
        """配置阶段的瞬时舵机读取失败可安全重发，不吞掉真实姿态错误。"""
        for config_attempt in range(1, 4):
            try:
                self.serial.command(
                    command, "OK configured", recoverable_rejection=True)
                if config_attempt > 1:
                    print(f"固件配置第 {config_attempt} 次发送成功。")
                return
            except DataInvalid as exc:
                self.wait_state(0, 2.0, "固件拒绝配置后确认三轴断扭矩")
                try:
                    actual = self.verify_pose(targets, active=active)
                except DataInvalid as pose_exc:
                    raise DataInvalid(
                        f"固件拒绝配置后姿态已变化：{pose_exc}") from exc
                self.event(
                    "trial_config_rejected", dof=active,
                    config_attempt=config_attempt, targets=targets,
                    actual=actual, response=str(exc))
                if config_attempt >= 3:
                    raise DataInvalid(
                        "三轴姿态仍在容差内，但固件连续三次拒绝 c 配置；"
                        "可能存在舵机瞬时通信或反馈读取问题") from exc
                print(
                    f"固件第 {config_attempt} 次配置读取失败，但三轴仍在目标容差内；"
                    "保持三轴断扭矩，正在自动重试。")

    def auto_position_for_trial(self, active: str, kind: str, repeat: int,
                                targets: dict[str, int], duration_ms: int) -> None:
        """经一次人工确认后，让三轴同步缓慢到达该段起始姿态。"""
        frame = self.serial.latest()
        if frame["st"] != 0 or frame["mask"] != 0:
            raise AbortExperiment("自动设姿只能从三轴断扭矩状态开始")
        current = {axis: frame[f"p{SERVO_ID[axis]}"] for axis in DOFS}
        bounds: dict[str, tuple[int, int]] = {}
        for axis in DOFS:
            low, high = sorted((int(self.calibration[axis]["q0"]),
                                int(self.calibration[axis]["q_limit"])))
            bounds[axis] = (low, high)
            if not low <= targets[axis] <= high:
                raise AbortExperiment(f"{axis} 自动设姿目标超出本次安全包络")
            if current[axis] < low - POSITION_TOLERANCE or current[axis] > high + POSITION_TOLERANCE:
                raise DataInvalid(
                    f"{axis} 当前编码 {current[axis]} 已超出自动设姿安全包络 "
                    f"{low}..{high}（仅容许边界外 {POSITION_TOLERANCE} counts）")

        condition = tuple("T" if targets[axis] == self.calibration[axis]["q_test"] else "0"
                          for axis in OTHER_AXES[active])
        self.set_angle_guide(
            f"{active.upper()} {kind.upper()} {repeat}: AUTO POSITION READY",
            active=active, motor_targets=targets)
        self.confirm(
            f"{active} {kind} {repeat} 姿态 ({condition[0]},{condition[1]})："
            f"三轴将以受限扭矩同步缓慢自动到达 {targets}，到位后 {active} 会从 q0 "
            "自动运行到 q_test。确认佩戴舒适、运动路径无卡滞并准备好物理断电后，按 y 启动本段。")

        ordered_axes = sorted(DOFS, key=SERVO_ID.get)
        goals = [targets[axis] for axis in ordered_axes]
        envelope = [value for axis in ordered_axes for value in bounds[axis]]
        pose_limits = [int(self.bench["torque_limits"][axis]["hold"])
                       for axis in ordered_axes]
        speed = int(self.bench["speed_limit_counts_s"])
        command = "p " + " ".join(str(value) for value in (
            *goals, *envelope, duration_ms, *pose_limits, speed))
        self.serial.command(command, "OK pose_running", recoverable_rejection=True)
        self.serial.active_expected = True
        self.event("auto_pose_started", active=active, kind=kind, repeat=repeat,
                   current=current, targets=targets, duration_ms=duration_ms,
                   torque_limits=pose_limits)
        self.set_angle_guide(
            f"{active.upper()} {kind.upper()} {repeat}: AUTO POSITIONING",
            active=active, motor_targets=targets)
        reached = self.wait_state(
            12, duration_ms / 1000 + 8.0,
            f"{active} {kind} {repeat}：三轴正在自动设姿")
        actual = {axis: reached[f"p{SERVO_ID[axis]}"] for axis in DOFS}
        for axis in DOFS:
            if abs(actual[axis] - targets[axis]) > POSITION_TOLERANCE:
                raise DataInvalid(
                    f"{axis} 自动设姿未到目标：目标={targets[axis]}，当前={actual[axis]}")
        self.event("auto_pose_complete", active=active, kind=kind, repeat=repeat,
                   targets=targets, actual=actual)

    def run_trial(self, active: str, kind: str, repeat: int,
                  a_target: int, b_target: int, block: int | None = None,
                  first_condition_exposure: bool = False,
                  condition_group: int | None = None,
                  condition_repeat: int | None = None) -> dict:
        targets = pose_targets(active, self.calibration, a_target, b_target)
        attempt = 0
        while attempt < 2:
            self.serial.torque_off()
            self.wait_state(0, 2.0, "正式段开始前断扭矩")
            self.confirm_motor_targets(
                f"{active} {kind} {repeat} 姿态 "
                f"({'T' if a_target else '0'},{'T' if b_target else '0'})："
                f"手动将三轴设为 {targets}。"
                "相机画面 MOTOR 区会显示当前/目标编码及误差；"
                f"三轴进入目标 ±{MANUAL_POSE_TOLERANCE} counts并变绿后按 y。",
                targets, active=active,
                phase=f"{active.upper()} {kind.upper()} {repeat}: MANUAL SERVO POSE")
            attempt += 1
            try:
                q = self.calibration[active]
                first, second = self.other_by_id(active)
                limits = self.bench["torque_limits"]
                active_limit = limits[active]["active"]
                hold_limit = min(limits[first]["hold"], limits[second]["hold"])
                speed = int(self.bench["speed_limit_counts_s"])
                duration = movement_duration_ms(q["q0"], q["q_test"], speed)
                command = (f"c {SERVO_ID[active]} {q['q0']} {q['q_test']} {q['q_limit']} "
                           f"{targets[first]} {targets[second]} {duration} "
                           f"{active_limit} {hold_limit} {speed}")
                self.configure_trial_with_retry(command, targets, active)
                self.wait_state(2, 1.0, "人工设姿已配置，三轴仍断扭矩")
                self.confirm(
                    f"即将对佩戴中的 {active} 使能受限扭矩；"
                    "确认没有牵拉或卡滞，按 y。")
                self.serial.command("a", "OK armed", recoverable_rejection=True)
                self.serial.active_expected = True
                self.wait_state(3, 1.0, "已在人工设定位置使能三轴")
                start = self.sample_window(active, f"{active} 运动起点", delay_s=0.0)
                self.confirm(
                    f"最后确认：{active} 将在 {duration/1000:.1f}s 内单程运动到 "
                    f"q_test={q['q_test']}；按 y 启动。")
                move_targets = dict(targets)
                move_targets[active] = q["q_test"]
                self.set_angle_guide(
                    f"{active.upper()} {kind.upper()} {repeat}: MOTOR MOVE TO Q_TEST",
                    active=active, motor_targets=move_targets)
                self.serial.command(
                    "g", "OK running", recoverable_rejection=True)
                move_start_ns = time.monotonic_ns()
                self.wait_state(6, duration / 1000 + 8.0, f"{active} 单程运动中")
                move_done_ns = time.monotonic_ns()
                self.set_angle_guide(
                    f"{active.upper()} AT Q_TEST: PRESS E TO CAPTURE 1S",
                    active=active, motor_targets=move_targets)
                self.confirm_endpoint_capture(
                    f"{active} 已到达 q_test={q['q_test']} 并保持。确认手指和圆片稳定后，"
                    "在相机窗口按 e 开始采集 1 秒末端真实角。")
                self.set_angle_guide(
                    f"{active.upper()} Q_TEST: CAPTURING ENDPOINT 1S",
                    active=active, motor_targets=move_targets)
                end = self.sample_window(active, f"{active} 测试位置末端", delay_s=0.0)
                movement = self.serial.recent(move_start_ns, move_done_ns)
                if not movement or abs(end["motor_raw"] - q["q_test"]) > POSITION_TOLERANCE:
                    raise DataInvalid(
                        f"主动轴未稳定到共同 q_test±{POSITION_TOLERANCE} counts")
                for held in (first, second):
                    if (abs(end["positions"][held] - start["positions"][held]) >
                            HOLD_DRIFT_LIMIT):
                        raise DataInvalid(
                            f"保持轴 {held} 编码漂移超过 {HOLD_DRIFT_LIMIT} counts")
                current_rms = {axis: math.sqrt(sum(item[f"c{SERVO_ID[axis]}"] ** 2
                                                   for item in movement) / len(movement))
                               for axis in DOFS}
                record = {"dof": active, "kind": kind, "repeat": repeat,
                          "block": block, "a_target": a_target, "b_target": b_target,
                          "condition_group": condition_group,
                          "condition_repeat": condition_repeat,
                          "first_condition_exposure": first_condition_exposure,
                          "attempt": attempt, "valid": True,
                          "q0": q["q0"], "q_test": q["q_test"],
                          "q_limit": q["q_limit"],
                          "duration_ms": duration,
                          "manual_pose_tolerance_counts": MANUAL_POSE_TOLERANCE,
                          "start": start, "end": end,
                          "movement_current_rms_raw": current_rms}
                self.trials.append(record)
                self.event("trial_valid", dof=active, kind=kind,
                           repeat=repeat, block=block,
                           a_target=a_target, b_target=b_target,
                           first_condition_exposure=first_condition_exposure)
                write_axis_trials(self.run_dir, self.trials, active)
                return record
            except DataInvalid as exc:
                self.trials.append({"dof": active, "kind": kind, "repeat": repeat,
                                    "block": block, "a_target": a_target,
                                    "b_target": b_target,
                                    "condition_group": condition_group,
                                    "condition_repeat": condition_repeat,
                                    "first_condition_exposure": first_condition_exposure,
                                    "attempt": attempt, "valid": False, "reason": str(exc)})
                self.event("trial_invalid", dof=active, kind=kind,
                           repeat=repeat, attempt=attempt, reason=str(exc))
                write_axis_trials(self.run_dir, self.trials, active)
                print(f"本次段无效：{exc}；断扭矩后最多重测一次。")
            finally:
                self.serial.torque_off()
                self.wait_state(0, 2.0, "段结束，确认三轴断扭矩")
                self.set_angle_guide(
                    f"{active.upper()} {kind.upper()} {repeat}: TORQUE OFF",
                    active=active)
        raise AbortExperiment(f"{active} {kind} 连续两次质量无效，终止本次参与者实验")

    def run_axis(self, active: str) -> None:
        if active not in DOFS:
            raise DataInvalid(f"未知主动自由度：{active}")
        if set(self.calibration) != set(DOFS):
            raise DataInvalid("必须先完成三轴零位采集和测试位置计算")
        for repeat in range(1, CONTROL_REPEATS + 1):
            self.run_trial(active, "control", repeat, 0, 0,
                           first_condition_exposure=(repeat == 1))
        seen = {(0, 0)}
        schedule = formal_schedule(self.seed + 1009 * SERVO_ID[active])
        write_json(self.run_dir / active / "schedule.json", schedule)
        for index, condition in enumerate(schedule, start=1):
            pair = (condition["a_target"], condition["b_target"])
            first_condition_exposure = pair not in seen
            seen.add(pair)
            self.run_trial(active, "formal", index, *pair,
                           block=condition["block"],
                           condition_group=condition["condition_group"],
                           condition_repeat=condition["condition_repeat"],
                           first_condition_exposure=first_condition_exposure)

    def run(self, axes: tuple[str, ...] = DOFS) -> None:
        """供离线流程测试使用；实物入口在标定后通过菜单逐轴调用 run_axis。"""
        self.calibrate()
        for active in axes:
            self.run_axis(active)


def simulate_run(output: Path, participant: str, seed: int = 23) -> Path:
    """不加载串口、摄像头或固件，生成可复现的完整三轴分析输入。"""
    if not PARTICIPANT.fullmatch(participant):
        raise DataInvalid("参与者必须为 Pxx 匿名编号")
    output.mkdir(parents=True, exist_ok=False)
    prepare_axis_directories(output)
    rng = random.Random(seed)
    zero_raw = {"mcp": 2050, "pip": 2200, "side": 1750}
    zero_angles = {"mcp": 4.0, "pip": 2.0, "side": 0.0}
    target_angles = {"mcp": 28.0, "pip": -29.0, "side": 12.0}
    position_config = {
        "mcp": {"direction": 1, "target_amplitude_counts": 200,
                "previous_rom_span_counts": 312},
        "pip": {"direction": 1, "target_amplitude_counts": 120,
                "previous_rom_span_counts": 250},
        "side": {"direction": 1, "target_amplitude_counts": 120,
                 "previous_rom_span_counts": 252},
    }
    calibration = {
        dof: build_axis_calibration(
            q0=zero_raw[dof], zero_angle_deg=zero_angles[dof],
            **position_config[dof])
        for dof in DOFS}
    records = []
    for dof in DOFS:
        baseline = target_angles[dof]
        a_axis, b_axis = OTHER_AXES[dof]
        schedule = formal_schedule(seed + 1009 * SERVO_ID[dof])
        write_json(output / dof / "schedule.json", schedule)
        conditions = ([{"kind": "control", "repeat": i, "block": None,
                        "a_target": 0, "b_target": 0}
                       for i in range(1, CONTROL_REPEATS + 1)] +
                      [{"kind": "formal", "repeat": i, **condition}
                       for i, condition in enumerate(schedule, start=1)])
        seen_conditions: set[tuple[int, int]] = set()
        for condition in conditions:
            a_target, b_target = condition["a_target"], condition["b_target"]
            pair = (a_target, b_target)
            first_condition_exposure = pair not in seen_conditions
            seen_conditions.add(pair)
            shift = 0.55 * a_target - 0.35 * b_target + 0.15 * a_target * b_target
            start_angle = zero_angles[dof] + 0.2 * a_target + rng.gauss(0, 0.08)
            end_angle = baseline + shift + rng.gauss(0, 0.2)
            targets = pose_targets(dof, calibration, a_target, b_target)
            positions_start = dict(targets)
            positions_end = dict(targets)
            positions_end[dof] = calibration[dof]["q_test"]
            start_angles = dict(zero_angles)
            end_angles = dict(start_angles)
            start_angles[dof] = start_angle
            end_angles[dof] = end_angle
            for axis, target_level in ((a_axis, a_target), (b_axis, b_target)):
                angle = (zero_angles[axis] + target_level *
                         (target_angles[axis] - zero_angles[axis]))
                start_angles[axis] = end_angles[axis] = angle
            q = calibration[dof]
            records.append({**condition, "dof": dof, "attempt": 1,
                            "first_condition_exposure": first_condition_exposure,
                            "valid": True, "q0": q["q0"], "q_test": q["q_test"],
                            "q_limit": q["q_limit"],
                            "duration_ms": movement_duration_ms(q["q0"], q["q_test"]),
                            "start": {"angle_deg": start_angle,
                                      "reference_source": "as5600" if dof == "side" else "camera_markers_2d",
                                      "motor_raw": q["q0"], "positions": positions_start,
                                      "angles_deg": start_angles,
                                      "sd_deg": 0.2, "reference_count": 30},
                            "end": {"angle_deg": end_angle,
                                    "reference_source": "as5600" if dof == "side" else "camera_markers_2d",
                                    "motor_raw": q["q_test"], "positions": positions_end,
                                    "angles_deg": end_angles,
                                    "sd_deg": 0.2, "reference_count": 30},
                            "movement_current_rms_raw": {axis: 20.0 + (axis == dof) * 35
                                                         for axis in DOFS}})
    write_json(output / "metadata.json", {"schema": 2, "mode": "simulation",
                                          "participant": participant, "seed": seed,
                                          "capture_status": "complete",
                                          "calibration_status": "complete",
                                          "axis_status": {axis: "complete" for axis in DOFS},
                                          "completed_axes": list(DOFS),
                                          "axis_execution_order": list(DOFS),
                                          "data_layout": "axis_subdirectories_v1"})
    write_json(output / "calibration.json", {
        "schema": 2,
        "definition": "single_zero_plus_bench_config_direction",
        "side_zero_as_raw": zero_raw["side"],
        "reference_sources": {
            "mcp": "camera_markers_2d", "pip": "camera_markers_2d",
            "side": "as5600_relative_to_side_zero_as_raw",
        }, "axes": calibration,
    })
    for dof in DOFS:
        write_axis_trials(output, records, dof)
    from analyze import analyze_run
    analyze_run(output)
    return output


def run_live(args: argparse.Namespace) -> Path:
    if not args.enable_live:
        raise SystemExit("实物运行必须显式提供 --enable-live；离线检查请用 simulate")
    if not PARTICIPANT.fullmatch(args.participant):
        raise SystemExit("参与者编号须为 Pxx")
    if not re.fullmatch(r"COM\d+", args.port, flags=re.IGNORECASE):
        raise SystemExit("必须显式提供具体 Mega 串口，如 COM8；程序不会自动探测 COM 口")
    bench = load_bench_config(args.bench_config)
    validate_bench_config(bench)
    if not bench.get("physical_estop_verified"):
        raise SystemExit("台架配置必须明确确认可用的物理断电/急停")
    for sign in (args.mcp_sign, args.pip_sign, bench.get("side_sign", 1)):
        if sign not in (-1, 1):
            raise SystemExit("关节角正方向只能为 +1 或 -1")
    print("将打开串口，Mega 可能复位。必须已在无人佩戴台架验证方向、限位、"
          "最低有效扭矩、物理断电，并确认当前佩戴无疼痛/卡滞。")
    if not ask_yes_no(f"确认打开 {args.port.upper()} 并开始 {args.participant} 实验？"):
        raise SystemExit("已取消；未打开串口")
    run_dir = args.output / args.participant / datetime.now().strftime("worn_decoupling_%Y%m%d_%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=False)
    prepare_axis_directories(run_dir)
    write_json(run_dir / "test_config.json", {
        "schema": 2, "participant": args.participant, "mode": "live",
        "firmware_protocol": "v8_voltage_5.5_to_7.5V",
        "servo_ids": SERVO_ID,
        "calibration": "single_zero_plus_bench_config_direction",
        "control_repeats": CONTROL_REPEATS, "formal_blocks": FORMAL_BLOCKS,
        "formal_schedule": "four_conditions_random_order_five_consecutive_repeats",
        "conditions": CONDITIONS, "seed": args.seed, "bench_config": bench,
        "camera": {"index": args.camera, "backend": args.camera_backend,
                   "width": args.width, "height": args.height, "fps": args.fps,
                   "hsv_config": str(args.hsv_config), "mcp_sign": args.mcp_sign,
                   "pip_sign": args.pip_sign, "record_video": args.record_video}})
    metadata = {"schema": 2, "mode": "live", "participant": args.participant,
                "firmware_protocol": "v8_voltage_5.5_to_7.5V",
                "capture_status": "started", "calibration_status": "not_started",
                "axis_status": {axis: "not_started" for axis in DOFS},
                "completed_axes": [], "axis_execution_order": [],
                "data_layout": "axis_subdirectories_v1",
                "started_at": datetime.now().isoformat()}
    write_json(run_dir / "metadata.json", metadata)
    camera: CameraRecorder | None = None
    serial: SerialRecorder | None = None
    active_axis: str | None = None
    try:
        camera = CameraRecorder(run_dir, args)
        serial = SerialRecorder(args.port, run_dir)
        camera.start()
        serial.start()  # 仅此处连接用户指定的 COM 口
        deadline = time.monotonic() + 10.0
        voltage_bad_streak = 0
        last_voltage_seq: int | None = None
        while time.monotonic() < deadline:
            serial.raise_if_unsafe()
            try:
                first = serial.latest(max_age_s=0.5)
            except AbortExperiment:
                time.sleep(0.05)
                continue
            if first["st"] != 0 or first["mask"] != 0 or first["fault"] != 0:
                serial.emergency("固件启动未处于三轴断扭矩状态")
                raise AbortExperiment(serial.error or "启动状态错误")
            if first["seq"] == last_voltage_seq:
                time.sleep(0.01)
                continue
            last_voltage_seq = first["seq"]
            try:
                validate_startup_voltage(first)
            except DataInvalid as exc:
                voltage_bad_streak += 1
                if voltage_bad_streak >= 3:
                    raise DataInvalid(f"启动电压反馈连续 3 帧异常：{exc}") from exc
                time.sleep(0.01)
                continue
            voltage_bad_streak = 0
            break
        else:
            raise AbortExperiment("10 秒内未获得完整安全遥测")
        if not serial.banner_seen or serial.detected != {1, 2, 3}:
            raise AbortExperiment("固件版本标识或三个舵机在线状态未确认")
        serial.command("x", "OK torque_off")
        session = LiveSession(serial, camera, bench, run_dir, args.participant, args.seed)
        metadata["calibration_status"] = "in_progress"
        write_json(run_dir / "metadata.json", metadata)
        session.calibrate()
        metadata["calibration_status"] = "complete"
        metadata["calibration_completed_at"] = datetime.now().isoformat()
        write_json(run_dir / "metadata.json", metadata)

        from analyze import analyze_run
        remaining = list(DOFS)
        completed: list[str] = []
        while remaining:
            serial.torque_off()
            session.wait_state(0, 2.0, "自由度选择前确认三轴断扭矩")
            selected = choose_next_axis(remaining, completed)
            if selected is None:
                break
            active_axis = selected
            metadata["axis_status"][selected] = "in_progress"
            metadata["axis_execution_order"].append(selected)
            metadata.setdefault("axis_started_at", {})[selected] = datetime.now().isoformat()
            write_json(run_dir / "metadata.json", metadata)

            session.run_axis(selected)
            metadata["axis_status"][selected] = "complete"
            completed.append(selected)
            metadata["completed_axes"] = list(completed)
            metadata.setdefault("axis_completed_at", {})[selected] = datetime.now().isoformat()
            write_json(run_dir / "metadata.json", metadata)
            active_axis = None
            serial.torque_off()
            session.wait_state(0, 2.0, f"{AXIS_LABELS[selected]} 完成，确认三轴断扭矩")
            result = analyze_run(run_dir)
            print(f"{AXIS_LABELS[selected]} 解耦采集完成，已保存并分析 "
                  f"{len(result['errors'])} 个累计正式角差。")
            remaining.remove(selected)

        metadata["capture_status"] = "complete"
        metadata["end_reason"] = ("all_selected_axes_complete" if not remaining
                                  else "operator_finished_after_calibration")
        metadata["completed_at"] = datetime.now().isoformat()
        write_json(run_dir / "metadata.json", metadata)
        if completed:
            analyze_run(run_dir)
        else:
            print("本次只保存三轴零位与测试位置，未执行解耦运动。")
        return run_dir
    except BaseException as exc:
        if active_axis is not None and metadata["axis_status"].get(active_axis) == "in_progress":
            metadata["axis_status"][active_axis] = "incomplete"
        metadata["capture_status"] = "interrupted"
        metadata["stop_reason"] = str(exc)
        metadata["stopped_at"] = datetime.now().isoformat()
        write_json(run_dir / "metadata.json", metadata)
        if metadata.get("completed_axes"):
            try:
                from analyze import analyze_run
                analyze_run(run_dir)
            except Exception:
                pass
        raise
    finally:
        if serial is not None:
            serial.close()
        if camera is not None:
            camera.close()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Mglove 三自由度佩戴状态解耦实验")
    sub = parser.add_subparsers(dest="command", required=True)
    sim = sub.add_parser("simulate", help="完整三轴合成数据和离线分析；绝不连接硬件")
    sim.add_argument("--participant", default="P01")
    sim.add_argument("--seed", type=int, default=23)
    sim.add_argument("--output", type=Path, required=True)
    live = sub.add_parser("live", help="实物佩戴流程；有台架配置和人工确认才连接")
    live.add_argument("--participant", required=True)
    live.add_argument("--port", required=True)
    live.add_argument("--bench-config", type=Path, required=True)
    live.add_argument("--enable-live", action="store_true")
    live.add_argument("--camera", type=int, required=True)
    live.add_argument("--camera-backend", choices=("auto", "dshow"), default="dshow")
    live.add_argument("--width", type=int, default=640)
    live.add_argument("--height", type=int, default=480)
    live.add_argument("--fps", type=int, default=30)
    live.add_argument("--hsv-config", type=Path, default=ROM_CODE / "hsv_config.json")
    live.add_argument("--marker-order", choices=("left-to-right", "right-to-left"),
                      default="right-to-left")
    live.add_argument("--mcp-sign", type=int, choices=(-1, 1), default=1)
    live.add_argument("--pip-sign", type=int, choices=(-1, 1), default=1)
    live.add_argument("--record-video", action="store_true")
    live.add_argument("--seed", type=int, default=23)
    live.add_argument("--output", type=Path, default=HERE / "data")
    return parser


def main() -> None:
    args = build_parser().parse_args()
    try:
        if args.command == "simulate":
            path = simulate_run(args.output, args.participant, args.seed)
        else:
            path = run_live(args)
    except (DataInvalid, AbortExperiment) as exc:
        raise SystemExit(f"实验未启动或已安全停止：{exc}") from None
    print(f"实验目录：{path}")


if __name__ == "__main__":
    main()
