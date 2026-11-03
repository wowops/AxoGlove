"""纯离线、无摄像头/串口/舵机动作的实验规则与协议测试。"""

from __future__ import annotations

import argparse
import copy
import inspect
import json
import queue
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from pathlib import Path

from analyze import analyze_data, analyze_run, normalize_calibration
from capture import (
    AbortExperiment, CameraRecorder, LiveSession, SerialRecorder, ask_yes_no, choose_next_axis,
    draw_angle_overlay, draw_marker_overlay, import_vision, load_bench_config, run_live, simulate_run,
    validate_startup_voltage,
)
from common import (
    ANGLE_TOLERANCE_DEG, CONDITIONS, DOFS, MANUAL_POSE_TOLERANCE, DataInvalid,
    build_axis_calibration, endpoint_summary, formal_schedule,
    movement_duration_ms, parse_telemetry, pose_targets, reposition_duration_ms,
    side_relative_deg, validate_bench_config,
)


def make_t(st: int = 0, fault: int = 0, seq: int = 1) -> str:
    return (f"T ms=100 seq={seq} st={st} aid=2 p1=1900 p2=2050 p3=1750 "
            f"c1=5 c2=7 c3=6 v1=74 v2=74 v3=74 t1=30 t2=30 t3=30 "
            f"as=3900 ast=32 tgt=2050 mask={3 if st == 1 else 0} fault={fault}")


def read_all_axis_trials(run_dir: Path) -> list[dict]:
    records: list[dict] = []
    for axis in DOFS:
        records.extend(json.loads(
            (run_dir / axis / "trials.json").read_text(encoding="utf-8")))
    return records


class FakePort:
    def __init__(self, *_args, **_kwargs):
        self.incoming: queue.Queue[bytes] = queue.Queue()
        self.writes: list[str] = []
        self.closed = False
        for line in ("Mglove three_dof_decoupling v8", make_t()):
            self.incoming.put((line + "\n").encode())

    def write(self, value: bytes) -> int:
        command = value.decode().strip()
        self.writes.append(command)
        if command == "x":
            self.incoming.put(b"OK torque_off\n")
            self.incoming.put((make_t(st=0, seq=len(self.writes)) + "\n").encode())
        elif command.startswith("h "):
            self.incoming.put(b"OK manual_hold\n")
            self.incoming.put((make_t(st=1, seq=len(self.writes)) + "\n").encode())
        return len(value)

    def readline(self) -> bytes:
        try:
            return self.incoming.get(timeout=0.05)
        except queue.Empty:
            return b""

    def close(self) -> None:
        self.closed = True


class ExperimentRulesTest(unittest.TestCase):
    def test_existing_four_marker_angle_pipeline_with_synthetic_frame(self):
        rom, cv2, np = import_vision()
        frame = np.zeros((220, 260, 3), dtype=np.uint8)
        for point in ((50, 150), (100, 150), (150, 100), (200, 100)):
            cv2.circle(frame, point, 6, (0, 0, 255), -1)
        candidates, _ = rom.detect_marker_candidates(
            frame, rom.DEFAULT_HSV["marker"], rom.DEFAULT_MIN_MARKER_AREA,
            rom.DEFAULT_MAX_MARKER_AREA, rom.DEFAULT_MIN_MARKER_CIRCULARITY,
            cv2, np)
        tracker = rom.JointMarkerTracker(order="left-to-right")
        self.assertTrue(tracker.initialize(candidates)[0])
        points = tracker.update(candidates)
        angles = rom.landmark_flexion_angles({
            "wrist": points["h"], "mcp": points["mcp"],
            "pip": points["pip"], "dip": points["dip"]})
        self.assertAlmostEqual(angles["mcp_raw_deg"], -45.0, delta=1.0)
        self.assertAlmostEqual(angles["pip_raw_deg"], 45.0, delta=1.0)

    def test_marker_overlay_draws_rom_style_skeleton_without_changing_raw_frame(self):
        rom, cv2, np = import_vision()
        frame = np.zeros((220, 260, 3), dtype=np.uint8)
        points = {
            "h": (50.0, 150.0), "mcp": (100.0, 150.0),
            "pip": (150.0, 100.0), "dip": (200.0, 100.0),
        }
        overlay = draw_marker_overlay(frame, points, [], None, rom, cv2)
        self.assertEqual(tuple(overlay[150, 75]), (0, 255, 255))
        self.assertFalse(frame.any())

    def test_angle_overlay_contains_three_live_angles_targets_errors_and_tolerances(self):
        _rom, cv2, np = import_vision()

        class RecordingCV:
            FONT_HERSHEY_SIMPLEX = cv2.FONT_HERSHEY_SIMPLEX

            def __init__(self):
                self.texts = []
                self.colors = []

            def rectangle(self, *args):
                return cv2.rectangle(*args)

            def putText(self, image, text, origin, font, scale, color, thickness):
                self.texts.append(text)
                self.colors.append(color)
                return cv2.putText(image, text, origin, font, scale, color, thickness)

        recorder = RecordingCV()
        frame = np.zeros((240, 640, 3), dtype=np.uint8)
        result = draw_angle_overlay(
            frame, {"mcp": 10.0, "pip": 5.0, "side": -0.2},
            {"phase": "MCP ROM 2/2: REPRODUCE ZERO", "active": "mcp",
             "targets": {"mcp": 10.0, "pip": 2.0, "side": 0.0},
             "motor_actual_raw": {"mcp": 2034, "pip": 2226, "side": 1821},
             "motor_targets_raw": {"mcp": 1938, "pip": 2226, "side": 1821},
             "motor_tolerance_counts": 10,
             "tolerances": ANGLE_TOLERANCE_DEG}, recorder)
        joined = "\n".join(recorder.texts)
        for token in ("MCP", "PIP", "SIDE", "actual=", "target=", "err=", "tol="):
            self.assertIn(token, joined)
        for token in ("SERVO ENCODER", "MOTOR", "cur=2034", "tgt=1938",
                      "err=+96", "+8.44 deg"):
            self.assertIn(token, joined)
        self.assertIn((40, 220, 40), recorder.colors)
        self.assertIn((0, 0, 255), recorder.colors)
        self.assertTrue(result.any())
        source = (Path(__file__).parent / "capture.py").read_text(encoding="utf-8")
        self.assertIn("display = draw_angle_overlay", source)
        self.assertIn("self.annotated_video.write(display)", source)

    def test_camera_settings_only_use_directshow(self):
        class FakeCap:
            def __init__(self, backend):
                self.backend = backend
                self.settings_calls = []

            def getBackendName(self):
                return self.backend

            def set(self, prop, value):
                self.settings_calls.append((prop, value))
                return True

        recorder = CameraRecorder.__new__(CameraRecorder)
        recorder.cv2 = SimpleNamespace(CAP_PROP_SETTINGS=37)
        recorder.capture_lock = threading.Lock()
        recorder.cap = FakeCap("DSHOW")
        self.assertTrue(recorder.open_settings())
        self.assertEqual(recorder.cap.settings_calls, [(37, 1)])
        recorder.cap = FakeCap("MSMF")
        self.assertFalse(recorder.open_settings())
        self.assertEqual(recorder.cap.settings_calls, [])

    def test_configured_direction_and_non_midpoint_targets_support_both_signs(self):
        positive = build_axis_calibration(
            q0=2000, zero_angle_deg=4.0, direction=1,
            target_amplitude_counts=200, previous_rom_span_counts=312)
        negative = build_axis_calibration(
            q0=2000, zero_angle_deg=4.0, direction=-1,
            target_amplitude_counts=120, previous_rom_span_counts=250)
        self.assertEqual((positive["q_test"], positive["q_limit"]), (2200, 2312))
        self.assertEqual((negative["q_test"], negative["q_limit"]), (1880, 1750))
        self.assertEqual(positive["direction_source"], "bench_config_confirmed")

    def test_configured_direction_and_range_are_validated(self):
        for direction in (0, 2):
            with self.assertRaises(DataInvalid):
                build_axis_calibration(
                    q0=2000, zero_angle_deg=0.0, direction=direction,
                    target_amplitude_counts=120, previous_rom_span_counts=250)
        with self.assertRaises(DataInvalid):
            build_axis_calibration(
                q0=4000, zero_angle_deg=0.0, direction=1,
                target_amplitude_counts=200, previous_rom_span_counts=312)

    def test_as5600_wrap(self):
        self.assertAlmostEqual(side_relative_deg(5, 4090), 11 * 360 / 4096)
        self.assertAlmostEqual(side_relative_deg(4090, 5), -11 * 360 / 4096)

    def test_current_true_side_angle_uses_wrap_and_missing_camera_is_rejected(self):
        session = LiveSession.__new__(LiveSession)
        session.side_zero_raw = 4090
        session.bench = {"side_sign": 1}
        session.serial = SimpleNamespace(latest=lambda **_kwargs: {"as": 5})
        now = time.monotonic_ns()
        session.camera = SimpleNamespace(latest=lambda: {
            "host_time_ns": now, "mcp_deg": 4.0, "pip_deg": 3.0})
        actual, _ = session.current_true_angles(("side",))
        self.assertAlmostEqual(actual["side"], 11 * 360 / 4096)
        session.camera = SimpleNamespace(latest=lambda: {
            "host_time_ns": time.monotonic_ns(), "mcp_deg": None, "pip_deg": 3.0})
        with self.assertRaisesRegex(DataInvalid, "禁止编码器回退"):
            session.current_true_angles(("mcp",))

    def test_schedule_groups_five_repeats_of_each_condition(self):
        schedule = formal_schedule(19)
        self.assertEqual(len(schedule), 20)
        self.assertEqual(schedule, formal_schedule(19))
        chunks = [schedule[index:index + 5] for index in range(0, 20, 5)]
        self.assertEqual(
            {tuple((row["a_target"], row["b_target"]) for row in chunk)
             for chunk in chunks},
            {tuple([condition] * 5) for condition in CONDITIONS})
        for group, chunk in enumerate(chunks, start=1):
            self.assertEqual([row["condition_group"] for row in chunk], [group] * 5)
            self.assertEqual([row["condition_repeat"] for row in chunk], list(range(1, 6)))
        for block in range(1, 6):
            self.assertEqual({(row["a_target"], row["b_target"])
                              for row in schedule if row["block"] == block}, set(CONDITIONS))

    def test_live_plan_has_no_manual_dynamic_preflight(self):
        with tempfile.TemporaryDirectory() as directory:
            session = LiveSession.__new__(LiveSession)
            session.seed = 23
            session.run_dir = Path(directory)
            session.calibration = {
                axis: {"q0": 1000, "q_test": 1100, "q_limit": 1200}
                for axis in DOFS}
            calls = []
            session.calibrate = lambda: None
            session.run_trial = lambda active, kind, repeat, a_target, b_target, **kwargs: calls.append({
                "dof": active, "kind": kind, "repeat": repeat,
                "a_target": a_target, "b_target": b_target, **kwargs})

            session.run()

        self.assertFalse(hasattr(LiveSession, "manual_range_preflight"))
        self.assertFalse(hasattr(LiveSession, "identify_direction"))
        self.assertEqual(len(calls), 69)
        for dof in DOFS:
            axis_calls = [item for item in calls if item["dof"] == dof]
            self.assertEqual(len(axis_calls), 23)
            first_exposures = [item for item in axis_calls
                               if item["first_condition_exposure"]]
            self.assertEqual(len(first_exposures), 4)
            self.assertEqual({(item["a_target"], item["b_target"])
                              for item in first_exposures}, set(CONDITIONS))

    def test_axis_selection_menu_only_accepts_remaining_axes(self):
        answers = iter(["bad", "y", "2"])
        selected = choose_next_axis(["pip", "side"], ["mcp"],
                                    input_fn=lambda _prompt: next(answers))
        self.assertEqual(selected, "side")
        self.assertIsNone(choose_next_axis(["pip"], ["mcp"],
                                           input_fn=lambda _prompt: "n"))
        self.assertEqual(choose_next_axis(list(DOFS), [],
                                          input_fn=lambda _prompt: "2"), "pip")

    def test_yes_no_confirmation_requires_single_letter(self):
        answers = iter(["yes", "Y"])
        self.assertTrue(ask_yes_no("confirm", input_fn=lambda _prompt: next(answers)))
        self.assertFalse(ask_yes_no("confirm", input_fn=lambda _prompt: "n"))

    def test_endpoint_capture_waits_for_e_and_does_not_accept_y(self):
        session = LiveSession.__new__(LiveSession)
        keys = iter([ord("y"), ord("e")])
        events = []
        latest_calls = []
        session.pump = lambda _prompt: next(keys)
        session.camera = SimpleNamespace(
            initialized=lambda: True, latest_valid_ns=time.monotonic_ns())
        session.serial = SimpleNamespace(
            active_expected=True, error=None,
            latest=lambda **kwargs: latest_calls.append(kwargs) or {"fault": 0},
            emergency=lambda reason: self.fail(f"unexpected emergency: {reason}"))
        session.event = lambda label, **fields: events.append((label, fields))

        session.confirm_endpoint_capture("offline")

        self.assertEqual(latest_calls, [{"max_age_s": 0.3}])
        self.assertEqual([name for name, _ in events],
                         ["operator_endpoint_capture_start"])

    def test_operator_confirmation_and_endpoint_capture_have_no_deadline(self):
        source = (Path(__file__).parent / "capture.py").read_text(encoding="utf-8")
        self.assertNotIn("active_timeout_s", source)
        self.assertNotIn("等待人工确认超时", source)
        self.assertNotIn("末端采集确认超时", source)
        # 取消的是操作者按键倒计时，不是通信或硬件安全看门狗。
        sketch = (Path(__file__).parent / "three_dof_decoupling.ino").read_text(
            encoding="utf-8")
        self.assertIn("HEARTBEAT_TIMEOUT_MS", sketch)

    def test_endpoint_drops_missing_reference(self):
        reference = [(i / 30, 42.0) for i in range(30)]
        motor = [2200] * 20
        endpoint = endpoint_summary(reference, motor, dof="mcp",
                                    expected_count=26, motor_expected_count=20)
        self.assertEqual(endpoint.angle_deg, 42.0)
        with self.assertRaises(DataInvalid):
            endpoint_summary(reference[:15], motor, dof="mcp",
                             expected_count=26, motor_expected_count=20)
        with self.assertRaises(DataInvalid):
            endpoint_summary([(i / 30, 40 + i) for i in range(30)], motor,
                             dof="mcp", expected_count=26, motor_expected_count=20)

    def test_camera_window_rejects_more_than_five_percent_lost_markers(self):
        session = LiveSession.__new__(LiveSession)
        session.side_zero_raw = 0
        session.bench = {"side_sign": 1}
        session.rest = lambda *_args, **_kwargs: None
        serial_rows = [{"host_time_ns": i, "fault": 0, "as": 0,
                        "p1": 1900, "p2": 2200, "p3": 1750,
                        "c1": 1, "c2": 1, "c3": 1} for i in range(20)]
        camera_rows = [{"host_time_ns": i, "mcp_deg": 30.0 if i < 27 else None,
                        "pip_deg": 20.0 if i < 27 else None} for i in range(30)]
        session.serial = SimpleNamespace(recent=lambda *_args: serial_rows)
        session.camera = SimpleNamespace(recent=lambda *_args: camera_rows)
        with self.assertRaisesRegex(DataInvalid, "95%"):
            session.sample_window("mcp", "offline")

    def test_tracking_loss_does_not_trigger_timeout_and_i_reinitializes(self):
        session = LiveSession.__new__(LiveSession)
        initialized = []
        events = []
        session.camera = SimpleNamespace(
            error=None, latest_valid_ns=0, show=lambda _prompt: ord("i"),
            initialize_markers=lambda: initialized.append(True),
        )
        session.serial = SimpleNamespace(
            active_expected=True, raise_if_unsafe=lambda: None,
            emergency=lambda reason: self.fail(f"unexpected emergency: {reason}"),
        )
        session.event = lambda label, **fields: events.append((label, fields))
        self.assertIsNone(session._camera_safety_reason())
        self.assertEqual(session.pump("offline"), ord("i"))
        self.assertEqual(initialized, [True])
        self.assertEqual(events[0][0], "marker_reinitialize_requested")

    def test_motor_pose_miss_keeps_waiting_without_consuming_trial_attempt(self):
        session = LiveSession.__new__(LiveSession)
        guides = []
        confirmations = []
        events = []
        session.set_angle_guide = lambda *args, **kwargs: guides.append((args, kwargs))
        session.confirm = lambda prompt: confirmations.append(prompt)
        results = iter([DataInvalid("mcp 手动设姿超差"),
                        {"mcp": 1938, "pip": 2226, "side": 1821}])

        def verify(*_args, **_kwargs):
            result = next(results)
            if isinstance(result, Exception):
                raise result
            return result

        session.verify_pose = verify
        session.event = lambda label, **fields: events.append((label, fields))
        targets = {"mcp": 1938, "pip": 2226, "side": 1821}
        actual = session.confirm_motor_targets(
            "offline", targets, active="mcp", phase="MANUAL SERVO POSE")
        self.assertEqual(actual, targets)
        self.assertEqual(len(confirmations), 2)
        self.assertEqual([name for name, _ in events],
                         ["motor_pose_rejected", "motor_pose_confirmed"])
        self.assertEqual(guides[0][1]["motor_targets"], targets)
        self.assertEqual(
            guides[0][1]["motor_tolerance_counts"], MANUAL_POSE_TOLERANCE)

    def test_manual_pose_accepts_20_counts_but_rejects_21(self):
        session = LiveSession.__new__(LiveSession)
        targets = {"mcp": 2000, "pip": 1800, "side": 1700}
        session.serial = SimpleNamespace(latest=lambda: {
            "st": 0, "mask": 0, "p1": 1820, "p2": 1980, "p3": 1720})
        self.assertEqual(
            session.verify_pose(targets, active="mcp"),
            {"mcp": 1980, "pip": 1820, "side": 1720})
        session.serial = SimpleNamespace(latest=lambda: {
            "st": 0, "mask": 0, "p1": 1821, "p2": 2000, "p3": 1700})
        with self.assertRaisesRegex(DataInvalid, "允许 ±20"):
            session.verify_pose(targets, active="mcp")

    def test_live_trial_uses_manual_pose_not_auto_reposition(self):
        source = inspect.getsource(LiveSession.run_trial)
        self.assertIn("self.confirm_motor_targets", source)
        self.assertIn('self.serial.command("a", "OK armed"', source)
        self.assertNotIn("self.auto_position_for_trial", source)

    def test_trial_configuration_retries_transient_firmware_rejection(self):
        session = LiveSession.__new__(LiveSession)
        calls = []

        def command(*_args, **kwargs):
            calls.append(kwargs)
            if len(calls) < 3:
                raise DataInvalid("ERR c: invalid_or_not_at_manual_pose")

        session.serial = SimpleNamespace(command=command)
        session.wait_state = lambda *_args, **_kwargs: {"st": 0}
        session.verify_pose = lambda targets, **_kwargs: dict(targets)
        session.event = lambda *_args, **_kwargs: None

        session.configure_trial_with_retry(
            "c 3 1845 1965 2097 2039 2168 6284 500 250 30",
            {"side": 1845, "pip": 2039, "mcp": 2168}, "side")

        self.assertEqual(len(calls), 3)
        self.assertTrue(all(call["recoverable_rejection"] for call in calls))

    def test_trial_configuration_stops_retry_when_pose_changes(self):
        session = LiveSession.__new__(LiveSession)

        def reject(*_args, **_kwargs):
            raise DataInvalid("ERR c")

        def pose_changed(*_args, **_kwargs):
            raise DataInvalid("side 起点超差")

        session.serial = SimpleNamespace(command=reject)
        session.wait_state = lambda *_args, **_kwargs: {"st": 0}
        session.verify_pose = pose_changed
        session.event = lambda *_args, **_kwargs: None
        with self.assertRaisesRegex(DataInvalid, "姿态已变化"):
            session.configure_trial_with_retry(
                "c ...", dict.fromkeys(DOFS, 1), "side")

    def test_pose_targets_three_active_axes(self):
        calibration = {"mcp": {"q0": 2000, "q_test": 2100},
                       "pip": {"q0": 1800, "q_test": 1900},
                       "side": {"q0": 1700, "q_test": 1750}}
        self.assertEqual(pose_targets("mcp", calibration, 1, 0),
                         {"mcp": 2000, "side": 1750, "pip": 1800})
        self.assertEqual(pose_targets("side", calibration, 1, 1),
                         {"side": 1700, "mcp": 2100, "pip": 1900})

    def test_trajectory_has_five_second_floor_and_speed_limit(self):
        self.assertEqual(movement_duration_ms(2050, 2200, 60), 5000)
        self.assertGreater(movement_duration_ms(2050, 2450, 60), 10000)
        with self.assertRaises(DataInvalid):
            movement_duration_ms(0, 4095, 1)

    def test_auto_reposition_duration_uses_largest_axis_delta(self):
        current = {"mcp": 2000, "pip": 1800, "side": 1700}
        targets = {"mcp": 2200, "pip": 1800, "side": 1750}
        self.assertEqual(reposition_duration_ms(current, current, 30), 2000)
        self.assertEqual(reposition_duration_ms(current, targets, 30), 10472)
        with self.assertRaises(DataInvalid):
            reposition_duration_ms(current, {**targets, "side": 5000}, 30)

    def test_auto_pose_protocol_uses_safe_envelopes_and_hold_limits(self):
        session = LiveSession.__new__(LiveSession)
        session.calibration = {
            "mcp": {"q0": 2000, "q_test": 2200, "q_limit": 2312},
            "pip": {"q0": 1800, "q_test": 1920, "q_limit": 2050},
            "side": {"q0": 1700, "q_test": 1820, "q_limit": 1952},
        }
        session.bench = {
            "speed_limit_counts_s": 30,
            "torque_limits": {
                "mcp": {"hold": 40}, "pip": {"hold": 30},
                "side": {"hold": 20},
            },
        }
        writes = []
        session.serial = SimpleNamespace(
            latest=lambda: {"st": 0, "mask": 0, "p1": 1800,
                            "p2": 2000, "p3": 1700},
            command=lambda command, ack, **kwargs: writes.append((command, ack, kwargs)),
            active_expected=False,
        )
        session.set_angle_guide = lambda *_args, **_kwargs: None
        session.confirm = lambda _prompt: None
        session.event = lambda *_args, **_kwargs: None
        session.wait_state = lambda *_args, **_kwargs: {
            "st": 12, "p1": 1920, "p2": 2000, "p3": 1820}

        session.auto_position_for_trial(
            "mcp", "formal", 1,
            {"mcp": 2000, "pip": 1920, "side": 1820}, 6284)

        self.assertEqual(writes[0][1], "OK pose_running")
        self.assertEqual(
            writes[0][0],
            "p 1920 2000 1820 1800 2050 2000 2312 1700 1952 6284 30 40 20 30")
        self.assertTrue(session.serial.active_expected)

    def test_telemetry_requires_all_three_currents_and_as(self):
        self.assertEqual(parse_telemetry(make_t())["as"], 3900)
        self.assertIsNone(parse_telemetry(make_t().replace(" c3=6", "")))

    def test_bench_config_and_live_flag_fail_closed(self):
        example_path = Path(__file__).parent / "bench_config.example.json"
        example = json.loads(example_path.read_text(encoding="utf-8"))
        with self.assertRaises(DataInvalid):
            validate_bench_config(example)
        with self.assertRaises(SystemExit):
            run_live(argparse.Namespace(enable_live=False))
        with self.assertRaises(DataInvalid):
            run_live(argparse.Namespace(enable_live=True, participant="P01", port="COM8",
                                        bench_config=example_path))

    def test_bench_config_reports_servo_model_and_id_separately(self):
        example_path = Path(__file__).parent / "bench_config.example.json"
        config = json.loads(example_path.read_text(encoding="utf-8"))
        config["bench_verified"] = True
        config["servo_family"] = "STS3020"
        with self.assertRaisesRegex(DataInvalid, "STS3020.*STS3032"):
            validate_bench_config(config)
        config["servo_family"] = "STS3032"
        config["servo_ids"]["pip"] = 4
        with self.assertRaisesRegex(DataInvalid, "servo_ids"):
            validate_bench_config(config)

    def test_sts3032_supply_voltage_and_startup_feedback(self):
        example_path = Path(__file__).parent / "bench_config.example.json"
        config = json.loads(example_path.read_text(encoding="utf-8"))
        config["bench_verified"] = True
        config["supply_voltage_v"] = 6.0
        with self.assertRaisesRegex(DataInvalid, "7.4"):
            validate_bench_config(config)
        validate_startup_voltage({"v1": 55, "v2": 74, "v3": 75})
        with self.assertRaisesRegex(DataInvalid, "ID2"):
            validate_startup_voltage({"v1": 74, "v2": 76, "v3": 74})
        with self.assertRaisesRegex(DataInvalid, "ID3"):
            validate_startup_voltage({"v1": 74, "v2": 74, "v3": 54})

    def test_complete_sts3032_bench_config_is_accepted(self):
        example_path = Path(__file__).parent / "bench_config.example.json"
        config = json.loads(example_path.read_text(encoding="utf-8"))
        config["bench_verified"] = True
        config["physical_estop_verified"] = True
        config["speed_limit_counts_s"] = 30
        config["torque_limits"] = {
            axis: {"active": 100, "hold": 50} for axis in DOFS
        }
        validate_bench_config(config)
        self.assertTrue(all(
            config["decoupling_positions"][axis]["direction"] == 1
            for axis in DOFS))

    def test_all_missing_bench_motion_limits_are_reported_together(self):
        example_path = Path(__file__).parent / "bench_config.example.json"
        config = json.loads(example_path.read_text(encoding="utf-8"))
        config["bench_verified"] = True
        with self.assertRaises(DataInvalid) as caught:
            validate_bench_config(config)
        message = str(caught.exception)
        for field in (
            "torque_limits.mcp.active=None", "torque_limits.mcp.hold=None",
            "torque_limits.pip.active=None", "torque_limits.pip.hold=None",
            "torque_limits.side.active=None", "torque_limits.side.hold=None",
            "speed_limit_counts_s=None",
        ):
            self.assertIn(field, message)

    def test_firmware_declares_sts3032_voltage_and_current_limits(self):
        sketch = (Path(__file__).parent / "three_dof_decoupling.ino").read_text(
            encoding="utf-8"
        )
        self.assertIn("Mglove three_dof_decoupling v8", sketch)
        self.assertIn("POSITION_TOLERANCE = 20", sketch)
        self.assertIn("MANUAL_POSE_TOLERANCE = 20", sketch)
        self.assertIn("HOLD_DRIFT_LIMIT = 20", sketch)
        self.assertIn("runStartRaw = constrain(pos[activeId - 1]", sketch)
        self.assertIn("POSE_RUNNING = 10", sketch)
        self.assertIn("POSE_DONE = 12", sketch)
        self.assertIn("beginAutoPose", sketch)
        self.assertIn("ERR p: invalid_or_outside_safe_pose_range", sketch)
        self.assertIn("OK configured_armed", sketch)
        self.assertIn("pose_feedback_outside_limit", sketch)
        self.assertIn("test <= min(start, limit) || test >= max(start, limit)", sketch)
        self.assertNotIn("abs(2 * middle - start - far)", sketch)
        self.assertIn("MAX_CURRENT_RAW = 154", sketch)
        self.assertIn("MIN_VOLTAGE_RAW = 55", sketch)
        self.assertIn("MAX_VOLTAGE_RAW = 75", sketch)
        self.assertIn("VOLTAGE_ERROR_LIMIT = 3", sketch)
        self.assertIn("voltageErrorCount[i] = 0", sketch)
        self.assertIn("voltageErrorCount[i] >= VOLTAGE_ERROR_LIMIT", sketch)
        self.assertIn("TEMPERATURE_ERROR_LIMIT = 3", sketch)
        self.assertIn("temperatureErrorCount[i] = 0", sketch)
        self.assertIn("temperatureErrorCount[i] >= TEMPERATURE_ERROR_LIMIT", sketch)
        self.assertIn("temperature_limit_3_frames", sketch)
        self.assertIn("if (!activeState())", sketch)
        self.assertIn("manualSideAxisIsFree()", sketch)
        self.assertIn("state == MANUAL_HOLD && activeId == 3", sketch)
        self.assertIn("manualAsCandidateRaw", sketch)
        self.assertIn("abs(candidateJump) <= 256", sketch)
        self.assertIn("asRaw = previousAsRaw", sketch)
        self.assertIn("previousAsRaw = raw", sketch)
        self.assertIn("consecutiveAsErrors = 0", sketch)
        self.assertIn("VOLTAGE = 9", sketch)

    def test_missing_or_invalid_bench_config_has_controlled_error(self):
        with tempfile.TemporaryDirectory() as directory:
            missing = Path(directory) / "bench_config.local.json"
            with self.assertRaisesRegex(DataInvalid, "找不到台架配置文件"):
                load_bench_config(missing)
            invalid = Path(directory) / "invalid.json"
            invalid.write_text("{", encoding="utf-8")
            with self.assertRaisesRegex(DataInvalid, "不是有效 JSON"):
                load_bench_config(invalid)


class OfflinePipelineTest(unittest.TestCase):
    def test_cli_simulation_and_analysis_without_hardware(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "cli_synthetic"
            command = [sys.executable, str(Path(__file__).parent / "capture.py"),
                       "simulate", "--participant", "P01", "--seed", "17",
                       "--output", str(path)]
            completed = subprocess.run(command, capture_output=True, text=True, timeout=30)
            self.assertEqual(completed.returncode, 0, completed.stderr)
            self.assertEqual(len(analyze_run(path)["errors"]), 60)

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.path = Path(self.temporary.name) / "synthetic"
        simulate_run(self.path, "P01", 23)

    def test_complete_three_axis_analysis_has_sixty_differences(self):
        result = analyze_run(self.path)
        self.assertEqual(len(result["errors"]), 60)
        for dof in DOFS:
            self.assertEqual(sum(row["dof"] == dof for row in result["errors"]), 20)
        self.assertFalse((self.path / "trials.json").exists())
        for dof in DOFS:
            self.assertTrue((self.path / dof / "trials.json").is_file())
            self.assertTrue((self.path / dof / "summary.csv").is_file())
            self.assertTrue((self.path / dof / "errors.csv").is_file())
            self.assertTrue((self.path / dof / "schedule.json").is_file())
            self.assertIn(
                "合成数据",
                (self.path / dof / "summary.md").read_text(encoding="utf-8"))

    def test_simulation_writes_zero_direction_calibration_and_common_targets(self):
        value = json.loads((self.path / "calibration.json").read_text(encoding="utf-8"))
        calibration = normalize_calibration(value)
        required = {
            "q0", "zero_angle_deg", "direction", "direction_source",
            "target_amplitude_counts", "target_offset_counts", "q_test",
            "previous_rom_span_counts", "q_limit", "definition",
        }
        for dof in DOFS:
            self.assertTrue(required.issubset(calibration[dof]))
            self.assertIn(calibration[dof]["direction"], (-1, 1))
            self.assertEqual(
                calibration[dof]["q_test"],
                calibration[dof]["q0"] + calibration[dof]["target_offset_counts"])
        self.assertFalse((self.path / "rom_cycles.json").exists())
        self.assertFalse((self.path / "rom.json").exists())
        trials = read_all_axis_trials(self.path)
        for dof in DOFS:
            axis_trials = [row for row in trials if row["dof"] == dof]
            self.assertEqual(len(axis_trials), 23)
            self.assertTrue(all(row["q0"] == calibration[dof]["q0"] and
                                row["q_test"] == calibration[dof]["q_test"]
                                for row in axis_trials))

    def test_interrupted_session_keeps_completed_axis_report(self):
        metadata = json.loads((self.path / "metadata.json").read_text(encoding="utf-8"))
        metadata["capture_status"] = "interrupted"
        metadata["completed_axes"] = ["mcp"]
        metadata["axis_status"] = {"mcp": "complete", "pip": "incomplete",
                                   "side": "not_started"}
        (self.path / "metadata.json").write_text(
            json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")

        result = analyze_run(self.path)

        self.assertEqual(result["analysis_axes"], ("mcp",))
        self.assertEqual(len(result["errors"]), 20)
        self.assertEqual(set(result["effects"]), {"mcp"})
        self.assertIn("3次独立对照和20次正式段",
                      (self.path / "mcp" / "summary.md").read_text(encoding="utf-8"))

        metadata["completed_axes"] = ["mcp", "pip"]
        metadata["axis_status"]["pip"] = "complete"
        (self.path / "metadata.json").write_text(
            json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
        two_axis_result = analyze_run(self.path)
        self.assertEqual(two_axis_result["analysis_axes"], ("mcp", "pip"))
        self.assertEqual(len(two_axis_result["errors"]), 40)

    def test_missing_camera_angle_never_falls_back_to_motor(self):
        metadata = json.loads((self.path / "metadata.json").read_text(encoding="utf-8"))
        calibration = json.loads((self.path / "calibration.json").read_text(encoding="utf-8"))
        trials = read_all_axis_trials(self.path)
        broken = copy.deepcopy(trials)
        del broken[3]["end"]["angle_deg"]
        self.assertIn("motor_raw", broken[3]["end"])
        with self.assertRaisesRegex(DataInvalid, "禁止使用电机编码器回退"):
            analyze_data(metadata, calibration, broken)
        wrong_source = copy.deepcopy(trials)
        wrong_source[3]["end"]["reference_source"] = "motor_encoder"
        with self.assertRaisesRegex(DataInvalid, "禁止使用电机编码器回退"):
            analyze_data(metadata, calibration, wrong_source)

    def test_analysis_uses_unified_twenty_count_position_tolerance(self):
        metadata = json.loads((self.path / "metadata.json").read_text(encoding="utf-8"))
        calibration = json.loads((self.path / "calibration.json").read_text(encoding="utf-8"))
        trials = read_all_axis_trials(self.path)
        within = copy.deepcopy(trials)
        item = next(row for row in within if row["kind"] == "formal")
        item["end"]["motor_raw"] = item["q_test"] + 20
        self.assertEqual(len(analyze_data(metadata, calibration, within)[0]), 60)
        outside = copy.deepcopy(trials)
        item = next(row for row in outside if row["kind"] == "formal")
        item["end"]["motor_raw"] = item["q_test"] + 21
        with self.assertRaisesRegex(DataInvalid, "未到共同 q_test"):
            analyze_data(metadata, calibration, outside)

    def test_legacy_rom_and_half_fields_remain_analyzable(self):
        metadata = json.loads((self.path / "metadata.json").read_text(encoding="utf-8"))
        calibration = normalize_calibration(json.loads(
            (self.path / "calibration.json").read_text(encoding="utf-8")))
        legacy_rom = {
            axis: {"q0": item["q0"], "q50": item["q_test"],
                   "q1": item["q_limit"]}
            for axis, item in calibration.items()}
        legacy_trials = copy.deepcopy(read_all_axis_trials(self.path))
        for item in legacy_trials:
            item["a_half"] = item.pop("a_target")
            item["b_half"] = item.pop("b_target")
            item["q50"] = item.pop("q_test")
            item["q1"] = item.pop("q_limit")
        errors, _, _ = analyze_data(metadata, legacy_rom, legacy_trials)
        self.assertEqual(len(errors), 60)

    def test_incomplete_or_bad_block_refused(self):
        metadata = json.loads((self.path / "metadata.json").read_text(encoding="utf-8"))
        calibration = json.loads((self.path / "calibration.json").read_text(encoding="utf-8"))
        trials = read_all_axis_trials(self.path)
        with self.assertRaises(DataInvalid):
            analyze_data(metadata, calibration, trials[:-1])
        broken = copy.deepcopy(trials)
        first = next(item for item in broken if item["kind"] == "formal" and item["dof"] == "mcp")
        first["block"] = 5
        with self.assertRaises(DataInvalid):
            analyze_data(metadata, calibration, broken)


class MockSerialTest(unittest.TestCase):
    def test_sensor_loss_causes_immediate_torque_off(self):
        with tempfile.TemporaryDirectory() as directory:
            fake = FakePort()
            recorder = SerialRecorder("COM_TEST", Path(directory), lambda *_args, **_kw: fake)
            recorder.start()
            try:
                deadline = time.monotonic() + 1.0
                while not recorder.frames and time.monotonic() < deadline:
                    time.sleep(0.01)
                recorder.sensor_check = lambda: "camera_lost"
                recorder.active_expected = True
                deadline = time.monotonic() + 1.0
                while recorder.error is None and time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertEqual(recorder.error, "camera_lost")
                self.assertIn("x", fake.writes)
            finally:
                recorder.close()

    def test_fault_causes_three_axis_torque_off_command(self):
        with tempfile.TemporaryDirectory() as directory:
            fake = FakePort()
            recorder = SerialRecorder("COM_TEST", Path(directory), lambda *_args, **_kw: fake)
            recorder.start()
            try:
                deadline = time.monotonic() + 1.0
                while not recorder.frames and time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertTrue(recorder.frames)
                recorder.command("h 2 1900 1750 100", "OK manual_hold")
                recorder.active_expected = True
                fake.incoming.put(b"FAULT code=4 reason=current_limit\n")
                deadline = time.monotonic() + 1.0
                while recorder.error is None and time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertIsNotNone(recorder.error)
                self.assertIn("x", fake.writes)
                with self.assertRaises(AbortExperiment):
                    recorder.latest()
            finally:
                recorder.close()


if __name__ == "__main__":
    unittest.main()
