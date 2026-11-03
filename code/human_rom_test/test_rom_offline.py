from __future__ import annotations

import csv
import importlib.util
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import rom_analyze
import rom_capture


class TelemetryTests(unittest.TestCase):
    def test_confirmed_servo_mapping(self):
        expected = {
            "pip": {"id": 1, "field": "pip_p"},
            "mcp": {"id": 2, "field": "mcp_p"},
            "side": {"id": 3, "field": "side_p"},
        }
        self.assertEqual(rom_capture.DOF_SERVO, expected)
        self.assertEqual(rom_analyze.DOF_SERVO, expected)

    def test_dof_specific_isolation_policy(self):
        expected = {
            "pip": {"free_servo_ids": [1, 2], "held_servo_ids": [3]},
            "mcp": {"free_servo_ids": [1, 2], "held_servo_ids": [3]},
            "side": {"free_servo_ids": [3], "held_servo_ids": [1, 2]},
        }
        self.assertEqual(rom_capture.DOF_ISOLATION_POLICY, expected)
        self.assertEqual(rom_analyze.DOF_ISOLATION_POLICY, expected)
        self.assertEqual(rom_capture.servo_id_mask([3]), 4)
        self.assertEqual(rom_capture.servo_id_mask([1, 2]), 3)

    def test_firmware_has_isolated_hold_and_watchdog_release(self):
        firmware = Path(__file__).with_name("human_rom_test.ino").read_text(
            encoding="utf-8"
        )
        self.assertIn("HOLD_WATCHDOG_TIMEOUT_MS = 1500", firmware)
        self.assertIn("startIsolatedHold", firmware)
        self.assertIn("WritePosEx", firmware)
        self.assertIn("heldMaskForDof", firmware)
        self.assertIn("servoIsHeld", firmware)
        self.assertIn("WARN hold watchdog timeout; all torque disabled", firmware)
        self.assertIn('Serial.print(F(" hold="))', firmware)
        self.assertIn('Serial.print(F(" free_id="))', firmware)
        self.assertIn('Serial.print(F(" hold_mask="))', firmware)

    def test_parse_valid_telemetry(self):
        line = (
            "R ms=100 seq=5 side_p=1000 mcp_p=2000 pip_p=3000 "
            "as_raw=2048 side_deg=-12.5 hold=1 free_id=2 hold_mask=4"
        )
        result = rom_capture.parse_telemetry(line)
        self.assertIsNotNone(result)
        assert result is not None
        self.assertEqual(result["seq"], 5)
        self.assertAlmostEqual(float(result["side_deg"]), -12.5)
        self.assertEqual(result["hold"], 1)
        self.assertEqual(result["free_id"], 2)
        self.assertEqual(result["hold_mask"], 4)

    def test_reject_v1_telemetry_without_isolation_state(self):
        self.assertIsNone(
            rom_capture.parse_telemetry(
                "R ms=100 seq=5 side_p=1000 mcp_p=2000 pip_p=3000 "
                "as_raw=2048 side_deg=-12.5"
            )
        )

    def test_reject_incomplete_telemetry(self):
        self.assertIsNone(rom_capture.parse_telemetry("R ms=1 seq=2"))

    def test_signed_wrap(self):
        self.assertAlmostEqual(rom_capture.wrap_signed(190.0), -170.0)
        self.assertAlmostEqual(rom_capture.wrap_signed(-190.0), 170.0)

    def test_serial_access_error_has_clear_message(self):
        class FakeSerialException(Exception):
            pass

        class FakeSerialPort:
            def __init__(self, *args, **kwargs):
                raise FakeSerialException("access denied")

        fake_serial = SimpleNamespace(
            Serial=FakeSerialPort, SerialException=FakeSerialException
        )
        with tempfile.TemporaryDirectory() as temp_name, patch.object(
            rom_capture, "require_serial", return_value=fake_serial
        ):
            with self.assertRaisesRegex(rom_capture.CaptureSetupError, "无法打开串口 COM8"):
                rom_capture.SerialRecorder("COM8", 115200, Path(temp_name))


class VisionGeometryTests(unittest.TestCase):
    def test_straight_index_finger_is_zero(self):
        angles = rom_capture.landmark_flexion_angles(
            {
                "wrist": (0.0, 0.0),
                "mcp": (1.0, 0.0),
                "pip": (2.0, 0.0),
                "dip": (3.0, 0.0),
            }
        )
        self.assertAlmostEqual(angles["mcp_raw_deg"], 0.0)
        self.assertAlmostEqual(angles["pip_raw_deg"], 0.0)

    def test_mcp_and_pip_use_adjacent_segment_directions(self):
        mcp_angles = rom_capture.landmark_flexion_angles(
            {
                "wrist": (0.0, 0.0),
                "mcp": (1.0, 0.0),
                "pip": (1.0, 1.0),
                "dip": (1.0, 2.0),
            }
        )
        self.assertAlmostEqual(mcp_angles["mcp_raw_deg"], 90.0)
        self.assertAlmostEqual(mcp_angles["pip_raw_deg"], 0.0)

        pip_angles = rom_capture.landmark_flexion_angles(
            {
                "wrist": (0.0, 0.0),
                "mcp": (1.0, 0.0),
                "pip": (2.0, 0.0),
                "dip": (2.0, 1.0),
            }
        )
        self.assertAlmostEqual(pip_angles["mcp_raw_deg"], 0.0)
        self.assertAlmostEqual(pip_angles["pip_raw_deg"], 90.0)


class AngleOverlayTests(unittest.TestCase):
    def test_skeleton_line_is_thinner_than_before(self):
        self.assertEqual(rom_capture.SKELETON_LINE_THICKNESS, 2)

    def test_uninitialized_markers_show_no_track(self):
        overlay = rom_capture.build_angle_overlay(
            "mcp", False, None, None, None, None
        )
        self.assertEqual(overlay.primary_text, "MCP NO TRACK")
        self.assertEqual(overlay.primary_color, rom_capture.ANGLE_LOST_COLOR)
        self.assertEqual(overlay.raw_text, "raw MCP=--")

    def test_initialized_before_zero_shows_raw_angle(self):
        overlay = rom_capture.build_angle_overlay(
            "mcp", True, 7.54, 2.04, None, None
        )
        self.assertEqual(overlay.primary_text, "MCP WAIT ZERO")
        self.assertEqual(overlay.primary_color, rom_capture.ANGLE_WAIT_COLOR)
        self.assertEqual(overlay.raw_text, "raw MCP=7.5 deg")
        self.assertEqual(overlay.secondary_text, "PIP raw=2.0 deg")

    def test_mcp_relative_angle_is_primary(self):
        overlay = rom_capture.build_angle_overlay(
            "mcp", True, 67.54, 14.0, 60.04, 12.26
        )
        self.assertEqual(overlay.primary_text, "MCP 60.0 deg")
        self.assertEqual(overlay.primary_color, rom_capture.ANGLE_VALID_COLOR)
        self.assertEqual(overlay.raw_text, "raw MCP=67.5 deg")
        self.assertEqual(overlay.secondary_text, "PIP 12.3 deg")

    def test_pip_relative_angle_is_primary(self):
        overlay = rom_capture.build_angle_overlay(
            "pip", True, 15.0, 72.26, 13.0, 65.14
        )
        self.assertEqual(overlay.primary_text, "PIP 65.1 deg")
        self.assertEqual(overlay.raw_text, "raw PIP=72.3 deg")
        self.assertEqual(overlay.secondary_text, "MCP 13.0 deg")

    def test_tracking_loss_does_not_show_stale_relative_angle(self):
        overlay = rom_capture.build_angle_overlay(
            "mcp", True, None, None, 60.0, 12.0
        )
        self.assertEqual(overlay.primary_text, "MCP TRACK LOST")
        self.assertEqual(overlay.primary_color, rom_capture.ANGLE_LOST_COLOR)
        self.assertNotIn("60.0", overlay.primary_text)


class RedMarkerTests(unittest.TestCase):
    def test_default_and_file_hsv_use_noise_resistant_saturation(self):
        expected = [
            [[0, 80, 60], [12, 255, 255]],
            [[170, 80, 60], [179, 255, 255]],
        ]
        self.assertEqual(rom_capture.DEFAULT_HSV["marker"], expected)
        config = json.loads(
            Path(rom_capture.__file__).with_name("hsv_config.json").read_text(
                encoding="utf-8"
            )
        )
        self.assertEqual(config["marker"], expected)

    def test_default_cli_uses_single_color_markers(self):
        args = rom_capture.build_parser().parse_args(
            ["--participant", "P01", "--dof", "mcp", "--port", "COM_TEST"]
        )
        self.assertEqual(args.vision_mode, "markers")
        self.assertEqual(args.marker_order, "right-to-left")
        self.assertEqual(args.max_marker_jump_px, 80.0)
        self.assertEqual(args.min_marker_circularity, 0.30)
        self.assertEqual(args.roi_padding_px, 80)
        self.assertEqual(args.roi_hold_lost_frames, 5)
        self.assertEqual(args.roi_expand_step_px, 20)

    def test_detects_four_red_circles_and_rejects_other_colors_and_long_shape(self):
        cv2, np = rom_capture.require_capture_dependencies()
        frame = np.zeros((160, 320, 3), dtype=np.uint8)
        for center in ((40, 80), (100, 80), (160, 80), (220, 80)):
            cv2.circle(frame, center, 8, (0, 0, 255), -1)
        cv2.rectangle(frame, (250, 20), (310, 27), (0, 0, 255), -1)
        cv2.circle(frame, (40, 30), 8, (0, 255, 0), -1)
        cv2.circle(frame, (100, 30), 8, (255, 0, 0), -1)
        candidates, mask = rom_capture.detect_marker_candidates(
            frame,
            rom_capture.DEFAULT_HSV["marker"],
            30.0,
            2000.0,
            0.55,
            cv2,
            np,
        )
        self.assertEqual(len(candidates), 4)
        self.assertEqual(mask.shape, frame.shape[:2])
        self.assertEqual(int(mask[30, 40]), 0)
        self.assertEqual(int(mask[30, 100]), 0)
        self.assertEqual(
            sorted(round(candidate.center[0]) for candidate in candidates),
            [40, 100, 160, 220],
        )

    def test_detection_roi_excludes_background_and_preserves_full_coordinates(self):
        cv2, np = rom_capture.require_capture_dependencies()
        frame = np.zeros((160, 320, 3), dtype=np.uint8)
        for center in ((30, 30), (120, 80), (180, 80), (290, 130)):
            cv2.circle(frame, center, 8, (0, 0, 255), -1)
        candidates, mask = rom_capture.detect_marker_candidates(
            frame,
            rom_capture.DEFAULT_HSV["marker"],
            30.0,
            2000.0,
            0.55,
            cv2,
            np,
            (80, 50, 140, 60),
        )
        self.assertEqual(
            sorted(tuple(round(value) for value in item.center) for item in candidates),
            [(120, 80), (180, 80)],
        )
        self.assertEqual(int(mask[30, 30]), 0)
        self.assertGreater(int(mask[80, 120]), 0)

    def test_default_circularity_accepts_perspective_distorted_marker(self):
        cv2, np = rom_capture.require_capture_dependencies()
        frame = np.zeros((120, 160, 3), dtype=np.uint8)
        cv2.ellipse(frame, (80, 60), (14, 4), 15, 0, 360, (0, 0, 255), -1)
        candidates, _ = rom_capture.detect_marker_candidates(
            frame,
            rom_capture.DEFAULT_HSV["marker"],
            rom_capture.DEFAULT_MIN_MARKER_AREA,
            rom_capture.DEFAULT_MAX_MARKER_AREA,
            rom_capture.DEFAULT_MIN_MARKER_CIRCULARITY,
            cv2,
            np,
        )
        self.assertEqual(len(candidates), 1)
        self.assertGreaterEqual(
            candidates[0].circularity,
            rom_capture.DEFAULT_MIN_MARKER_CIRCULARITY,
        )

    def test_initialization_supports_both_image_directions(self):
        candidates = [
            rom_capture.MarkerCandidate((x, 20.0), 100.0, 0.9)
            for x in (160.0, 40.0, 220.0, 100.0)
        ]
        left = rom_capture.JointMarkerTracker(order="left-to-right")
        ok, _ = left.initialize(candidates)
        self.assertTrue(ok)
        self.assertEqual([left.points[name][0] for name in rom_capture.MARKER_NAMES], [40.0, 100.0, 160.0, 220.0])

        right = rom_capture.JointMarkerTracker(order="right-to-left")
        ok, _ = right.initialize(candidates)
        self.assertTrue(ok)
        self.assertEqual([right.points[name][0] for name in rom_capture.MARKER_NAMES], [220.0, 160.0, 100.0, 40.0])

    def test_tracker_preserves_identity_when_x_order_changes(self):
        tracker = rom_capture.JointMarkerTracker(max_jump_px=80.0)
        initial = [
            rom_capture.MarkerCandidate(point, 100.0, 0.9)
            for point in ((20.0, 50.0), (80.0, 50.0), (140.0, 50.0), (200.0, 50.0))
        ]
        self.assertTrue(tracker.initialize(initial)[0])
        tracker.points = {
            "h": (20.0, 50.0),
            "mcp": (80.0, 50.0),
            "pip": (82.0, 100.0),
            "dip": (70.0, 145.0),
        }
        crossed = [
            rom_capture.MarkerCandidate(point, 100.0, 0.9)
            for point in ((68.0, 146.0), (81.0, 101.0), (20.0, 50.0), (80.0, 50.0))
        ]
        points = tracker.update(crossed)
        self.assertIsNotNone(points)
        assert points is not None
        self.assertEqual(points["mcp"], (80.0, 50.0))
        self.assertEqual(points["pip"], (81.0, 101.0))
        self.assertLess(points["dip"][0], points["mcp"][0])

    def test_tracker_rejects_missing_tolerates_extra_and_rejects_large_jump(self):
        tracker = rom_capture.JointMarkerTracker(max_jump_px=20.0)
        initial = [
            rom_capture.MarkerCandidate((float(x), 20.0), 100.0, 0.9)
            for x in (20, 60, 100, 140)
        ]
        self.assertTrue(tracker.initialize(initial)[0])
        self.assertIsNone(tracker.update(initial[:3]))
        self.assertEqual(tracker.state, "invalid_count_3")
        recovered = tracker.update(
            initial + [rom_capture.MarkerCandidate((180.0, 20.0), 100.0, 0.9)]
        )
        self.assertIsNotNone(recovered)
        self.assertEqual(tracker.state, "tracking_ignored_1_extra")
        jumped = [
            rom_capture.MarkerCandidate((point.center[0] + 30.0, point.center[1]), 100.0, 0.9)
            for point in initial
        ]
        self.assertIsNone(tracker.update(jumped))
        self.assertEqual(tracker.state, "jump_too_large")

    def test_tracker_can_be_manually_reinitialized_after_tracking_loss(self):
        tracker = rom_capture.JointMarkerTracker(
            order="right-to-left", max_jump_px=20.0
        )
        initial = [
            rom_capture.MarkerCandidate((float(x), 20.0), 100.0, 0.9)
            for x in (20, 60, 100, 140)
        ]
        self.assertTrue(tracker.initialize(initial)[0])
        moved = [
            rom_capture.MarkerCandidate((float(x), 100.0), 100.0, 0.9)
            for x in (30, 70, 110, 150)
        ]
        self.assertIsNone(tracker.update(moved))
        self.assertEqual(tracker.state, "jump_too_large")

        initialized, _ = tracker.initialize(moved)
        self.assertTrue(initialized)
        self.assertEqual(tracker.state, "tracking")
        self.assertEqual(tracker.points["h"], (150.0, 100.0))
        self.assertEqual(tracker.points["dip"], (30.0, 100.0))

    def test_dynamic_roi_follows_holds_then_expands_to_fixed_roi(self):
        controller = rom_capture.MarkerROIController(
            padding_px=10, hold_lost_frames=2, expand_step_px=20
        )
        fixed = controller.select((20, 20, 200, 140), 320, 200)
        self.assertEqual(fixed, (20, 20, 200, 140))
        points = {
            "h": (50.0, 60.0), "mcp": (80.0, 65.0),
            "pip": (120.0, 75.0), "dip": (150.0, 80.0),
        }
        dynamic = controller.tracking_success(points)
        self.assertEqual(dynamic, (40, 50, 120, 40))
        self.assertEqual(controller.state, "dynamic_tracking")

        self.assertEqual(controller.tracking_failure(), dynamic)
        self.assertEqual(controller.state, "dynamic_hold")
        self.assertEqual(controller.tracking_failure(), dynamic)
        expanded = controller.tracking_failure()
        self.assertEqual(expanded, (20, 30, 160, 80))
        self.assertEqual(controller.state, "dynamic_expanding")

        for _ in range(10):
            controller.tracking_failure()
        self.assertEqual(controller.search_roi, fixed)
        self.assertEqual(controller.state, "fixed_reacquire")

    def test_dynamic_roi_moves_with_valid_markers(self):
        controller = rom_capture.MarkerROIController(padding_px=20)
        controller.select((0, 0, 300, 200), 300, 200)
        first = {
            name: point for name, point in zip(
                rom_capture.MARKER_NAMES,
                ((40.0, 80.0), (80.0, 80.0), (120.0, 80.0), (160.0, 80.0)),
            )
        }
        second = {
            name: (point[0] + 30.0, point[1] + 20.0)
            for name, point in first.items()
        }
        self.assertEqual(controller.tracking_success(first), (20, 60, 160, 40))
        self.assertEqual(controller.tracking_success(second), (50, 80, 160, 40))

    def test_full_frame_mode_needs_no_manual_roi(self):
        controller = rom_capture.MarkerROIController(padding_px=20)
        self.assertEqual(controller.use_full_frame(640, 480), (0, 0, 640, 480))
        self.assertTrue(controller.ready)
        self.assertEqual(controller.search_roi, (0, 0, 640, 480))
        self.assertEqual(controller.state, "full_frame_waiting_init")
        source = Path(rom_capture.__file__).read_text(encoding="utf-8")
        self.assertNotIn("cv2.selectROI", source)
        self.assertNotIn('key == ord("r")', source)

    def test_roi_warns_when_marker_is_too_close_to_fixed_edge(self):
        controller = rom_capture.MarkerROIController(
            padding_px=20, edge_margin_px=20
        )
        controller.select((0, 0, 300, 200), 300, 200)
        points = {
            "h": (5.0, 80.0), "mcp": (70.0, 80.0),
            "pip": (130.0, 80.0), "dip": (190.0, 80.0),
        }
        self.assertEqual(
            rom_capture.roi_edge_clearance(points, controller.fixed_roi), 5.0
        )
        controller.tracking_success(points)
        self.assertEqual(controller.state, "dynamic_tracking_edge_warning")


class ManualMarkerPlacementTests(unittest.TestCase):
    def test_marker_capture_needs_no_placement_record(self):
        parser = rom_capture.build_parser()
        args = parser.parse_args(
            ["--participant", "P01", "--dof", "mcp", "--port", "COM_TEST"]
        )
        rom_capture.validate_args(args)
        self.assertNotIn("placement_record", vars(args))

    def test_manual_marker_capture_uses_new_schema(self):
        self.assertEqual(rom_capture.CAPTURE_SCHEMA_VERSION, 12)

    def test_new_isolation_metadata_requires_exact_policy(self):
        metadata = {
            "schema_version": 11,
            "safety_mode": rom_analyze.CURRENT_SAFETY_MODE,
            "isolation": {
                "free_dof": "mcp",
                "free_servo_id": 2,
                "tested_servo_id": 2,
                "free_servo_ids": [1, 2],
                "held_servo_ids": [3],
                "hold_mask": 4,
            },
        }
        self.assertTrue(rom_analyze.isolation_config_matches(metadata, "mcp"))
        metadata["isolation"]["held_servo_ids"] = [1, 3]
        self.assertFalse(rom_analyze.isolation_config_matches(metadata, "mcp"))

    def test_legacy_isolation_metadata_remains_analyzable(self):
        metadata = {
            "schema_version": 10,
            "safety_mode": rom_analyze.LEGACY_SAFETY_MODE,
            "isolation": {
                "free_dof": "mcp",
                "free_servo_id": 2,
                "held_servo_ids": [1, 3],
            },
        }
        self.assertTrue(rom_analyze.isolation_config_matches(metadata, "mcp"))

    def test_camera_settings_and_marker_reinitialization_are_not_setup_only(self):
        source = Path(rom_capture.__file__).read_text(encoding="utf-8")
        self.assertNotIn("摄像头设置被拒绝：圆片已经初始化", source)
        self.assertNotIn("圆片初始化被拒绝：已经归零", source)
        self.assertIn('"camera_settings"', source)
        self.assertIn('"marker_reinitialize"', source)


class EndpointTests(unittest.TestCase):
    def test_default_protocol_uses_five_cycles(self):
        args = rom_capture.build_parser().parse_args(
            ["--participant", "P01", "--dof", "mcp", "--port", "COM_TEST"]
        )
        self.assertEqual(args.cycles, 5)

    def test_trial1_endpoints_automatically_finish_calibration(self):
        with tempfile.TemporaryDirectory() as temp_name:
            event_path = Path(temp_name) / "events.csv"
            logger = rom_capture.EventLogger(event_path)
            trials = rom_capture.TrialController(
                logger, 5, calibration_required=True, dof="mcp"
            )
            self.assertIn("按 z", trials.start())
            self.assertIn("已归零", trials.mark_zero("vision", 1000))
            self.assertIn("自动用于电机标定", trials.start())
            result = {
                "angle_deg": 0.0,
                "sd_deg": 0.1,
                "drift_deg_s": 0.1,
                "quality_ok": 1,
                "quality_reason": "",
            }
            for angle in (0.0, 90.0):
                _, request = trials.endpoint()
                assert request is not None
                trials.endpoint_result(request, {**result, "angle_deg": angle})
            self.assertFalse(trials.calibration_completed)
            self.assertIn("电机标定已建立", trials.finish())
            self.assertTrue(trials.calibration_completed)
            self.assertIn("开始 trial 2", trials.start())
            logger.close()
            with event_path.open(newline="", encoding="utf-8") as file:
                events = list(csv.DictReader(file))
            self.assertEqual(
                [row["event"] for row in events].count("calibration_start"), 1
            )
            self.assertEqual(
                [row["event"] for row in events].count("calibration_finish"), 1
            )

    def test_default_sd_limit_is_two_degrees_for_vision_only(self):
        args = SimpleNamespace(
            min_valid_pct=95.0,
            max_dropout_pct=5.0,
            max_endpoint_sd=None,
            max_endpoint_drift=1.0,
        )
        times = [index * 0.02 for index in range(50)]
        values = [1.0 if index % 2 == 0 else -1.0 for index in range(50)]
        common = (
            "synthetic", "P01", rom_analyze.ACTIVE_CONDITION, 1, 1,
            0, 0, int(1e9), times, values, len(values), 0.0, args,
        )

        visual = rom_analyze.analyze_triggered_endpoint(
            common[0], common[1], common[2], "mcp", *common[3:]
        )
        side = rom_analyze.analyze_triggered_endpoint(
            common[0], common[1], common[2], "side", *common[3:]
        )

        self.assertEqual(visual["quality_ok"], 1)
        self.assertEqual(side["quality_ok"], 0)
        self.assertIn("endpoint_sd_above_threshold", side["quality_reason"])

    def test_triggered_endpoint_uses_one_second_median(self):
        request = rom_capture.EndpointRequest(trial=1, number=1, requested_ns=0)
        sampler = rom_capture.EndpointSampler(
            request=request,
            delay_s=0.2,
            window_s=1.0,
            samples=[
                (int((0.2 + index * 0.02) * 1e9), 90.0 + 0.05 * math.sin(index))
                for index in range(50)
            ],
            total_samples=50,
        )
        result = rom_capture.summarize_endpoint(sampler, 95.0, 0.5, 1.0, 5.0)
        self.assertEqual(result["quality_ok"], 1)
        self.assertAlmostEqual(float(result["angle_deg"]), 90.0, delta=0.1)

    def test_triggered_endpoint_rejects_drifting_hand(self):
        request = rom_capture.EndpointRequest(trial=1, number=1, requested_ns=0)
        sampler = rom_capture.EndpointSampler(
            request=request,
            delay_s=0.2,
            window_s=1.0,
            samples=[
                (int((0.2 + index * 0.02) * 1e9), index * 0.1)
                for index in range(50)
            ],
            total_samples=50,
        )
        result = rom_capture.summarize_endpoint(sampler, 95.0, 2.0, 1.0, 5.0)
        self.assertEqual(result["quality_ok"], 0)
        self.assertIn("漂移", str(result["quality_reason"]))

    def test_triggered_trial_uses_valid_endpoint_extremes(self):
        args = SimpleNamespace(
            min_valid_pct=95.0,
            max_dropout_pct=5.0,
            max_endpoint_sd=0.5,
            max_endpoint_drift=1.0,
        )
        endpoint_rows = []
        for number, center in ((1, 0.0), (2, 90.0)):
            times = [1000.0 + number * 2.0 + index * 0.02 for index in range(50)]
            values = [center + 0.02 * math.sin(index) for index in range(50)]
            endpoint_rows.append(
                rom_analyze.analyze_triggered_endpoint(
                    "synthetic", "P01", rom_analyze.ACTIVE_CONDITION, "mcp", 1, number,
                    int(times[0] * 1e9), int(times[0] * 1e9),
                    int((times[0] + 1.0) * 1e9), times, values, len(values), 0.0,
                    args,
                )
            )
        result = rom_analyze.analyze_triggered_trial(
            "synthetic", "P01", rom_analyze.ACTIVE_CONDITION, "mcp", 1,
            (int(1000e9), int(1006e9)), endpoint_rows,
        )
        self.assertEqual(result["quality_ok"], 1)
        self.assertAlmostEqual(float(result["rom_deg"]), 90.0, delta=0.1)

    def test_trial_cannot_finish_before_two_valid_endpoints(self):
        with tempfile.TemporaryDirectory() as temp_name:
            logger = rom_capture.EventLogger(Path(temp_name) / "events.csv")
            trials = rom_capture.TrialController(logger, 1)
            trials.mark_zero("test")
            self.assertIn("开始 trial 1", trials.start())
            valid_result = {
                "angle_deg": 0.0,
                "sd_deg": 0.1,
                "drift_deg_s": 0.1,
                "quality_ok": 1,
                "quality_reason": "",
            }
            _, first = trials.endpoint()
            assert first is not None
            trials.endpoint_result(first, valid_result)
            self.assertIn("只有 1 个有效端点", trials.finish())
            _, second = trials.endpoint()
            assert second is not None
            trials.endpoint_result(second, {**valid_result, "angle_deg": 90.0})
            self.assertIn("完成 trial 1", trials.finish())
            logger.close()

    def test_undo_endpoint_deletes_old_event_and_remeasures_same_slot(self):
        with tempfile.TemporaryDirectory() as temp_name:
            event_path = Path(temp_name) / "events.csv"
            logger = rom_capture.EventLogger(event_path)
            trials = rom_capture.TrialController(logger, 4)
            valid_result = {
                "angle_deg": 0.0,
                "sd_deg": 0.1,
                "drift_deg_s": 0.1,
                "quality_ok": 1,
                "quality_reason": "",
            }
            trials.mark_zero("test")
            trials.start()
            _, first = trials.endpoint()
            assert first is not None
            trials.endpoint_result(first, valid_result)
            _, old_second = trials.endpoint()
            assert old_second is not None
            trials.endpoint_result(old_second, {**valid_result, "angle_deg": 90.0})

            self.assertIn("已撤销 trial 1 端点 2", trials.undo())
            _, new_second = trials.endpoint()
            assert new_second is not None
            self.assertEqual(new_second.number, 2)
            self.assertNotEqual(new_second.requested_ns, old_second.requested_ns)
            trials.endpoint_result(new_second, {**valid_result, "angle_deg": 80.0})
            self.assertAlmostEqual(trials.current_range()[2], 80.0)
            self.assertIn("完成 trial 1", trials.finish())
            logger.close()

            with event_path.open(newline="", encoding="utf-8") as file:
                events = list(csv.DictReader(file))
            self.assertNotIn("endpoint_undo", {row["event"] for row in events})
            self.assertFalse(
                any(str(old_second.requested_ns) in str(row) for row in events)
            )
            self.assertEqual(
                rom_analyze.endpoint_requests(events)[1],
                [(1, first.requested_ns), (2, new_second.requested_ns)],
            )

    def test_cancel_pending_endpoint_is_excluded(self):
        with tempfile.TemporaryDirectory() as temp_name:
            event_path = Path(temp_name) / "events.csv"
            logger = rom_capture.EventLogger(event_path)
            trials = rom_capture.TrialController(logger, 4)
            trials.mark_zero("test")
            trials.start()
            _, cancelled = trials.endpoint()
            assert cancelled is not None
            self.assertIn("已取消 trial 1 端点 1", trials.cancel_pending_endpoint(cancelled))
            _, replacement = trials.endpoint()
            assert replacement is not None
            self.assertEqual(replacement.number, 1)
            logger.close()

            with event_path.open(newline="", encoding="utf-8") as file:
                events = list(csv.DictReader(file))
            self.assertFalse(
                any(str(cancelled.requested_ns) in str(row) for row in events)
            )
            self.assertEqual(
                rom_analyze.endpoint_requests(events)[1],
                [(1, replacement.requested_ns)],
            )

    def test_undo_trial1_endpoint_replaces_calibration_source_point(self):
        with tempfile.TemporaryDirectory() as temp_name:
            event_path = Path(temp_name) / "events.csv"
            logger = rom_capture.EventLogger(event_path)
            trials = rom_capture.TrialController(
                logger, 5, calibration_required=True, dof="mcp"
            )
            result = {
                "angle_deg": 0.0,
                "sd_deg": 0.1,
                "drift_deg_s": 0.1,
                "quality_ok": 1,
                "quality_reason": "",
            }
            trials.mark_zero("vision", 1000)
            trials.start()
            requests = []
            for angle in (0.0, 90.0):
                _, request = trials.endpoint()
                assert request is not None
                requests.append(request)
                trials.endpoint_result(request, {**result, "angle_deg": angle})
            old_second = requests[-1]
            self.assertFalse(trials.calibration_completed)
            self.assertIn("已撤销 trial 1 端点 2", trials.undo())

            _, replacement = trials.endpoint()
            assert replacement is not None
            trials.endpoint_result(replacement, {**result, "angle_deg": 80.0})
            self.assertIn("电机标定已建立", trials.finish())
            logger.close()
            with event_path.open(newline="", encoding="utf-8") as file:
                events = list(csv.DictReader(file))
            self.assertFalse(
                any(str(old_second.requested_ns) in str(row) for row in events)
            )
            self.assertEqual(len(rom_analyze.endpoint_requests(events)[1]), 2)
            self.assertEqual(
                sum(row["event"] == "calibration_finish" for row in events), 1
            )

    def test_side_endpoint_uses_all_valid_angles_and_counts_dropouts(self):
        rows = [
            {"host_time_ns": "100", "side_deg": "-10", "seq": "1"},
            {"host_time_ns": "200", "side_deg": "0", "seq": "2"},
            {"host_time_ns": "300", "side_deg": "10", "seq": "4"},
        ]
        times, values, total, dropout = rom_analyze.extract_side_endpoint(
            rows, 100, 300
        )
        self.assertEqual(len(times), 3)
        self.assertEqual(values, [-10.0, 0.0, 10.0])
        self.assertEqual(total, 3)
        self.assertAlmostEqual(dropout, 25.0)


class SummaryTests(unittest.TestCase):
    def test_plot_functions_write_rom_and_motor_figures(self):
        if importlib.util.find_spec("matplotlib") is None:
            self.skipTest("matplotlib not installed")
        with tempfile.TemporaryDirectory() as temp_name:
            root = Path(temp_name)
            output = root / "results"
            output.mkdir()
            flexion = [
                {
                    "participant": "P01",
                    "mcp_rom_deg": 80.0,
                    "pip_rom_deg": 70.0,
                }
            ]
            side = [
                {
                    "participant": "P01",
                    "negative_endpoint_deg": -15.0,
                    "positive_endpoint_deg": 15.0,
                    "worn_side_rom_deg": 30.0,
                }
            ]
            rom_analyze.create_plots(root, output, flexion, side, None)
            pairs = [
                {
                    "run": "synthetic",
                    "participant": "P01",
                    "dof": "mcp",
                    "trial": 1,
                    "time_s": index * 0.1,
                    "reference_deg": float(index),
                    "motor_estimate_deg": float(index) + 0.2,
                    "trial_quality_ok": 1,
                }
                for index in range(10)
            ]
            participants = [
                {
                    "participant": "P01",
                    "dof": "mcp",
                    "mae_deg": 0.2,
                }
            ]
            rom_analyze.create_motor_plots(output, pairs, participants)
            self.assertTrue((output / "flexion_rom.svg").exists())
            self.assertTrue((output / "side_swing_ranges.png").exists())
            self.assertTrue((output / "motor_reference_agreement.svg").exists())
            self.assertTrue((output / "motor_error_individual.png").exists())
            self.assertTrue((output / "motor_representative_timeseries.svg").exists())

    def test_encoder_unwrap_handles_both_wrap_directions(self):
        rows = [
            {"host_time_ns": "1", "mcp_p": "4090"},
            {"host_time_ns": "2", "mcp_p": "2"},
            {"host_time_ns": "3", "mcp_p": "4090"},
        ]
        samples = rom_analyze.unwrap_encoder_rows(rows, "mcp_p")
        scale = 360.0 / 4096.0
        self.assertAlmostEqual(samples[1][2] - samples[0][2], 8 * scale)
        self.assertAlmostEqual(samples[2][2], samples[0][2])

    def test_motor_interpolation_rejects_large_gap(self):
        samples = [(0, 1000, 0.0), (40_000_000, 1010, 4.0)]
        self.assertAlmostEqual(
            rom_analyze.interpolate_motor_deg(samples, 20_000_000), 2.0
        )
        self.assertIsNone(
            rom_analyze.interpolate_motor_deg(samples, 100_000_000)
        )

    def test_three_point_affine_fit_recovers_known_mapping(self):
        fit = rom_analyze.fit_affine([(0.0, 1.0), (10.0, 21.0), (20.0, 41.0)])
        self.assertAlmostEqual(fit["slope"], 2.0)
        self.assertAlmostEqual(fit["intercept"], 1.0)
        self.assertAlmostEqual(fit["rmse"], 0.0)

    def test_side_three_point_fit_recovers_transmission_ratio(self):
        fit = rom_analyze.fit_affine(
            [(-40.0, -10.0), (0.0, 0.0), (40.0, 10.0)]
        )
        self.assertAlmostEqual(fit["slope"], 0.25)
        self.assertAlmostEqual(fit["intercept"], 0.0)
        self.assertAlmostEqual(fit["rmse"], 0.0)

    def test_trial1_two_endpoint_calibration_recovers_mapping(self):
        with tempfile.TemporaryDirectory() as temp_name:
            run_dir = Path(temp_name) / "worn-isolated_mcp_trial1"
            run_dir.mkdir()
            metadata = {
                "participant": "P01",
                "dof": "mcp",
                "motor_calibration": {
                    "method": rom_analyze.TRIAL1_CALIBRATION_METHOD,
                    "source_trial": 1,
                },
            }
            events = [
                {
                    "host_time_ns": "4000000000",
                    "event": "calibration_finish",
                    "trial": "1",
                    "detail": "",
                }
            ]
            endpoints = [
                {
                    "trial": 1,
                    "endpoint": 1,
                    "request_time_ns": 1_000_000_000,
                    "window_start_ns": 1_200_000_000,
                    "window_end_ns": 2_200_000_000,
                    "angle_deg": 0.0,
                    "sd_deg": 0.1,
                    "quality_ok": 1,
                },
                {
                    "trial": 1,
                    "endpoint": 2,
                    "request_time_ns": 2_500_000_000,
                    "window_start_ns": 2_700_000_000,
                    "window_end_ns": 3_700_000_000,
                    "angle_deg": 90.0,
                    "sd_deg": 0.1,
                    "quality_ok": 1,
                },
            ]
            telemetry = []
            sequence = 0
            for start_ns, raw in ((1_200_000_000, 1000), (2_700_000_000, 1512)):
                for index in range(51):
                    telemetry.append(
                        {
                            "host_time_ns": str(start_ns + index * 20_000_000),
                            "seq": str(sequence),
                            "mcp_p": str(raw),
                        }
                    )
                    sequence += 1
            args = SimpleNamespace(min_valid_pct=95.0, max_dropout_pct=5.0)
            model, rows, _ = rom_analyze.build_trial1_endpoint_calibration(
                run_dir, metadata, events, telemetry, endpoints, args
            )
            self.assertEqual(len(rows), 2)
            self.assertTrue(all(row["selected_for_fit"] == 1 for row in rows))
            self.assertAlmostEqual(model["slope"], 2.0, places=6)
            self.assertAlmostEqual(model["reference_span"], 90.0)

    def test_trial1_is_excluded_from_independent_motor_validation(self):
        with tempfile.TemporaryDirectory() as temp_name:
            run_dir = Path(temp_name) / "worn-isolated_mcp_five_cycles"
            run_dir.mkdir()
            rom_analyze.write_csv(
                run_dir / "events.csv",
                [
                    {"host_time_ns": 0, "event": "trial_start", "trial": 1, "detail": ""},
                    {"host_time_ns": 10, "event": "trial_finish", "trial": 1, "detail": ""},
                    {"host_time_ns": 20, "event": "calibration_finish", "trial": 1, "detail": ""},
                    {"host_time_ns": 30, "event": "trial_start", "trial": 2, "detail": ""},
                    {"host_time_ns": 40, "event": "trial_finish", "trial": 2, "detail": ""},
                ],
                ["host_time_ns", "event", "trial", "detail"],
            )
            metadata = {
                "schema_version": 12,
                "participant": "P01",
                "dof": "mcp",
                "servo_mapping": rom_analyze.DOF_SERVO,
                "motor_calibration": {
                    "method": rom_analyze.TRIAL1_CALIBRATION_METHOD,
                    "source_trial": 1,
                },
            }
            trial_rows = [
                {"trial": 1, "quality_ok": 1},
                {"trial": 2, "quality_ok": 1},
            ]
            endpoint_rows = [
                {
                    "trial": trial,
                    "endpoint": endpoint,
                    "window_start_ns": 0,
                    "window_end_ns": 1,
                    "angle_deg": angle,
                    "quality_ok": 1,
                }
                for trial in (1, 2)
                for endpoint, angle in ((1, 0.0), (2, 90.0))
            ]
            args = SimpleNamespace(min_valid_pct=95.0, max_dropout_pct=5.0)
            model = {
                "origin": 0.0,
                "slope": 1.0,
                "intercept": 0.0,
                "reference_min": 0.0,
                "reference_max": 90.0,
            }
            with patch.object(
                rom_analyze,
                "build_trial1_endpoint_calibration",
                return_value=(model, [], []),
            ):
                _, endpoint_comparisons, motor_trials, _ = rom_analyze.analyze_motor_run(
                    run_dir, metadata, trial_rows, endpoint_rows, args
                )
            self.assertEqual({row["trial"] for row in endpoint_comparisons}, {2})
            self.assertEqual([row["trial"] for row in motor_trials], [2])

    def test_incomplete_capture_is_excluded(self):
        reason = rom_analyze.incomplete_run_reason(
            {"target_cycles": 3, "completed_cycles": 0}
        )
        self.assertEqual(reason, "incomplete_cycles=0/3")

    def test_isolation_fault_is_excluded(self):
        reason = rom_analyze.incomplete_run_reason(
            {
                "capture_status": "completed",
                "target_cycles": 3,
                "completed_cycles": 3,
                "isolation_fault": True,
            }
        )
        self.assertEqual(reason, "isolation_fault=true")

    def test_participant_is_statistical_unit(self):
        trials = []
        for trial, rom in enumerate([81.0, 82.0, 83.0], start=1):
            trials.append(
                {
                    "participant": "P01",
                    "condition": rom_analyze.ACTIVE_CONDITION,
                    "dof": "mcp",
                    "trial": trial,
                    "q_min_deg": 0.0,
                    "q_max_deg": rom,
                    "rom_deg": rom,
                    "quality_ok": 1,
                }
            )
        summary = rom_analyze.participant_summaries(trials)
        flexion = rom_analyze.worn_flexion(summary)
        self.assertEqual(len(flexion), 1)
        self.assertAlmostEqual(float(flexion[0]["mcp_q_min_deg"]), 0.0)
        self.assertAlmostEqual(float(flexion[0]["mcp_q_max_deg"]), 82.0)
        self.assertAlmostEqual(float(flexion[0]["mcp_rom_deg"]), 82.0)

    def test_missing_triggered_endpoint_config_is_rejected(self):
        with tempfile.TemporaryDirectory() as temp_name:
            run_dir = Path(temp_name)
            (run_dir / "metadata.json").write_text(
                json.dumps(
                    {"participant": "P01", "condition": rom_analyze.ACTIVE_CONDITION, "dof": "mcp"}
                ),
                encoding="utf-8",
            )
            args = SimpleNamespace(
                min_valid_pct=95.0,
                max_dropout_pct=5.0,
                max_endpoint_sd=0.5,
                max_endpoint_drift=1.0,
            )
            with self.assertRaisesRegex(ValueError, "triggered_median"):
                rom_analyze.analyze_run(run_dir, args)

    def test_triggered_analysis_cli_uses_e_windows(self):
        with tempfile.TemporaryDirectory() as temp_name:
            root = Path(temp_name)
            run_dir = root / "data" / "P01" / "worn-isolated_mcp_triggered"
            run_dir.mkdir(parents=True)
            (run_dir / "metadata.json").write_text(
                json.dumps(
                    {
                        "schema_version": 5,
                        "participant": "P01",
                        "condition": rom_analyze.ACTIVE_CONDITION,
                        "dof": "mcp",
                        "capture_status": "completed",
                        "completed_cycles": 1,
                        "target_cycles": 1,
                        "calibration_completed": True,
                        "servo_mapping": rom_analyze.DOF_SERVO,
                        "safety_mode": "tested_dof_free_other_two_position_hold",
                        "isolation": {
                            "free_dof": "mcp",
                            "free_servo_id": 2,
                            "held_servo_ids": [1, 3],
                            "hold_torque_limit": 300,
                            "firmware_watchdog_timeout_ms": 1500,
                        },
                        "motor_calibration": {
                            "method": "three_pose_linear",
                            "points": 3,
                            "encoder_counts_per_rev": 4096,
                            "max_alignment_gap_ms": 60,
                        },
                        "endpoint_sampling": {
                            "method": "triggered_median",
                            "delay_s": 0.2,
                            "window_s": 1.0,
                        },
                    }
                ),
                encoding="utf-8",
            )
            base_ns = int(1000e9)
            with (run_dir / "events.csv").open("w", newline="", encoding="utf-8") as file:
                writer = csv.DictWriter(
                    file, fieldnames=["host_time_ns", "event", "trial", "detail"]
                )
                writer.writeheader()
                writer.writerows(
                    [
                        {"host_time_ns": base_ns, "event": "calibration_start", "trial": "", "detail": ""},
                        {"host_time_ns": base_ns + int(1e9), "event": "calibration_endpoint", "trial": "", "detail": "point_1"},
                        {"host_time_ns": base_ns + int(3e9), "event": "calibration_endpoint", "trial": "", "detail": "point_2"},
                        {"host_time_ns": base_ns + int(5e9), "event": "calibration_endpoint", "trial": "", "detail": "point_3"},
                        {"host_time_ns": base_ns + int(6.3e9), "event": "calibration_finish", "trial": "", "detail": ""},
                        {"host_time_ns": base_ns + int(7e9), "event": "trial_start", "trial": 1, "detail": ""},
                        {"host_time_ns": base_ns + int(8e9), "event": "endpoint", "trial": 1, "detail": "endpoint_1"},
                        {"host_time_ns": base_ns + int(10e9), "event": "endpoint", "trial": 1, "detail": "endpoint_2"},
                        {"host_time_ns": base_ns + int(12e9), "event": "trial_finish", "trial": 1, "detail": ""},
                    ]
                )
            with (run_dir / "frames.csv").open("w", newline="", encoding="utf-8") as file:
                writer = csv.DictWriter(
                    file, fieldnames=["host_time_ns", "trial", "mcp_deg"]
                )
                writer.writeheader()
                for index in range(626):
                    time_s = index * 0.02
                    angle = 0.0
                    if 3.0 <= time_s <= 4.4:
                        angle = 45.0
                    elif 5.0 <= time_s <= 6.4 or 10.0 <= time_s <= 11.4:
                        angle = 90.0
                    writer.writerow(
                        {
                            "host_time_ns": base_ns + int(time_s * 1e9),
                            "trial": 1,
                            "mcp_deg": angle,
                        }
                    )
            with (run_dir / "telemetry.csv").open("w", newline="", encoding="utf-8") as file:
                fields = [
                    "host_time_ns", "ms", "seq", "side_p", "mcp_p",
                    "pip_p", "as_raw", "side_deg", "hold", "free_id",
                ]
                writer = csv.DictWriter(file, fieldnames=fields)
                writer.writeheader()
                for index in range(626):
                    time_s = index * 0.02
                    angle = 0.0
                    if 3.0 <= time_s <= 4.4:
                        angle = 45.0
                    elif 5.0 <= time_s <= 6.4 or 10.0 <= time_s <= 11.4:
                        angle = 90.0
                    raw = 1000 + round(angle * 4096.0 / 360.0)
                    writer.writerow(
                        {
                            "host_time_ns": base_ns + int(time_s * 1e9),
                            "ms": index * 20,
                            "seq": index,
                            "side_p": 1500,
                            "mcp_p": raw,
                            "pip_p": 2500,
                            "as_raw": 2000,
                            "side_deg": 0.0,
                            "hold": 1,
                            "free_id": 2,
                        }
                    )
            output = root / "results"
            argv = [
                "rom_analyze.py", "--data", str(root / "data"),
                "--output", str(output), "--no-plots",
            ]
            with patch.object(sys, "argv", argv):
                rom_analyze.main()
            with (output / "rom_endpoints.csv").open(encoding="utf-8-sig") as file:
                endpoints = list(csv.DictReader(file))
            with (output / "rom_trials.csv").open(encoding="utf-8-sig") as file:
                trials = list(csv.DictReader(file))
            self.assertEqual(len(endpoints), 2)
            self.assertTrue(all(row["quality_ok"] == "1" for row in endpoints))
            self.assertAlmostEqual(float(trials[0]["rom_deg"]), 90.0, delta=0.1)
            self.assertTrue((output / "participant_summary.csv").exists())
            self.assertTrue((output / "flexion_summary.csv").exists())
            self.assertTrue((output / "motor_calibration.csv").exists())
            self.assertTrue((output / "motor_error_trials.csv").exists())
            self.assertTrue((output / "motor_error_participants.csv").exists())
            self.assertTrue((output / "motor_error_descriptive.csv").exists())
            self.assertTrue((output / "paper_summary.md").exists())


if __name__ == "__main__":
    unittest.main()
