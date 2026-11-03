#!/usr/bin/env python3
"""response_rate_test 的纯离线测试；不会打开串口或驱动舵机。"""

from __future__ import annotations

import csv
import json
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import response_analyze
import response_capture


class ProtocolTests(unittest.TestCase):
    def test_yes_no_confirmation_only_accepts_y(self):
        self.assertTrue(response_capture.confirmed_yes("y"))
        self.assertTrue(response_capture.confirmed_yes(" Y "))
        self.assertFalse(response_capture.confirmed_yes("n"))
        self.assertFalse(response_capture.confirmed_yes(""))
        self.assertFalse(response_capture.confirmed_yes("yes"))

    def test_firmware_source_matches_host_motion_profile(self):
        source = (response_capture.BASE_DIR / "response_rate_test.ino").read_text(encoding="utf-8")
        self.assertIn("Mglove response_rate_test v4", source)
        self.assertIn("TEST_SPEED_COUNTS_PER_S = 4095", source)
        self.assertIn("EXTENDED_PEAK_SPEED_PRODUCT_LIMIT = 644000UL", source)
        self.assertIn("Mglove response_rate_test v4.2", source)
        self.assertIn("CENTER_SPEED_COUNTS_PER_S = 300", source)
        self.assertIn("TEST_ACC = 0", source)
        self.assertIn("CENTER_ACC = 5", source)
        self.assertIn("STATE_SETTLING", source)
        self.assertIn("OK settling", source)
        self.assertIn("SETTLE_STABLE_MS = 500", source)
        self.assertIn("startSettling(uint32_t nowMs)", source)
        self.assertIn("settleStartMs = nowMs", source)
        self.assertNotIn("settleStartMs = millis()", source)
        self.assertIn("speed_unit=encoder_counts_per_second", source)
        self.assertNotIn("signed_multiturn_position", source)
        self.assertNotIn("SMS_STS_MIN_ANGLE_LIMIT_L", source)
        self.assertNotIn("SMS_STS_MAX_ANGLE_LIMIT_L", source)
        self.assertNotIn("smsSts.ServoMode", source)

        example = json.loads(
            (response_capture.BASE_DIR / "test_config_P01_side.json").read_text(encoding="utf-8")
        )
        self.assertEqual(example["firmware"], response_capture.EXPECTED_FIRMWARE_PROFILE)

    def test_parse_frame(self):
        line = "F us=123 q=4 st=4 j=2 f=750 tp=2010 ap=2008 e=0"
        record = response_capture.parse_frame_line(line)
        self.assertIsNotNone(record)
        self.assertEqual(record["us"], 123)
        self.assertEqual(record["f"], 750)
        self.assertNotIn("ok", record)

    def test_reject_incomplete_frame(self):
        self.assertIsNone(response_capture.parse_frame_line("F us=1 q=2"))
        self.assertIsNone(response_capture.parse_frame_line("INFO ready"))

    def test_parse_health(self):
        self.assertEqual(
            response_capture.parse_health_line("H us=50 st=4 p1=1000 p2=2000 p3=3000 sp=-5 c=20 v=74 tm=31"),
            {"us": 50, "st": 4, "p1": 1000, "p2": 2000, "p3": 3000,
             "sp": -5, "c": 20, "v": 74, "tm": 31},
        )

    def test_reject_stitched_frame_and_health_without_killing_capture(self):
        valid_frame = "F us=10 q=1 st=4 j=2 f=2500 tp=2108 ap=2107 e=0"
        stitched = (
            "F us=20 q=2 st=4 j=2 f=2500 tp=1988 ap=1993 e=0"
            "H us=25 st=4 p1=2422 p2=1990 p3=2030 sp=-800 c=0 v=68 tm=38"
        )
        valid_health = "H us=30 st=4 p1=2422 p2=2107 p3=2030 sp=0 c=0 v=72 tm=38"
        self.assertIsNone(response_capture.parse_frame_line(stitched))
        self.assertIsNone(response_capture.parse_health_line(stitched))
        self.assertIsNone(response_capture.parse_frame_line(valid_frame + " p2=1990"))
        self.assertIsNone(response_capture.parse_frame_line(valid_frame + " st=4"))
        with tempfile.TemporaryDirectory() as temporary:
            capture = response_capture.SerialCapture(Mock(), Path(temporary))
            capture.set_context({
                "dof": "mcp", "repeat": 2, "segment": "sweep_2500",
                "kind": "sweep", "frequency_hz": 2.5,
                "center_raw": 2108, "amplitude_raw": 120,
            })
            try:
                for line in (valid_frame, stitched, valid_health):
                    capture._process_serial_line((line + "\n").encode("ascii"))
                frames, health = capture.rows_for("mcp", 2, "sweep_2500")
                self.assertEqual(len(frames), 1)
                self.assertEqual(len(health), 1)
                self.assertIn(stitched, capture.messages)
                with (Path(temporary) / "telemetry.csv").open(newline="", encoding="utf-8") as file:
                    self.assertEqual(len(list(csv.DictReader(file))), 1)
            finally:
                capture.raw_file.close()
                capture.telemetry_file.close()
                capture.health_file.close()

    def test_reader_failure_attempts_torque_off_and_surfaces_error(self):
        with tempfile.TemporaryDirectory() as temporary:
            serial = Mock()
            capture = response_capture.SerialCapture(serial, Path(temporary))
            try:
                capture._reader_failed(OSError("offline write failed"))
                serial.write.assert_called_once_with(b"x\n")
                with self.assertRaisesRegex(RuntimeError, "SERIAL_ERROR OSError"):
                    capture.wait_message(0, lambda _line: False, 1.0)
            finally:
                capture.raw_file.close()
                capture.telemetry_file.close()
                capture.health_file.close()

    def test_startup_diagnostic_for_no_data(self):
        message = response_capture.firmware_startup_diagnostic(
            [], "COM7", 115200, "Mglove response_rate_test v1",
        )
        self.assertIn("没有收到任何串口数据", message)
        self.assertIn("COM7", message)

    def test_startup_diagnostic_for_rom_firmware(self):
        message = response_capture.firmware_startup_diagnostic(
            ["=== Mglove human_rom_test ===", "R us=1"],
            "COM7", 115200, "Mglove response_rate_test v1",
        )
        self.assertIn("human_rom_test", message)
        self.assertIn("重新上传", message)

    def test_startup_diagnostic_for_garbled_data(self):
        message = response_capture.firmware_startup_diagnostic(
            ["=\ufffd"], "COM7", 115200, "Mglove response_rate_test v1",
        )
        self.assertIn("乱码", message)
        self.assertIn("115200", message)

    def test_startup_diagnostic_for_wrong_text_protocol(self):
        message = response_capture.firmware_startup_diagnostic(
            ["some other firmware"], "COM7", 115200, "Mglove response_rate_test v1",
        )
        self.assertIn("不是Mglove response_rate_test v1协议", message)

    def test_startup_diagnostic_rejects_old_response_firmware(self):
        message = response_capture.firmware_startup_diagnostic(
            ["=== Mglove response_rate_test v1 ==="],
            "COM7", 115200, "Mglove response_rate_test v4",
        )
        self.assertIn("旧版响应测试固件", message)
        self.assertIn("v4", message)

    def test_space_or_escape_triggers_immediate_stop_command(self):
        capture = response_capture.SerialCapture.__new__(response_capture.SerialCapture)
        capture.messages = []
        capture.message_condition = response_capture.threading.Condition()
        capture.send = Mock()
        with patch.object(response_capture, "emergency_stop_key_pressed", return_value=True):
            with self.assertRaises(response_capture.EmergencyStopError):
                capture.wait_message(0, lambda _line: False, 1.0)
        capture.send.assert_called_once_with("x")


class ScheduleTests(unittest.TestCase):
    def test_rom_percent_prompt_retries_and_can_cancel(self):
        with patch("builtins.input", side_effect=["40", "", "50"]):
            self.assertEqual(response_capture.prompt_rom_percent(), 50)
        with patch("builtins.input", return_value="80"):
            self.assertEqual(response_capture.prompt_rom_percent(), 80)
        with patch("builtins.input", return_value="q"):
            with self.assertRaises(SystemExit):
                response_capture.prompt_rom_percent()

    def test_selected_amplitude_uses_rom_endpoints_and_stays_bounded(self):
        config = json.loads(
            (response_capture.BASE_DIR / "test_config_P01_mcp.json").read_text(encoding="utf-8")
        )
        item = config["dofs"]["mcp"]
        self.assertEqual(response_capture.selected_amplitude_raw(item, 50), 75)
        self.assertEqual(response_capture.selected_amplitude_raw(item, 80), 120)
        response_capture.apply_selected_rom_percent(config, 50)
        self.assertEqual(item["formal_amplitude_raw"], 75)
        self.assertEqual(item["preflight_amplitude_raw"], 75)
        self.assertEqual(config["selected_rom_percent"], 50)
        self.assertEqual(config["formal_peak_to_peak_rom_fraction"], 0.5)
        self.assertEqual(config["preflight_peak_to_peak_rom_fraction"], 0.5)
        with self.assertRaises(ValueError):
            response_capture.selected_amplitude_raw(item, 90)
        item["center_raw"] = 4090
        with self.assertRaises(ValueError):
            response_capture.selected_amplitude_raw(item, 50)

    def test_existing_configs_still_match_quality_checked_rom_sources(self):
        for dof in ("mcp", "side"):
            config = json.loads(
                (response_capture.BASE_DIR / f"test_config_P01_{dof}.json").read_text(encoding="utf-8")
            )
            item = config["dofs"][dof]
            response_capture.validate_source_rom_config(dof, item, "P01")
            tampered = dict(item, low_raw=int(item["low_raw"]) - 10)
            with self.assertRaises(ValueError):
                response_capture.validate_source_rom_config(dof, tampered, "P01")

    def test_pip_rom50_delay20_config_uses_quality_checked_motor_endpoints(self):
        config = json.loads(
            (response_capture.BASE_DIR / "test_config_P01_pip_rom50_delay20.json")
            .read_text(encoding="utf-8")
        )
        item = config["dofs"]["pip"]
        source = response_capture.load_rom_result(Path(item["source_result_dir"]), "pip")
        response_capture.validate_source_rom_config("pip", item, "P01")
        response_capture.validate_dof_motion_config("pip", item)
        response_capture.validate_firmware_profile(config)
        response_capture.validate_decision_policy(config)
        self.assertEqual(config["selected_dofs"], ["pip"])
        self.assertEqual(config["required_rom_percent"], 50)
        self.assertEqual(config["tracking_criterion"], "delay20")
        self.assertEqual((config["preflight_frequency_hz"], config["formal_start_frequency_hz"]),
                         (0.5, 2.0))
        self.assertEqual((item["low_raw"], item["high_raw"], item["center_raw"]),
                         (2357, 2588, 2472))
        self.assertEqual(item["span_raw"], source["span_raw"])
        self.assertEqual(response_capture.selected_amplitude_raw(item, 50), 57)
        self.assertEqual((item["preflight_amplitude_raw"], item["formal_amplitude_raw"]),
                         (57, 57))
        self.assertEqual((item["center_raw"] - 57, item["center_raw"] + 57),
                         (2415, 2529))

    def test_pip_start_outside_source_rom_stops_before_motion(self):
        config_path = response_capture.BASE_DIR / "test_config_P01_pip_rom50_delay20.json"
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "run"
            args = SimpleNamespace(
                config=config_path, port="COM8", baud=115200, reset_wait=0,
                output=output, no_analyze=True,
            )
            fake_serial = SimpleNamespace(Serial=Mock(return_value=Mock()))
            fake_capture = Mock()
            fake_capture.wait_health.return_value = {"p1": 2000, "p2": 2108, "p3": 2030}
            with patch("builtins.input", side_effect=["50", "y"]):
                with patch.object(response_capture, "_load_serial_module", return_value=fake_serial):
                    with patch.object(response_capture, "SerialCapture", return_value=fake_capture):
                        with patch.object(response_capture, "ExperimentRunner") as runner:
                            with patch.object(response_capture.time, "sleep"):
                                with self.assertRaisesRegex(RuntimeError, "不在来源ROM的2357..2588内"):
                                    response_capture.run_experiment(args)
            runner.assert_not_called()
            self.assertEqual(
                json.loads((output / "metadata.json").read_text(encoding="utf-8"))["capture_status"],
                "failed",
            )

    def test_manual_mcp_reanchor_is_conservative_and_explicit(self):
        original = json.loads(
            (response_capture.BASE_DIR / "test_config_P01_mcp.json").read_text(encoding="utf-8")
        )
        anchored = response_capture.reanchor_mcp_config(original, 2265, 1740)
        item = anchored["dofs"]["mcp"]
        self.assertEqual((item["low_raw"], item["high_raw"], item["center_raw"]), (1963, 2265, 2114))
        self.assertEqual(item["span_raw"], 302)
        self.assertEqual(response_capture.selected_amplitude_raw(item, 50), 75)
        self.assertEqual(item["manual_range_reanchor"]["meaning"],
                         "conservative_servo_test_interval_not_new_human_rom")
        response_capture.validate_source_rom_config("mcp", item, "P01")
        self.assertEqual(original["dofs"]["mcp"]["low_raw"], 2620)
        self.assertNotIn("manual_range_reanchor", original["dofs"]["mcp"])
        for changes in (
            {"low_raw": 1962},
            {"high_raw": 2266},
            {"center_raw": 2115},
            {"manual_range_reanchor": dict(item["manual_range_reanchor"], witnessed_low_raw=2000)},
        ):
            with self.subTest(changes=changes):
                tampered = dict(item, **changes)
                with self.assertRaises(ValueError):
                    response_capture.validate_source_rom_config("mcp", tampered, "P01")
        with self.assertRaises(ValueError):
            response_capture.reanchor_mcp_config(original, 2265, 1970)
        with self.assertRaises(ValueError):
            response_capture.reanchor_mcp_config(original, 250, 0)

    def test_manual_side_reanchor_requires_witnessed_full_source_span(self):
        original = json.loads(
            (response_capture.BASE_DIR / "test_config_P01_side.json").read_text(encoding="utf-8")
        )
        with self.assertRaises(ValueError):
            response_capture.reanchor_servo_config(original, "side", 2197, 2026)
        anchored = response_capture.reanchor_servo_config(
            original, "side", 2197, 1738, witness_mode="controlled",
        )
        item = anchored["dofs"]["side"]
        self.assertEqual((item["low_raw"], item["high_raw"], item["center_raw"]),
                         (1738, 2197, 1968))
        self.assertEqual(item["span_raw"], 459)
        self.assertEqual(response_capture.selected_amplitude_raw(item, 50), 114)
        self.assertEqual(item["manual_range_reanchor"]["method"],
                         "source_span_with_firmware_witnessed_subset")
        self.assertEqual(item["manual_range_reanchor"]["measured_via"],
                         "response_rate_test v4 F ap for ID 3, controlled firmware motion")
        response_capture.validate_source_rom_config("side", item, "P01")
        response_capture.apply_selected_rom_percent(anchored, 50)
        with tempfile.TemporaryDirectory() as temporary:
            summary_path = Path(temporary) / "summary.md"
            response_analyze._write_markdown(summary_path, anchored, [])
            self.assertIn("固件受控运动的编码遥测到达1738", summary_path.read_text(encoding="utf-8"))
        self.assertEqual(original["dofs"]["side"]["low_raw"], 1815)
        for changes in (
            {"low_raw": 1737},
            {"high_raw": 2198},
            {"center_raw": 1967},
            {"manual_range_reanchor": dict(item["manual_range_reanchor"], witnessed_low_raw=2026)},
            {"manual_range_reanchor": dict(item["manual_range_reanchor"], source_rom_span_raw=460)},
        ):
            with self.subTest(changes=changes):
                with self.assertRaises(ValueError):
                    response_capture.validate_source_rom_config("side", dict(item, **changes), "P01")

    def test_reanchored_start_rejects_position_outside_range_before_motion(self):
        original = json.loads(
            (response_capture.BASE_DIR / "test_config_P01_mcp.json").read_text(encoding="utf-8")
        )
        anchored = response_capture.reanchor_mcp_config(original, 2265, 1740)
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            config_path = root / "anchored.json"
            config_path.write_text(json.dumps(anchored), encoding="utf-8")
            args = SimpleNamespace(
                config=config_path, port="COM8", baud=115200, reset_wait=0,
                output=root / "run", no_analyze=True,
            )
            fake_serial = SimpleNamespace(Serial=Mock(return_value=Mock()))
            fake_capture = Mock()
            fake_capture.wait_health.return_value = {"p1": 2000, "p2": 1740, "p3": 2000}
            with patch("builtins.input", side_effect=["50", "y"]):
                with patch.object(response_capture, "_load_serial_module", return_value=fake_serial):
                    with patch.object(response_capture, "SerialCapture", return_value=fake_capture):
                        with patch.object(response_capture, "ExperimentRunner") as runner:
                            with patch.object(response_capture.time, "sleep"):
                                with self.assertRaisesRegex(RuntimeError, "不在重新锚定"):
                                    response_capture.run_experiment(args)
            runner.assert_not_called()
            self.assertEqual(
                json.loads((root / "run" / "metadata.json").read_text(encoding="utf-8"))["capture_status"],
                "failed",
            )

    def test_reanchored_analysis_labels_not_new_human_rom(self):
        original = json.loads(
            (response_capture.BASE_DIR / "test_config_P01_mcp.json").read_text(encoding="utf-8")
        )
        anchored = response_capture.reanchor_mcp_config(original, 2265, 1740)
        response_capture.apply_selected_rom_percent(anchored, 50)
        self.assertEqual(
            response_analyze.range_basis_for_dof(anchored, "mcp"),
            "conservative_reanchored_servo_interval",
        )
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "summary.md"
            response_analyze._write_markdown(path, anchored, [])
            body = path.read_text(encoding="utf-8")
            self.assertIn("不是重新测得的人体ROM", body)
            self.assertIn("1963..2265", body)
            self.assertIn("50%", body)

    def test_cancel_before_serial_or_result_directory_creation(self):
        config_path = response_capture.BASE_DIR / "test_config_P01_mcp.json"
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "not_created"
            args = SimpleNamespace(config=config_path, port="COM8", output=output)
            with patch.object(response_capture, "validate_source_rom_config"):
                with patch.object(response_capture, "_load_serial_module") as serial_loader:
                    with patch("builtins.input", return_value="q"):
                        with self.assertRaises(SystemExit):
                            response_capture.run_experiment(args)
            self.assertFalse(output.exists())
            serial_loader.assert_not_called()

    def test_mcp_rom80_delay20_config_and_percent_lock(self):
        config_path = (
            response_capture.BASE_DIR
            / "test_config_P01_mcp_anchor2259_span302_rom80_delay20.json"
        )
        config = json.loads(config_path.read_text(encoding="utf-8"))
        item = config["dofs"]["mcp"]
        response_capture.validate_dof_motion_config("mcp", item)
        response_capture.validate_source_rom_config("mcp", item, "P01")
        response_capture.validate_decision_policy(config)
        self.assertEqual(config["required_rom_percent"], 80)
        self.assertEqual(config["tracking_criterion"], "delay20")
        self.assertEqual(config["preflight_frequency_hz"], 0.5)
        self.assertEqual(config["formal_start_frequency_hz"], 2.0)
        self.assertEqual((item["low_raw"], item["high_raw"], item["center_raw"]),
                         (1957, 2259, 2108))
        self.assertEqual(response_capture.selected_amplitude_raw(item, 80), 120)
        self.assertEqual((item["preflight_amplitude_raw"], item["formal_amplitude_raw"]),
                         (120, 120))
        self.assertEqual((item["center_raw"] - 120, item["center_raw"] + 120),
                         (1988, 2228))
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "not_created"
            args = SimpleNamespace(config=config_path, port="COM8", output=output)
            with patch.object(response_capture, "_load_serial_module") as serial_loader:
                with patch("builtins.input", return_value="50"):
                    with self.assertRaisesRegex(SystemExit, "仅用于80%测试"):
                        response_capture.run_experiment(args)
            self.assertFalse(output.exists())
            serial_loader.assert_not_called()
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "mock_mcp_rom80_delay20"
            args = SimpleNamespace(
                config=config_path, port="COM8", baud=115200, reset_wait=0,
                output=output, no_analyze=True,
            )
            fake_serial = SimpleNamespace(Serial=Mock(return_value=Mock()))
            fake_capture = Mock()
            fake_capture.wait_health.return_value = {"p1": 2000, "p2": 2259, "p3": 2000}
            fake_runner = Mock()
            fake_runner.run_axis.return_value = 3.0
            with patch("builtins.input", side_effect=["80", "y"]):
                with patch.object(response_capture, "_load_serial_module", return_value=fake_serial):
                    with patch.object(response_capture, "SerialCapture", return_value=fake_capture):
                        with patch.object(response_capture, "ExperimentRunner", return_value=fake_runner):
                            with patch.object(response_capture.time, "sleep"):
                                self.assertEqual(response_capture.run_experiment(args), output)
            saved = json.loads((output / "test_config.json").read_text(encoding="utf-8"))
            metadata = json.loads((output / "metadata.json").read_text(encoding="utf-8"))
            self.assertEqual(saved["selected_rom_percent"], 80)
            self.assertEqual(saved["tracking_criterion"], "delay20")
            self.assertEqual(saved["dofs"]["mcp"]["preflight_amplitude_raw"], 120)
            self.assertEqual(saved["dofs"]["mcp"]["formal_amplitude_raw"], 120)
            self.assertEqual(metadata["amplitude_raw_by_dof"], {"mcp": 120})
            fake_runner.run_axis.assert_called_once_with("mcp")

    def test_mcp_rom50_extended8hz_config_and_sweep_limit(self):
        config_path = (
            response_capture.BASE_DIR
            / "test_config_P01_mcp_anchor2259_span302_rom50_delay20_extended8hz.json"
        )
        config = json.loads(config_path.read_text(encoding="utf-8"))
        item = config["dofs"]["mcp"]
        response_capture.validate_dof_motion_config("mcp", item)
        response_capture.validate_source_rom_config("mcp", item, "P01")
        response_capture.validate_firmware_profile(config)
        response_capture.validate_decision_policy(config)
        self.assertEqual(config["required_rom_percent"], 50)
        self.assertEqual(config["maximum_frequency_hz"], 8.0)
        self.assertEqual(config["firmware"]["expected_banner"],
                         response_capture.EXTENDED_FIRMWARE_BANNER)
        self.assertEqual(
            response_capture.run_directory_name(
                "P01", ["mcp"], "20260914_220000", 50, True, "delay20", 8.0,
            ),
            "response_P01_mcp_rom50_reanchored_delay20ms_max8hz_20260914_220000",
        )
        self.assertEqual(response_capture.selected_amplitude_raw(item, 50), 75)
        self.assertEqual((item["center_raw"] - 75, item["center_raw"] + 75),
                         (2033, 2183))
        self.assertLess(2 * math.pi * 8.0 * 75, 4095)

        runner = response_capture.ExperimentRunner.__new__(response_capture.ExperimentRunner)
        runner.config = config
        calls = []

        def pass_all(dof, repetition, frequency_hz, amplitude_raw, kind):
            calls.append((frequency_hz, amplitude_raw))
            return {"pass": True}

        runner.run_valid_segment = pass_all
        self.assertEqual(runner.run_sweep("mcp", 1), 8.0)
        self.assertEqual(calls[0], (2.0, 75))
        self.assertEqual(calls[-1], (8.0, 75))
        self.assertTrue(any(frequency > 5.0 for frequency, _ in calls))
        self.assertTrue(all(frequency <= 8.0 and
                            abs(frequency / 0.05 - round(frequency / 0.05)) < 1e-9
                            for frequency, _ in calls))

        old_firmware = json.loads(json.dumps(config))
        old_firmware["firmware"]["expected_banner"] = "Mglove response_rate_test v4"
        with self.assertRaises(ValueError):
            response_capture.validate_firmware_profile(old_firmware)
        too_fast = json.loads(json.dumps(config))
        too_fast["dofs"]["mcp"]["low_raw"] = 1857
        with self.assertRaisesRegex(ValueError, "速度余量"):
            response_capture.validate_decision_policy(too_fast)
        old_banner = ["=== Mglove response_rate_test v4 ==="]
        self.assertIn("配置要求Mglove response_rate_test v4.1",
                      response_capture.firmware_startup_diagnostic(
                          old_banner, "COM8", 115200,
                          response_capture.EXTENDED_FIRMWARE_BANNER,
                      ))
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "not_created"
            args = SimpleNamespace(
                config=config_path, port="COM8", output=output, criterion="legacy",
            )
            with patch.object(response_capture, "_load_serial_module") as serial_loader:
                with patch("builtins.input", return_value="50"):
                    with self.assertRaisesRegex(SystemExit, "固定使用20 ms判据"):
                        response_capture.run_experiment(args)
            self.assertFalse(output.exists())
            serial_loader.assert_not_called()

    def test_pip_rom50_extended8hz_is_speed_bounded_and_hardware_blocked(self):
        config_path = (
            response_capture.BASE_DIR / "test_config_P01_pip_rom50_delay20_extended8hz.json"
        )
        config = json.loads(config_path.read_text(encoding="utf-8"))
        item = config["dofs"]["pip"]
        response_capture.validate_dof_motion_config("pip", item)
        response_capture.validate_source_rom_config("pip", item, "P01")
        response_capture.validate_firmware_profile(config)
        response_capture.validate_decision_policy(config)
        self.assertEqual(config["maximum_frequency_hz"], 8.0)
        self.assertEqual(config["required_rom_percent"], 50)
        self.assertEqual(config["firmware"]["expected_banner"],
                         response_capture.EXTENDED_FIRMWARE_BANNER)
        self.assertEqual(config["hardware_model_reported"], "STS3032")
        self.assertIsNone(config["supply_voltage_v"])
        self.assertTrue(config["run_blocked_reason"])
        self.assertEqual(response_capture.selected_amplitude_raw(item, 50), 57)
        self.assertEqual((item["center_raw"] - 57, item["center_raw"] + 57),
                         (2415, 2529))
        self.assertLess(2 * math.pi * 8.0 * 57, 0.95 * 4095)
        self.assertLess(8000 * 57, 619000)
        self.assertEqual(
            response_capture.run_directory_name(
                "P01", ["pip"], "20260915_010000", 50, False, "delay20", 8.0,
            ),
            "response_P01_pip_rom50_delay20ms_max8hz_20260915_010000",
        )

        runner = response_capture.ExperimentRunner.__new__(response_capture.ExperimentRunner)
        runner.config = config
        calls = []

        def pass_all(dof, repetition, frequency_hz, amplitude_raw, kind):
            calls.append((frequency_hz, amplitude_raw))
            return {"pass": True}

        runner.run_valid_segment = pass_all
        self.assertEqual(runner.run_sweep("pip", 1), 8.0)
        self.assertEqual(calls[0], (2.0, 57))
        self.assertEqual(calls[-1], (8.0, 57))
        self.assertTrue(all(frequency <= 8.0 and
                            abs(frequency / 0.05 - round(frequency / 0.05)) < 1e-9
                            for frequency, _ in calls))

        too_fast = json.loads(json.dumps(config))
        too_fast["dofs"]["pip"]["high_raw"] = 2700
        with self.assertRaisesRegex(ValueError, "速度余量"):
            response_capture.validate_decision_policy(too_fast)
        wrong_axis = json.loads(json.dumps(config))
        wrong_axis["dofs"] = {"side": item}
        with self.assertRaisesRegex(ValueError, "仅用于PIP或MCP"):
            response_capture.validate_decision_policy(wrong_axis)

        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "must_not_exist"
            args = SimpleNamespace(config=config_path, port="COM8", output=output)
            with patch.object(response_capture, "_load_serial_module") as serial_loader:
                with patch("builtins.input") as prompt:
                    with self.assertRaisesRegex(SystemExit, "仅供离线准备"):
                        response_capture.run_experiment(args)
            self.assertFalse(output.exists())
            serial_loader.assert_not_called()
            prompt.assert_not_called()

    def test_pip_rom80_extended6p7hz_requires_operator_range_witness(self):
        config_path = (
            response_capture.BASE_DIR / "test_config_P01_pip_rom80_delay20_extended6p7hz.json"
        )
        config = json.loads(config_path.read_text(encoding="utf-8"))
        item = config["dofs"]["pip"]
        response_capture.validate_dof_motion_config("pip", item)
        response_capture.validate_source_rom_config("pip", item, "P01")
        response_capture.validate_firmware_profile(config)
        response_capture.validate_decision_policy(config)
        self.assertEqual(config["required_rom_percent"], 80)
        self.assertEqual(config["maximum_frequency_hz"], 6.7)
        self.assertEqual(config["firmware"]["expected_banner"],
                         response_capture.EXTENDED_FIRMWARE_BANNER)
        self.assertEqual(config["supply_voltage_v"], 7.4)
        self.assertIn("operator_selected", config["supply_voltage_basis"])
        self.assertTrue(config["operator_range_witness_required"])
        self.assertNotIn("run_blocked_reason", config)
        self.assertEqual(response_capture.selected_amplitude_raw(item, 80), 92)
        self.assertEqual((item["center_raw"] - 92, item["center_raw"] + 92),
                         (2380, 2564))
        self.assertLess(2 * math.pi * 6.7 * 92, 0.95 * 4095)
        self.assertLess(6700 * 92, response_capture.EXTENDED_PEAK_SPEED_PRODUCT_LIMIT)
        self.assertGreater(6750 * 92, response_capture.EXTENDED_PEAK_SPEED_PRODUCT_LIMIT)
        self.assertEqual(
            response_capture.run_directory_name(
                "P01", ["pip"], "20260915_020000", 80, False, "delay20", 6.7,
            ),
            "response_P01_pip_rom80_delay20ms_max6p7hz_20260915_020000",
        )

        runner = response_capture.ExperimentRunner.__new__(response_capture.ExperimentRunner)
        runner.config = config
        calls = []

        def pass_all(dof, repetition, frequency_hz, amplitude_raw, kind):
            calls.append((frequency_hz, amplitude_raw))
            return {"pass": True}

        runner.run_valid_segment = pass_all
        self.assertEqual(runner.run_sweep("pip", 1), 6.7)
        self.assertEqual(calls[0], (2.0, 92))
        self.assertEqual(calls[-1], (6.7, 92))
        self.assertTrue(all(frequency <= 6.7 and
                            abs(frequency / 0.05 - round(frequency / 0.05)) < 1e-9
                            for frequency, _ in calls))

        cap_too_high = json.loads(json.dumps(config))
        cap_too_high["maximum_frequency_hz"] = 6.75
        with self.assertRaisesRegex(ValueError, "频率上限"):
            response_capture.validate_decision_policy(cap_too_high)
        old_firmware = json.loads(json.dumps(config))
        old_firmware["firmware"]["expected_banner"] = "Mglove response_rate_test v4"
        with self.assertRaises(ValueError):
            response_capture.validate_firmware_profile(old_firmware)

        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "must_not_exist"
            args = SimpleNamespace(config=config_path, port="COM8", output=output)
            with patch.object(response_capture, "_load_serial_module") as serial_loader:
                with patch("builtins.input", side_effect=["80", "n"]) as prompt:
                    with self.assertRaisesRegex(SystemExit, "未确认当前目标区间"):
                        response_capture.run_experiment(args)
            self.assertFalse(output.exists())
            serial_loader.assert_not_called()
            self.assertIn("2380", prompt.call_args_list[1].args[0])
            self.assertIn("2564", prompt.call_args_list[1].args[0])

            with patch.object(response_capture, "_load_serial_module") as serial_loader:
                with patch("builtins.input", side_effect=["80", "y", "n"]) as prompt:
                    with self.assertRaisesRegex(SystemExit, "操作者未确认"):
                        response_capture.run_experiment(args)
            self.assertEqual(prompt.call_count, 3)
            self.assertFalse(output.exists())
            serial_loader.assert_not_called()

    def test_pip_rom80_mocked_run_records_operator_range_witness(self):
        config_path = (
            response_capture.BASE_DIR / "test_config_P01_pip_rom80_delay20_extended6p7hz.json"
        )
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "response_P01_pip_rom80_mock"
            args = SimpleNamespace(
                config=config_path, port="COM8", baud=115200, reset_wait=0,
                output=output, no_analyze=True,
            )
            fake_ser = Mock()
            fake_serial = SimpleNamespace(Serial=Mock(return_value=fake_ser))
            fake_capture = Mock()
            fake_capture.wait_health.return_value = {"p1": 2472, "p2": 2000, "p3": 2000}
            fake_runner = Mock()
            fake_runner.run_axis.return_value = 3.0
            with patch("builtins.input", side_effect=["80", "y", "y"]):
                with patch.object(response_capture, "_load_serial_module", return_value=fake_serial):
                    with patch.object(response_capture, "SerialCapture", return_value=fake_capture):
                        with patch.object(response_capture, "ExperimentRunner", return_value=fake_runner):
                            with patch.object(response_capture.time, "sleep"):
                                self.assertEqual(response_capture.run_experiment(args), output)
            saved = json.loads((output / "test_config.json").read_text(encoding="utf-8"))
            metadata = json.loads((output / "metadata.json").read_text(encoding="utf-8"))
            self.assertEqual(saved["operator_range_witness"]["target_raw_by_dof"]["pip"],
                             [2380, 2564])
            self.assertEqual(metadata["operator_range_witness"], saved["operator_range_witness"])
            self.assertEqual(metadata["supply_voltage_v"], 7.4)
            self.assertEqual(metadata["hardware_model_reported"], "STS3032")
            fake_serial.Serial.assert_called_once_with("COM8", 115200, timeout=0.05)

    def test_pip_shared_50_80_config_uses_v42_and_caps_both_at_7hz(self):
        config_path = (
            response_capture.BASE_DIR / "test_config_P01_pip_rom50_80_delay20_max7hz.json"
        )
        config = json.loads(config_path.read_text(encoding="utf-8"))
        item = config["dofs"]["pip"]
        response_capture.validate_dof_motion_config("pip", item)
        response_capture.validate_source_rom_config("pip", item, "P01")
        response_capture.validate_firmware_profile(config)
        response_capture.validate_decision_policy(config)
        self.assertNotIn("required_rom_percent", config)
        self.assertEqual(config["maximum_frequency_hz"], 7.0)
        self.assertEqual(config["firmware"]["expected_banner"],
                         response_capture.SEVEN_HZ_FIRMWARE_BANNER)
        self.assertEqual(response_capture.selected_amplitude_raw(item, 50), 57)
        self.assertEqual(response_capture.selected_amplitude_raw(item, 80), 92)
        self.assertEqual(7000 * 92, response_capture.SEVEN_HZ_PEAK_SPEED_PRODUCT_LIMIT)
        self.assertLess(2 * math.pi * 7 * 92,
                        response_capture.SEVEN_HZ_TARGET_SPEED_FRACTION * 4095)
        self.assertGreater(7050 * 92, response_capture.SEVEN_HZ_PEAK_SPEED_PRODUCT_LIMIT)

        for percent, amplitude in ((50, 57), (80, 92)):
            with self.subTest(sweep_percent=percent):
                selected = json.loads(json.dumps(config))
                response_capture.apply_selected_rom_percent(selected, percent)
                runner = response_capture.ExperimentRunner.__new__(response_capture.ExperimentRunner)
                runner.config = selected
                calls = []

                def pass_all(dof, repetition, frequency_hz, amplitude_raw, kind):
                    calls.append((frequency_hz, amplitude_raw))
                    return {"pass": True}

                runner.run_valid_segment = pass_all
                self.assertEqual(runner.run_sweep("pip", 1), 7.0)
                self.assertEqual(calls[0], (2.0, amplitude))
                self.assertEqual(calls[-1], (7.0, amplitude))
                self.assertTrue(all(frequency <= 7.0 for frequency, _ in calls))

        for percent, amplitude, target in ((50, 57, [2415, 2529]),
                                           (80, 92, [2380, 2564])):
            with self.subTest(percent=percent), tempfile.TemporaryDirectory() as temporary:
                output = Path(temporary) / f"response_P01_pip_rom{percent}_mock"
                args = SimpleNamespace(
                    config=config_path, port="COM8", baud=115200, reset_wait=0,
                    output=output, no_analyze=True,
                )
                fake_ser = Mock()
                fake_serial = SimpleNamespace(Serial=Mock(return_value=fake_ser))
                fake_capture = Mock()
                fake_capture.wait_health.return_value = {"p1": 2472, "p2": 2000, "p3": 2000}
                fake_runner = Mock()
                fake_runner.run_axis.return_value = 3.0
                with patch("builtins.input", side_effect=[str(percent), "y", "y"]):
                    with patch.object(response_capture, "_load_serial_module", return_value=fake_serial):
                        with patch.object(response_capture, "SerialCapture", return_value=fake_capture):
                            with patch.object(response_capture, "ExperimentRunner", return_value=fake_runner):
                                with patch.object(response_capture.time, "sleep"):
                                    self.assertEqual(response_capture.run_experiment(args), output)
                saved = json.loads((output / "test_config.json").read_text(encoding="utf-8"))
                metadata = json.loads((output / "metadata.json").read_text(encoding="utf-8"))
                self.assertEqual(saved["selected_rom_percent"], percent)
                self.assertEqual(saved["dofs"]["pip"]["formal_amplitude_raw"], amplitude)
                self.assertEqual(saved["dofs"]["pip"]["preflight_amplitude_raw"], amplitude)
                self.assertEqual(saved["maximum_frequency_hz"], 7.0)
                self.assertEqual(metadata["operator_range_witness"]["target_raw_by_dof"]["pip"],
                                 target)
                fake_serial.Serial.assert_called_once()

        too_fast = json.loads(json.dumps(config))
        too_fast["maximum_frequency_hz"] = 7.05
        with self.assertRaisesRegex(ValueError, "频率上限"):
            response_capture.validate_decision_policy(too_fast)
        old_firmware = json.loads(json.dumps(config))
        old_firmware["firmware"]["expected_banner"] = response_capture.EXTENDED_FIRMWARE_BANNER
        with self.assertRaisesRegex(ValueError, "v4.2"):
            response_capture.validate_decision_policy(old_firmware)

        self.assertTrue(response_capture.firmware_banner_compatible(
            "=== Mglove response_rate_test v4.2 ===", response_capture.EXTENDED_FIRMWARE_BANNER,
        ))
        self.assertFalse(response_capture.firmware_banner_compatible(
            "=== Mglove response_rate_test v4.1 ===", response_capture.SEVEN_HZ_FIRMWARE_BANNER,
        ))
        self.assertIn("配置要求Mglove response_rate_test v4.2",
                      response_capture.firmware_startup_diagnostic(
                          ["=== Mglove response_rate_test v4.1 ==="], "COM8", 115200,
                          response_capture.SEVEN_HZ_FIRMWARE_BANNER,
                      ))

        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "must_not_exist"
            args = SimpleNamespace(config=config_path, port="COM8", output=output)
            with patch("builtins.input", side_effect=["80", "n"]):
                with patch.object(response_capture, "_load_serial_module") as serial_loader:
                    with self.assertRaisesRegex(SystemExit, "未确认当前目标区间"):
                        response_capture.run_experiment(args)
            self.assertFalse(output.exists())
            serial_loader.assert_not_called()

    def test_mocked_run_records_single_selected_amplitude(self):
        config_path = response_capture.BASE_DIR / "test_config_P01_mcp.json"
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "response_P01_mcp_rom50_mock"
            args = SimpleNamespace(
                config=config_path, port="COM8", baud=115200, reset_wait=0,
                output=output, no_analyze=True,
            )
            fake_ser = Mock()
            fake_serial = SimpleNamespace(Serial=Mock(return_value=fake_ser))
            fake_capture = Mock()
            fake_capture.wait_health.return_value = {"p1": 2000, "p2": 2771, "p3": 2000}
            fake_runner = Mock()
            fake_runner.run_axis.return_value = 1.0
            with patch("builtins.input", side_effect=["50", "y"]):
                with patch.object(response_capture, "_load_serial_module", return_value=fake_serial):
                    with patch.object(response_capture, "SerialCapture", return_value=fake_capture):
                        with patch.object(response_capture, "ExperimentRunner", return_value=fake_runner):
                            with patch.object(response_capture.time, "sleep"):
                                self.assertEqual(response_capture.run_experiment(args), output)
            fake_serial.Serial.assert_called_once_with("COM8", 115200, timeout=0.05)
            fake_runner.run_axis.assert_called_once_with("mcp")
            saved = json.loads((output / "test_config.json").read_text(encoding="utf-8"))
            metadata = json.loads((output / "metadata.json").read_text(encoding="utf-8"))
            self.assertEqual(saved["selected_rom_percent"], 50)
            self.assertEqual(saved["dofs"]["mcp"]["formal_amplitude_raw"], 75)
            self.assertEqual(saved["dofs"]["mcp"]["preflight_amplitude_raw"], 75)
            self.assertEqual(metadata["amplitude_raw_by_dof"], {"mcp": 75})
            self.assertEqual(metadata["capture_status"], "completed")

    def test_new_side_config_uses_witnessed_interval_and_delay20_by_default(self):
        config_path = response_capture.BASE_DIR / "test_config_P01_side_anchor2259_span459_delay20.json"
        config = json.loads(config_path.read_text(encoding="utf-8"))
        item = config["dofs"]["side"]
        response_capture.validate_dof_motion_config("side", item)
        response_capture.validate_source_rom_config("side", item, "P01")
        response_capture.validate_decision_policy(config)
        self.assertEqual((item["low_raw"], item["high_raw"], item["center_raw"]), (1800, 2259, 2030))
        self.assertEqual(item["manual_range_reanchor"]["witnessed_low_raw"], 1738)
        self.assertEqual(config["formal_start_frequency_hz"], 2.0)
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "mock_side_delay20"
            args = SimpleNamespace(
                config=config_path, port="COM8", baud=115200, reset_wait=0,
                output=output, no_analyze=True,
            )
            fake_serial = SimpleNamespace(Serial=Mock(return_value=Mock()))
            fake_capture = Mock()
            fake_capture.wait_health.return_value = {"p1": 2422, "p2": 2186, "p3": 2259}
            fake_runner = Mock()
            fake_runner.run_axis.return_value = 3.5
            with patch("builtins.input", side_effect=["50", "y"]):
                with patch.object(response_capture, "_load_serial_module", return_value=fake_serial):
                    with patch.object(response_capture, "SerialCapture", return_value=fake_capture):
                        with patch.object(response_capture, "ExperimentRunner", return_value=fake_runner):
                            with patch.object(response_capture.time, "sleep"):
                                response_capture.run_experiment(args)
            saved = json.loads((output / "test_config.json").read_text(encoding="utf-8"))
            self.assertEqual(saved["tracking_criterion"], "delay20")
            self.assertEqual(saved["formal_start_frequency_hz"], 2.0)
            self.assertEqual(saved["dofs"]["side"]["formal_amplitude_raw"], 114)
            self.assertEqual(saved["dofs"]["side"]["preflight_amplitude_raw"], 114)
            self.assertEqual(saved["pass_criteria"]["max_abs_phase_derived_delay_ms"], 20.0)
            self.assertEqual(saved["runtime_neutral_centers_raw"]["3"], 2030)
            self.assertEqual(
                json.loads((output / "metadata.json").read_text(encoding="utf-8"))
                ["highest_delay20_frequency_hz"], {"side": 3.5},
            )

    def test_side_rom80_config_uses_safe_speed_limited_sweep(self):
        config_path = (
            response_capture.BASE_DIR
            / "test_config_P01_side_anchor2259_span459_rom80_delay20.json"
        )
        config = json.loads(config_path.read_text(encoding="utf-8"))
        item = config["dofs"]["side"]
        response_capture.validate_dof_motion_config("side", item)
        response_capture.validate_source_rom_config("side", item, "P01")
        response_capture.validate_firmware_profile(config)
        response_capture.validate_decision_policy(config)
        self.assertEqual(config["required_rom_percent"], 80)
        self.assertEqual(config["maximum_frequency_hz"], 3.35)
        self.assertEqual((item["low_raw"], item["high_raw"], item["center_raw"]),
                         (1800, 2259, 2030))
        self.assertEqual(response_capture.selected_amplitude_raw(item, 80), 183)
        self.assertEqual((item["preflight_amplitude_raw"], item["formal_amplitude_raw"]),
                         (183, 183))
        self.assertEqual((item["center_raw"] - 183, item["center_raw"] + 183),
                         (1847, 2213))
        self.assertLess(2 * math.pi * 3.35 * 183, 0.95 * 4095)

        runner = response_capture.ExperimentRunner.__new__(response_capture.ExperimentRunner)
        runner.config = config
        calls = []

        def pass_all(dof, repetition, frequency_hz, amplitude_raw, kind):
            calls.append((frequency_hz, amplitude_raw))
            return {"pass": True}

        runner.run_valid_segment = pass_all
        self.assertEqual(runner.run_sweep("side", 1), 3.35)
        self.assertEqual(calls[0], (2.0, 183))
        self.assertEqual(calls[-1], (3.35, 183))
        self.assertTrue(all(frequency <= 3.35 for frequency, _ in calls))

        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "not_created"
            args = SimpleNamespace(config=config_path, port="COM8", output=output)
            with patch.object(response_capture, "_load_serial_module") as serial_loader:
                with patch("builtins.input", return_value="50"):
                    with self.assertRaisesRegex(SystemExit, "仅用于80%测试"):
                        response_capture.run_experiment(args)
            self.assertFalse(output.exists())
            serial_loader.assert_not_called()

        unsafe = json.loads(json.dumps(config))
        unsafe["maximum_frequency_hz"] = 3.40
        with self.assertRaisesRegex(ValueError, "速度余量"):
            response_capture.validate_decision_policy(unsafe)

    def test_run_directory_name_includes_participant_and_dofs(self):
        self.assertEqual(
            response_capture.run_directory_name("P01", ["side"], "20260912_215619"),
            "response_P01_side_20260912_215619",
        )
        self.assertEqual(
            response_capture.run_directory_name("P01", ["side", "pip", "mcp"], "20260912_215619"),
            "response_P01_pip_mcp_side_20260912_215619",
        )
        self.assertEqual(
            response_capture.run_directory_name("P01", ["mcp"], "20260912_215619", 50),
            "response_P01_mcp_rom50_20260912_215619",
        )
        self.assertEqual(
            response_capture.run_directory_name("P01", ["mcp"], "20260912_215619", 50, True),
            "response_P01_mcp_rom50_reanchored_20260912_215619",
        )
        self.assertEqual(
            response_capture.run_directory_name(
                "P01", ["side"], "20260914_010000", 50, True, "delay20",
            ),
            "response_P01_side_rom50_reanchored_delay20ms_20260914_010000",
        )
        with self.assertRaises(ValueError):
            response_capture.run_directory_name("P01", ["mcp"], "20260912_215619", 40)
        with self.assertRaises(ValueError):
            response_capture.run_directory_name("P01", ["mcp", "mcp"], "20260912_215619")

    def test_coarse_schedule_is_monotonic_and_grid_aligned(self):
        values = [response_capture.FORMAL_START_FREQUENCY_HZ]
        while values[-1] < 5.0:
            values.append(response_capture.next_coarse_frequency(values[-1]))
        self.assertEqual(response_capture.PREFLIGHT_FREQUENCY_HZ, 0.50)
        self.assertEqual(values[0], 1.00)
        self.assertEqual(values[-1], 5.0)
        self.assertTrue(all(right > left for left, right in zip(values, values[1:])))
        self.assertTrue(all(abs(value / 0.05 - round(value / 0.05)) < 1e-9 for value in values))
        delay_values = [response_capture.DELAY20_FORMAL_START_FREQUENCY_HZ]
        while delay_values[-1] < 5.0:
            delay_values.append(response_capture.next_coarse_frequency(delay_values[-1]))
        self.assertEqual(delay_values[:3], [2.0, 2.5, 3.15])
        self.assertEqual(delay_values[-1], 5.0)
        self.assertTrue(all(right > left for left, right in zip(delay_values, delay_values[1:])))
        self.assertTrue(all(abs(value / 0.05 - round(value / 0.05)) < 1e-9 for value in delay_values))

    def test_frequency_rounding(self):
        self.assertEqual(response_capture.round_frequency(1.274), 1.25)
        self.assertEqual(response_capture.round_frequency(1.276), 1.30)

    def test_three_cutoff_median_candidate(self):
        self.assertEqual(
            response_capture.majority_cutoff_candidate([2.65, 2.50, 2.65]),
            2.65,
        )
        self.assertEqual(
            response_capture.majority_cutoff_candidate([None, 2.50, 2.65]),
            2.50,
        )
        self.assertIsNone(
            response_capture.majority_cutoff_candidate([None, None, 2.65])
        )

    def test_formal_sweep_starts_at_one_hz_without_response_retry(self):
        runner = response_capture.ExperimentRunner.__new__(response_capture.ExperimentRunner)
        runner.config = {"dofs": {"side": {"formal_amplitude_raw": 80}}}
        calls = []

        def fail_first(dof, repetition, frequency_hz, amplitude_raw, kind):
            calls.append((dof, repetition, frequency_hz, amplitude_raw, kind))
            return {"pass": False}

        runner.run_valid_segment = fail_first
        self.assertIsNone(runner.run_sweep("side", 1))
        self.assertEqual(calls, [("side", 1, 1.00, 80, "formal")])

    def test_delay20_formal_sweep_starts_at_two_hz(self):
        runner = response_capture.ExperimentRunner.__new__(response_capture.ExperimentRunner)
        runner.config = {
            "formal_start_frequency_hz": 2.0,
            "dofs": {"side": {"formal_amplitude_raw": 114}},
        }
        calls = []

        def fail_first(dof, repetition, frequency_hz, amplitude_raw, kind):
            calls.append((dof, repetition, frequency_hz, amplitude_raw, kind))
            return {"pass": False}

        runner.run_valid_segment = fail_first
        self.assertIsNone(runner.run_sweep("side", 1))
        self.assertEqual(calls, [("side", 1, 2.00, 114, "formal")])

    @patch("builtins.input", side_effect=["y", "y"])
    def test_selected_percent_is_only_amplitude_for_preflight_and_sweeps(self, _input):
        runner = response_capture.ExperimentRunner.__new__(response_capture.ExperimentRunner)
        runner.config = {
            "selected_rom_percent": 50,
            "dofs": {"side": {
                "servo_id": 3, "preflight_amplitude_raw": 114, "formal_amplitude_raw": 114,
            }},
        }
        calls = []

        def fake_valid(dof, repetition, frequency_hz, amplitude_raw, kind):
            calls.append((dof, repetition, frequency_hz, amplitude_raw, kind))
            return {"pass": kind == "preflight", "failure_reasons": ""}

        runner.run_valid_segment = fake_valid
        self.assertIsNone(runner.run_axis("side"))
        self.assertEqual(calls[0], ("side", 0, 0.50, 114, "preflight"))
        self.assertEqual(calls[1:], [
            ("side", repetition, 1.00, 114, "formal") for repetition in (1, 2, 3)
        ])

    def make_runner(self, cutoffs, confirmation_outcomes):
        runner = response_capture.ExperimentRunner.__new__(response_capture.ExperimentRunner)
        runner.config = {
            "selected_rom_percent": 50,
            "dofs": {
                "side": {
                    "servo_id": 3,
                    "preflight_amplitude_raw": 80,
                    "formal_amplitude_raw": 80,
                }
            }
        }
        calls = []
        outcomes = list(confirmation_outcomes)

        def fake_valid(dof, repetition, frequency_hz, amplitude_raw, kind):
            calls.append((dof, repetition, frequency_hz, amplitude_raw, kind))
            if kind == "preflight":
                return {"pass": True, "failure_reasons": ""}
            return {"pass": outcomes.pop(0), "failure_reasons": ""}

        runner.run_valid_segment = fake_valid
        runner.run_sweep = lambda _dof, repetition: cutoffs[repetition - 1]
        return runner, calls

    @patch("builtins.input", side_effect=["y", "y"])
    def test_two_of_three_confirmation_accepts_candidate(self, _input):
        runner, calls = self.make_runner([2.65, 2.50, 2.65], [True, False, True])
        result = runner.run_axis("side")
        confirmation_calls = [call for call in calls if call[-1] == "confirmation"]
        preflight_calls = [call for call in calls if call[-1] == "preflight"]
        self.assertEqual(result, 2.65)
        self.assertEqual(preflight_calls[0][2], 0.50)
        self.assertEqual(preflight_calls[0][3], 80)
        self.assertEqual(len(confirmation_calls), 3)
        self.assertTrue(all(call[3] == 80 for call in calls))
        self.assertTrue(all(call[2] == 2.65 for call in confirmation_calls))

    @patch("builtins.input", side_effect=["y", "y"])
    def test_one_of_three_steps_down_and_runs_three_more(self, _input):
        runner, calls = self.make_runner(
            [2.65, 2.50, 2.65],
            [True, False, False, True, True, False],
        )
        result = runner.run_axis("side")
        confirmation_calls = [call for call in calls if call[-1] == "confirmation"]
        self.assertEqual(result, 2.60)
        self.assertEqual([call[2] for call in confirmation_calls], [2.65] * 3 + [2.60] * 3)

    @patch("builtins.input", side_effect=["y", "y"])
    def test_delay20_confirmation_never_falls_below_two_hz(self, _input):
        runner, calls = self.make_runner([2.0, 2.0, 2.0], [False, False, False])
        runner.config["formal_start_frequency_hz"] = 2.0
        self.assertIsNone(runner.run_axis("side"))
        confirmation_calls = [call for call in calls if call[-1] == "confirmation"]
        self.assertEqual([call[2] for call in confirmation_calls], [2.0] * 3)


class MathTests(unittest.TestCase):
    def test_unwrap_micros(self):
        values = [0xFFFFFF00, 0xFFFFFFF0, 0x00000020, 0x00000100]
        unwrapped = response_analyze.unwrap_micros(values)
        self.assertEqual(unwrapped[2], 0x100000020)
        self.assertTrue(all(right > left for left, right in zip(unwrapped, unwrapped[1:])))

    def test_fit_sine_known_amplitude_and_phase(self):
        frequency = 1.25
        phase = math.radians(-12.0)
        times = [index / 100.0 for index in range(600)]
        values = [5.0 + 80.0 * math.sin(2.0 * math.pi * frequency * time + phase) for time in times]
        fitted = response_analyze.fit_sine(times, values, frequency)
        self.assertAlmostEqual(fitted.offset, 5.0, places=6)
        self.assertAlmostEqual(fitted.amplitude, 80.0, places=6)
        self.assertAlmostEqual(fitted.phase_rad, phase, places=6)

    @staticmethod
    def make_segment(
        phase_lag_deg: float = 5.0, amplitude_ratio: float = 0.96,
        skip: set[int] | None = None, frequency_hz: float = 1.0,
    ):
        skip = skip or set()
        frequency = frequency_hz
        center = 2000
        amplitude = 100.0
        rows = []
        sequence = 0
        for index in range(701):
            if index in skip:
                sequence += 1
                continue
            time_s = index / 100.0
            target = center + amplitude * math.sin(2.0 * math.pi * frequency * time_s)
            actual = center + amplitude * amplitude_ratio * math.sin(
                2.0 * math.pi * frequency * time_s - math.radians(phase_lag_deg)
            )
            rows.append({
                "us": int(time_s * 1_000_000) & 0xFFFFFFFF,
                "q": sequence,
                "st": 4,
                "j": 2,
                "f": 1000,
                "tp": int(round(target)),
                "ap": int(round(actual)),
                "ok": 1,
                "sp": 0,
                "c": 0,
                "v": 74,
                "tm": 30,
                "e": 0,
            })
            sequence += 1
        health = [
            {"us": index * 100_000, "st": 4, "p1": 1000, "p2": 2000, "p3": 3000}
            for index in range(71)
        ]
        return rows, health

    def test_evaluate_passing_segment(self):
        rows, health = self.make_segment()
        result = response_analyze.evaluate_segment(
            rows, health, frequency_hz=1.0, center_raw=2000,
            test_servo_id=2, neutral_centers={"1": 1000, "2": 2000, "3": 3000},
        )
        self.assertTrue(result["pass"], result)
        self.assertAlmostEqual(result["amplitude_ratio"], 0.96, delta=0.01)
        self.assertAlmostEqual(result["phase_lag_deg"], 5.0, delta=0.5)
        self.assertLess(result["nrmse"], 0.10)

    def test_evaluate_rejects_phase_and_error(self):
        rows, health = self.make_segment(phase_lag_deg=35.0)
        result = response_analyze.evaluate_segment(
            rows, health, frequency_hz=1.0, center_raw=2000,
            test_servo_id=2, neutral_centers={"1": 1000, "2": 2000, "3": 3000},
        )
        self.assertFalse(result["pass"])
        self.assertIn("phase_lag", result["failure_reasons"])
        self.assertIn("nrmse", result["failure_reasons"])

    def test_delay20_accepts_large_phase_angle_when_time_offset_is_below_limit(self):
        rows, health = self.make_segment(
            phase_lag_deg=27.36, amplitude_ratio=1.0, frequency_hz=4.0,
        )
        result = response_analyze.evaluate_segment(
            rows, health, frequency_hz=4.0, center_raw=2000,
            test_servo_id=2, neutral_centers={"1": 1000, "2": 2000, "3": 3000},
            criterion="delay20",
        )
        self.assertTrue(result["pass"], result)
        self.assertAlmostEqual(result["delay_ms"], 19.0, delta=0.2)
        self.assertGreater(result["nrmse"], 0.10)
        self.assertLess(result["phase_aligned_nrmse"], 0.02)

    def test_delay20_eight_hz_has_enough_100hz_samples_for_five_cycles(self):
        rows, health = self.make_segment(
            phase_lag_deg=28.8, amplitude_ratio=1.0, frequency_hz=8.0,
        )
        rows = [row for row in rows if row["us"] <= 875_000]
        health = [row for row in health if row["us"] <= 875_000]
        result = response_analyze.evaluate_segment(
            rows, health, frequency_hz=8.0, center_raw=2000,
            test_servo_id=2, neutral_centers={"1": 1000, "2": 2000, "3": 3000},
            criterion="delay20",
        )
        self.assertGreaterEqual(result["samples"], 50)
        self.assertTrue(result["pass"], result)
        self.assertAlmostEqual(result["delay_ms"], 10.0, delta=0.3)

    def test_delay20_rejects_time_offset_above_limit(self):
        rows, health = self.make_segment(
            phase_lag_deg=30.24, amplitude_ratio=1.0, frequency_hz=4.0,
        )
        result = response_analyze.evaluate_segment(
            rows, health, frequency_hz=4.0, center_raw=2000,
            test_servo_id=2, neutral_centers={"1": 1000, "2": 2000, "3": 3000},
            criterion="delay20",
        )
        self.assertFalse(result["pass"])
        self.assertIn("delay_ms", result["failure_reasons"])
        self.assertNotIn("phase_aligned_nrmse", result["failure_reasons"])

    def test_delay20_rejects_waveform_distortion_despite_short_offset(self):
        rows, health = self.make_segment(
            phase_lag_deg=10.0, amplitude_ratio=1.0, frequency_hz=4.0,
        )
        for row in rows:
            time_s = row["us"] / 1_000_000.0
            row["ap"] += round(50 * math.sin(2.0 * math.pi * 8.0 * time_s))
        result = response_analyze.evaluate_segment(
            rows, health, frequency_hz=4.0, center_raw=2000,
            test_servo_id=2, neutral_centers={"1": 1000, "2": 2000, "3": 3000},
            criterion="delay20",
        )
        self.assertFalse(result["pass"])
        self.assertIn("phase_aligned_nrmse", result["failure_reasons"])
        self.assertNotIn("delay_ms", result["failure_reasons"])

    def test_evaluate_rejects_dropout(self):
        rows, health = self.make_segment(skip=set(range(300, 321)))
        result = response_analyze.evaluate_segment(
            rows, health, frequency_hz=1.0, center_raw=2000,
            test_servo_id=2, neutral_centers={"1": 1000, "2": 2000, "3": 3000},
        )
        self.assertFalse(result["pass"])
        self.assertGreater(result["dropout_pct"], 1.0)
        self.assertIn("dropout", result["failure_reasons"])

    def test_evaluate_rejects_hold_drift(self):
        rows, health = self.make_segment()
        health[-1]["p1"] = 1030
        result = response_analyze.evaluate_segment(
            rows, health, frequency_hz=1.0, center_raw=2000,
            test_servo_id=2, neutral_centers={"1": 1000, "2": 2000, "3": 3000},
        )
        self.assertFalse(result["pass"])
        self.assertIn("hold_drift", result["failure_reasons"])


class RomImportTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def make_result(self, dof: str, participant: str = "P01", quality: int = 1) -> Path:
        result = self.root / f"{participant}_{dof}"
        data = self.root / f"data_{participant}_{dof}"
        result.mkdir()
        data.mkdir()
        (data / "metadata.json").write_text(json.dumps({
            "capture_status": "completed", "dof": dof, "participant": participant,
        }), encoding="utf-8")
        (result / "analysis_config.json").write_text(json.dumps({
            "included_condition": "worn-isolated",
            "servo_mapping": response_capture.EXPECTED_MAPPING,
            "data_directory": str(data),
        }), encoding="utf-8")
        self.write_csv(result / "rom_trials.csv", [
            {
                "run": f"run_{dof}", "participant": participant, "condition": "worn-isolated",
                "dof": dof, "trial": trial, "quality_ok": quality,
            }
            for trial in (1, 2)
        ])
        self.write_csv(result / "motor_endpoint_comparison.csv", [
            {"participant": participant, "dof": dof, "trial": 1, "endpoint": 1,
             "reference_deg": -30, "motor_raw_median": 1000, "quality_ok": 1},
            {"participant": participant, "dof": dof, "trial": 1, "endpoint": 2,
             "reference_deg": 30, "motor_raw_median": 2000, "quality_ok": 1},
            {"participant": participant, "dof": dof, "trial": 2, "endpoint": 1,
             "reference_deg": -31, "motor_raw_median": 1020, "quality_ok": 1},
            {"participant": participant, "dof": dof, "trial": 2, "endpoint": 2,
             "reference_deg": 31, "motor_raw_median": 1980, "quality_ok": 1},
        ])
        return result

    @staticmethod
    def write_csv(path: Path, rows: list[dict[str, object]]) -> None:
        with path.open("w", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

    def test_load_rom_and_compute_80_percent_amplitude(self):
        result = response_capture.load_rom_result(self.make_result("mcp"), "mcp")
        self.assertEqual(result["low_raw"], 1010)
        self.assertEqual(result["high_raw"], 1990)
        self.assertEqual(result["center_raw"], 1500)
        self.assertEqual(result["formal_amplitude_raw"], 392)
        self.assertEqual(result["preflight_amplitude_raw"], 98)

    def test_import_discards_invalid_endpoint_and_uses_valid_retake(self):
        result = self.make_result("mcp")
        path = result / "motor_endpoint_comparison.csv"
        with path.open(newline="", encoding="utf-8") as file:
            rows = list(csv.DictReader(file))
        rows[-1]["quality_ok"] = 0
        rows.append({**rows[-1], "endpoint": 3, "motor_raw_median": 1970,
                     "quality_ok": 1})
        self.write_csv(path, rows)
        loaded = response_capture.load_rom_result(result, "mcp")
        self.assertEqual(loaded["low_raw"], 1010)
        self.assertEqual(loaded["high_raw"], 1985)

    def test_import_uses_trial_one_two_point_calibration(self):
        result = self.make_result("mcp")
        path = result / "motor_endpoint_comparison.csv"
        with path.open(newline="", encoding="utf-8") as file:
            rows = list(csv.DictReader(file))
        self.write_csv(path, rows[2:])
        self.write_csv(result / "motor_calibration.csv", [
            {"participant": "P01", "dof": "mcp", "method": "trial1_two_endpoint_linear",
             "reference_deg": -30, "motor_raw_median": 1000,
             "point_quality_ok": 1, "selected_for_fit": 1, "calibration_quality_ok": 1},
            {"participant": "P01", "dof": "mcp", "method": "trial1_two_endpoint_linear",
             "reference_deg": 30, "motor_raw_median": 2000,
             "point_quality_ok": 1, "selected_for_fit": 1, "calibration_quality_ok": 1},
        ])
        loaded = response_capture.load_rom_result(result, "mcp")
        self.assertEqual(loaded["low_raw"], 1010)
        self.assertEqual(loaded["high_raw"], 1990)

    def test_import_rejects_three_valid_extremes(self):
        result = self.make_result("mcp")
        path = result / "motor_endpoint_comparison.csv"
        with path.open(newline="", encoding="utf-8") as file:
            rows = list(csv.DictReader(file))
        rows.append({**rows[-1], "endpoint": 3, "motor_raw_median": 1970})
        self.write_csv(path, rows)
        with self.assertRaisesRegex(ValueError, "恰好有两个"):
            response_capture.load_rom_result(result, "mcp")

    def test_prepare_requires_same_participant(self):
        paths = {
            "pip": self.make_result("pip", "P01"),
            "mcp": self.make_result("mcp", "P02"),
            "side": self.make_result("side", "P01"),
        }
        with self.assertRaisesRegex(ValueError, "同一参与者"):
            response_capture.prepare_config(paths)

    def test_reject_failed_rom_trial(self):
        with self.assertRaisesRegex(ValueError, "质量检查"):
            response_capture.load_rom_result(self.make_result("side", quality=0), "side")

    def test_import_rejects_encoder_wrap(self):
        result = self.make_result("side")
        rows = [
            {"participant": "P01", "dof": "side", "trial": 1, "endpoint": 1,
             "reference_deg": 5, "motor_raw_median": 3993, "quality_ok": 1},
            {"participant": "P01", "dof": "side", "trial": 1, "endpoint": 2,
             "reference_deg": -61, "motor_raw_median": 297, "quality_ok": 1},
            {"participant": "P01", "dof": "side", "trial": 2, "endpoint": 1,
             "reference_deg": 6, "motor_raw_median": 4013, "quality_ok": 1},
            {"participant": "P01", "dof": "side", "trial": 2, "endpoint": 2,
             "reference_deg": -64, "motor_raw_median": 277, "quality_ok": 1},
        ]
        self.write_csv(result / "motor_endpoint_comparison.csv", rows)
        with self.assertRaisesRegex(ValueError, "跨越0/4095"):
            response_capture.load_rom_result(result, "side")

    def test_prepare_complete_config(self):
        paths = {dof: self.make_result(dof) for dof in response_capture.DOF_ORDER}
        config = response_capture.prepare_config(paths)
        self.assertEqual(config["participant"], "P01")
        self.assertEqual(config["schema_version"], 2)
        self.assertEqual(config["repeats"], 3)
        self.assertEqual(config["preflight_frequency_hz"], 0.50)
        self.assertEqual(config["formal_start_frequency_hz"], 1.00)
        self.assertEqual(config["decision_policy"]["candidate_statistic"], "median_of_three_cutoffs")
        self.assertEqual(config["decision_policy"]["confirmation_passes_required"], 2)
        self.assertEqual(config["dofs"]["side"]["servo_id"], 3)
        self.assertEqual(config["firmware"]["expected_banner"], "Mglove response_rate_test v4")
        self.assertEqual(config["firmware"]["speed_unit"], "encoder_counts_per_second")
        self.assertEqual(config["firmware"]["test_speed_raw"], 4095)
        self.assertEqual(config["firmware"]["center_speed_raw"], 300)
        self.assertIs(response_capture.validate_firmware_profile(config), config["firmware"])
        self.assertIs(response_capture.validate_decision_policy(config), config["decision_policy"])

    def test_reject_stale_v1_speed_profile(self):
        config = response_capture.prepare_config({"side": self.make_result("side")})
        config["firmware"]["expected_banner"] = "Mglove response_rate_test v1"
        config["firmware"]["test_speed_raw"] = 92
        with self.assertRaisesRegex(ValueError, "参数已过期"):
            response_capture.validate_firmware_profile(config)

    def test_reject_stale_conditional_retry_policy(self):
        config = response_capture.prepare_config({"side": self.make_result("side")})
        config["decision_policy"]["sweep_response_retries"] = 1
        with self.assertRaisesRegex(ValueError, "策略已过期"):
            response_capture.validate_decision_policy(config)

    def test_prepare_single_side_config(self):
        config = response_capture.prepare_config({"side": self.make_result("side")})
        self.assertEqual(config["participant"], "P01")
        self.assertEqual(config["selected_dofs"], ["side"])
        self.assertEqual(set(config["dofs"]), {"side"})
        self.assertEqual(config["dofs"]["side"]["servo_id"], 3)

    def test_prepare_requires_at_least_one_rom(self):
        with self.assertRaisesRegex(ValueError, "至少需要"):
            response_capture.prepare_config({})

    def test_partial_config_uses_live_positions_for_unselected_axes(self):
        config = response_capture.prepare_config({"side": self.make_result("side")})
        centers = response_capture.runtime_neutral_centers(
            config, {"p1": 1111, "p2": 2222, "p3": 3333},
        )
        self.assertEqual(centers["1"], 1111)
        self.assertEqual(centers["2"], 2222)
        self.assertEqual(centers["3"], config["dofs"]["side"]["center_raw"])

    def test_prepare_cli_accepts_only_side_rom(self):
        args = response_capture.build_parser().parse_args([
            "prepare", "--side-rom", "side_result", "--output", "config.json",
        ])
        self.assertIsNone(args.pip_rom)
        self.assertIsNone(args.mcp_rom)
        self.assertEqual(args.side_rom, Path("side_result"))


class SummaryTests(unittest.TestCase):
    def test_superseded_failure_does_not_reduce_cutoff(self):
        rows = [
            {"dof": "side", "repeat": 1, "kind": "formal", "frequency_hz": 0.50,
             "pass": True, "decision_eligible": 1},
            {"dof": "side", "repeat": 1, "kind": "formal", "frequency_hz": 0.65,
             "pass": False, "decision_eligible": 0},
            {"dof": "side", "repeat": 1, "kind": "formal", "frequency_hz": 0.65,
             "pass": True, "decision_eligible": 1},
        ]
        summary = response_analyze.summarize_highest_frequencies(rows)
        side = next(row for row in summary if row["dof"] == "side")
        self.assertEqual(side["repeat_1_cutoff_hz"], 0.65)
        self.assertEqual(side["best_observed_pass_hz"], 0.65)

    def test_three_confirmations_define_final_frequency(self):
        rows = []
        for repetition in (1, 2, 3):
            for frequency in (0.25, 0.50, 0.75):
                rows.append({
                    "dof": "pip", "repeat": repetition, "kind": "formal",
                    "frequency_hz": frequency, "pass": frequency <= 0.50,
                })
            rows.append({
                "dof": "pip", "repeat": repetition, "kind": "confirmation",
                "frequency_hz": 0.50, "pass": True,
            })
        summary = response_analyze.summarize_highest_frequencies(rows)
        pip = next(row for row in summary if row["dof"] == "pip")
        self.assertEqual(pip["highest_stable_frequency_hz"], 0.50)
        self.assertTrue(pip["confirmed_three_times"])
        self.assertEqual(pip["confirmation_rule"], "3_of_3")

    def test_legacy_policy_still_rejects_two_of_three(self):
        rows = [
            {"dof": "pip", "repeat": repetition, "kind": "confirmation",
             "frequency_hz": 1.0, "pass": repetition != 3}
            for repetition in (1, 2, 3)
        ]
        summary = response_analyze.summarize_highest_frequencies(rows)
        pip = next(row for row in summary if row["dof"] == "pip")
        self.assertIsNone(pip["highest_stable_frequency_hz"])
        self.assertEqual(pip["confirmation_rule"], "3_of_3")

    def test_new_policy_uses_two_of_three_and_reports_cutoff_statistics(self):
        rows = [
            {"dof": "side", "repeat": 1, "kind": "formal", "frequency_hz": 2.65,
             "pass": True},
            {"dof": "side", "repeat": 2, "kind": "formal", "frequency_hz": 2.50,
             "pass": True},
            {"dof": "side", "repeat": 3, "kind": "formal", "frequency_hz": 2.65,
             "pass": True},
            {"dof": "side", "repeat": 1, "kind": "confirmation", "frequency_hz": 2.65,
             "pass": True},
            {"dof": "side", "repeat": 2, "kind": "confirmation", "frequency_hz": 2.65,
             "pass": False},
            {"dof": "side", "repeat": 3, "kind": "confirmation", "frequency_hz": 2.65,
             "pass": True},
        ]
        summary = response_analyze.summarize_highest_frequencies(
            rows, decision_policy=response_capture.EXPECTED_DECISION_POLICY,
        )
        side = next(row for row in summary if row["dof"] == "side")
        self.assertAlmostEqual(side["mean_cutoff_hz"], 2.60)
        self.assertEqual(side["median_cutoff_hz"], 2.65)
        self.assertEqual(side["highest_stable_frequency_hz"], 2.65)
        self.assertEqual(side["confirmation_passes"], 2)
        self.assertEqual(side["confirmation_trials"], 3)
        self.assertEqual(side["confirmation_rule"], "2_of_3")
        self.assertTrue(side["majority_confirmed"])
        self.assertFalse(side["confirmed_three_times"])

    def test_new_policy_rejects_one_of_three_and_uses_lower_candidate(self):
        rows = []
        for frequency, outcomes in ((2.65, (True, False, False)), (2.60, (True, True, False))):
            for repetition, outcome in enumerate(outcomes, start=1):
                rows.append({
                    "dof": "side", "repeat": repetition, "kind": "confirmation",
                    "frequency_hz": frequency, "pass": outcome,
                })
        summary = response_analyze.summarize_highest_frequencies(
            rows, decision_policy=response_capture.EXPECTED_DECISION_POLICY,
        )
        side = next(row for row in summary if row["dof"] == "side")
        self.assertEqual(side["highest_stable_frequency_hz"], 2.60)
        self.assertEqual(side["confirmation_passes"], 2)
        self.assertEqual(side["confirmation_trials"], 3)

    def test_invalid_segments_do_not_become_zero_hz_failures(self):
        rows = [
            {"dof": "side", "repeat": 1, "kind": "formal", "frequency_hz": 0.75,
             "pass": True, "valid": 1},
            {"dof": "side", "repeat": 1, "kind": "formal", "frequency_hz": 0.95,
             "pass": False, "valid": 0},
            {"dof": "side", "repeat": 2, "kind": "formal", "frequency_hz": 0.25,
             "pass": False, "valid": 0},
            {"dof": "side", "repeat": 3, "kind": "formal", "frequency_hz": 2.20,
             "pass": True, "valid": 1},
        ]
        summary = response_analyze.summarize_highest_frequencies(rows)
        side = next(row for row in summary if row["dof"] == "side")
        self.assertEqual(side["repeat_1_cutoff_hz"], 0.75)
        self.assertIsNone(side["repeat_2_cutoff_hz"])
        self.assertEqual(side["repeat_3_cutoff_hz"], 2.20)
        self.assertEqual(side["best_observed_pass_hz"], 2.20)
        self.assertIsNone(side["highest_stable_frequency_hz"])
        self.assertFalse(side["confirmed_three_times"])


class AnalyzerIntegrationTests(unittest.TestCase):
    def test_delay20_analysis_recomputes_votes_and_labels_outputs(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            run_dir = root / "run"
            result_dir = root / "result"
            run_dir.mkdir()
            config = {
                "participant": "P01", "supply_voltage_v": 7.4,
                "formal_peak_to_peak_rom_fraction": 0.5,
                "preflight_peak_to_peak_rom_fraction": 0.5,
                "tracking_criterion": "delay20",
                "decision_policy": dict(response_capture.EXPECTED_DECISION_POLICY),
                "dofs": {"side": {"servo_id": 3, "center_raw": 2000}},
                "runtime_neutral_centers_raw": {"1": 1000, "2": 2000, "3": 2000},
            }
            (run_dir / "test_config.json").write_text(json.dumps(config), encoding="utf-8")
            telemetry_rows, health_rows, segment_rows = [], [], []
            for repetition, lag in enumerate((27.36, 30.24, 27.36), start=1):
                frames, health = MathTests.make_segment(
                    phase_lag_deg=lag, amplitude_ratio=1.0, frequency_hz=4.0,
                )
                for row in health:
                    row["p1"], row["p2"], row["p3"] = 1000, 2000, 2000
                context = {
                    "dof": "side", "repeat": repetition,
                    "segment": f"confirmation_{repetition}", "kind": "confirmation",
                    "frequency_hz": 4.0, "center_raw": 2000, "amplitude_raw": 100,
                }
                telemetry_rows.extend({**context, **row} for row in frames)
                health_rows.extend({**context, **row} for row in health)
                segment_rows.append({**context, "firmware_completed": 1})
            self.write_csv(run_dir / "telemetry.csv", telemetry_rows)
            self.write_csv(run_dir / "health.csv", health_rows)
            self.write_csv(run_dir / "segments.csv", segment_rows)
            metrics, summary = response_analyze.analyze_run(run_dir, result_dir)
            self.assertEqual([row["pass"] for row in metrics], [True, False, True])
            self.assertEqual(summary[0]["highest_stable_frequency_hz"], 4.0)
            self.assertEqual(summary[0]["confirmation_passes"], 2)
            self.assertEqual(summary[0]["tracking_criterion"], "delay20")
            body = (result_dir / "summary.md").read_text(encoding="utf-8")
            self.assertIn("20 ms", body)
            self.assertIn("原始NRMSE仅报告", body)
            self.assertIn("2/3 PASS", body)
            self.assertIn("phase_aligned_nrmse", (
                result_dir / "per_frequency_metrics.csv").read_text(encoding="utf-8"))

    def test_analyze_run_writes_tables_and_plots(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            run_dir = root / "run"
            output_dir = root / "results"
            run_dir.mkdir()
            config = {
                "participant": "P01",
                "supply_voltage_v": 7.4,
                "selected_rom_percent": 50,
                "formal_peak_to_peak_rom_fraction": 0.5,
                "preflight_peak_to_peak_rom_fraction": 0.5,
                "decision_policy": dict(response_capture.EXPECTED_DECISION_POLICY),
                "dofs": {
                    "pip": {"servo_id": 1, "center_raw": 2000},
                },
                "runtime_neutral_centers_raw": {"1": 2000, "2": 2000, "3": 2000},
            }
            (run_dir / "test_config.json").write_text(json.dumps(config), encoding="utf-8")

            telemetry_rows = []
            health_rows = []
            segment_rows = []
            for repetition in (1, 2, 3):
                segment = f"confirm_{repetition}"
                frames, health = MathTests.make_segment(
                    phase_lag_deg=18.0 if repetition == 3 else 5.0,
                )
                for row in health:
                    row["p1"] = row["p2"] = row["p3"] = 2000
                context = {
                    "dof": "pip", "repeat": repetition, "segment": segment,
                    "kind": "confirmation", "frequency_hz": 1.0,
                    "center_raw": 2000, "amplitude_raw": 100,
                }
                telemetry_rows.extend({"host_time_ns": 0, **context, **row} for row in frames)
                health_rows.extend({"host_time_ns": 0, **context, **row} for row in health)
                segment_rows.append({**context, "firmware_completed": 1})

                if repetition <= 2:
                    failed_frames, failed_health = MathTests.make_segment(
                        phase_lag_deg=35.0, frequency_hz=1.05,
                    )
                    for row in failed_health:
                        row["p1"] = row["p2"] = row["p3"] = 2000
                    failed_context = {
                        "dof": "pip", "repeat": repetition, "segment": f"formal_fail_{repetition}",
                        "kind": "formal", "frequency_hz": 1.05,
                        "center_raw": 2000, "amplitude_raw": 100,
                    }
                    telemetry_rows.extend({"host_time_ns": 0, **failed_context, **row} for row in failed_frames)
                    health_rows.extend({"host_time_ns": 0, **failed_context, **row} for row in failed_health)
                    segment_rows.append({**failed_context, "firmware_completed": 1})

            self.write_csv(run_dir / "telemetry.csv", telemetry_rows)
            self.write_csv(run_dir / "health.csv", health_rows)
            self.write_csv(run_dir / "segments.csv", segment_rows)
            metrics, summary = response_analyze.analyze_run(run_dir, output_dir)
            pip = next(row for row in summary if row["dof"] == "pip")
            self.assertEqual(pip["highest_stable_frequency_hz"], 1.0)
            self.assertEqual(pip["rom_percent"], 50)
            self.assertTrue(all(row["rom_percent"] == 50 for row in metrics))
            self.assertEqual(pip["confirmation_passes"], 2)
            self.assertEqual(pip["confirmation_rule"], "2_of_3")
            self.assertTrue((output_dir / "per_frequency_metrics.csv").is_file())
            self.assertTrue((output_dir / "highest_stable_frequency.csv").is_file())
            self.assertTrue((output_dir / "summary.md").is_file())
            self.assertIn("2/3 PASS", (output_dir / "summary.md").read_text(encoding="utf-8"))
            self.assertIn("50%", (output_dir / "summary.md").read_text(encoding="utf-8"))
            self.assertIn("rom_percent", (output_dir / "per_frequency_metrics.csv").read_text(encoding="utf-8"))
            # matplotlib在项目依赖可用时应同时生成图；核心表格不依赖matplotlib。
            try:
                import matplotlib  # noqa: F401
            except ImportError:
                pass
            else:
                self.assertTrue((output_dir / "highest_stable_frequency.png").is_file())
                self.assertTrue((output_dir / "timeseries_pip_critical.png").is_file())
                self.assertTrue((output_dir / "timeseries_pip_first_fail.png").is_file())
                self.assertIn("50% ROM", (output_dir / "response_metrics.svg").read_text(encoding="utf-8"))

            # 没有selected_rom_percent的旧采集配置仍按原正式80%解释。
            config.pop("selected_rom_percent")
            config["formal_peak_to_peak_rom_fraction"] = 0.8
            config["preflight_peak_to_peak_rom_fraction"] = 0.2
            (run_dir / "test_config.json").write_text(json.dumps(config), encoding="utf-8")
            old_metrics, old_summary = response_analyze.analyze_run(run_dir, root / "old_results")
            self.assertTrue(all(row["rom_percent"] == 80 for row in old_metrics))
            self.assertEqual(old_summary[0]["rom_percent"], 80)

    @staticmethod
    def write_csv(path: Path, rows: list[dict[str, object]]) -> None:
        fieldnames: list[str] = []
        for row in rows:
            for key in row:
                if key not in fieldnames:
                    fieldnames.append(key)
        with path.open("w", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    unittest.main(verbosity=2)
