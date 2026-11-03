#!/usr/bin/env python3
"""4 Hz侧摆单点程序的纯离线测试；不打开串口。"""

from __future__ import annotations

import math
import csv
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import response_4hz_side as probe


class Probe4HzTests(unittest.TestCase):
    def test_config_is_pinned_to_witnessed_side_interval(self):
        config = probe.load_probe_config()
        side = config["dofs"]["side"]
        self.assertEqual(config["selected_rom_percent"], 50)
        self.assertEqual((side["low_raw"], side["high_raw"], side["center_raw"]), (1738, 2197, 1968))
        self.assertEqual(side["formal_amplitude_raw"], 114)
        self.assertEqual(side["preflight_amplitude_raw"], 114)
        self.assertEqual(config["probe_protocol"]["frequency_hz"], 4.0)
        self.assertEqual(config["probe_protocol"]["phase_advance_ms"], 0)

    def test_declining_initial_confirmation_does_not_open_serial_or_make_directory(self):
        with patch("builtins.input", return_value="n"), \
             patch.object(probe.capture_lib, "_load_serial_module") as serial_loader, \
             patch.object(probe.Path, "mkdir") as mkdir:
            with self.assertRaises(probe.OperatorCancelled):
                probe.run_probe("COM8")
        serial_loader.assert_not_called()
        mkdir.assert_not_called()

    def test_one_preflight_then_exactly_three_4hz_trials(self):
        runner = Mock()
        good_preflight = {
            "valid": 1, "firmware_completed": 1, "fault": "", "pass": True,
            "failure_reasons": "",
        }
        timing_fail = {
            "valid": 1, "firmware_completed": 1, "fault": "", "pass": False,
            "failure_reasons": "phase_lag;nrmse",
        }
        runner.run_segment.side_effect = [good_preflight, timing_fail, timing_fail, timing_fail]
        answers = iter(["y", "y", "y", "y"])
        results = probe.execute_motion_plan(runner, lambda _prompt: next(answers))
        self.assertEqual(len(results), 3)
        self.assertEqual(
            [call.args for call in runner.run_segment.call_args_list],
            [
                ("side", 0, 0.5, 114, "preflight"),
                ("side", 1, 4.0, 114, "probe"),
                ("side", 2, 4.0, 114, "probe"),
                ("side", 3, 4.0, 114, "probe"),
            ],
        )

    def test_preflight_or_non_timing_problem_stops_4hz_trials(self):
        preflight_fail = {
            "valid": 1, "firmware_completed": 1, "fault": "", "pass": False,
            "failure_reasons": "nrmse",
        }
        runner = Mock()
        runner.run_segment.return_value = preflight_fail
        with self.assertRaises(RuntimeError):
            probe.execute_motion_plan(runner, lambda _prompt: "y")
        self.assertEqual(runner.run_segment.call_count, 1)

        runner.reset_mock()
        runner.run_segment.side_effect = [
            {"valid": 1, "firmware_completed": 1, "fault": "", "pass": True, "failure_reasons": ""},
            {"valid": 1, "firmware_completed": 1, "fault": "", "pass": False,
             "failure_reasons": "amplitude_ratio;nrmse"},
        ]
        with self.assertRaises(RuntimeError):
            probe.execute_motion_plan(runner, lambda _prompt: "y")
        self.assertEqual(runner.run_segment.call_count, 2)

    def test_phase_aligned_diagnostic_removes_fixed_lag_not_raw_error(self):
        rows = []
        for index in range(176):
            t = index / 100.0
            rows.append({
                "st": "4", "us": str(index * 10000),
                "tp": str(round(1968 + 114 * math.sin(2 * math.pi * 4 * t))),
                "ap": str(round(1968 + 114 * math.sin(2 * math.pi * 4 * (t - 0.020)))),
            })
        raw = probe.response_analyze.evaluate_segment(
            rows, frequency_hz=4.0, center_raw=1968, test_servo_id=3,
        )
        aligned = probe.phase_aligned_nrmse(rows, 4.0)
        self.assertGreater(raw["nrmse"], 0.16)
        self.assertLess(aligned, 0.01)

    def test_offline_analysis_writes_both_error_definitions(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            run = root / "data" / "probe_synthetic"
            run.mkdir(parents=True)
            (run / "test_config.json").write_text(json.dumps({
                "probe_protocol": {"frequency_hz": 4.0},
                "runtime_neutral_centers_raw": {"1": 2000, "2": 2100, "3": 1968},
            }), encoding="utf-8")
            with (run / "segments.csv").open("w", newline="", encoding="utf-8") as file:
                writer = csv.DictWriter(file, fieldnames=[
                    "dof", "repeat", "segment", "kind", "frequency_hz", "firmware_completed", "fault",
                ])
                writer.writeheader()
                writer.writerow({"dof": "side", "repeat": 1, "segment": "probe_1", "kind": "probe",
                                 "frequency_hz": 4.0, "firmware_completed": 1, "fault": ""})
            with (run / "telemetry.csv").open("w", newline="", encoding="utf-8") as file:
                writer = csv.DictWriter(file, fieldnames=[
                    "dof", "repeat", "segment", "st", "us", "q", "tp", "ap", "e",
                ])
                writer.writeheader()
                for index in range(176):
                    t = index / 100.0
                    writer.writerow({
                        "dof": "side", "repeat": 1, "segment": "probe_1", "st": 4,
                        "us": index * 10000, "q": index, "e": 0,
                        "tp": round(1968 + 114 * math.sin(2 * math.pi * 4 * t)),
                        "ap": round(1968 + 114 * math.sin(2 * math.pi * 4 * (t - 0.020))),
                    })
            with (run / "health.csv").open("w", newline="", encoding="utf-8") as file:
                file.write("dof,repeat,segment,st,p1,p2,p3\n")
            with patch.object(probe, "BASE_DIR", root):
                result_dir = probe.analyze_probe(run)
            with (result_dir / "probe_metrics.csv").open("r", newline="", encoding="utf-8") as file:
                row = next(csv.DictReader(file))
            self.assertGreater(float(row["nrmse_uncompensated"]), 0.16)
            self.assertLess(float(row["nrmse_phase_aligned_diagnostic"]), 0.01)
            self.assertIn("4 Hz单点探测", (result_dir / "summary.md").read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
