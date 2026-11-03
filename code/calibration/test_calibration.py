from __future__ import annotations

import math
import unittest
from unittest.mock import patch

import numpy as np

from .core import (
    CalibrationError,
    POSE_NAMES,
    circle_intersections,
    fit_affine_metric,
    solve_session,
)
from .capture import (
    open_camera,
    select_realsense_rgb_device,
)


def unit(angle_deg: float) -> np.ndarray:
    angle = math.radians(angle_deg)
    return np.asarray([math.cos(angle), math.sin(angle)], dtype=float)


def synthetic_session() -> tuple[dict, dict[str, float]]:
    dimensions = {"AD": 14.28, "AB": 13.96, "IK": 19.50, "IJ": 21.33}
    c = np.asarray([0.0, 0.0])
    d = np.asarray([3.0, 15.0])
    f = np.asarray([40.0, 0.0])
    k = np.asarray([40.0, 25.0])
    cb = math.hypot(8.0, 12.5)
    cb_phase = math.degrees(math.atan2(12.5, 8.0))
    fl, lj = 17.93, 17.0
    fj = math.hypot(fl, lj)
    fj_local_phase = math.degrees(math.atan2(lj, -fl))
    link_inputs = [115.0, 140.0, 165.0]
    index_inputs = [138.0, 155.0, 172.0]
    transform_mm_per_px = np.asarray([[0.085, 0.012], [-0.004, 0.097]])
    pixel_from_mm = np.linalg.inv(transform_mm_per_px)
    translation_px = np.asarray([500.0, 350.0])
    poses = []
    for pose_index, pose_name in enumerate(POSE_NAMES):
        # First solve the MCP four-bar.  Its rigid output rotates the complete
        # proximal/PIP mechanism about F, exactly as index_m1.py models it.
        i_point = k + dimensions["IK"] * unit(index_inputs[pose_index])
        j_candidates = circle_intersections(f, fj, i_point, dimensions["IJ"])
        if not j_candidates:
            raise AssertionError("synthetic index pose is unreachable")
        j = min(j_candidates, key=lambda point: point[0])
        fj_angle = math.degrees(math.atan2(j[1] - f[1], j[0] - f[0]))
        rigid_rotation = fj_angle - fj_local_phase
        rotation = np.asarray(
            [
                [math.cos(math.radians(rigid_rotation)), -math.sin(math.radians(rigid_rotation))],
                [math.sin(math.radians(rigid_rotation)), math.cos(math.radians(rigid_rotation))],
            ]
        )
        rotate_about_f = lambda point: f + rotation @ (point - f)

        # Solve the PIP four-bar in the proximal-link local frame.  C is the
        # physical PIP axis, E is DIP, and F is MCP.
        a = d + dimensions["AD"] * unit(link_inputs[pose_index])
        b_candidates = circle_intersections(c, cb, a, dimensions["AB"])
        if not b_candidates:
            raise AssertionError("synthetic linkss pose is unreachable")
        b = min(b_candidates, key=lambda point: point[0])
        cg_angle = math.degrees(math.atan2(b[1], b[0])) + cb_phase
        g = c + 8.0 * unit(cg_angle)
        e = c + 25.0 * unit(cg_angle)
        a_world, b_world = rotate_about_f(a), rotate_about_f(b)
        c_world, d_world, e_world, g_world = (
            rotate_about_f(c), rotate_about_f(d), rotate_about_f(e), rotate_about_f(g)
        )
        l = f + np.asarray(
            [
                -fl * math.cos(math.radians(rigid_rotation)),
                -fl * math.sin(math.radians(rigid_rotation)),
            ]
        )
        h = rotate_about_f(np.asarray([3.0, 0.0]))
        world = {
            "A": a_world, "B": b_world, "C": c_world, "D": d_world, "E": e_world,
            "G": g_world, "F": f,
            "L": l, "J": j, "I": i_point, "K": k,
            "H": h,
        }
        pixels = {name: (pixel_from_mm @ point + translation_px).tolist() for name, point in world.items()}
        poses.append(
            {
                "name": pose_name,
                "image": f"{pose_index + 1}_{pose_name}.png",
                "points": pixels,
            }
        )
    return {"schema_version": 1, "participant": "PXX", "poses": poses}, dimensions


class MetricTests(unittest.TestCase):
    def test_rejects_degenerate_known_edge_directions(self):
        poses = [
            {"name": name, "points": {"A": [0, 0], "D": [10, 0], "B": [20, 0]}}
            for name in POSE_NAMES
        ]
        with self.assertRaisesRegex(CalibrationError, "span enough directions"):
            fit_affine_metric(poses, {"AD": ("A", "D"), "AB": ("A", "B")}, {"AD": 1, "AB": 2})


class CameraTests(unittest.TestCase):
    def test_camera_auto_falls_back_without_leaving_failed_backend_open(self):
        class Frame:
            size = 1

        class FakeCapture:
            def __init__(self, returns_frame):
                self.returns_frame = returns_frame
                self.released = False

            def isOpened(self):
                return True

            def set(self, _key, _value):
                return True

            def read(self):
                return (True, Frame()) if self.returns_frame else (False, None)

            def release(self):
                self.released = True

        class FakeCv2:
            CAP_DSHOW = 700
            CAP_MSMF = 1400
            CAP_ANY = 0
            CAP_PROP_FRAME_WIDTH = 3
            CAP_PROP_FRAME_HEIGHT = 4

            def __init__(self):
                self.captures = []

            def VideoCapture(self, _index, api=None):
                capture = FakeCapture(returns_frame=api == self.CAP_MSMF)
                self.captures.append((api, capture))
                return capture

        fake_cv2 = FakeCv2()
        with patch("calibration.capture.os.name", "nt"):
            camera, frame, backend = open_camera(
                fake_cv2, camera_index=1, width=1920, height=1080, warmup_reads=1
            )
        self.assertEqual(backend, "msmf")
        self.assertEqual(frame.size, 1)
        self.assertTrue(fake_cv2.captures[0][1].released)
        self.assertFalse(camera.released)

    def test_realsense_selects_d435i_by_name_and_serial(self):
        class CameraInfo:
            name = "name"
            serial_number = "serial"

        class Device:
            def __init__(self, name, serial):
                self.values = {CameraInfo.name: name, CameraInfo.serial_number: serial}

            def supports(self, key):
                return key in self.values

            def get_info(self, key):
                return self.values[key]

        class Context:
            def query_devices(self):
                return [
                    Device("Intel RealSense D435I", "D435-001"),
                    Device("Intel RealSense L515", "L515-001"),
                ]

        class FakeRs:
            camera_info = CameraInfo

            @staticmethod
            def context():
                return Context()

        selected = select_realsense_rgb_device(FakeRs())
        self.assertEqual(selected["serial"], "D435-001")
        selected = select_realsense_rgb_device(FakeRs(), "D435-001")
        self.assertEqual(selected["name"], "Intel RealSense D435I")


class SolverTests(unittest.TestCase):
    def test_recovers_observed_and_projected_model_lengths_without_encoders(self):
        session, dimensions = synthetic_session()
        result = solve_session(session, dimensions)
        link_edges = result["mechanisms"]["linkss"]["edges"]
        index_edges = result["mechanisms"]["index_m"]["edges"]
        link_derived = result["mechanisms"]["linkss"]["derived_lengths"]
        index_derived = result["mechanisms"]["index_m"]["derived_lengths"]
        self.assertAlmostEqual(link_edges["CB"]["mean_mm"], math.hypot(8.0, 12.5), places=5)
        self.assertAlmostEqual(index_edges["FJ"]["mean_mm"], math.hypot(17.93, 17.0), places=5)
        self.assertAlmostEqual(link_derived["CG"]["mean_mm"], 8.0, places=5)
        self.assertAlmostEqual(link_derived["BG"]["mean_mm"], 12.5, places=5)
        self.assertAlmostEqual(link_derived["CH"]["mean_mm"], 3.0, places=5)
        self.assertAlmostEqual(link_derived["DH"]["mean_mm"], 15.0, places=5)
        self.assertAlmostEqual(index_derived["FL"]["mean_mm"], 17.93, places=5)
        self.assertAlmostEqual(index_derived["LJ"]["mean_mm"], 17.0, places=5)
        self.assertEqual(result["schema_version"], 2)
        self.assertEqual(result["kind"], "mglove_linkage_length_calibration")
        self.assertNotIn("joints", result)
        self.assertNotIn("encoder_raw", result["source"]["poses"][0])
        self.assertTrue(result["quality"]["geometry_accepted"], result["quality"]["reasons"])
        self.assertTrue(result["quality"]["accepted"])
        self.assertEqual(result["quality"]["joint_point_map"], {"MCP": "F", "PIP": "C", "DIP": "E"})
        parameters = result["model_parameters"]
        self.assertAlmostEqual(parameters["linkss"]["L_CG"], 8.0, places=5)
        self.assertAlmostEqual(parameters["index_m"]["L_FL"], 17.93, places=5)

    def test_right_angle_construction_points_are_not_required(self):
        session, dimensions = synthetic_session()
        for pose in session["poses"]:
            del pose["points"]["G"]
            del pose["points"]["L"]
            del pose["points"]["H"]
        result = solve_session(session, dimensions)
        self.assertEqual(result["quality"]["omitted_construction_points"], ["G", "H", "L"])
        self.assertIn("CG", result["mechanisms"]["linkss"]["derived_lengths"])
        self.assertIn("FL", result["mechanisms"]["index_m"]["derived_lengths"])

    def test_camera_frame_motion_does_not_fail_geometry(self):
        session, dimensions = synthetic_session()
        for pose_index, pose in enumerate(session["poses"]):
            shift = np.asarray([80.0 * pose_index, -45.0 * pose_index])
            for name, point in pose["points"].items():
                pose["points"][name] = (np.asarray(point) + shift).tolist()
        result = solve_session(session, dimensions)
        self.assertTrue(result["quality"]["camera_frame_motion_allowed"])
        self.assertTrue(result["quality"]["accepted"])

    def test_missing_point_is_rejected(self):
        session, dimensions = synthetic_session()
        del session["poses"][0]["points"]["A"]
        with self.assertRaisesRegex(CalibrationError, "missing point A"):
            solve_session(session, dimensions)

    def test_duplicate_annotation_is_rejected(self):
        session, dimensions = synthetic_session()
        session["poses"][0]["points"]["A"] = session["poses"][0]["points"]["B"]
        with self.assertRaisesRegex(CalibrationError, "duplicate/overlapping"):
            solve_session(session, dimensions)

if __name__ == "__main__":
    unittest.main()
