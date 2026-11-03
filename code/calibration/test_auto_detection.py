from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from .auto_detector import (
    AutoDetectionError,
    DEFAULT_PROFILE,
    HAND_NAMES,
    PIVOT_NAMES,
    assign_extended_hand,
    detect_pivot_candidates,
    detect_red_markers,
    detect_session,
    load_profile,
)
from .test_calibration import synthetic_session


def require_cv2(testcase: unittest.TestCase):
    try:
        import cv2  # type: ignore
    except ImportError:
        testcase.skipTest("opencv-python is not available in this interpreter")
    return cv2


def render_session(root: Path):
    cv2 = __import__("cv2")
    session, dimensions = synthetic_session()
    scale = 0.55
    source_origin = np.asarray([500.0, 350.0])
    target_origin = np.asarray([500.0, 300.0])
    expected = []
    for pose_index, pose in enumerate(session["poses"]):
        transformed = {
            name: ((np.asarray(point, dtype=float) - source_origin) * scale + target_origin)
            for name, point in pose["points"].items()
        }
        image = np.full((650, 1400, 3), 24, dtype=np.uint8)
        for name in PIVOT_NAMES:
            center = tuple(int(round(value)) for value in transformed[name])
            cv2.circle(image, center, 9, (225, 225, 225), 3, cv2.LINE_AA)
            cv2.circle(image, center, 3, (115, 115, 115), -1, cv2.LINE_AA)
        for name in HAND_NAMES:
            center = tuple(int(round(value)) for value in transformed[name])
            cv2.circle(image, center, 8, (0, 0, 255), -1, cv2.LINE_AA)
        # Deterministic mild sensor noise and a few non-circular distractors.
        rng = np.random.default_rng(100 + pose_index)
        noise = rng.normal(0.0, 1.5, image.shape).astype(np.int16)
        image = np.clip(image.astype(np.int16) + noise, 0, 255).astype(np.uint8)
        cv2.rectangle(image, (1050, 500), (1090, 515), (210, 210, 210), 2)
        image_path = root / pose["image"]
        if not cv2.imwrite(str(image_path), image):
            raise AssertionError("failed to write synthetic fixture")
        pose.pop("points")
        pose["image"] = image_path.name
        expected.append(transformed)

    profile = json.loads(DEFAULT_PROFILE.read_text(encoding="utf-8"))
    # The generic solver fixture points distally toward +x; the real hardware
    # default profile points distally toward -x in its fixed side view.
    profile["hand_distal_axis"] = [1.0, 0.0]
    profile_path = root / "test_profile.json"
    profile_path.write_text(json.dumps(profile), encoding="utf-8")
    session_path = root / "session.json"
    session_path.write_text(json.dumps(session), encoding="utf-8")
    return session, session_path, dimensions, profile_path, expected


class CandidateTests(unittest.TestCase):
    def test_red_detection_requires_physical_red_regions(self):
        cv2 = require_cv2(self)
        profile, _path, _digest = load_profile()
        image = np.zeros((400, 600, 3), dtype=np.uint8)
        for x in (100, 200, 300, 400):
            cv2.circle(image, (x, 200), 10, (0, 0, 255), -1)
        candidates = detect_red_markers(image, profile, cv2, np)
        self.assertEqual(len(candidates), 4)
        points, confidence, _details = assign_extended_hand(candidates, np.asarray([1.0, 0.0]), 100.0, np)
        self.assertEqual(set(points), set(HAND_NAMES))
        self.assertGreaterEqual(min(confidence.values()), 0.70)

        cv2.circle(image, (500, 200), 10, (255, 0, 0), -1)
        self.assertEqual(len(detect_red_markers(image, profile, cv2, np)), 4)

    def test_missing_red_marker_is_rejected(self):
        cv2 = require_cv2(self)
        profile, _path, _digest = load_profile()
        image = np.zeros((300, 500, 3), dtype=np.uint8)
        for x in (100, 200, 300):
            cv2.circle(image, (x, 150), 9, (0, 0, 255), -1)
        candidates = detect_red_markers(image, profile, cv2, np)
        with self.assertRaisesRegex(AutoDetectionError, "need four"):
            assign_extended_hand(candidates, np.asarray([1.0, 0.0]), 100.0, np)

    def test_ambiguous_extra_red_marker_is_rejected(self):
        cv2 = require_cv2(self)
        profile, _path, _digest = load_profile()
        image = np.zeros((300, 700, 3), dtype=np.uint8)
        for x in (100, 200, 300, 400, 500):
            cv2.circle(image, (x, 150), 9, (0, 0, 255), -1)
        candidates = detect_red_markers(image, profile, cv2, np)
        with self.assertRaisesRegex(AutoDetectionError, "similar scores"):
            assign_extended_hand(candidates, np.asarray([1.0, 0.0]), 100.0, np)

    def test_ellipse_candidate_survives_blur_and_glare(self):
        cv2 = require_cv2(self)
        profile, _path, _digest = load_profile()
        image = np.full((420, 640, 3), 28, dtype=np.uint8)
        cv2.ellipse(image, (260, 210), (15, 11), 18, 0, 360, (225, 225, 225), 3, cv2.LINE_AA)
        cv2.circle(image, (430, 90), 24, (255, 255, 255), -1, cv2.LINE_AA)
        image = cv2.GaussianBlur(image, (5, 5), 1.2)
        candidates = detect_pivot_candidates(image, profile, 2, cv2, np)
        self.assertTrue(candidates)
        self.assertLess(min(np.linalg.norm(candidate.center - [260, 210]) for candidate in candidates), 2.0)


@unittest.skip("automatic session calibration retired; manual points are authoritative")
class SessionDetectionTests(unittest.TestCase):
    def test_detects_synthetic_three_pose_session(self):
        require_cv2(self)
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            session, session_path, dimensions, profile_path, expected = render_session(root)
            try:
                detected, diagnostics = detect_session(
                    session,
                    session_path,
                    dimensions,
                    profile_path=profile_path,
                    attempts=3,
                    overlay_dir=root / "overlays",
                )
            except AutoDetectionError as exc:
                self.fail(json.dumps(exc.diagnostics, indent=2))
            self.assertTrue(diagnostics["accepted"])
            self.assertGreaterEqual(diagnostics["overall_confidence"], 0.80)
            for pose_index, pose in enumerate(detected["poses"]):
                self.assertEqual(set(pose["points"]), set((*PIVOT_NAMES, *HAND_NAMES)))
                self.assertTrue(all(source.startswith("automatic_") for source in pose["point_sources"].values()))
                for name in (*PIVOT_NAMES, *HAND_NAMES):
                    error = np.linalg.norm(np.asarray(pose["points"][name]) - expected[pose_index][name])
                    self.assertLess(error, 3.0, f"{pose['name']}.{name}")
            self.assertTrue(all(Path(path).is_file() for path in diagnostics["overlays"]))

    def test_existing_points_require_replace(self):
        require_cv2(self)
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            session, session_path, dimensions, profile_path, _expected = render_session(root)
            session["poses"][0]["points"] = {"A": [1.0, 2.0]}
            with self.assertRaisesRegex(AutoDetectionError, "--replace"):
                detect_session(session, session_path, dimensions, profile_path=profile_path)

    def test_bad_resolution_is_rejected(self):
        cv2 = require_cv2(self)
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            session, session_path, dimensions, profile_path, _expected = render_session(root)
            last_path = root / session["poses"][-1]["image"]
            image = cv2.imread(str(last_path))
            cv2.imwrite(str(last_path), image[:-20])
            with self.assertRaisesRegex(AutoDetectionError, "same resolution"):
                detect_session(session, session_path, dimensions, profile_path=profile_path)

    def test_missing_pivot_is_rejected_and_writes_candidate_overlays(self):
        cv2 = require_cv2(self)
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            session, session_path, dimensions, profile_path, expected = render_session(root)
            first_path = root / session["poses"][0]["image"]
            image = cv2.imread(str(first_path))
            center = tuple(int(round(value)) for value in expected[0]["A"])
            cv2.circle(image, center, 18, (24, 24, 24), -1)
            cv2.imwrite(str(first_path), image)
            with self.assertRaises(AutoDetectionError) as captured:
                detect_session(
                    session,
                    session_path,
                    dimensions,
                    profile_path=profile_path,
                    overlay_dir=root / "failed_overlays",
                )
            attempts = captured.exception.diagnostics["attempts"]
            self.assertTrue(any(record.get("candidate_overlays") for record in attempts))
            self.assertFalse(captured.exception.diagnostics["accepted"])

if __name__ == "__main__":
    unittest.main()
