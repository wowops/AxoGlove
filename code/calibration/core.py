"""Pure geometry for three-pose Mglove linkage calibration.

This module never opens a camera or serial port. It converts manually annotated
pixel coordinates and four reference dimensions into linkage lengths for the
mathematical mechanism models.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable

import numpy as np


SCHEMA_VERSION = 2
ENCODER_COUNTS_PER_REV = 4096
POSE_NAMES = ("extended", "middle", "flexed")
POINT_NAMES = ("A", "B", "C", "D", "E", "F", "J", "I", "K")
# F/C/E are the physical MCP/PIP/DIP axes. G, H and L are perpendicular
# construction feet recovered from the annotated lines; they are not clicked.
JOINT_POINT_MAP = {"MCP": "F", "PIP": "C", "DIP": "E"}
OMITTED_CONSTRUCTION_POINTS = ("G", "H", "L")
# The glove-mounted mechanism may translate and rotate between photos.  Points
# are therefore expressed in a per-pose mechanism frame rather than locked to
# camera pixels.
FIXED_POINTS: tuple[str, ...] = ()
LINKSS_EDGES = {
    "AD": ("A", "D"),
    "AB": ("A", "B"),
    "CD": ("C", "D"),
    "CF": ("C", "F"),
    "CB": ("C", "B"),
    "CE": ("C", "E"),
}
INDEX_EDGES = {
    "IJ": ("I", "J"),
    "IK": ("I", "K"),
    "FK": ("F", "K"),
    "FJ": ("F", "J"),
    "FC": ("F", "C"),
}


class CalibrationError(ValueError):
    """Raised when annotations cannot produce a physically valid calibration."""


def wrap_deg(value: float) -> float:
    return (float(value) + 180.0) % 360.0 - 180.0


def circular_mean_deg(values: Iterable[float]) -> float:
    values = list(values)
    if not values:
        raise CalibrationError("cannot average an empty angle list")
    radians = np.radians(values)
    return math.degrees(math.atan2(float(np.sin(radians).mean()), float(np.cos(radians).mean())))


def circular_sd_deg(values: Iterable[float], center: float | None = None) -> float:
    values = list(values)
    if not values:
        return math.inf
    if center is None:
        center = circular_mean_deg(values)
    residuals = [wrap_deg(value - center) for value in values]
    return float(np.sqrt(np.mean(np.square(residuals))))


def point_array(points: dict[str, Any], name: str) -> np.ndarray:
    if name not in points:
        raise CalibrationError(f"missing point {name}")
    value = points[name]
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise CalibrationError(f"point {name} must be [x, y]")
    result = np.asarray(value, dtype=float)
    if not np.all(np.isfinite(result)):
        raise CalibrationError(f"point {name} is not finite")
    return result


def angle_of(vector: np.ndarray) -> float:
    return math.degrees(math.atan2(float(vector[1]), float(vector[0])))


def angle_between(first: np.ndarray, second: np.ndarray) -> float:
    return wrap_deg(angle_of(second) - angle_of(first))


@dataclass(frozen=True)
class AffineMetric:
    matrix: np.ndarray
    q_matrix: np.ndarray
    residuals: list[dict[str, float]]

    def transform(self, point: np.ndarray) -> np.ndarray:
        return self.matrix @ point

    def as_dict(self) -> dict[str, Any]:
        return {
            "method": "affine_metric_from_known_edges",
            "matrix": self.matrix.tolist(),
            "q_matrix": self.q_matrix.tolist(),
            "known_edge_residuals": self.residuals,
        }


def fit_affine_metric(
    poses: list[dict[str, Any]],
    known_edges: dict[str, tuple[str, str]],
    dimensions_mm: dict[str, float],
) -> AffineMetric:
    """Fit Q where pixel_delta.T @ Q @ pixel_delta == length_mm**2."""
    rows: list[list[float]] = []
    targets: list[float] = []
    metadata: list[tuple[str, str, float, np.ndarray]] = []
    for pose in poses:
        points = pose["points"]
        for edge, (first, second) in known_edges.items():
            length = float(dimensions_mm[edge])
            if not math.isfinite(length) or length <= 0.0:
                raise CalibrationError(f"known length {edge} must be positive")
            delta = point_array(points, second) - point_array(points, first)
            dx, dy = map(float, delta)
            rows.append([dx * dx, 2.0 * dx * dy, dy * dy])
            targets.append(length * length)
            metadata.append((str(pose["name"]), edge, length, delta))
    design = np.asarray(rows, dtype=float)
    if np.linalg.matrix_rank(design) < 3:
        raise CalibrationError("known edges do not span enough directions for a 2-D metric")
    coefficients, *_ = np.linalg.lstsq(design, np.asarray(targets, dtype=float), rcond=None)
    q_matrix = np.asarray(
        [[coefficients[0], coefficients[1]], [coefficients[1], coefficients[2]]],
        dtype=float,
    )
    eigenvalues, eigenvectors = np.linalg.eigh(q_matrix)
    if float(eigenvalues.min()) <= 1e-12:
        raise CalibrationError("fitted pixel metric is not positive definite")
    matrix = np.diag(np.sqrt(eigenvalues)) @ eigenvectors.T
    residuals: list[dict[str, float]] = []
    for pose_name, edge, expected, delta in metadata:
        measured = float(np.linalg.norm(matrix @ delta))
        residuals.append(
            {
                "pose": pose_name,
                "edge": edge,
                "expected_mm": expected,
                "measured_mm": measured,
                "relative_error": abs(measured - expected) / expected,
            }
        )
    return AffineMetric(matrix=matrix, q_matrix=q_matrix, residuals=residuals)


def transformed_points(pose: dict[str, Any], metric: AffineMetric) -> dict[str, np.ndarray]:
    return {name: metric.transform(point_array(pose["points"], name)) for name in POINT_NAMES}


def edge_statistics(
    poses_mm: list[dict[str, np.ndarray]], edges: dict[str, tuple[str, str]]
) -> dict[str, dict[str, Any]]:
    result: dict[str, dict[str, Any]] = {}
    for name, (first, second) in edges.items():
        values = [float(np.linalg.norm(points[second] - points[first])) for points in poses_mm]
        mean = float(np.mean(values))
        sd = float(np.std(values))
        result[name] = {
            "mean_mm": mean,
            "sd_mm": sd,
            "cv": 0.0 if mean <= 1e-12 else sd / mean,
            "per_pose_mm": values,
        }
    return result


def _zero_at_extended_and_make_flexion_positive(values: list[float]) -> list[float]:
    unwrapped = np.degrees(np.unwrap(np.radians(values)))
    relative = unwrapped - unwrapped[0]
    direction = 1.0 if relative[-1] >= 0.0 else -1.0
    return [float(direction * value) for value in relative]


def relative_raw_counts(raw_values: list[int], origin_raw: int) -> list[int]:
    output = []
    for value in raw_values:
        if not 0 <= int(value) < ENCODER_COUNTS_PER_REV:
            raise CalibrationError(f"encoder value {value} is outside 0..4095")
        output.append(
            (int(value) - int(origin_raw) + ENCODER_COUNTS_PER_REV // 2)
            % ENCODER_COUNTS_PER_REV
            - ENCODER_COUNTS_PER_REV // 2
        )
    return output


def fit_signed_angle_relation(x_deg: list[float], y_deg: list[float]) -> dict[str, float]:
    """Fit y = direction*x + offset on a circle, direction in {-1,+1}."""
    best: dict[str, float] | None = None
    for direction in (-1, 1):
        offsets = [wrap_deg(y - direction * x) for x, y in zip(x_deg, y_deg)]
        offset = circular_mean_deg(offsets)
        rmse = circular_sd_deg(offsets, offset)
        candidate = {"direction": direction, "offset_deg": offset, "rmse_deg": rmse}
        if best is None or rmse < best["rmse_deg"]:
            best = candidate
    assert best is not None
    return best


def circle_intersections(
    center1: np.ndarray, radius1: float, center2: np.ndarray, radius2: float
) -> list[np.ndarray]:
    delta = center2 - center1
    distance = float(np.linalg.norm(delta))
    if distance < 1e-12 or distance > radius1 + radius2 + 1e-8 or distance < abs(radius1 - radius2) - 1e-8:
        return []
    along = (radius1 * radius1 - radius2 * radius2 + distance * distance) / (2.0 * distance)
    height_sq = max(0.0, radius1 * radius1 - along * along)
    midpoint = center1 + along * delta / distance
    perpendicular = np.asarray([-delta[1], delta[0]], dtype=float) / distance
    height = math.sqrt(height_sq)
    if height < 1e-10:
        return [midpoint]
    return [midpoint + height * perpendicular, midpoint - height * perpendicular]


def _select_candidate(candidates: list[np.ndarray], center: np.ndarray, target_angle: float) -> np.ndarray:
    if not candidates:
        raise CalibrationError("mechanism has no circle-intersection solution in calibrated range")
    return min(candidates, key=lambda point: abs(wrap_deg(angle_of(point - center) - target_angle)))


def _align_unwrapped(values: list[float], references: list[float]) -> np.ndarray:
    radians = np.unwrap(np.radians(values))
    degrees = np.degrees(radians)
    shift = round((float(np.mean(references)) - float(np.mean(degrees))) / 360.0) * 360.0
    return degrees + shift


def _make_lookup(
    raw_relative: list[int],
    input_relation: dict[str, float],
    output_relation: dict[str, float],
    observed_output_angles: list[float],
    solve_output,
) -> dict[str, Any]:
    low, high = min(raw_relative), max(raw_relative)
    if high - low < 8:
        raise CalibrationError("encoder span is too small to build a lookup table")
    count = max(33, min(257, high - low + 1))
    grid = np.linspace(low, high, count)
    observed_x = np.asarray(raw_relative, dtype=float)
    observed_y = np.asarray(observed_output_angles, dtype=float)
    order = np.argsort(observed_x)
    observed_x = observed_x[order]
    observed_y = np.degrees(np.unwrap(np.radians(observed_y[order])))
    solved_angles: list[float] = []
    previous = float(observed_y[0])
    for value in grid:
        encoder_deg = float(value) * 360.0 / ENCODER_COUNTS_PER_REV
        input_angle = input_relation["direction"] * encoder_deg + input_relation["offset_deg"]
        expected = float(np.interp(value, observed_x, observed_y))
        output_angle = float(solve_output(input_angle, expected, previous))
        solved_angles.append(output_angle)
        previous = output_angle
    joint_values = [
        output_relation["direction"] * value + output_relation["offset_deg"]
        for value in solved_angles
    ]
    joint_values = _align_unwrapped(joint_values, [
        output_relation["direction"] * value + output_relation["offset_deg"]
        for value in observed_output_angles
    ])
    differences = np.diff(joint_values)
    tolerance = 1e-5
    monotonic_up = bool(np.all(differences >= -tolerance))
    monotonic_down = bool(np.all(differences <= tolerance))
    if not (monotonic_up or monotonic_down):
        raise CalibrationError("calibrated mechanism branch is not monotonic")
    return {
        "encoder_origin_raw": None,
        "raw_relative_counts": [round(float(value), 6) for value in grid],
        "base_joint_deg": [round(float(value), 6) for value in joint_values],
        "joint_deg": [round(float(value), 6) for value in joint_values],
        "monotonic": "increasing" if monotonic_up else "decreasing",
    }


def _orientation_diagnostic(first: np.ndarray, second: np.ndarray) -> float:
    return abs(abs(wrap_deg(angle_of(first) - angle_of(second))) - 90.0)


def length_statistics(values: Iterable[float]) -> dict[str, Any]:
    values = [float(value) for value in values]
    mean = float(np.mean(values))
    sd = float(np.std(values))
    return {
        "mean_mm": mean,
        "sd_mm": sd,
        "cv": 0.0 if mean <= 1e-12 else sd / mean,
        "per_pose_mm": values,
    }


def projected_components(
    poses_mm: list[dict[str, np.ndarray]],
    origin: str,
    axis_end: str,
    point: str,
) -> tuple[dict[str, Any], dict[str, Any], list[float], list[float]]:
    """Return the along-axis and perpendicular lengths of a construction foot."""
    along_signed: list[float] = []
    perpendicular_signed: list[float] = []
    for points in poses_mm:
        axis = points[axis_end] - points[origin]
        axis_length = float(np.linalg.norm(axis))
        if axis_length <= 1e-9:
            raise CalibrationError(f"axis {origin}{axis_end} is degenerate")
        unit = axis / axis_length
        offset = points[point] - points[origin]
        along_signed.append(float(np.dot(offset, unit)))
        perpendicular_signed.append(float(unit[0] * offset[1] - unit[1] * offset[0]))
    along = length_statistics(abs(value) for value in along_signed)
    perpendicular = length_statistics(abs(value) for value in perpendicular_signed)
    return along, perpendicular, along_signed, perpendicular_signed


def solve_session(
    session: dict[str, Any],
    dimensions_mm: dict[str, float],
    source_path: Path | None = None,
) -> dict[str, Any]:
    poses = session.get("poses")
    if not isinstance(poses, list) or len(poses) != 3:
        raise CalibrationError("session must contain exactly three poses")
    for expected, pose in zip(POSE_NAMES, poses):
        if pose.get("name") != expected:
            raise CalibrationError(f"pose order must be {POSE_NAMES}")
        if not isinstance(pose.get("points"), dict):
            raise CalibrationError(f"pose {expected} has no annotations")
        for name in POINT_NAMES:
            point_array(pose["points"], name)
        coordinates = [point_array(pose["points"], name) for name in POINT_NAMES]
        for first_index, first in enumerate(coordinates):
            for second in coordinates[first_index + 1 :]:
                if float(np.linalg.norm(first - second)) < 1.0:
                    raise CalibrationError(f"pose {expected} contains duplicate/overlapping point annotations")

    required_dimensions = ("AD", "AB", "IK", "IJ")
    for name in required_dimensions:
        if name not in dimensions_mm:
            raise CalibrationError(f"missing known dimension {name}")
        if float(dimensions_mm[name]) <= 0.0:
            raise CalibrationError(f"known dimension {name} must be positive")

    link_metric = fit_affine_metric(
        poses, {"AD": LINKSS_EDGES["AD"], "AB": LINKSS_EDGES["AB"]}, dimensions_mm
    )
    index_metric = fit_affine_metric(
        poses, {"IK": INDEX_EDGES["IK"], "IJ": INDEX_EDGES["IJ"]}, dimensions_mm
    )
    link_points = [transformed_points(pose, link_metric) for pose in poses]
    index_points = [transformed_points(pose, index_metric) for pose in poses]
    link_stats = edge_statistics(link_points, LINKSS_EDGES)
    index_stats = edge_statistics(index_points, INDEX_EDGES)

    cg, bg, cg_signed, _ = projected_components(link_points, "C", "E", "B")
    ch, dh, ch_signed, _ = projected_components(link_points, "C", "F", "D")
    fl, lj, fl_signed, _ = projected_components(index_points, "F", "C", "J")
    link_derived = {"CG": cg, "BG": bg, "CH": ch, "DH": dh}
    index_derived = {"FL": fl, "LJ": lj}

    known_errors = link_metric.residuals + index_metric.residuals
    max_known_error = max(item["relative_error"] for item in known_errors)
    rigid_stats = {
        **{f"linkss.{key}": value for key, value in link_stats.items()},
        **{f"linkss.{key}": value for key, value in link_derived.items()},
        **{f"index_m.{key}": value for key, value in index_stats.items()},
        **{f"index_m.{key}": value for key, value in index_derived.items()},
    }
    max_rigid_cv = max(value["cv"] for value in rigid_stats.values())
    reasons: list[str] = []
    if max_known_error > 0.02:
        reasons.append(f"known_edge_relative_error={max_known_error:.4f}>0.02")
    if max_rigid_cv > 0.02:
        reasons.append(f"rigid_edge_cv={max_rigid_cv:.4f}>0.02")
    axis_lengths = {
        "CG": [link_stats["CE"]["per_pose_mm"][index] for index in range(3)],
        "CH": [link_stats["CF"]["per_pose_mm"][index] for index in range(3)],
        "FL": [index_stats["FC"]["per_pose_mm"][index] for index in range(3)],
    }
    for name, signed_values in (("CG", cg_signed), ("CH", ch_signed), ("FL", fl_signed)):
        for pose_name, value, axis_length in zip(POSE_NAMES, signed_values, axis_lengths[name]):
            if value < -1e-6 or value > axis_length + 1e-6:
                reasons.append(
                    f"{pose_name}.{name}_foot_outside_segment={value:.3f}mm "
                    f"(segment={axis_length:.3f}mm)"
                )

    link_parameters = {
        "L_AD": float(dimensions_mm["AD"]),
        "L_AB": float(dimensions_mm["AB"]),
        "L_CG": cg["mean_mm"],
        "B_offset": bg["mean_mm"],
        "L_crank": link_stats["CE"]["mean_mm"],
        "L_base": link_stats["CF"]["mean_mm"],
        "xD": ch["mean_mm"],
        "yD": dh["mean_mm"],
        "R_B": math.hypot(cg["mean_mm"], bg["mean_mm"]),
    }
    index_parameters = {
        "L_FL": fl["mean_mm"],
        "L_LJ": lj["mean_mm"],
        "L_JI": float(dimensions_mm["IJ"]),
        "L_IK": float(dimensions_mm["IK"]),
        "L_KF": index_stats["FK"]["mean_mm"],
        "R_FJ": math.hypot(fl["mean_mm"], lj["mean_mm"]),
    }
    now = datetime.now(timezone.utc).astimezone().isoformat()
    output = {
        "schema_version": SCHEMA_VERSION,
        "kind": "mglove_linkage_length_calibration",
        "created_at": now,
        "source": {
            "session": None if source_path is None else str(source_path.resolve()),
            "participant": session.get("participant", ""),
            "capture": session.get("capture", {}),
            "poses": [
                {
                    "name": pose["name"],
                    "image": pose.get("image", ""),
                    "points": pose["points"],
                }
                for pose in poses
            ],
        },
        "dimensions_mm": {name: float(dimensions_mm[name]) for name in required_dimensions},
        "metrics": {"linkss": link_metric.as_dict(), "index_m": index_metric.as_dict()},
        "mechanisms": {
            "linkss": {
                "edges": link_stats,
                "derived_lengths": link_derived,
                "omitted_construction_points": ["G", "H"],
                "joint_points": {"PIP": "C", "DIP": "E", "proximal_reference": "F"},
            },
            "index_m": {
                "edges": index_stats,
                "derived_lengths": index_derived,
                "omitted_construction_points": ["L"],
                "joint_points": {"MCP": "F", "proximal_axis": "FC", "ground_axis": "FK"},
            },
        },
        "model_parameters": {"linkss": link_parameters, "index_m": index_parameters},
        "quality": {
            "geometry_accepted": not reasons,
            "accepted": not reasons,
            "reasons": reasons,
            "max_known_edge_relative_error": max_known_error,
            "max_rigid_edge_cv": max_rigid_cv,
            "camera_frame_motion_allowed": True,
            "joint_point_map": JOINT_POINT_MAP,
            "omitted_construction_points": list(OMITTED_CONSTRUCTION_POINTS),
            "thresholds": {
                "known_edge_relative_error_max": 0.02,
                "rigid_length_cv_max": 0.02,
            },
        },
    }
    return output
