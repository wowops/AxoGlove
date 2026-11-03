"""Automatic fixed-camera pivot and red hand-marker detection.

The detector is deliberately offline: it reads the three images already listed
in a calibration session and never opens a camera or serial port.  Visible
circular pivot ends are detected without coloured linkage markers.  H/MCP/PIP/
DIP are accepted only from four physical red markers.
"""

from __future__ import annotations

import copy
import hashlib
import itertools
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable

from .core import FIXED_POINTS, CalibrationError, solve_session


DETECTOR_VERSION = "1.0"
PIVOT_NAMES = ("A", "B", "C", "D", "G", "F", "L", "J", "I", "K")
HAND_NAMES = ("H", "MCP", "PIP", "DIP")
TOPOLOGY = (
    ("D", "A"), ("A", "B"), ("B", "G"), ("G", "C"), ("C", "D"), ("C", "F"),
    ("F", "L"), ("L", "J"), ("J", "I"), ("I", "K"), ("K", "F"),
    ("H", "MCP"), ("MCP", "PIP"), ("PIP", "DIP"),
)
RIGID_EDGES = (
    ("A", "D"), ("A", "B"), ("C", "G"), ("B", "G"), ("C", "D"), ("C", "F"), ("C", "B"),
    ("F", "L"), ("L", "J"), ("I", "J"), ("I", "K"), ("F", "K"), ("F", "J"),
)
DEFAULT_PROFILE = Path(__file__).resolve().parent / "profiles" / "fixed_side_v1.json"


class AutoDetectionError(CalibrationError):
    """Raised when automatic annotation is not safe to use."""

    def __init__(self, message: str, diagnostics: dict[str, Any] | None = None):
        super().__init__(message)
        self.diagnostics = diagnostics or {}


@dataclass
class CircleCandidate:
    center: Any
    radius: float
    confidence: float
    sources: set[str] = field(default_factory=set)
    spread_px: float = 0.0

    def as_dict(self) -> dict[str, Any]:
        return {
            "center": [float(self.center[0]), float(self.center[1])],
            "radius_px": float(self.radius),
            "confidence": float(self.confidence),
            "sources": sorted(self.sources),
            "center_spread_px": float(self.spread_px),
        }


def load_profile(path: Path | None = None) -> tuple[dict[str, Any], Path, str]:
    profile_path = (path or DEFAULT_PROFILE).resolve()
    try:
        raw = profile_path.read_bytes()
        profile = json.loads(raw.decode("utf-8"))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise AutoDetectionError(f"cannot read detector profile {profile_path}: {exc}") from exc
    if profile.get("schema_version") != 1:
        raise AutoDetectionError("unsupported detector profile schema")
    points = profile.get("template_points")
    if not isinstance(points, dict) or set(points) != set(PIVOT_NAMES):
        raise AutoDetectionError("detector profile must define all ten named pivots")
    for name, point in points.items():
        if not isinstance(point, list) or len(point) != 2:
            raise AutoDetectionError(f"invalid template point {name}")
    topology = profile.get("topology")
    if not isinstance(topology, list) or tuple(tuple(edge) for edge in topology) != TOPOLOGY:
        raise AutoDetectionError("detector profile topology does not match the calibration model")
    return profile, profile_path, hashlib.sha256(raw).hexdigest()


def _resolve_image(session_path: Path, pose: dict[str, Any]) -> Path:
    path = Path(str(pose.get("image", "")))
    return path if path.is_absolute() else session_path.parent / path


def _red_mask(image, cv2, np):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    low = cv2.inRange(hsv, np.asarray([0, 80, 60], dtype=np.uint8), np.asarray([10, 255, 255], dtype=np.uint8))
    high = cv2.inRange(hsv, np.asarray([170, 80, 60], dtype=np.uint8), np.asarray([179, 255, 255], dtype=np.uint8))
    mask = low | high
    kernel = np.ones((3, 3), dtype=np.uint8)
    return cv2.morphologyEx(cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel), cv2.MORPH_CLOSE, kernel)


def detect_red_markers(image, profile: dict[str, Any], cv2, np) -> list[CircleCandidate]:
    """Return only physically red, approximately circular marker candidates."""
    mask = _red_mask(image, cv2, np)
    height, width = image.shape[:2]
    base = float(min(height, width))
    min_fraction, max_fraction = map(float, profile.get("red_radius_fraction", [0.003, 0.04]))
    min_radius, max_radius = base * min_fraction, base * max_fraction
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    output: list[CircleCandidate] = []
    for contour in contours:
        area = float(cv2.contourArea(contour))
        perimeter = float(cv2.arcLength(contour, True))
        if area <= 0.0 or perimeter <= 0.0:
            continue
        radius = math.sqrt(area / math.pi)
        if not min_radius <= radius <= max_radius:
            continue
        circularity = 4.0 * math.pi * area / (perimeter * perimeter)
        x, y, box_w, box_h = cv2.boundingRect(contour)
        aspect = min(box_w, box_h) / max(box_w, box_h) if max(box_w, box_h) else 0.0
        moments = cv2.moments(contour)
        if circularity < 0.55 or aspect < 0.60 or moments["m00"] == 0.0:
            continue
        center = np.asarray([moments["m10"] / moments["m00"], moments["m01"] / moments["m00"]], dtype=float)
        confidence = float(np.clip(0.50 + 0.30 * circularity + 0.20 * aspect, 0.0, 1.0))
        output.append(CircleCandidate(center, radius, confidence, {"red_hsv"}, 0.0))
    return sorted(output, key=lambda item: item.confidence, reverse=True)


def _refine_circle(gray, edges, center, radius: float, cv2, np) -> tuple[Any, float, float]:
    """Least-squares circle fit to edge pixels in an annulus around a candidate."""
    height, width = gray.shape[:2]
    x0, y0 = map(float, center)
    margin = max(4, int(math.ceil(radius * 1.6)))
    xa, xb = max(0, int(x0) - margin), min(width, int(x0) + margin + 1)
    ya, yb = max(0, int(y0) - margin), min(height, int(y0) + margin + 1)
    ys, xs = np.nonzero(edges[ya:yb, xa:xb])
    if len(xs) < 12:
        return np.asarray(center, dtype=float), float(radius), float("inf")
    xs = xs.astype(float) + xa
    ys = ys.astype(float) + ya
    distance = np.hypot(xs - x0, ys - y0)
    keep = (distance >= radius * 0.55) & (distance <= radius * 1.45)
    xs, ys = xs[keep], ys[keep]
    if len(xs) < 12:
        return np.asarray(center, dtype=float), float(radius), float("inf")
    matrix = np.column_stack((2.0 * xs, 2.0 * ys, np.ones(len(xs))))
    target = xs * xs + ys * ys
    try:
        solution, *_ = np.linalg.lstsq(matrix, target, rcond=None)
    except np.linalg.LinAlgError:
        return np.asarray(center, dtype=float), float(radius), float("inf")
    fitted = np.asarray(solution[:2], dtype=float)
    radius_sq = float(solution[2] + fitted @ fitted)
    if radius_sq <= 0.0 or float(np.linalg.norm(fitted - center)) > max(3.0, radius * 0.45):
        return np.asarray(center, dtype=float), float(radius), float("inf")
    fitted_radius = math.sqrt(radius_sq)
    residual = float(np.median(np.abs(np.hypot(xs - fitted[0], ys - fitted[1]) - fitted_radius)))
    return fitted, fitted_radius, residual


def _merge_candidates(raw: list[CircleCandidate], gray, edges, cv2, np) -> list[CircleCandidate]:
    groups: list[list[CircleCandidate]] = []
    for candidate in sorted(raw, key=lambda item: item.confidence, reverse=True):
        for group in groups:
            reference = group[0]
            tolerance = max(2.0, 0.30 * min(reference.radius, candidate.radius))
            if float(np.linalg.norm(reference.center - candidate.center)) <= tolerance:
                group.append(candidate)
                break
        else:
            groups.append([candidate])
    output = []
    for group in groups:
        weights = np.asarray([max(item.confidence, 0.05) for item in group], dtype=float)
        centers = np.asarray([item.center for item in group], dtype=float)
        center = np.average(centers, axis=0, weights=weights)
        radius = float(np.average([item.radius for item in group], weights=weights))
        refined, refined_radius, residual = _refine_circle(gray, edges, center, radius, cv2, np)
        spread = float(max((np.linalg.norm(item.center - center) for item in group), default=0.0))
        sources = set().union(*(item.sources for item in group))
        base_confidence = max(item.confidence for item in group)
        multi_bonus = 0.12 if len(sources) >= 2 else 0.0
        residual_score = 0.0 if not math.isfinite(residual) else max(0.0, 1.0 - residual / max(radius, 1.0))
        confidence = float(np.clip(base_confidence + multi_bonus + 0.08 * residual_score, 0.0, 1.0))
        output.append(CircleCandidate(refined, refined_radius, confidence, sources, spread))
    return sorted(output, key=lambda item: item.confidence, reverse=True)


def detect_pivot_candidates(image, profile: dict[str, Any], attempt: int, cv2, np) -> list[CircleCandidate]:
    """Detect visible natural pivot rings; red hand markers are masked out."""
    height, width = image.shape[:2]
    base = float(min(height, width))
    min_fraction, max_fraction = map(float, profile.get("pivot_radius_fraction", [0.003, 0.04]))
    min_radius = max(2, int(round(base * min_fraction)))
    max_radius = max(min_radius + 2, int(round(base * max_fraction)))
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    red = cv2.dilate(_red_mask(image, cv2, np), np.ones((5, 5), dtype=np.uint8), iterations=1)
    fill = int(np.median(gray[red == 0])) if np.any(red == 0) else 0
    gray = gray.copy()
    gray[red != 0] = fill
    clip_limits = (2.0, 3.5, 5.0)
    param2_values = (24.0, 18.0, 13.0)
    canny_values = ((70, 150), (45, 120), (25, 90))
    index = min(max(int(attempt), 0), 2)
    enhanced = cv2.createCLAHE(clipLimit=clip_limits[index], tileGridSize=(8, 8)).apply(gray)
    filtered = cv2.bilateralFilter(enhanced, 7 + index * 2, 45 + index * 15, 45 + index * 15)
    edges = cv2.Canny(filtered, *canny_values[index])
    raw: list[CircleCandidate] = []

    contours, _ = cv2.findContours(edges, cv2.RETR_TREE, cv2.CHAIN_APPROX_NONE)
    for contour in contours:
        if len(contour) < 12:
            continue
        area = abs(float(cv2.contourArea(contour)))
        perimeter = float(cv2.arcLength(contour, True))
        if area <= 0.0 or perimeter <= 0.0:
            continue
        equivalent_radius = math.sqrt(area / math.pi)
        if not min_radius * 0.70 <= equivalent_radius <= max_radius * 1.30:
            continue
        if len(contour) >= 5:
            (cx, cy), (major, minor), _ = cv2.fitEllipse(contour)
            if max(major, minor) <= 0.0:
                continue
            aspect = min(major, minor) / max(major, minor)
            radius = 0.25 * (major + minor)
        else:
            (cx, cy), radius = cv2.minEnclosingCircle(contour)
            aspect = 1.0
        circularity = min(1.0, 4.0 * math.pi * area / (perimeter * perimeter))
        if aspect < (0.58 - 0.05 * index) or circularity < (0.35 - 0.05 * index):
            continue
        confidence = float(np.clip(0.38 + 0.32 * aspect + 0.22 * circularity, 0.0, 0.92))
        raw.append(CircleCandidate(np.asarray([cx, cy], dtype=float), float(radius), confidence, {"ellipse"}))

    circles = cv2.HoughCircles(
        filtered,
        cv2.HOUGH_GRADIENT,
        dp=1.2,
        minDist=max(4.0, min_radius * 1.25),
        param1=float(canny_values[index][1]),
        param2=param2_values[index],
        minRadius=min_radius,
        maxRadius=max_radius,
    )
    if circles is not None:
        for cx, cy, radius in circles[0]:
            raw.append(CircleCandidate(np.asarray([cx, cy], dtype=float), float(radius), 0.76, {"hough"}))
    merged = _merge_candidates(raw, filtered, edges, cv2, np)
    # Retain enough distractors for topology matching while bounding search time.
    return merged[:48]


def _profile_array(profile: dict[str, Any], name: str, np):
    return np.asarray(profile["template_points"][name], dtype=float)


def _basis_from_fk(f_point, k_point, handedness: int, np):
    vector = np.asarray(k_point, dtype=float) - np.asarray(f_point, dtype=float)
    scale = float(np.linalg.norm(vector))
    if scale <= 1e-6:
        raise AutoDetectionError("F and K candidates overlap")
    y_axis = vector / scale
    x_axis = handedness * np.asarray([y_axis[1], -y_axis[0]], dtype=float)
    return x_axis, y_axis, scale


def _predict_template(profile: dict[str, Any], f_point, k_point, handedness: int, np) -> dict[str, Any]:
    x_axis, y_axis, scale = _basis_from_fk(f_point, k_point, handedness, np)
    origin = np.asarray(f_point, dtype=float)
    return {
        name: origin + scale * (_profile_array(profile, name, np)[0] * x_axis + _profile_array(profile, name, np)[1] * y_axis)
        for name in PIVOT_NAMES
    }


def _rotate_linkss_predictions(predictions: dict[str, Any], angle_deg: float, np) -> dict[str, Any]:
    """Allow the PIP mechanism base to rotate with MCP around shared point F."""
    angle = math.radians(float(angle_deg))
    rotation = np.asarray(
        [[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]], dtype=float
    )
    output = {name: np.asarray(point, dtype=float).copy() for name, point in predictions.items()}
    origin = output["F"]
    for name in ("A", "B", "C", "D", "G"):
        output[name] = origin + rotation @ (output[name] - origin)
    return output


def _new_edge_penalty(
    newest_name: str,
    points: dict[str, Any],
    reference_lengths: dict[tuple[str, str], float],
    np,
) -> float:
    penalty = 0.0
    for edge, expected in reference_lengths.items():
        first, second = edge
        if newest_name not in edge:
            continue
        if first not in points or second not in points or expected <= 1e-6:
            continue
        actual = float(np.linalg.norm(points[first] - points[second]))
        relative = abs(actual / expected - 1.0)
        penalty += min(relative, 1.0) * 12.0
        if relative > 0.35:
            penalty += 50.0
    return penalty


def _beam_assignment(
    predictions: dict[str, Any],
    candidates: list[CircleCandidate],
    scale: float,
    np,
    *,
    fixed: dict[str, Any] | None = None,
    reference_lengths: dict[tuple[str, str], float] | None = None,
    search_fraction: float = 0.35,
) -> tuple[dict[str, int], float, float]:
    labels = sorted(PIVOT_NAMES, key=lambda name: 0 if name in FIXED_POINTS else 1)
    choices: dict[str, list[tuple[int, float]]] = {}
    search_radius = max(8.0, scale * search_fraction)
    for name in labels:
        target = np.asarray((fixed or {}).get(name, predictions[name]), dtype=float)
        ranked = []
        for index, candidate in enumerate(candidates):
            distance = float(np.linalg.norm(candidate.center - target))
            allowed = 5.0 if fixed is not None and name in fixed else search_radius
            if distance <= allowed:
                # A concentric ring supported independently by ellipse and
                # Hough detection is more trustworthy than a nearby one-off
                # response, especially after large optical-flow motion.
                source_cost = 0.0 if len(candidate.sources) >= 2 else 0.35
                appearance_cost = (1.0 - candidate.confidence) * 1.5 + source_cost
                ranked.append((index, distance / max(allowed, 1.0) + appearance_cost))
        choices[name] = sorted(ranked, key=lambda item: item[1])[:4]
        if not choices[name]:
            raise AutoDetectionError(f"no pivot candidate near predicted {name}")

    beams: list[tuple[float, dict[str, int], set[int]]] = [(0.0, {}, set())]
    beam_width = 256
    for name in labels:
        expanded = []
        for score, assignment, used in beams:
            for candidate_index, local_cost in choices[name]:
                if candidate_index in used:
                    continue
                next_assignment = dict(assignment)
                next_assignment[name] = candidate_index
                next_used = set(used)
                next_used.add(candidate_index)
                partial_points = {label: candidates[index].center for label, index in next_assignment.items()}
                edge_cost = _new_edge_penalty(name, partial_points, reference_lengths or {}, np)
                expanded.append((score + local_cost + edge_cost, next_assignment, next_used))
        if not expanded:
            raise AutoDetectionError(f"pivot assignment became ambiguous at {name}")
        expanded.sort(key=lambda item: item[0])
        beams = expanded[:beam_width]
    best = beams[0]
    second_score = beams[1][0] if len(beams) > 1 else best[0] + 1.0
    return best[1], float(best[0]), float(second_score - best[0])


def _fit_affine_predictions(profile: dict[str, Any], assignment: dict[str, int], candidates, cv2, np):
    source = np.asarray([profile["template_points"][name] for name in PIVOT_NAMES], dtype=np.float32)
    target = np.asarray([candidates[assignment[name]].center for name in PIVOT_NAMES], dtype=np.float32)
    matrix, _ = cv2.estimateAffine2D(source, target, method=cv2.LMEDS)
    if matrix is None:
        return None
    homogeneous = np.column_stack((source, np.ones(len(source), dtype=np.float32)))
    values = homogeneous @ matrix.T
    return {name: values[index].astype(float) for index, name in enumerate(PIVOT_NAMES)}


def match_extended_pivots(candidates, image_shape, profile, cv2, np):
    if len(candidates) < len(PIVOT_NAMES):
        raise AutoDetectionError(f"found only {len(candidates)} pivot candidates; need {len(PIVOT_NAMES)}")
    height, width = image_shape[:2]
    min_fraction, max_fraction = map(float, profile.get("fk_image_fraction", [0.025, 0.65]))
    image_base = float(min(height, width))
    solutions = []
    handedness_values = (-1, 1) if profile.get("allow_reflection", True) else (1,)
    for f_index, f_candidate in enumerate(candidates):
        for k_index, k_candidate in enumerate(candidates):
            if f_index == k_index:
                continue
            scale = float(np.linalg.norm(k_candidate.center - f_candidate.center))
            if not image_base * min_fraction <= scale <= image_base * max_fraction:
                continue
            for handedness in handedness_values:
                base_predictions = _predict_template(profile, f_candidate.center, k_candidate.center, handedness, np)
                rotation_values = profile.get("linkss_base_rotation_deg", [-45, -30, -15, 0, 15, 30, 45])
                for linkss_rotation in rotation_values:
                    predictions = _rotate_linkss_predictions(base_predictions, float(linkss_rotation), np)
                    try:
                        assignment, score, margin = _beam_assignment(
                            predictions, candidates, scale, np, search_fraction=0.44
                        )
                    except AutoDetectionError:
                        continue
                    refined_predictions = _fit_affine_predictions(profile, assignment, candidates, cv2, np)
                    if refined_predictions is not None:
                        # One global affine fit cannot model the proximal-body
                        # rotation perfectly, so keep it only when it improves
                        # the candidate assignment score.
                        try:
                            refined_assignment, refined_score, refined_margin = _beam_assignment(
                                refined_predictions, candidates, scale, np, search_fraction=0.24
                            )
                            if refined_score < score:
                                assignment, score, margin = refined_assignment, refined_score, refined_margin
                                predictions = refined_predictions
                        except AutoDetectionError:
                            pass
                    solutions.append(
                        (score, -margin, assignment, predictions, handedness, scale, float(linkss_rotation))
                    )
    if not solutions:
        raise AutoDetectionError("no complete pivot topology matches the extended photo")
    solutions.sort(key=lambda item: (item[0], item[1]))
    score, negative_margin, assignment, predictions, handedness, scale, linkss_rotation = solutions[0]
    points = {name: candidates[assignment[name]].center.copy() for name in PIVOT_NAMES}
    confidences = {}
    for name in PIVOT_NAMES:
        candidate = candidates[assignment[name]]
        distance = float(np.linalg.norm(candidate.center - predictions[name]))
        match_score = math.exp(-distance / max(scale * 0.12, 1.0))
        confidences[name] = float(np.clip(0.75 * candidate.confidence + 0.25 * match_score, 0.0, 1.0))
    return points, confidences, {
        "score": float(score),
        "score_margin": float(-negative_margin),
        "handedness": int(handedness),
        "linkss_base_rotation_deg": float(linkss_rotation),
        "fk_scale_px": float(scale),
        "assignment": assignment,
    }


def _track_predictions(previous_image, image, previous_points, cv2, np):
    previous_gray = cv2.cvtColor(previous_image, cv2.COLOR_BGR2GRAY)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    source = np.asarray([previous_points[name] for name in PIVOT_NAMES], dtype=np.float32).reshape(-1, 1, 2)
    tracked, status, _error = cv2.calcOpticalFlowPyrLK(
        previous_gray,
        gray,
        source,
        None,
        winSize=(31, 31),
        maxLevel=4,
        criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 40, 0.01),
    )
    output = {}
    for index, name in enumerate(PIVOT_NAMES):
        if tracked is not None and status is not None and int(status[index][0]) == 1:
            output[name] = tracked[index][0].astype(float)
        else:
            output[name] = np.asarray(previous_points[name], dtype=float)
    return output


def match_tracked_pivots(previous_image, image, previous_points, first_points, candidates, attempt, cv2, np):
    if len(candidates) < len(PIVOT_NAMES):
        raise AutoDetectionError(f"found only {len(candidates)} pivot candidates; need {len(PIVOT_NAMES)}")
    predictions = _track_predictions(previous_image, image, previous_points, cv2, np)
    scale = float(np.linalg.norm(np.asarray(first_points["K"]) - np.asarray(first_points["F"])))
    reference_lengths = {
        edge: float(np.linalg.norm(np.asarray(first_points[edge[0]]) - np.asarray(first_points[edge[1]])))
        for edge in RIGID_EDGES
    }
    tracking_fractions = (0.35, 0.60, 0.90)
    search_fraction = tracking_fractions[min(max(attempt, 0), 2)]
    assignment, score, margin = _beam_assignment(
        predictions,
        candidates,
        scale,
        np,
        fixed={name: first_points[name] for name in FIXED_POINTS},
        reference_lengths=reference_lengths,
        search_fraction=search_fraction,
    )
    points = {name: candidates[assignment[name]].center.copy() for name in PIVOT_NAMES}
    confidences = {}
    radius = max(scale * search_fraction, 1.0)
    for name in PIVOT_NAMES:
        candidate = candidates[assignment[name]]
        target = np.asarray(first_points[name] if name in FIXED_POINTS else predictions[name], dtype=float)
        match_score = math.exp(-float(np.linalg.norm(candidate.center - target)) / radius)
        confidences[name] = float(np.clip(0.75 * candidate.confidence + 0.25 * match_score, 0.0, 1.0))
    return points, confidences, {"score": score, "score_margin": margin, "assignment": assignment}


def _hand_axis(profile, pivot_details, first_pivots, np):
    handedness = int(pivot_details["handedness"])
    x_axis, y_axis, _ = _basis_from_fk(first_pivots["F"], first_pivots["K"], handedness, np)
    configured = np.asarray(profile.get("hand_distal_axis", [-1.0, 0.0]), dtype=float)
    axis = configured[0] * x_axis + configured[1] * y_axis
    norm = float(np.linalg.norm(axis))
    if norm <= 1e-9:
        raise AutoDetectionError("invalid hand_distal_axis in detector profile")
    return axis / norm


def assign_extended_hand(candidates, axis, fk_scale: float, np):
    if len(candidates) < 4:
        raise AutoDetectionError(f"found only {len(candidates)} red hand markers; need four")
    if len(candidates) > 12:
        raise AutoDetectionError(f"found {len(candidates)} red objects; marker assignment is unsafe")
    solutions = []
    perpendicular = np.asarray([-axis[1], axis[0]], dtype=float)
    for indexes in itertools.combinations(range(len(candidates)), 4):
        ordered = sorted(indexes, key=lambda index: float(candidates[index].center @ axis))
        points = np.asarray([candidates[index].center for index in ordered], dtype=float)
        gaps = np.diff(points @ axis)
        if np.any(gaps <= max(2.0, fk_scale * 0.015)):
            continue
        segment_lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        if np.any(segment_lengths <= 2.0):
            continue
        sideways = float(np.std(points @ perpendicular)) / max(float(np.sum(segment_lengths)), 1.0)
        gap_balance = float(np.std(segment_lengths) / max(np.mean(segment_lengths), 1.0))
        appearance = float(np.mean([1.0 - candidates[index].confidence for index in ordered]))
        score = sideways + 0.20 * gap_balance + 0.30 * appearance
        solutions.append((score, ordered, segment_lengths))
    if not solutions:
        raise AutoDetectionError("four red markers do not form an unambiguous extended finger chain")
    solutions.sort(key=lambda item: item[0])
    if len(solutions) > 1 and solutions[1][0] - solutions[0][0] < 0.03:
        raise AutoDetectionError("multiple red-marker chains have similar scores")
    score, ordered, segment_lengths = solutions[0]
    points = {name: candidates[index].center.copy() for name, index in zip(HAND_NAMES, ordered)}
    confidence = float(np.clip(np.mean([candidates[index].confidence for index in ordered]) - score * 0.15, 0.0, 1.0))
    return points, {name: confidence for name in HAND_NAMES}, {
        "score": float(score),
        "assignment": {name: int(index) for name, index in zip(HAND_NAMES, ordered)},
        "segment_lengths_px": [float(value) for value in segment_lengths],
    }


def assign_tracked_hand(candidates, previous_points, reference_lengths, fk_scale: float, np):
    if len(candidates) < 4:
        raise AutoDetectionError(f"found only {len(candidates)} red hand markers; need four")
    if len(candidates) > 12:
        raise AutoDetectionError(f"found {len(candidates)} red objects; marker assignment is unsafe")
    solutions = []
    motion_scale = max(fk_scale * 0.75, 1.0)
    for indexes in itertools.permutations(range(len(candidates)), 4):
        points = np.asarray([candidates[index].center for index in indexes], dtype=float)
        segment_lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        if np.any(segment_lengths <= 2.0):
            continue
        length_error = float(np.mean(np.abs(segment_lengths / np.asarray(reference_lengths) - 1.0)))
        tracking = float(np.mean([
            np.linalg.norm(points[index] - np.asarray(previous_points[name])) / motion_scale
            for index, name in enumerate(HAND_NAMES)
        ]))
        appearance = float(np.mean([1.0 - candidates[index].confidence for index in indexes]))
        score = 3.0 * length_error + 0.35 * tracking + 0.30 * appearance
        solutions.append((score, indexes, segment_lengths))
    if not solutions:
        raise AutoDetectionError("red markers cannot preserve the hand-chain topology")
    solutions.sort(key=lambda item: item[0])
    if len(solutions) > 1 and solutions[1][0] - solutions[0][0] < 0.02:
        raise AutoDetectionError("red-marker names are ambiguous in a later pose")
    score, indexes, segment_lengths = solutions[0]
    points = {name: candidates[index].center.copy() for name, index in zip(HAND_NAMES, indexes)}
    geometry_score = math.exp(-max(0.0, score))
    confidences = {
        name: float(np.clip(0.70 * candidates[index].confidence + 0.30 * geometry_score, 0.0, 1.0))
        for name, index in zip(HAND_NAMES, indexes)
    }
    return points, confidences, {
        "score": float(score),
        "assignment": {name: int(index) for name, index in zip(HAND_NAMES, indexes)},
        "segment_lengths_px": [float(value) for value in segment_lengths],
    }


def _draw_overlay(image, pivot_candidates, red_candidates, points, confidences, cv2):
    output = image.copy()
    for candidate in pivot_candidates:
        center = tuple(int(round(value)) for value in candidate.center)
        cv2.circle(output, center, max(2, int(round(candidate.radius))), (255, 180, 40), 1)
    for candidate in red_candidates:
        center = tuple(int(round(value)) for value in candidate.center)
        cv2.circle(output, center, max(2, int(round(candidate.radius))), (0, 255, 255), 2)
    for first, second in TOPOLOGY:
        if first in points and second in points:
            one = tuple(int(round(value)) for value in points[first])
            two = tuple(int(round(value)) for value in points[second])
            cv2.line(output, one, two, (80, 220, 80), 2)
    for name, point in points.items():
        center = tuple(int(round(value)) for value in point)
        cv2.circle(output, center, 5, (40, 40, 255), -1)
        label = f"{name} {confidences.get(name, 0.0):.2f}"
        cv2.putText(output, label, (center[0] + 7, center[1] - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 2)
    return output


def _write_overlay(path: Path, image, cv2) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(path), image):
        raise AutoDetectionError(f"cannot write detection overlay {path}")


def _quality_failures(confidences: list[dict[str, float]], chosen_candidates, geometry: dict[str, Any]) -> list[str]:
    reasons = []
    all_values = [value for pose in confidences for value in pose.values()]
    if any(value < 0.70 for value in all_values):
        low = [f"pose{pose_index + 1}.{name}={value:.3f}" for pose_index, pose in enumerate(confidences) for name, value in pose.items() if value < 0.70]
        reasons.append("point_confidence<0.70:" + ",".join(low))
    if all_values and sum(all_values) / len(all_values) < 0.80:
        reasons.append(f"overall_confidence={sum(all_values) / len(all_values):.3f}<0.80")
    for pose_index, candidates in enumerate(chosen_candidates):
        for name, candidate in candidates.items():
            if len(candidate.sources) >= 2 and candidate.spread_px > 2.0:
                reasons.append(f"pose{pose_index + 1}.{name}.detector_spread={candidate.spread_px:.3f}>2px")
    if geometry.get("geometry_accepted") is not True:
        reasons.extend(str(reason) for reason in geometry.get("reasons", []))
    return reasons


def detect_session(
    session: dict[str, Any],
    session_path: Path,
    dimensions_mm: dict[str, float],
    *,
    profile_path: Path | None = None,
    attempts: int = 3,
    overlay_dir: Path | None = None,
    replace: bool = False,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Automatically annotate all three poses and require geometry acceptance."""
    try:
        import cv2  # type: ignore
        import numpy as np
    except ImportError as exc:
        raise AutoDetectionError("automatic detection requires opencv-python and numpy") from exc
    poses = session.get("poses")
    if not isinstance(poses, list) or len(poses) != 3:
        raise AutoDetectionError("session must contain exactly three poses")
    if not replace and any(isinstance(pose.get("points"), dict) and pose["points"] for pose in poses):
        raise AutoDetectionError("session already contains points; use --replace to overwrite them")
    profile, resolved_profile, profile_hash = load_profile(profile_path)
    images = []
    for pose in poses:
        image_path = _resolve_image(session_path, pose)
        image = cv2.imread(str(image_path))
        if image is None:
            raise AutoDetectionError(f"cannot read image: {image_path}")
        images.append(image)
    if any(image.shape[:2] != images[0].shape[:2] for image in images[1:]):
        raise AutoDetectionError("all three images must have the same resolution")

    output_dir = overlay_dir or session_path.parent / f"{session_path.stem}_auto"
    history = []
    for attempt in range(min(max(int(attempts), 1), 3)):
        attempt_record: dict[str, Any] = {"attempt": attempt + 1, "poses": [], "reasons": []}
        pivot_candidates: list[list[CircleCandidate]] = []
        red_candidates: list[list[CircleCandidate]] = []
        try:
            pivot_candidates = [detect_pivot_candidates(image, profile, attempt, cv2, np) for image in images]
            red_candidates = [detect_red_markers(image, profile, cv2, np) for image in images]
            attempt_record["candidate_counts"] = [
                {"pivot": len(pivot_candidates[index]), "red": len(red_candidates[index])}
                for index in range(3)
            ]
            attempt_record["candidate_previews"] = [
                {
                    "pivot": [candidate.as_dict() for candidate in pivot_candidates[index][:20]],
                    "red": [candidate.as_dict() for candidate in red_candidates[index][:8]],
                }
                for index in range(3)
            ]
            pivot_points = []
            pivot_confidences = []
            pivot_details = []
            first_points, first_confidence, first_details = match_extended_pivots(
                pivot_candidates[0], images[0].shape, profile, cv2, np
            )
            pivot_points.append(first_points)
            pivot_confidences.append(first_confidence)
            pivot_details.append(first_details)
            for pose_index in (1, 2):
                points, confidence, details = match_tracked_pivots(
                    images[pose_index - 1],
                    images[pose_index],
                    pivot_points[pose_index - 1],
                    first_points,
                    pivot_candidates[pose_index],
                    attempt,
                    cv2,
                    np,
                )
                pivot_points.append(points)
                pivot_confidences.append(confidence)
                pivot_details.append(details)

            hand_points = []
            hand_confidences = []
            hand_details = []
            hand_axis = _hand_axis(profile, first_details, first_points, np)
            points, confidence, details = assign_extended_hand(
                red_candidates[0], hand_axis, first_details["fk_scale_px"], np
            )
            hand_points.append(points)
            hand_confidences.append(confidence)
            hand_details.append(details)
            reference_lengths = details["segment_lengths_px"]
            for pose_index in (1, 2):
                points, confidence, details = assign_tracked_hand(
                    red_candidates[pose_index],
                    hand_points[pose_index - 1],
                    reference_lengths,
                    first_details["fk_scale_px"],
                    np,
                )
                hand_points.append(points)
                hand_confidences.append(confidence)
                hand_details.append(details)

            candidate_session = copy.deepcopy(session)
            all_confidences = []
            chosen_candidates = []
            overlay_paths = []
            for pose_index, pose in enumerate(candidate_session["poses"]):
                points = {**pivot_points[pose_index], **hand_points[pose_index]}
                confidences = {**pivot_confidences[pose_index], **hand_confidences[pose_index]}
                all_confidences.append(confidences)
                chosen = {
                    name: pivot_candidates[pose_index][pivot_details[pose_index]["assignment"][name]]
                    for name in PIVOT_NAMES
                }
                chosen_candidates.append(chosen)
                pose["points"] = {name: [float(value) for value in points[name]] for name in (*PIVOT_NAMES, *HAND_NAMES)}
                pose["point_sources"] = {
                    **{name: "automatic_pivot" for name in PIVOT_NAMES},
                    **{name: "automatic_red_marker" for name in HAND_NAMES},
                }
                pose["point_confidence"] = {name: float(confidences[name]) for name in (*PIVOT_NAMES, *HAND_NAMES)}
                overlay_path = output_dir / f"attempt_{attempt + 1}_{pose['name']}.png"
                overlay = _draw_overlay(
                    images[pose_index], pivot_candidates[pose_index], red_candidates[pose_index], points, confidences, cv2
                )
                _write_overlay(overlay_path, overlay, cv2)
                overlay_paths.append(str(overlay_path.resolve()))
                attempt_record["poses"].append({
                    "name": pose["name"],
                    "pivot_candidate_count": len(pivot_candidates[pose_index]),
                    "red_candidate_count": len(red_candidates[pose_index]),
                    "pivot_match": pivot_details[pose_index],
                    "hand_match": hand_details[pose_index],
                    "overlay": str(overlay_path.resolve()),
                })

            solved = solve_session(candidate_session, dimensions_mm, session_path)
            reasons = _quality_failures(all_confidences, chosen_candidates, solved["quality"])
            attempt_record["reasons"] = reasons
            attempt_record["overall_confidence"] = float(sum(value for item in all_confidences for value in item.values()) / 42.0)
            history.append(attempt_record)
            if reasons:
                continue
            detection = {
                "version": DETECTOR_VERSION,
                "accepted": True,
                "profile": str(resolved_profile),
                "profile_sha256": profile_hash,
                "attempt_used": attempt + 1,
                "attempts": history,
                "overlays": overlay_paths,
                "overall_confidence": attempt_record["overall_confidence"],
            }
            candidate_session["automatic_detection"] = detection
            return candidate_session, detection
        except (AutoDetectionError, CalibrationError) as exc:
            attempt_record["reasons"].append(str(exc))
            if len(pivot_candidates) == 3 and len(red_candidates) == 3:
                candidate_overlays = []
                for pose_index, pose in enumerate(poses):
                    overlay_path = output_dir / f"attempt_{attempt + 1}_{pose['name']}_candidates.png"
                    overlay = _draw_overlay(
                        images[pose_index],
                        pivot_candidates[pose_index],
                        red_candidates[pose_index],
                        {},
                        {},
                        cv2,
                    )
                    _write_overlay(overlay_path, overlay, cv2)
                    candidate_overlays.append(str(overlay_path.resolve()))
                attempt_record["candidate_overlays"] = candidate_overlays
            history.append(attempt_record)

    diagnostics = {
        "version": DETECTOR_VERSION,
        "accepted": False,
        "profile": str(resolved_profile),
        "profile_sha256": profile_hash,
        "attempts": history,
    }
    last_reasons = history[-1].get("reasons", []) if history else ["automatic detection did not run"]
    raise AutoDetectionError("automatic detection failed: " + "; ".join(last_reasons), diagnostics)
