"""Held-out four-cycle validation and residual correction."""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from .core import CalibrationError, ENCODER_COUNTS_PER_REV


JOINTS = ("mcp_flex", "pip_flex")


def raw_relative(raw: int, origin: int) -> int:
    return (int(raw) - int(origin) + ENCODER_COUNTS_PER_REV // 2) % ENCODER_COUNTS_PER_REV - ENCODER_COUNTS_PER_REV // 2


def interpolate_lookup(joint_config: dict[str, Any], raw: int) -> float | None:
    lookup = joint_config["lookup"]
    relative = raw_relative(raw, int(lookup["encoder_origin_raw"]))
    x = np.asarray(lookup["raw_relative_counts"], dtype=float)
    y = np.asarray(lookup["joint_deg"], dtype=float)
    if relative < x[0] or relative > x[-1]:
        return None
    return float(np.interp(relative, x, y))


def load_validation_rows(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    with path.open("r", newline="", encoding="utf-8-sig") as file:
        for line, row in enumerate(csv.DictReader(file), start=2):
            try:
                joint = str(row["joint"])
                cycle = int(row["cycle"])
                raw = int(row["raw"])
                reference = float(row["reference_deg"])
            except (KeyError, TypeError, ValueError) as exc:
                raise CalibrationError(f"invalid validation CSV row {line}") from exc
            if joint not in JOINTS or cycle not in (1, 2, 3, 4) or not 0 <= raw < 4096 or not math.isfinite(reference):
                raise CalibrationError(f"invalid validation CSV value at row {line}")
            rows.append({"joint": joint, "cycle": cycle, "raw": raw, "reference_deg": reference})
    return rows


def _fit_residual_knots(samples: list[tuple[float, float]], count: int = 9) -> tuple[np.ndarray, np.ndarray]:
    samples.sort()
    x = np.asarray([sample[0] for sample in samples], dtype=float)
    residual = np.asarray([sample[1] for sample in samples], dtype=float)
    if len(samples) < 30 or float(x.max() - x.min()) < 8:
        raise CalibrationError("each joint needs at least 30 training samples over a useful encoder span")
    edges = np.linspace(float(x.min()), float(x.max()), count + 1)
    knot_x, knot_y = [], []
    for index in range(count):
        mask = (x >= edges[index]) & (x <= edges[index + 1] if index == count - 1 else x < edges[index + 1])
        if int(mask.sum()) < 3:
            continue
        knot_x.append(float(np.median(x[mask])))
        knot_y.append(float(np.median(residual[mask])))
    if len(knot_x) < 3:
        raise CalibrationError("residual correction has fewer than three populated bins")
    return np.asarray(knot_x), np.asarray(knot_y)


def validate_calibration(config: dict[str, Any], rows: list[dict[str, Any]]) -> dict[str, Any]:
    result = json.loads(json.dumps(config))
    metrics: dict[str, Any] = {}
    accepted = bool(result.get("quality", {}).get("geometry_accepted"))
    reasons = [reason for reason in result.get("quality", {}).get("reasons", []) if reason != "continuous_validation_not_run"]
    for joint in JOINTS:
        joint_rows = [row for row in rows if row["joint"] == joint]
        train = [row for row in joint_rows if row["cycle"] in (1, 2, 3)]
        held_out = [row for row in joint_rows if row["cycle"] == 4]
        if not train or not held_out:
            raise CalibrationError(f"{joint} requires cycles 1..4")
        lookup = result["joints"][joint]["lookup"]
        origin = int(lookup["encoder_origin_raw"])
        samples: list[tuple[float, float]] = []
        for row in train:
            prediction = interpolate_lookup(result["joints"][joint], row["raw"])
            if prediction is not None:
                samples.append((raw_relative(row["raw"], origin), row["reference_deg"] - prediction))
        knot_x, knot_y = _fit_residual_knots(samples)
        base_x = np.asarray(lookup["raw_relative_counts"], dtype=float)
        base_y = np.asarray(lookup["base_joint_deg"], dtype=float)
        correction = np.interp(base_x, knot_x, knot_y, left=knot_y[0], right=knot_y[-1])
        lookup["joint_deg"] = [round(float(value), 6) for value in base_y + correction]
        lookup["residual_correction"] = {
            "method": "median_piecewise_linear_cycles_1_to_3",
            "raw_relative_counts": knot_x.tolist(),
            "delta_joint_deg": knot_y.tolist(),
        }
        errors = []
        directional_errors: dict[str, list[float]] = {"increasing": [], "decreasing": []}
        valid = 0
        previous_relative: int | None = None
        for row in held_out:
            prediction = interpolate_lookup(result["joints"][joint], row["raw"])
            current_relative = raw_relative(row["raw"], origin)
            if prediction is not None:
                valid += 1
                error = prediction - row["reference_deg"]
                errors.append(error)
                if previous_relative is not None and current_relative != previous_relative:
                    direction = "increasing" if current_relative > previous_relative else "decreasing"
                    directional_errors[direction].append(error)
            previous_relative = current_relative
        if not errors:
            raise CalibrationError(f"{joint} held-out cycle has no samples inside calibrated range")
        absolute = np.abs(np.asarray(errors, dtype=float))
        mae = float(absolute.mean())
        rmse = float(np.sqrt(np.mean(np.square(errors))))
        p95 = float(np.percentile(absolute, 95))
        direction_means = {
            name: (None if not values else float(np.mean(values)))
            for name, values in directional_errors.items()
        }
        if all(value is not None for value in direction_means.values()):
            hysteresis_gap = abs(float(direction_means["increasing"]) - float(direction_means["decreasing"]))
        else:
            hysteresis_gap = None
        joint_ok = mae <= 2.0 and p95 <= 5.0
        metrics[joint] = {
            "held_out_cycle": 4,
            "samples": len(held_out),
            "valid_samples": valid,
            "valid_pct": 100.0 * valid / len(held_out),
            "mae_deg": mae,
            "rmse_deg": rmse,
            "p95_abs_deg": p95,
            "direction_mean_error_deg": direction_means,
            "directional_bias_gap_deg": hysteresis_gap,
            "accepted": joint_ok,
        }
        if not joint_ok:
            accepted = False
            reasons.append(f"{joint}_validation_mae={mae:.3f}_p95={p95:.3f}")
    result["quality"]["validation"] = metrics
    result["quality"]["validation_accepted"] = all(metrics[joint]["accepted"] for joint in JOINTS)
    result["quality"]["accepted"] = accepted and result["quality"]["validation_accepted"]
    result["quality"]["reasons"] = reasons
    return result
