"""Lightweight runtime reader for Mglove joint-calibration JSON files."""

from __future__ import annotations

import bisect
import json
from pathlib import Path
from typing import Any


class JointCalibrationError(ValueError):
    pass


def _relative_raw(raw: int, origin: int) -> int:
    return (int(raw) - int(origin) + 2048) % 4096 - 2048


def _interpolate(x: list[float], y: list[float], value: float) -> float | None:
    if value < x[0] or value > x[-1]:
        return None
    index = bisect.bisect_left(x, value)
    if index == 0:
        return float(y[0])
    if index == len(x):
        return float(y[-1])
    x0, x1 = x[index - 1], x[index]
    y0, y1 = y[index - 1], y[index]
    if x1 == x0:
        return float(y0)
    ratio = (value - x0) / (x1 - x0)
    return float(y0 + ratio * (y1 - y0))


class JointCalibration:
    """Convert raw named-joint encoder positions without changing commands."""

    def __init__(self, data: dict[str, Any], allow_unverified: bool = False):
        if data.get("schema_version") != 1 or data.get("kind") != "mglove_joint_calibration":
            raise JointCalibrationError("unsupported calibration schema")
        quality = data.get("quality")
        if not isinstance(quality, dict):
            raise JointCalibrationError("calibration has no quality block")
        self.accepted = quality.get("accepted") is True
        self.quality_reasons = [str(reason) for reason in quality.get("reasons", [])]
        if not self.accepted and not allow_unverified:
            details = "; ".join(self.quality_reasons) or "quality.accepted=false"
            raise JointCalibrationError(f"calibration is not accepted: {details}")
        joints = data.get("joints")
        if not isinstance(joints, dict):
            raise JointCalibrationError("calibration has no joints block")
        self.joints: dict[str, dict[str, Any]] = {}
        for joint in ("mcp_flex", "pip_flex"):
            config = joints.get(joint)
            if not isinstance(config, dict) or not isinstance(config.get("lookup"), dict):
                raise JointCalibrationError(f"calibration missing {joint} lookup")
            lookup = config["lookup"]
            try:
                origin = int(lookup["encoder_origin_raw"])
                x = [float(value) for value in lookup["raw_relative_counts"]]
                y = [float(value) for value in lookup["joint_deg"]]
            except (KeyError, TypeError, ValueError) as exc:
                raise JointCalibrationError(f"invalid {joint} lookup") from exc
            if not 0 <= origin < 4096 or len(x) < 2 or len(x) != len(y):
                raise JointCalibrationError(f"invalid {joint} lookup dimensions")
            if any(second <= first for first, second in zip(x, x[1:])):
                raise JointCalibrationError(f"{joint} encoder axis is not strictly increasing")
            self.joints[joint] = {"origin": origin, "x": x, "y": y}

    @classmethod
    def from_path(cls, path: Path, allow_unverified: bool = False) -> "JointCalibration":
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise JointCalibrationError(f"cannot read calibration {path}: {exc}") from exc
        return cls(data, allow_unverified=allow_unverified)

    def convert(self, joint: str, raw: int) -> float | None:
        if joint not in self.joints or not isinstance(raw, int) or not 0 <= raw < 4096:
            return None
        config = self.joints[joint]
        relative = _relative_raw(raw, config["origin"])
        return _interpolate(config["x"], config["y"], relative)

    def augment_record(self, record: dict[str, Any]) -> list[str]:
        warnings = []
        for joint in ("mcp_flex", "pip_flex"):
            raw = record.get(f"{joint}_p")
            value = self.convert(joint, raw) if isinstance(raw, int) else None
            record[f"{joint}_joint_deg"] = None if value is None else round(value, 4)
            if isinstance(raw, int) and value is None:
                warnings.append(f"{joint} raw={raw} outside calibrated range")
        return warnings
