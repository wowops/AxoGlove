#!/usr/bin/env python3
"""Command line entry point for Mglove three-pose linkage calibration."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys
import tempfile

try:
    from .annotator import annotate_session
    from .capture import capture_session
    from .core import CalibrationError, POSE_NAMES, solve_session
except ImportError:  # Allow direct `python calibrate.py ...` execution.
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from calibration.annotator import annotate_session
    from calibration.capture import capture_session
    from calibration.core import CalibrationError, POSE_NAMES, solve_session


def init_session(args) -> None:
    output = args.output.resolve()
    if output.exists():
        raise SystemExit(f"refusing to overwrite {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    images = [args.extended, args.middle, args.flexed]
    poses = []
    for index, name in enumerate(POSE_NAMES):
        poses.append(
            {
                "name": name,
                "image": str(images[index].resolve()),
            }
        )
    output.write_text(
        json.dumps({"schema_version": 1, "participant": args.participant, "poses": poses}, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(output)


def write_json_atomic(path: Path, value: dict) -> None:
    """Write JSON without leaving a half-written session/config on failure."""
    path.parent.mkdir(parents=True, exist_ok=True)
    handle, temporary_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(handle, "w", encoding="utf-8") as stream:
            json.dump(value, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
        Path(temporary_name).replace(path)
    except Exception:
        try:
            Path(temporary_name).unlink(missing_ok=True)
        except OSError:
            pass
        raise


def quality_report(config: dict) -> str:
    quality = config["quality"]
    lines = [
        "Mglove linkage-length calibration quality",
        f"geometry_accepted: {quality['geometry_accepted']}",
        f"accepted: {quality['accepted']}",
        f"max_known_edge_relative_error: {quality['max_known_edge_relative_error']:.6f}",
        f"max_rigid_edge_cv: {quality['max_rigid_edge_cv']:.6f}",
    ]
    lines.extend(f"reason: {reason}" for reason in quality.get("reasons", []))
    for mechanism, data in config["mechanisms"].items():
        lines.append(f"[{mechanism}]")
        for edge, stats in data["edges"].items():
            lines.append(f"{edge}: {stats['mean_mm']:.4f} mm, sd={stats['sd_mm']:.4f}, cv={stats['cv']:.5f}")
        for edge, stats in data.get("derived_lengths", {}).items():
            lines.append(
                f"{edge} (derived): {stats['mean_mm']:.4f} mm, "
                f"sd={stats['sd_mm']:.4f}, cv={stats['cv']:.5f}"
            )
    for name, values in quality.get("diagnostics", {}).items():
        rendered = ", ".join(f"{float(value):.3f}" for value in values)
        lines.append(f"{name}: [{rendered}]")
    lines.append("[model_parameters]")
    for mechanism, parameters in config["model_parameters"].items():
        rendered = ", ".join(f"{name}={float(value):.4f}" for name, value in parameters.items())
        lines.append(f"{mechanism}: {rendered}")
    return "\n".join(lines) + "\n"


def write_solution(result: dict, output: Path) -> None:
    write_json_atomic(output, result)
    report_path = output.with_suffix(".quality.txt")
    report_path.write_text(quality_report(result), encoding="utf-8")
    print(output.resolve())
    print(report_path.resolve())


def solve_command(args) -> None:
    session = json.loads(args.session.read_text(encoding="utf-8"))
    dimensions = {"AD": args.ad, "AB": args.ab, "IK": args.ik, "IJ": args.ij}
    result = solve_session(session, dimensions, args.session)
    write_solution(result, args.output)


def _manual_fallback(args, dimensions: dict[str, float]) -> None:
    annotate_session(args.session.resolve())
    session = json.loads(args.session.read_text(encoding="utf-8"))
    result = solve_session(session, dimensions, args.session)
    write_solution(result, args.output)


def manual_command(args) -> None:
    dimensions = {"AD": args.ad, "AB": args.ab, "IK": args.ik, "IJ": args.ij}
    _manual_fallback(args, dimensions)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Mglove three-pose linkage-length calibration")
    subparsers = parser.add_subparsers(dest="command", required=True)

    capture = subparsers.add_parser("capture", help="capture three photos without opening a serial port")
    capture.add_argument(
        "--confirm-torque-off",
        action="store_true",
        help="confirm that all actuators are disabled or unpowered before camera-only capture",
    )
    capture.add_argument(
        "--camera-device",
        choices=("opencv", "realsense-rgb"),
        default="opencv",
        help="camera source; realsense-rgb selects the D435i color stream by device identity",
    )
    capture.add_argument("--camera", type=int, default=0)
    capture.add_argument(
        "--camera-backend",
        choices=("auto", "dshow", "msmf", "any"),
        default="auto",
        help="OpenCV camera backend; auto retries DirectShow, MSMF, then the default backend on Windows",
    )
    capture.add_argument("--width", type=int, default=1920)
    capture.add_argument("--height", type=int, default=1080)
    capture.add_argument("--camera-fps", type=int, default=30)
    capture.add_argument(
        "--realsense-serial",
        default="",
        help="optional D435i serial number when more than one RealSense is connected",
    )
    capture.add_argument("--participant", default="")
    capture.add_argument("--reset-wait", type=float, default=2.0)
    capture.add_argument("--ready-timeout", type=float, default=10.0)
    capture.add_argument("--output", type=Path, required=True)
    capture.set_defaults(func=lambda args: print(capture_session(args)))

    init = subparsers.add_parser("init", help="create a session from three existing images")
    init.add_argument("--extended", type=Path, required=True)
    init.add_argument("--middle", type=Path, required=True)
    init.add_argument("--flexed", type=Path, required=True)
    init.add_argument("--participant", default="")
    init.add_argument("--output", type=Path, required=True)
    init.set_defaults(func=init_session)

    annotate = subparsers.add_parser(
        "annotate", help="manually mark the nine physical points A/B/C/D/E/F/J/I/K"
    )
    annotate.add_argument("session", type=Path)
    annotate.set_defaults(func=lambda args: annotate_session(args.session.resolve()))

    manual = subparsers.add_parser(
        "manual", help="manually mark nine physical points and immediately solve calibration"
    )
    manual.add_argument("session", type=Path)
    manual.add_argument("--ad", type=float, required=True)
    manual.add_argument("--ab", type=float, required=True)
    manual.add_argument("--ik", type=float, required=True)
    manual.add_argument("--ij", type=float, required=True)
    manual.add_argument("--output", type=Path, required=True)
    manual.set_defaults(func=manual_command)

    solve = subparsers.add_parser("solve", help="solve geometry and write calibration JSON")
    solve.add_argument("session", type=Path)
    solve.add_argument("--ad", type=float, required=True)
    solve.add_argument("--ab", type=float, required=True)
    solve.add_argument("--ik", type=float, required=True)
    solve.add_argument("--ij", type=float, required=True)
    solve.add_argument("--output", type=Path, required=True)
    solve.set_defaults(func=solve_command)

    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()
    try:
        args.func(args)
    except CalibrationError as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
