#!/usr/bin/env python3
"""把旧侧摆“三姿势标定 + 4循环”迁移为可追溯的5循环数据。

迁移不会伪造新测量：旧标定的两个有效极限端点派生为Trial 1，旧Trial 1--4
顺延为Trial 2--5。执行前会把整个原始目录复制到data目录之外的备份位置，
并记录关键文件SHA-256；telemetry.csv和serial_raw.log始终保持原样。
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import shutil
from datetime import datetime
from pathlib import Path
from typing import Any


EVENT_FIELDS = ["host_time_ns", "event", "trial", "detail"]


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as file:
        for chunk in iter(lambda: file.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def read_events(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8-sig") as file:
        return list(csv.DictReader(file))


def parse_detail(row: dict[str, str]) -> dict[str, Any]:
    try:
        value = json.loads(row.get("detail", ""))
    except (TypeError, json.JSONDecodeError):
        return {}
    return value if isinstance(value, dict) else {}


def write_events(path: Path, rows: list[dict[str, Any]]) -> None:
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=EVENT_FIELDS, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def migrate(source: Path, backup_root: Path) -> Path:
    source = source.resolve()
    metadata_path = source / "metadata.json"
    events_path = source / "events.csv"
    telemetry_path = source / "telemetry.csv"
    serial_log_path = source / "serial_raw.log"
    required = (metadata_path, events_path, telemetry_path, serial_log_path)
    missing = [str(path) for path in required if not path.exists()]
    if missing:
        raise SystemExit("缺少迁移所需文件: " + ", ".join(missing))

    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    if metadata.get("migration", {}).get("type") == "legacy_side_calibration_to_trial1":
        raise SystemExit("该目录已经完成迁移，拒绝重复修改")
    if (
        metadata.get("dof") != "side"
        or metadata.get("target_cycles") != 4
        or metadata.get("completed_cycles") != 4
        or metadata.get("capture_status") != "completed"
        or metadata.get("motor_calibration", {}).get("method") != "three_pose_linear"
    ):
        raise SystemExit("源目录不是已完成的旧侧摆三姿势标定+4循环数据")

    original_hashes = {path.name: sha256(path) for path in required}
    participant = str(metadata.get("participant", "unknown"))
    backup_dir = backup_root.resolve() / participant / source.name
    if backup_dir.exists():
        raise SystemExit(f"备份目录已存在，拒绝覆盖: {backup_dir}")
    backup_dir.parent.mkdir(parents=True, exist_ok=True)
    shutil.copytree(source, backup_dir)

    events = read_events(events_path)
    calibration_results: list[tuple[float, dict[str, str], dict[str, Any]]] = []
    for row in events:
        if row.get("event") != "calibration_endpoint_result":
            continue
        detail = parse_detail(row)
        if int(detail.get("quality_ok", 0)) != 1:
            continue
        calibration_results.append((float(detail["angle_deg"]), row, detail))
    if len(calibration_results) < 2:
        raise SystemExit("旧标定没有至少两个有效端点")
    low_angle, low_result, low_detail = min(calibration_results, key=lambda item: item[0])
    high_angle, high_result, high_detail = max(calibration_results, key=lambda item: item[0])
    low_request = int(low_detail["request_time_ns"])
    high_request = int(high_detail["request_time_ns"])
    if high_angle - low_angle < 10.0:
        raise SystemExit("旧标定两个极限端点跨度不足10度")

    calibration_start = next(
        row for row in events if row.get("event") == "calibration_start"
    )
    calibration_finish = next(
        row for row in events if row.get("event") == "calibration_finish"
    )
    start_ns = int(calibration_start["host_time_ns"])
    finish_ns = int(calibration_finish["host_time_ns"])

    migrated_events: list[dict[str, Any]] = []
    for row in events:
        migrated = dict(row)
        trial_text = str(migrated.get("trial", "")).strip()
        if trial_text:
            migrated["trial"] = int(trial_text) + 1
        migrated_events.append(migrated)

    def endpoint_result(detail: dict[str, Any], endpoint: int) -> str:
        converted = dict(detail)
        converted["endpoint"] = endpoint
        converted["migration_source"] = "legacy_calibration_extreme"
        return json.dumps(converted, ensure_ascii=False, separators=(",", ":"))

    derived = [
        {
            "host_time_ns": start_ns,
            "event": "trial_start",
            "trial": 1,
            "detail": json.dumps(
                {"migration_source": "legacy_calibration_interval"},
                separators=(",", ":"),
            ),
        },
        {
            "host_time_ns": start_ns + 1,
            "event": "calibration_start",
            "trial": 1,
            "detail": json.dumps(
                {"method": "trial1_two_endpoint_linear", "source_trial": 1,
                 "migration_source": "legacy_three_pose_linear"},
                separators=(",", ":"),
            ),
        },
        {
            "host_time_ns": low_request,
            "event": "endpoint",
            "trial": 1,
            "detail": "endpoint_1",
        },
        {
            "host_time_ns": int(low_result["host_time_ns"]),
            "event": "endpoint_result",
            "trial": 1,
            "detail": endpoint_result(low_detail, 1),
        },
        {
            "host_time_ns": high_request,
            "event": "endpoint",
            "trial": 1,
            "detail": "endpoint_2",
        },
        {
            "host_time_ns": int(high_result["host_time_ns"]),
            "event": "endpoint_result",
            "trial": 1,
            "detail": endpoint_result(high_detail, 2),
        },
        {
            "host_time_ns": finish_ns + 1,
            "event": "trial_finish",
            "trial": 1,
            "detail": json.dumps(
                {
                    "q_min_deg": low_angle,
                    "q_max_deg": high_angle,
                    "rom_deg": high_angle - low_angle,
                    "migration_source": "legacy_calibration_extremes",
                },
                separators=(",", ":"),
            ),
        },
        {
            "host_time_ns": finish_ns + 2,
            "event": "calibration_finish",
            "trial": 1,
            "detail": json.dumps(
                {
                    "method": "trial1_two_endpoint_linear",
                    "source_trial": 1,
                    "reference_angles_deg": [low_angle, high_angle],
                    "migration_source": "legacy_calibration_extremes",
                },
                separators=(",", ":"),
            ),
        },
    ]
    migrated_events.extend(derived)
    migrated_events.sort(key=lambda row: int(row["host_time_ns"]))

    converted_at = datetime.now().astimezone().isoformat()
    metadata["target_cycles"] = 5
    metadata["completed_cycles"] = 5
    metadata["motor_calibration"] = {
        "method": "trial1_two_endpoint_linear",
        "source_trial": 1,
        "points": 2,
        "validation_trials": [2, 3, 4, 5],
        "encoder_counts_per_rev": 4096,
        "max_alignment_gap_ms": 60,
    }
    metadata["migration"] = {
        "type": "legacy_side_calibration_to_trial1",
        "converted_at": converted_at,
        "source_backup": str(backup_dir),
        "source_schema_version": metadata.get("schema_version"),
        "source_protocol": "three_pose_linear_plus_four_trials",
        "derived_trial_1": {
            "low_calibration_point": int(low_detail["endpoint"]),
            "high_calibration_point": int(high_detail["endpoint"]),
            "q_min_deg": low_angle,
            "q_max_deg": high_angle,
            "rom_deg": high_angle - low_angle,
        },
        "original_trial_renumbering": {"1": 2, "2": 3, "3": 4, "4": 5},
        "continuous_raw_files_modified": False,
        "original_sha256": original_hashes,
    }

    write_events(events_path, migrated_events)
    metadata_path.write_text(
        json.dumps(metadata, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    if sha256(telemetry_path) != original_hashes["telemetry.csv"]:
        raise RuntimeError("telemetry.csv在迁移过程中发生意外变化")
    if sha256(serial_log_path) != original_hashes["serial_raw.log"]:
        raise RuntimeError("serial_raw.log在迁移过程中发生意外变化")

    manifest = {
        "converted_at": converted_at,
        "source_directory": str(source),
        "backup_directory": str(backup_dir),
        "trial_1_rom_deg": high_angle - low_angle,
        "original_sha256": original_hashes,
        "converted_sha256": {
            "metadata.json": sha256(metadata_path),
            "events.csv": sha256(events_path),
            "telemetry.csv": sha256(telemetry_path),
            "serial_raw.log": sha256(serial_log_path),
        },
    }
    (source / "migration_manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    return backup_dir


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--backup-root", type=Path, required=True)
    args = parser.parse_args()
    backup = migrate(args.source, args.backup_root)
    print(f"迁移完成；原始备份: {backup}")


if __name__ == "__main__":
    main()
