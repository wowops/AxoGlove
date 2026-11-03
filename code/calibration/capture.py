"""Camera-only three-pose capture for linkage-length calibration."""

from __future__ import annotations

import json
import os
import time
from pathlib import Path
from typing import Any

from .core import POSE_NAMES


def camera_backend_candidates(cv2, requested: str) -> list[tuple[str, int | None]]:
    """Return local OpenCV camera backends in retry order without probing hardware."""
    available = {
        "dshow": getattr(cv2, "CAP_DSHOW", None),
        "msmf": getattr(cv2, "CAP_MSMF", None),
        "any": getattr(cv2, "CAP_ANY", None),
    }
    if requested != "auto":
        api = available.get(requested)
        if requested == "any":
            return [("any", api)]
        if api is None:
            raise RuntimeError(f"OpenCV does not provide the requested camera backend: {requested}")
        return [(requested, api)]

    order = ("dshow", "msmf", "any") if os.name == "nt" else ("any",)
    result: list[tuple[str, int | None]] = []
    seen: set[int | None] = set()
    for name in order:
        api = available[name]
        if name != "any" and api is None:
            continue
        if api in seen:
            continue
        seen.add(api)
        result.append((name, api))
    return result


def open_camera(
    cv2,
    camera_index: int,
    width: int,
    height: int,
    requested_backend: str = "auto",
    warmup_reads: int = 20,
):
    """Open and verify a camera, falling back between Windows backends."""
    failures: list[str] = []
    for backend_name, api in camera_backend_candidates(cv2, requested_backend):
        try:
            camera = cv2.VideoCapture(camera_index) if api is None else cv2.VideoCapture(camera_index, api)
        except Exception as exc:
            failures.append(f"{backend_name}: open raised {exc}")
            continue
        keep_open = False
        try:
            if not camera.isOpened():
                failures.append(f"{backend_name}: device did not open")
                continue
            camera.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            camera.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            for _ in range(max(1, warmup_reads)):
                ok, frame = camera.read()
                if ok and frame is not None and getattr(frame, "size", 0) > 0:
                    keep_open = True
                    return camera, frame, backend_name
                time.sleep(0.05)
            failures.append(f"{backend_name}: opened but returned no frames")
        finally:
            # Failed attempts must not keep the device locked before trying the
            # next local backend. A verified camera is returned still open.
            if not keep_open:
                camera.release()
    details = "; ".join(failures) if failures else "no supported backend"
    raise RuntimeError(
        f"cannot read camera {camera_index} ({details}); close other camera apps, "
        "check Windows camera permission, or try --camera 0"
    )


def read_camera_frame(camera, attempts: int = 10):
    """Tolerate a short transient frame loss after the preview has started."""
    for _ in range(max(1, attempts)):
        ok, frame = camera.read()
        if ok and frame is not None and getattr(frame, "size", 0) > 0:
            return frame
        time.sleep(0.03)
    return None


def _realsense_info(device, info_key) -> str:
    try:
        if hasattr(device, "supports") and not device.supports(info_key):
            return ""
        return str(device.get_info(info_key))
    except Exception:
        return ""


def select_realsense_rgb_device(rs, requested_serial: str = "") -> dict[str, str]:
    """Select one D435i by stable serial number instead of a video index."""
    devices: list[dict[str, str]] = []
    for device in rs.context().query_devices():
        devices.append(
            {
                "name": _realsense_info(device, rs.camera_info.name),
                "serial": _realsense_info(device, rs.camera_info.serial_number),
            }
        )
    if requested_serial:
        matches = [item for item in devices if item["serial"] == requested_serial]
        if not matches:
            available = ", ".join(
                f"{item['name']} ({item['serial'] or 'no serial'})" for item in devices
            ) or "none"
            raise RuntimeError(
                f"RealSense serial {requested_serial} was not found; available devices: {available}"
            )
        selected = matches[0]
        if "D435I" not in selected["name"].upper():
            raise RuntimeError(
                f"RealSense serial {requested_serial} is {selected['name']!r}, not a D435i"
            )
        return selected

    matches = [item for item in devices if "D435I" in item["name"].upper()]
    if not matches:
        available = ", ".join(
            f"{item['name']} ({item['serial'] or 'no serial'})" for item in devices
        ) or "none"
        raise RuntimeError(f"no Intel RealSense D435i found; available devices: {available}")
    if len(matches) > 1:
        serials = ", ".join(item["serial"] or "unknown" for item in matches)
        raise RuntimeError(
            f"multiple D435i devices found ({serials}); select one with --realsense-serial"
        )
    return matches[0]


class RealSenseColorCamera:
    """Small VideoCapture-compatible adapter around one RealSense color stream."""

    def __init__(self, pipeline, np_module):
        self.pipeline = pipeline
        self.np = np_module
        self.running = True

    def read(self):
        if not self.running:
            return False, None
        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=2000)
            color = frames.get_color_frame()
            if not color:
                return False, None
            frame = self.np.asanyarray(color.get_data()).copy()
            return (frame.size > 0), frame
        except RuntimeError:
            return False, None

    def release(self) -> None:
        if self.running:
            self.running = False
            try:
                self.pipeline.stop()
            except RuntimeError:
                pass


def open_realsense_rgb_camera(
    width: int,
    height: int,
    fps: int,
    requested_serial: str = "",
):
    """Open the D435i RGB stream explicitly; Depth/IR endpoints are never used."""
    try:
        import numpy as np
        import pyrealsense2 as rs
    except ImportError as exc:
        raise RuntimeError(
            "RealSense RGB capture requires pyrealsense2 in the active environment"
        ) from exc

    selected = select_realsense_rgb_device(rs, requested_serial)
    if not selected["serial"]:
        raise RuntimeError("selected D435i did not report a serial number")
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(selected["serial"])
    config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
    try:
        pipeline.start(config)
    except RuntimeError as exc:
        raise RuntimeError(
            f"cannot start D435i RGB {width}x{height}@{fps}: {exc}; "
            "close RealSense Viewer and Windows Camera, or choose a supported format"
        ) from exc

    camera = RealSenseColorCamera(pipeline, np)
    frame = read_camera_frame(camera, attempts=5)
    if frame is None:
        camera.release()
        raise RuntimeError(
            f"D435i {selected['serial']} started but returned no RGB frames; "
            "close other camera applications and reconnect the USB 3 cable"
        )
    return camera, frame, selected


def capture_session(args) -> Path:
    try:
        import cv2  # type: ignore
    except ImportError as exc:
        raise SystemExit("capture requires opencv-python") from exc

    if not args.confirm_torque_off:
        raise SystemExit(
            "capture is camera-only and cannot verify actuator state; disable/unpower all "
            "actuators, then rerun with --confirm-torque-off"
        )

    output_dir: Path = args.output.resolve()
    session_path = output_dir / "session.json"
    if session_path.exists():
        raise SystemExit(f"refusing to overwrite existing session: {session_path}")
    output_dir.mkdir(parents=True, exist_ok=True)

    camera = None
    poses: list[dict[str, Any]] = []
    try:
        try:
            if args.camera_device == "realsense-rgb":
                camera, prefetched_frame, realsense_device = open_realsense_rgb_camera(
                    args.width,
                    args.height,
                    args.camera_fps,
                    args.realsense_serial,
                )
                camera_backend = "realsense"
                camera_label = (
                    f"D435i RGB serial={realsense_device['serial']}"
                )
            else:
                camera, prefetched_frame, camera_backend = open_camera(
                    cv2,
                    args.camera,
                    args.width,
                    args.height,
                    args.camera_backend,
                )
                realsense_device = None
                camera_label = f"camera={args.camera} backend={camera_backend}"
        except RuntimeError as exc:
            raise SystemExit(str(exc)) from exc
        window = "Mglove linkage-length calibration capture"
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        while len(poses) < len(POSE_NAMES):
            if prefetched_frame is not None:
                frame = prefetched_frame
                prefetched_frame = None
            else:
                frame = read_camera_frame(camera)
            if frame is None:
                raise SystemExit(
                    f"{camera_label} stopped returning frames; "
                    "close other camera apps and retry"
                )
            pose_name = POSE_NAMES[len(poses)]
            display = frame.copy()
            color = (80, 220, 80)
            cv2.putText(display, f"Pose: {pose_name} ({len(poses)+1}/3)", (20, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
            cv2.putText(display, "SPACE=capture  Q=cancel; actuators must remain off", (20, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.58, color, 2)
            cv2.putText(display, camera_label, (20, 102), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
            cv2.imshow(window, display)
            key = cv2.waitKey(10) & 0xFF
            if key in (ord("q"), 27):
                raise SystemExit("capture cancelled")
            if key == ord(" "):
                image_name = f"{len(poses)+1}_{pose_name}.png"
                if not cv2.imwrite(str(output_dir / image_name), frame):
                    raise SystemExit(f"failed to save {image_name}")
                poses.append({"name": pose_name, "image": image_name})
        cv2.destroyWindow(window)
        session = {
            "schema_version": 1,
            "participant": args.participant,
            "capture": {
                "camera_device": args.camera_device,
                "camera": args.camera if args.camera_device == "opencv" else None,
                "camera_backend": camera_backend,
                "camera_fps": args.camera_fps,
                "realsense_name": None if realsense_device is None else realsense_device["name"],
                "realsense_serial": None if realsense_device is None else realsense_device["serial"],
                "actuator_state": "user_confirmed_off",
            },
            "poses": poses,
        }
        session_path.write_text(json.dumps(session, ensure_ascii=False, indent=2), encoding="utf-8")
        return session_path
    finally:
        if camera is not None:
            camera.release()
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
