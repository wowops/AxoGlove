"""OpenCV manual point annotator used by the photo-calibration CLI."""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path
from typing import Any

from .core import POINT_NAMES


TOPOLOGY = (
    ("D", "A"), ("A", "B"), ("B", "C"), ("C", "D"), ("C", "E"), ("C", "F"),
    ("F", "J"), ("J", "I"), ("I", "K"), ("K", "F"),
)

class AnnotationUI:
    width = 1400
    height = 900

    def __init__(self, image, points: dict[str, list[float]], pose_name: str, cv2, np):
        self.image = image
        self.points = points
        self.pose_name = pose_name
        self.cv2 = cv2
        self.np = np
        self.window = "Mglove manual linkage annotation"
        self.zoom = 1.0
        self.pan = np.asarray([0.0, 0.0], dtype=float)
        self.mouse = (self.width // 2, self.height // 2)
        self.drag_name: str | None = None
        self.panning = False
        self.last_mouse = self.mouse
        self.history: list[dict[str, list[float]]] = []
        self.current_index = self._first_missing_index()
        image_h, image_w = image.shape[:2]
        self.fit_scale = min((self.width - 320) / image_w, (self.height - 80) / image_h)

    def _first_missing_index(self) -> int:
        for index, name in enumerate(POINT_NAMES):
            if name not in self.points:
                return index
        return 0

    def _scale(self) -> float:
        return self.fit_scale * self.zoom

    def image_to_screen(self, point) -> tuple[int, int]:
        value = self.np.asarray(point, dtype=float) * self._scale() + self.pan + self.np.asarray([20.0, 55.0])
        return int(round(value[0])), int(round(value[1]))

    def screen_to_image(self, point) -> tuple[float, float]:
        value = (self.np.asarray(point, dtype=float) - self.pan - self.np.asarray([20.0, 55.0])) / self._scale()
        h, w = self.image.shape[:2]
        return float(self.np.clip(value[0], 0, w - 1)), float(self.np.clip(value[1], 0, h - 1))

    def nearest_point(self, screen_point, radius: float = 18.0) -> str | None:
        best = None
        best_distance = radius
        for name, point in self.points.items():
            sx, sy = self.image_to_screen(point)
            distance = math.hypot(screen_point[0] - sx, screen_point[1] - sy)
            if distance < best_distance:
                best, best_distance = name, distance
        return best

    def snapshot(self) -> None:
        self.history.append(copy.deepcopy(self.points))
        if len(self.history) > 100:
            self.history.pop(0)

    def mouse_callback(self, event, x, y, flags, _param) -> None:
        cv2 = self.cv2
        self.mouse = (x, y)
        if event == cv2.EVENT_MOUSEWHEEL:
            before = self.np.asarray(self.screen_to_image((x, y)))
            self.zoom = float(self.np.clip(self.zoom * (1.2 if flags > 0 else 1 / 1.2), 0.5, 12.0))
            after_screen = before * self._scale() + self.pan + self.np.asarray([20.0, 55.0])
            self.pan += self.np.asarray([x, y], dtype=float) - after_screen
        elif event == cv2.EVENT_MBUTTONDOWN:
            self.panning = True
            self.last_mouse = (x, y)
        elif event == cv2.EVENT_MBUTTONUP:
            self.panning = False
        elif event == cv2.EVENT_MOUSEMOVE and self.panning:
            delta = self.np.asarray([x - self.last_mouse[0], y - self.last_mouse[1]], dtype=float)
            self.pan += delta
            self.last_mouse = (x, y)
        elif event == cv2.EVENT_LBUTTONDOWN:
            nearest = self.nearest_point((x, y))
            self.snapshot()
            if nearest is not None:
                self.drag_name = nearest
                self.current_index = POINT_NAMES.index(nearest)
            else:
                name = POINT_NAMES[self.current_index]
                self.points[name] = list(self.screen_to_image((x, y)))
                self.current_index = (self.current_index + 1) % len(POINT_NAMES)
        elif event == cv2.EVENT_MOUSEMOVE and self.drag_name is not None:
            self.points[self.drag_name] = list(self.screen_to_image((x, y)))
        elif event == cv2.EVENT_LBUTTONUP:
            self.drag_name = None
        elif event == cv2.EVENT_RBUTTONDOWN:
            nearest = self.nearest_point((x, y))
            if nearest is not None:
                self.snapshot()
                del self.points[nearest]
                self.current_index = POINT_NAMES.index(nearest)

    def _render_image(self, canvas) -> None:
        scale = self._scale()
        matrix = self.np.asarray([[scale, 0.0, self.pan[0] + 20.0], [0.0, scale, self.pan[1] + 55.0]], dtype=float)
        warped = self.cv2.warpAffine(self.image, matrix, (self.width - 300, self.height), borderValue=(25, 25, 25))
        canvas[:, : self.width - 300] = warped

    def _draw_magnifier(self, canvas) -> None:
        ix, iy = self.screen_to_image(self.mouse)
        x, y = int(round(ix)), int(round(iy))
        radius = 22
        padded = self.cv2.copyMakeBorder(self.image, radius, radius, radius, radius, self.cv2.BORDER_REPLICATE)
        roi = padded[y : y + radius * 2 + 1, x : x + radius * 2 + 1]
        mag = self.cv2.resize(roi, (260, 260), interpolation=self.cv2.INTER_NEAREST)
        canvas[80:340, self.width - 280 : self.width - 20] = mag
        cx, cy = self.width - 150, 210
        self.cv2.line(canvas, (cx - 18, cy), (cx + 18, cy), (0, 255, 255), 1)
        self.cv2.line(canvas, (cx, cy - 18), (cx, cy + 18), (0, 255, 255), 1)

    def draw(self):
        canvas = self.np.full((self.height, self.width, 3), 28, dtype=self.np.uint8)
        self._render_image(canvas)
        for first, second in TOPOLOGY:
            if first in self.points and second in self.points:
                self.cv2.line(canvas, self.image_to_screen(self.points[first]), self.image_to_screen(self.points[second]), (255, 170, 40), 2)
        for name, point in self.points.items():
            sx, sy = self.image_to_screen(point)
            color = (60, 80, 255)
            self.cv2.circle(canvas, (sx, sy), 6, color, -1)
            self.cv2.putText(canvas, name, (sx + 8, sy - 8), self.cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        self.cv2.line(canvas, (self.mouse[0] - 10, self.mouse[1]), (self.mouse[0] + 10, self.mouse[1]), (255, 255, 0), 1)
        self.cv2.line(canvas, (self.mouse[0], self.mouse[1] - 10), (self.mouse[0], self.mouse[1] + 10), (255, 255, 0), 1)
        self._draw_magnifier(canvas)
        current = POINT_NAMES[self.current_index]
        lines = [
            f"Pose: {self.pose_name}", f"Current: {current}", f"Points: {len(self.points)}/{len(POINT_NAMES)}",
            "Left: set/drag", "Right: delete", "Wheel: zoom", "Middle: pan",
            "U: undo", "[ / ]: previous/next label", "N: accept pose", "Q: cancel",
            "All 9 physical points are confirmed manually.", "F=MCP, C=PIP, E=DIP; omit feet G/H/L.",
        ]
        for index, line in enumerate(lines):
            self.cv2.putText(canvas, line, (self.width - 285, 370 + index * 28), self.cv2.FONT_HERSHEY_SIMPLEX, 0.52, (230, 230, 230), 1)
        return canvas

    def run(self) -> dict[str, list[float]] | None:
        self.cv2.namedWindow(self.window, self.cv2.WINDOW_NORMAL)
        self.cv2.resizeWindow(self.window, self.width, self.height)
        self.cv2.setMouseCallback(self.window, self.mouse_callback)
        while True:
            self.cv2.imshow(self.window, self.draw())
            key = self.cv2.waitKey(20) & 0xFF
            if key in (ord("q"), 27):
                self.cv2.destroyWindow(self.window)
                return None
            if key == ord("u") and self.history:
                self.points = self.history.pop()
                self.current_index = self._first_missing_index()
            elif key == ord("["):
                self.current_index = (self.current_index - 1) % len(POINT_NAMES)
            elif key == ord("]"):
                self.current_index = (self.current_index + 1) % len(POINT_NAMES)
            elif key == ord("n"):
                missing = [name for name in POINT_NAMES if name not in self.points]
                if not missing:
                    self.cv2.destroyWindow(self.window)
                    return self.points


def annotate_session(session_path: Path) -> None:
    try:
        import cv2  # type: ignore
        import numpy as np
    except ImportError as exc:
        raise SystemExit("annotate requires opencv-python and numpy") from exc
    session = json.loads(session_path.read_text(encoding="utf-8"))
    poses = session.get("poses")
    if not isinstance(poses, list) or len(poses) != 3:
        raise SystemExit("session must contain exactly three poses")
    previous: dict[str, list[float]] = {}
    for index, pose in enumerate(poses):
        image_path = Path(str(pose["image"]))
        if not image_path.is_absolute():
            image_path = session_path.parent / image_path
        image = cv2.imread(str(image_path))
        if image is None:
            raise SystemExit(f"cannot read image: {image_path}")
        existing = pose.get("points")
        if isinstance(existing, dict) and existing:
            initial = {
                name: list(map(float, point))
                for name, point in existing.items()
                if name in POINT_NAMES
            }
        elif index == 0:
            initial = {}
        else:
            initial = copy.deepcopy(previous)
        result = AnnotationUI(image, initial, str(pose["name"]), cv2, np).run()
        if result is None:
            raise SystemExit("annotation cancelled; no partial pose was saved")
        pose["points"] = result
        pose["point_sources"] = {name: "manual" for name in POINT_NAMES}
        pose.pop("point_confidence", None)
        previous = result
        session.pop("automatic_detection", None)
        session_path.write_text(json.dumps(session, ensure_ascii=False, indent=2), encoding="utf-8")
