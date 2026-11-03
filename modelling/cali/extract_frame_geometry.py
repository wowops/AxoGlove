#!/usr/bin/env python3
"""Measure the four installation (frame) vectors of the Exo-glove prototype.

Inputs
------
  one side-view photo of the prototype  (a glove with the four-bar linkages
  mounted on the dorsal side of the hand)
  the IJ rod length in millimetres      (the designed coupler length, used
                                        as a single scale ruler)

Outputs
-------
  the four frame vectors, expressed in the modelling local frame
  (+x = finger extension / distal,  +y = dorsal):

      FK  =  vector from MCP joint centre F  to motor pivot K
      FJ  =  vector from F  to the output pin J   (zero-pose)
      CD  =  vector from PIP joint centre C  to motor pivot D
      CB  =  vector from C  to the output pin B   (zero-pose)

  each vector is reported in three equivalent forms:

      (length_mm, axial_mm, radial_mm)
      (x_local_mm, y_local_mm)
      the raw (length, angle_to_dorsal_deg)

  plus a verification of the IJ ruler and an overlay PNG showing the
  joint line, the four vectors, and their axial / radial components.

Why ``--ij`` and a marker map
-----------------------------
A single ruler (the IJ rod) sets an isotropic scale mm/px; it does not
uniquely identify which blue marker is I or J.  We therefore require a
small ``--map`` JSON that tells the tool which detected colour marker
corresponds to which model point name.  This is the same pattern the
three-pose ``calibrate.py`` tool uses (``marker.json``).

Why project onto the joint line
-------------------------------
The modelling code (``linkage_unified_optimization.py``) places each
mechanism in its own local frame whose +x is the finger extension
direction.  The joint line (the line through the two joint centres
C and F) IS that +x direction.  Decomposing each frame vector into an
axial (distal) and a radial (dorsal) component therefore yields the
exact ``(x_local, y_local)`` that the modelling code expects, ready to
replace the hard-coded installation constants.

  axial_mm > 0  -> distal (toward fingertip)
  radial_mm > 0 -> dorsal (toward back of hand)
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Optional

import cv2
import numpy as np


# --------------------------------------------------------------------- #
# 1.  Colour-based marker detection
# --------------------------------------------------------------------- #
DEFAULT_PROFILES = {
    "blue": {
        # vivid saturated blue marker dots.  The pale blue nitrile glove
        # and the orange / grey wires are excluded by the high minimum
        # saturation AND by the high circularity / fill floor -- the real
        # markers are nearly perfect circles (circ ~ 0.96, fill ~ 0.80,
        # r ~ 22 px) whereas the false-positive blobs on the glove and
        # the wire ends are not.
        "lower": (100, 170, 70),
        "upper": (135, 255, 255),
        "min_radius": 12,
        "max_radius": 30,
        "max_area": 2200,
        "min_circularity": 0.88,
        "min_fill": 0.74,
    },
    "red": {
        # red wraps the 0/180 hue boundary in HSV
        "lower_a": (0, 140, 80),
        "upper_a": (10, 255, 255),
        "lower_b": (168, 140, 80),
        "upper_b": (180, 255, 255),
        "min_radius": 12,
        "max_radius": 30,
        "max_area": 2200,
        "min_circularity": 0.88,
        "min_fill": 0.72,
    },
    "orange": {
        "lower": (8, 160, 120),
        "upper": (22, 255, 255),
        "min_radius": 4,
        "max_radius": 25,
        "max_area": 1800,
        "min_circularity": 0.65,
        "min_fill": 0.55,
    },
}


def _raw_mask(hsv: np.ndarray, color: str, profile: dict) -> np.ndarray:
    """Colour threshold only, no morphology."""
    if color == "red":
        return cv2.bitwise_or(
            cv2.inRange(hsv, profile["lower_a"], profile["upper_a"]),
            cv2.inRange(hsv, profile["lower_b"], profile["upper_b"]),
        )
    return cv2.inRange(hsv, profile["lower"], profile["upper"])


def _build_mask(hsv: np.ndarray, color: str, profile: dict) -> np.ndarray:
    m = _raw_mask(hsv, color, profile)
    open_k = int(profile.get("open_kernel", 3))
    close_k = int(profile.get("close_kernel", 3))
    open_it = int(profile.get("open_iter", 2))
    close_it = int(profile.get("close_iter", 2))
    if open_k > 1:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_k, open_k))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, kernel, iterations=open_it)
    if close_k > 1:
        # A larger CLOSE kernel reunites dot fragments that were split by
        # dark annotation lines crossing the markers (e.g. cali4.png).
        # Keep iterations low so neighbouring dots (~10 px apart) are not
        # bridged into a single blob.
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_k, close_k))
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, kernel, iterations=close_it)
    return m


def detect_colored_markers(
    image_bgr: np.ndarray,
    color: str,
    profile: dict,
    exclude_regions: Optional[list[tuple[int, int, int, int]]] = None,
) -> list[dict]:
    hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)
    mask = _build_mask(hsv, color, profile)
    raw = _raw_mask(hsv, color, profile)
    if exclude_regions:
        for x0, y0, x1, y1 in exclude_regions:
            x0c, y0c = max(0, x0), max(0, y0)
            x1c, y1c = min(mask.shape[1], x1), min(mask.shape[0], y1)
            mask[y0c:y1c, x0c:x1c] = 0
            raw[y0c:y1c, x0c:x1c] = 0
    n_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(
        mask, connectivity=8
    )
    markers: list[dict] = []
    for i in range(1, n_labels):
        x, y, w, h, area = stats[i]
        if area < 30:
            continue
        if area > profile.get("max_area", 10**6):
            continue
        (cx, cy), r = cv2.minEnclosingCircle(
            np.array(
                [[x, y], [x + w, y], [x + w, y + h], [x, y + h]], dtype=np.int32
            )
        )
        if not (profile["min_radius"] <= r <= profile["max_radius"]):
            continue
        perim = cv2.arcLength(
            cv2.findContours(
                (labels == i).astype(np.uint8) * 255,
                cv2.RETR_EXTERNAL,
                cv2.CHAIN_APPROX_NONE,
            )[0][0],
            True,
        ) + 1e-6
        circularity = 4 * np.pi * area / (perim * perim)
        min_circ = profile.get("min_circularity", 0.50)
        if circularity < min_circ:
            continue
        fill = area / (w * h + 1e-6)
        min_fill = profile.get("min_fill", 0.55)
        if fill < min_fill:
            continue
        # Centroid: prefer the *raw* colour pixels inside this component so
        # that closing-bridge pixels (added to reunite line-split fragments)
        # do not bias the centre.
        comp = labels == i
        sel = comp & (raw > 0)
        if sel.sum() > 0:
            ys, xs = np.nonzero(sel)
            cx_f, cy_f = float(xs.mean()), float(ys.mean())
        else:
            cx_f, cy_f = float(centroids[i][0]), float(centroids[i][1])
        markers.append(
            {
                "cx_px": cx_f,
                "cy_px": cy_f,
                "radius_px": float(r),
                "circularity": float(circularity),
                "fill": float(fill),
            }
        )
    markers.sort(key=lambda m: m["cx_px"])
    return markers


# --------------------------------------------------------------------- #
# 2.  Frame-vector extraction
# --------------------------------------------------------------------- #
def load_marker_map(path: Path) -> dict[str, str]:
    """Map ``color:idx`` (string) to a model point name.

    Keys that start with ``_`` are treated as comments and ignored.

    Example::

        {"blue:0": "B", "blue:1": "A", ..., "red:0": "C", "red:1": "F"}
    """
    raw = json.loads(path.read_text(encoding="utf-8"))
    out: dict[str, str] = {}
    for k, v in raw.items():
        if k.startswith("_"):
            continue
        if not isinstance(v, str):
            raise ValueError(f"map entry {k!r} must be a string, got {type(v)}")
        out[k] = v
    return out


def resolve_markers(
    detected: dict[str, list[dict]],
    mapping: dict[str, str],
) -> tuple[dict[str, np.ndarray], dict[str, str]]:
    """Translate ``color:idx`` -> ``(cx_px, cy_px)`` for every requested name.

    Returns ``(points_px, point_source)`` where ``point_source[name]`` is the
    ``color:idx`` string that was used (handy for overlays / audit).
    """
    points_px: dict[str, np.ndarray] = {}
    sources: dict[str, str] = {}
    for key, name in mapping.items():
        color, idx_s = key.split(":")
        idx = int(idx_s)
        if color not in detected:
            raise ValueError(f"map references color {color!r} which was not detected")
        if idx >= len(detected[color]):
            raise ValueError(
                f"map references {color}:{idx} but only {len(detected[color])} "
                f"{color} markers detected"
            )
        m = detected[color][idx]
        points_px[name] = np.array([m["cx_px"], m["cy_px"]], dtype=float)
        sources[name] = key
    return points_px, sources


def joint_line_frame(
    C_px: np.ndarray, F_px: np.ndarray, dorsal_points_px: list[np.ndarray]
) -> tuple[np.ndarray, np.ndarray, str]:
    """Return the joint-line unit vector and the dorsal unit normal.

    The joint line goes from C (distal) to F (proximal).  The local +x of
    each mechanism points DISTAL, so the distal unit vector is the
    negation of the C->F unit vector.  The dorsal normal is the
    perpendicular to the joint line that points toward the back of the
    hand; we choose its sign so that the supplied ``dorsal_points_px``
    (typically B, D, J, K) have a positive projection.
    """
    line_vec = F_px - C_px
    length = float(np.linalg.norm(line_vec))
    if length < 1e-6:
        raise ValueError("C and F coincide; cannot define a joint line")
    t_hat = line_vec / length            # C -> F  (proximal direction)
    distal_hat = -t_hat                  # +x of the model local frame
    # Two candidate perpendiculars.
    n_a = np.array([-t_hat[1], t_hat[0]], dtype=float)
    n_b = -n_a
    # Pick the one that gives the larger mean positive projection of the
    # dorsal mechanism points; flip if needed.
    if dorsal_points_px:
        proj_a = np.mean([(p - C_px) @ n_a for p in dorsal_points_px])
        # Use F as a second anchor: take the projection at the midpoint.
        proj_a_mid = ((F_px - C_px) / 2) @ n_a
        score_a = proj_a + proj_a_mid
        dorsal_hat = n_a if score_a > 0 else n_b
    else:
        dorsal_hat = n_a
    return distal_hat, dorsal_hat, "C_to_F_proximal"


def project_vector(
    centre_px: np.ndarray,
    point_px: np.ndarray,
    scale_mm_per_px: float,
    distal_hat: np.ndarray,
    dorsal_hat: np.ndarray,
) -> dict:
    """Project a single frame vector (e.g. CB) onto the joint line frame."""
    delta_px = point_px - centre_px
    axial_px = float(delta_px @ distal_hat)    # distal (toward fingertip)
    radial_px = float(delta_px @ dorsal_hat)   # dorsal (toward back of hand)
    length_px = float(np.linalg.norm(delta_px))
    return {
        "length_mm": length_px * scale_mm_per_px,
        "axial_mm": axial_px * scale_mm_per_px,
        "radial_mm": radial_px * scale_mm_per_px,
        "x_local_mm": axial_px * scale_mm_per_px,
        "y_local_mm": radial_px * scale_mm_per_px,
        "length_px": length_px,
        "axial_px": axial_px,
        "radial_px": radial_px,
        "angle_to_dorsal_deg": math.degrees(math.atan2(axial_px, radial_px)),
    }


# --------------------------------------------------------------------- #
# 3.  Main
# --------------------------------------------------------------------- #
def parse_exclude_regions(specs: list[str]) -> list[tuple[int, int, int, int]]:
    rects: list[tuple[int, int, int, int]] = []
    for s in specs:
        parts = s.replace(",", " ").split()
        if len(parts) != 4:
            raise ValueError(f"exclude region {s!r} must have 4 integers")
        rects.append(tuple(int(v) for v in parts))  # type: ignore
    return rects


def main() -> int:
    p = argparse.ArgumentParser(
        description="Measure the four installation (frame) vectors from a "
                    "single side-view photo using the IJ rod as scale ruler."
    )
    p.add_argument("image", type=Path)
    p.add_argument("--ij", type=float, required=True,
                   help="IJ rod length in mm (scale ruler 1).")
    p.add_argument("--ab", type=float, required=True,
                   help="AB rod length in mm (scale ruler 2); the final scale "
                        "is the average of the AB and IJ mm/px scales.")
    p.add_argument("--map", type=Path, required=True,
                   help="JSON mapping {'color:idx': 'NAME', ...}.  Must assign "
                        "B, D, K and I, J among the blue markers, and C, F "
                        "among the red markers.")
    p.add_argument("--output", type=Path, help="Write JSON report.")
    p.add_argument("--overlay", type=Path, help="Write annotated overlay PNG.")
    p.add_argument("--exclude-region", action="append", default=[],
                   metavar="X0 Y0 X1 Y1",
                   help="Pixel rectangle to exclude from detection. Repeatable.")
    # HSV overrides, useful when the default profile misses the markers.
    p.add_argument("--blue-hsv", type=str, default=None,
                   help='Override blue HSV range, e.g. "95 110 50  135 255 255".')
    p.add_argument("--red-hsv", type=str, default=None,
                   help='Override red HSV range, two sub-ranges separated by "|", '
                        'e.g. "0 130 80  10 255 255  |  168 130 80  180 255 255".')
    p.add_argument("--orange-hsv", type=str, default=None,
                   help='Override orange HSV range.')
    p.add_argument("--profile", type=Path, default=None,
                   help='JSON file with per-color profile overrides, e.g. '
                        '{"blue": {"lower": [108,90,40], "upper": [132,255,210], '
                        '"close_kernel": 9, "min_circularity": 0.4, ...}}. '
                        'Keys are merged over the built-in defaults; usable keys: '
                        'lower/upper (or lower_a/upper_a/lower_b/upper_b for red), '
                        'min_radius, max_radius, max_area, min_circularity, '
                        'min_fill, open_kernel, close_kernel.')
    args = p.parse_args()

    image = cv2.imread(str(args.image), cv2.IMREAD_COLOR)
    if image is None:
        print(f"failed to read image: {args.image}", file=sys.stderr)
        return 2
    H, W = image.shape[:2]

    # Build effective profiles.
    profiles = {k: dict(v) for k, v in DEFAULT_PROFILES.items()}
    if args.profile:
        overrides = json.loads(args.profile.read_text(encoding="utf-8"))
        for color, kv in overrides.items():
            if color.startswith("_"):
                continue
            if color not in profiles:
                raise SystemExit(f"--profile: unknown color {color!r}")
            for key, val in kv.items():
                if key.startswith("_"):
                    continue
                if key in ("lower", "upper", "lower_a", "upper_a",
                           "lower_b", "upper_b"):
                    val = tuple(int(v) for v in val)
                profiles[color][key] = val
    if args.blue_hsv:
        vals = list(map(int, args.blue_hsv.replace(",", " ").split()))
        if len(vals) != 6:
            raise SystemExit("--blue-hsv needs 6 integers")
        profiles["blue"]["lower"] = tuple(vals[:3])
        profiles["blue"]["upper"] = tuple(vals[3:])
    if args.red_hsv:
        ranges = [r for r in args.red_hsv.split("|") if r.strip()]
        if len(ranges) != 2:
            raise SystemExit("--red-hsv needs two sub-ranges separated by |")
        a = list(map(int, ranges[0].replace(",", " ").split()))
        b = list(map(int, ranges[1].replace(",", " ").split()))
        if len(a) != 6 or len(b) != 6:
            raise SystemExit("each red sub-range needs 6 integers")
        profiles["red"]["lower_a"] = tuple(a[:3]); profiles["red"]["upper_a"] = tuple(a[3:])
        profiles["red"]["lower_b"] = tuple(b[:3]); profiles["red"]["upper_b"] = tuple(b[3:])
    if args.orange_hsv:
        vals = list(map(int, args.orange_hsv.replace(",", " ").split()))
        if len(vals) != 6:
            raise SystemExit("--orange-hsv needs 6 integers")
        profiles["orange"]["lower"] = tuple(vals[:3])
        profiles["orange"]["upper"] = tuple(vals[3:])

    exclude = parse_exclude_regions(args.exclude_region) if args.exclude_region else []

    detected: dict[str, list[dict]] = {}
    for color in ("blue", "red", "orange"):
        detected[color] = detect_colored_markers(
            image, color, profiles[color], exclude
        )

    mapping = load_marker_map(args.map)
    points_px, sources = resolve_markers(detected, mapping)

    # Required names for measuring the four frame vectors.
    required = {"B", "D", "K", "I", "J", "C", "F"}
    missing = sorted(required - set(points_px))
    if missing:
        print(
            f"missing required markers in --map: {missing}\n"
            f"  blue detected  : {len(detected['blue'])}\n"
            f"  red  detected  : {len(detected['red'])}\n"
            f"  orange detected: {len(detected['orange'])}",
            file=sys.stderr,
        )
        return 3

    # ---- dual-ruler scale (AB + IJ), averaged ----
    ij_px = float(np.linalg.norm(points_px["I"] - points_px["J"]))
    ab_px = float(np.linalg.norm(points_px["A"] - points_px["B"]))
    if ij_px < 1.0:
        print("I and J are less than 1 px apart; check the map", file=sys.stderr)
        return 3
    if ab_px < 1.0:
        print("A and B are less than 1 px apart; check the map", file=sys.stderr)
        return 3
    scale_ij = args.ij / ij_px            # mm / px from the IJ ruler
    scale_ab = args.ab / ab_px            # mm / px from the AB ruler
    scale_mm_per_px = 0.5 * (scale_ij + scale_ab)
    ij_measured_mm = ij_px * scale_mm_per_px
    ab_measured_mm = ab_px * scale_mm_per_px
    ij_abs_err_mm = ij_measured_mm - args.ij
    ab_abs_err_mm = ab_measured_mm - args.ab
    ij_rel_err = ij_abs_err_mm / args.ij
    ab_rel_err = ab_abs_err_mm / args.ab
    # Consistency of the two rulers: a large split is a perspective /
    # detection warning (the two rods should share one scale in-plane).
    scale_split_rel = (scale_ab - scale_ij) / scale_ij

    # ---- Joint-line frame ----
    dorsal_pts_px = [points_px[n] for n in ("B", "D", "K")]
    distal_hat, dorsal_hat, t_note = joint_line_frame(
        points_px["C"], points_px["F"], dorsal_pts_px
    )

    # ---- Four frame vectors ----
    vec_CB = project_vector(
        points_px["C"], points_px["B"], scale_mm_per_px, distal_hat, dorsal_hat
    )
    vec_CD = project_vector(
        points_px["C"], points_px["D"], scale_mm_per_px, distal_hat, dorsal_hat
    )
    vec_FJ = project_vector(
        points_px["F"], points_px["J"], scale_mm_per_px, distal_hat, dorsal_hat
    )
    vec_FK = project_vector(
        points_px["F"], points_px["K"], scale_mm_per_px, distal_hat, dorsal_hat
    )

    # Quick consistency check: also measure the other three designed rods
    # and compare to their adopted design values, if those are known.
    extra_rods = {}
    for edge, (n1, n2) in {
        "AD": ("A", "D"), "AB": ("A", "B"),
        "IK": ("I", "K"), "IJ": ("I", "J"),
    }.items():
        if n1 in points_px and n2 in points_px:
            extra_rods[edge] = float(
                np.linalg.norm(points_px[n2] - points_px[n1]) * scale_mm_per_px
            )

    result = {
        "schema_version": 2,
        "kind": "frame_geometry_extraction",
        "image": str(args.image.resolve()),
        "image_size_px": [int(W), int(H)],
        "scale": {
            "rulers": ["AB", "IJ"],
            "ab_given_mm": args.ab,
            "ij_given_mm": args.ij,
            "ab_measured_px": ab_px,
            "ij_measured_px": ij_px,
            "ab_measured_mm": ab_measured_mm,
            "ij_measured_mm": ij_measured_mm,
            "ab_rel_err": ab_rel_err,
            "ij_rel_err": ij_rel_err,
            "scale_mm_per_px_from_AB": scale_ab,
            "scale_mm_per_px_from_IJ": scale_ij,
            "scale_split_rel": scale_split_rel,
            "scale_mm_per_px_averaged": scale_mm_per_px,
        },
        "joint_line": {
            "definition": "line through C (PIP) and F (MCP)",
            "C_px": points_px["C"].tolist(),
            "F_px": points_px["F"].tolist(),
            "distal_hat_px": distal_hat.tolist(),
            "dorsal_hat_px": dorsal_hat.tolist(),
            "dorsal_side_note": t_note,
        },
        "detected_counts": {
            "blue": len(detected["blue"]),
            "red": len(detected["red"]),
            "orange": len(detected["orange"]),
        },
        "marker_sources": sources,
        "frame_vectors_mm": {
            "CB": vec_CB,
            "CD": vec_CD,
            "FJ": vec_FJ,
            "FK": vec_FK,
        },
        # Explicit local-frame coordinates of B, D, J, K.  Each point's
        # coordinate equals its frame vector from its joint centre
        # (B = CB, D = CD, J = FJ, K = FK), so (x_local, y_local) here is
        # exactly what feeds the modelling code as p0 (for B/J) and s (for D/K).
        "point_coords_local_mm": {
            "B": {"x_local_mm": vec_CB["x_local_mm"], "y_local_mm": vec_CB["y_local_mm"],
                  "axial_mm": vec_CB["axial_mm"], "radial_mm": vec_CB["radial_mm"],
                  "length_mm": vec_CB["length_mm"]},
            "D": {"x_local_mm": vec_CD["x_local_mm"], "y_local_mm": vec_CD["y_local_mm"],
                  "axial_mm": vec_CD["axial_mm"], "radial_mm": vec_CD["radial_mm"],
                  "length_mm": vec_CD["length_mm"]},
            "J": {"x_local_mm": vec_FJ["x_local_mm"], "y_local_mm": vec_FJ["y_local_mm"],
                  "axial_mm": vec_FJ["axial_mm"], "radial_mm": vec_FJ["radial_mm"],
                  "length_mm": vec_FJ["length_mm"]},
            "K": {"x_local_mm": vec_FK["x_local_mm"], "y_local_mm": vec_FK["y_local_mm"],
                  "axial_mm": vec_FK["axial_mm"], "radial_mm": vec_FK["radial_mm"],
                  "length_mm": vec_FK["length_mm"]},
        },
        "all_rod_lengths_mm": extra_rods,
    }

    # ---- Console summary ----
    print(f"image          : {args.image}  ({W}x{H})")
    print(f"scale AB rule  : {scale_ab:.4f} mm/px  "
          f"(AB measured {ab_measured_mm:.3f} mm, rel err {ab_rel_err*100:+.2f}%)")
    print(f"scale IJ rule  : {scale_ij:.4f} mm/px  "
          f"(IJ measured {ij_measured_mm:.3f} mm, rel err {ij_rel_err*100:+.2f}%)")
    print(f"scale AVERAGED : {scale_mm_per_px:.4f} mm/px  "
          f"(ruler split {scale_split_rel*100:+.2f}%)")
    print(f"frame vectors  (length_mm, axial_distal_mm, radial_dorsal_mm):")
    for name, v in result["frame_vectors_mm"].items():
        print(f"  {name}: {v['length_mm']:6.2f} mm   "
              f"x = {v['x_local_mm']:+6.2f}   y = {v['y_local_mm']:+6.2f}   "
              f"angle-to-dorsal = {v['angle_to_dorsal_deg']:+6.1f} deg")
    print(f"B/D/J/K local coords (x=distal, y=dorsal, mm):")
    for name, v in result["point_coords_local_mm"].items():
        print(f"  {name}: x={v['x_local_mm']:+7.2f}  y={v['y_local_mm']:+7.2f}  "
              f"(len {v['length_mm']:.2f} mm)")
    print("other rod lengths (mm):", {k: round(v, 2) for k, v in extra_rods.items()})

    text = json.dumps(result, ensure_ascii=False, indent=2)
    if args.output:
        args.output.write_text(text, encoding="utf-8")
        print(f"\nJSON report    : {args.output}")

    # ---- Overlay ----
    if args.overlay:
        overlay = image.copy()
        bgr = {"blue": (255, 90, 0), "red": (0, 0, 230), "orange": (0, 150, 255)}
        for c, markers in detected.items():
            for idx, m in enumerate(markers):
                cx, cy = int(round(m["cx_px"])), int(round(m["cy_px"]))
                cv2.circle(
                    overlay, (cx, cy), int(round(m["radius_px"])) + 2, bgr[c], 2
                )
                cv2.putText(
                    overlay, f"{c[0]}{idx}", (cx + 6, cy - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, bgr[c], 1, cv2.LINE_AA,
                )
        # Detected -> assigned names.
        for name, (x, y) in points_px.items():
            cv2.putText(
                overlay, name, (int(x) + 8, int(y) + 14),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2, cv2.LINE_AA,
            )
            cv2.putText(
                overlay, name, (int(x) + 8, int(y) + 14),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA,
            )
        # Joint line C -> F.
        pC = tuple(int(round(v)) for v in points_px["C"])
        pF = tuple(int(round(v)) for v in points_px["F"])
        cv2.line(overlay, pC, pF, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.line(overlay, pC, pF, (0, 0, 0), 1, cv2.LINE_AA)
        # Frame vectors with axial (white) + radial (yellow) components.
        vec_specs = [
            ("CB", "C", "B", (0, 255, 255)),
            ("CD", "C", "D", (0, 200, 255)),
            ("FJ", "F", "J", (0, 255, 0)),
            ("FK", "F", "K", (0, 200, 0)),
        ]
        for name, c, p, col in vec_specs:
            centre = points_px[c]
            tip = points_px[p]
            tip_px = tuple(int(round(v)) for v in tip)
            centre_px = tuple(int(round(v)) for v in centre)
            # Full vector.
            cv2.arrowedLine(overlay, centre_px, tip_px, col, 2, cv2.LINE_AA, tipLength=0.05)
            # Decomposition: axial projection on distal axis, radial on dorsal.
            v = result["frame_vectors_mm"][name]
            axial_px = v["axial_px"]
            radial_px = v["radial_px"]
            axial_end = centre + axial_px * distal_hat
            radial_end = centre + radial_px * dorsal_hat
            ax = tuple(int(round(x)) for x in axial_end)
            rd = tuple(int(round(x)) for x in radial_end)
            cv2.line(overlay, centre_px, ax, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.line(overlay, centre_px, rd, (0, 255, 255), 1, cv2.LINE_AA)
            cv2.line(overlay, ax, tip_px, (200, 200, 200), 1, cv2.LINE_AA)
            label = f"{name} {v['length_mm']:.1f}mm"
            cv2.putText(
                overlay, label, (tip_px[0] + 8, tip_px[1] - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA,
            )
        # Legend in the top-left corner.
        legend_lines = [
            f"scale avg {scale_mm_per_px:.4f} mm/px",
            f"AB {ab_rel_err*100:+.1f}%  IJ {ij_rel_err*100:+.1f}%  split {scale_split_rel*100:+.1f}%",
            "frame vec  | axial(white) + radial(yellow)",
        ]
        for i, line in enumerate(legend_lines):
            cv2.putText(
                overlay, line, (10, 22 + 20 * i),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2, cv2.LINE_AA,
            )
            cv2.putText(
                overlay, line, (10, 22 + 20 * i),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA,
            )
        cv2.imwrite(str(args.overlay), overlay)
        print(f"overlay PNG    : {args.overlay}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
