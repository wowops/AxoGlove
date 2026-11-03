"""
Generate three animated GIFs that show the MCP and PIP four-bar linkages
driving the same horizontal finger from home (q = 0) to the target ROM.

  Layout (home pose, units = mm, fingertip along +x, palm along -y):
      MCP:  F = (0, 0)     -- MCP joint (= finger root)
            K = (0, 25)    -- MCP input pivot (motor hinge, dorsal side)
            J             -- moving pin on the proximal phalanx
            I             -- floating node
            L = (17.93, 0) -- distal end of proximal phalanx = PIP joint = C
      PIP:  C = L          -- PIP joint (shared with L)
            D = (C.x-3, 15) -- PIP input pivot (dorsal, slightly proximal)
            B             -- moving pin on the distal phalanx (fingertip)
            A             -- floating node
            E = C + (25, 0) -- fingertip

  Angle convention (matches modelling paper):
      q > 0 = clockwise flexion (finger curls toward the palm)
      phi = angle between the input link (KI / DA) and the vertical
            upward reference (+y) at S, positive in the clockwise
            (toward +x) direction.
              phi = atan2( A_x - S_x ,  A_y - S_y )
      The output bone direction is theta_FL = -q_MCP  (mirrors the
      modelling frame which used theta_FL = 180 - q).

  Outputs (saved to the package's paper_work/modelling/revised/):
      anim_mcp_flexion.gif        120 frames, q_MCP sweeps  0 ->  73 deg
      anim_pip_flexion.gif        120 frames, q_PIP sweeps  0 ->  86 deg
      anim_mcp_compact_flexion.gif 120 frames, q_MCP sweeps 0 -> 73 deg
                                   with the transmission-checked most
                                   compact design (L_IK=16.50, L_JI=29.00)

The 'mode' argument controls which joint moves and which labels are drawn:
  mode = 'mcp'         : move MCP, show only phi_MCP and q_MCP
  mode = 'pip'         : move PIP, show only phi_PIP and q_PIP
  mode = 'mcp_compact' : same as 'mcp' but with the compact MCP design
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np


# ------------------------------------------------------------------ style
C_LINK_B   = "#2166ac"   # blue   = output bone (proximal phalanx / distal phalanx)
C_LINK_A   = "#5b3a8a"   # purple = input crank (rod a)
C_LINK_BB  = "#d97a3a"   # orange = floating link (rod b)
C_BONE     = "#a07a52"   # bone tan
C_BONE_EDGE = "#3a2a1a"
C_GROUND   = "#7f7f7f"
C_PIN      = "#c0392b"
C_ARC_MCP  = "#1b7837"   # green  = MCP angle arcs
C_ARC_PIP  = "#e08214"   # orange = PIP angle arcs
C_TEXT     = "#222222"

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 10,
    "axes.titlesize": 11,
})


# ------------------------------------------------------------------ geometry
# Defaults (theoretical / design-drawing values).  These are overridden below
# if a measured installation JSON is present alongside this script.
# MCP (F-K-I-J)
F = np.array([0.0, 0.0])
K = np.array([0.0, 25.0])
L_FL = 17.93
L_LJ = 17.00
P0_MAG_MCP = math.hypot(L_FL, L_LJ)  # |p0| = 24.708 mm  (zero-pose output-pin radius, MCP)
L = np.array([L_FL, 0.0])             # = C (PIP joint)
# Two MCP designs: best transmission quality and transmission-checked compact
L_IK, L_JI = 23.50, 23.75
L_IK_C, L_JI_C = 16.50, 29.00

# PIP (D-A-B-C)
L_CG = 6.50
L_BG = 14.00
P0_MAG_PIP = math.hypot(L_CG, L_BG)  # |p0| = 15.4353 mm  (zero-pose output-pin radius, PIP)
PIN0_DEG_PIP = math.degrees(math.atan2(L_BG, L_CG))  # phi0 = 65.10 deg  (zero-pose pin angle, PIP)
# adopted design = best transmission quality over the full ROM
# (keep in sync with ADOPTED in linkage_unified_optimization.py)
L_AD = 14.25
L_AB = 14.50
# reference design = hand-picked parameters in linkss3.4.py
L_AD_REF, L_AB_REF = 13.87, 13.79
D_OFFSET = np.array([-3.0, 15.0])     # D relative to C, dorsal + slightly prox
L_CE = 25.0

# ------------------------------------------------------------------ install loader
# If cali/measured_installation.json exists, override the installation
# constants (motor pivots and zero-pose output pins) with the measured values.
# This keeps the GIFs in lock-step with the optimisation code that consumes
# the same JSON.  If optimisation has already been run, also override the
# adopted link lengths with the grid-search optimum.
_THIS_DIR = Path(__file__).resolve().parent
_MEAS_PATH = _THIS_DIR / "cali" / "measured_installation.json"
_RES_PATH = _THIS_DIR / "optimization_unified_results.json"
if _MEAS_PATH.exists():
    _meas = json.loads(_MEAS_PATH.read_text(encoding="utf-8"))
    _ic = _meas["installation_constants"]
    K = np.array(_ic["MCP_s_mm"],  dtype=float)        # MCP motor pivot K - F
    L_FL, L_LJ = (float(v) for v in _ic["MCP_p0_mm"]) # MCP zero-pose pin J - F
    D_OFFSET = np.array(_ic["PIP_s_mm"], dtype=float) # PIP motor pivot D - C
    L_CG, L_BG = (float(v) for v in _ic["PIP_p0_mm"]) # PIP zero-pose pin B - C
    P0_MAG_MCP = math.hypot(L_FL, L_LJ)
    P0_MAG_PIP = math.hypot(L_CG, L_BG)
    PIN0_DEG_PIP = math.degrees(math.atan2(L_BG, L_CG))
    L = np.array([L_FL, 0.0])
    print(f"# animate_linkage: installation loaded from {_MEAS_PATH.name}")
    print(f"#   K={tuple(K.round(3))}  J-F=({L_FL:.3f}, {L_LJ:.3f})")
    print(f"#   D-C={tuple(D_OFFSET.round(3))}  B-C=({L_CG:.3f}, {L_BG:.3f})")
else:
    print("# animate_linkage: using design-drawing installation (no measured JSON found)")

if _RES_PATH.exists():
    _res = json.loads(_RES_PATH.read_text(encoding="utf-8"))
    for _name, _a_name, _b_name in (("MCP", "L_IK", "L_JI"),
                                    ("PIP", "L_AD", "L_AB")):
        if _name in _res and "best_tq" in _res[_name] and _res[_name]["best_tq"]:
            _bt = _res[_name]["best_tq"]
            if _name == "MCP":
                L_IK, L_JI = float(_bt["a"]), float(_bt["b"])
            else:
                L_AD, L_AB = float(_bt["a"]), float(_bt["b"])
    print(f"# animate_linkage: adopted links loaded from {_RES_PATH.name}")
    print(f"#   MCP (L_IK, L_JI) = ({L_IK:.2f}, {L_JI:.2f})")
    print(f"#   PIP (L_AD, L_AB) = ({L_AD:.2f}, {L_AB:.2f})")
else:
    print("# animate_linkage: using design-drawing adopted links (no results JSON)")


# ------------------------------------------------------------------ kinematics
def solve_pin(O, R, p0_deg, q_flex):
    """Output pin at flexion q>0.  theta_P = p0 - q  (CW flexion)."""
    ang = math.radians(p0_deg - q_flex)
    return O + R * np.array([math.cos(ang), math.sin(ang)])


def solve_floating(S, pin, a, b, prefer="upper"):
    """Floating node A:  |S-A|=a, |A-pin|=b."""
    sx, sy = S
    px, py = pin
    dx, dy = px - sx, py - sy
    d = math.hypot(dx, dy)
    if d > a + b + 1e-9 or d < abs(a - b) - 1e-9:
        return None
    if d < 1e-9:
        return np.array([sx, sy + a])
    t = (a * a - b * b + d * d) / (2 * d)
    h2 = a * a - t * t
    h = math.sqrt(max(h2, 0.0))
    ex, ey = dx / d, dy / d
    fx, fy = sx + t * ex, sy + t * ey
    c1 = np.array([fx + h * ey, fy - h * ex])   # perpendicular: +h*(+ey, -ex)
    c2 = np.array([fx - h * ey, fy + h * ex])
    if prefer == "upper":
        return c1 if c1[1] >= c2[1] else c2
    return c1 if c1[1] < c2[1] else c2


def phi_from_vertical(S, I):
    """phi = atan2(dx, dy), degrees.  0 = rod straight up; +x = positive."""
    return math.degrees(math.atan2(I[0] - S[0], I[1] - S[1]))


# ------------------------------------------------------------------ drawing
def draw_finger(ax, q_mcp: float, q_pip: float, mode: str,
                l_ik: float, l_ji: float,
                l_ad: float, l_ab: float) -> list:
    """
    q_mcp, q_pip : flexion angles in degrees (positive = clockwise curl).
    mode         : 'mcp' | 'pip' | 'mcp_compact' -- controls which angles
                   and which labels are shown.
    """
    artists = []

    # ---- proximal phalanx at q_mcp (CW rotation => theta = -q) ----
    bone_ang = math.radians(-q_mcp)
    ca, sa = math.cos(bone_ang), math.sin(bone_ang)
    Rmat = np.array([[ca, -sa], [sa, ca]])
    L_pos = F + Rmat @ np.array([L_FL, 0.0])
    J_pos = L_pos + Rmat @ np.array([0.0, L_LJ])

    # ---- distal phalanx at (q_mcp + q_pip) ----
    distal_ang = math.radians(-(q_mcp + q_pip))
    ca2, sa2 = math.cos(distal_ang), math.sin(distal_ang)
    Rmat2 = np.array([[ca2, -sa2], [sa2, ca2]])
    B_pos = L_pos + Rmat2 @ np.array([L_CG, L_BG])
    E_pos = L_pos + Rmat2 @ np.array([L_CE, 0.0])

    # ---- draw proximal phalanx body ----
    bone_w = 8.0
    bone_vec = L_pos - F
    bone_u = bone_vec / math.hypot(*bone_vec)
    bone_perp = np.array([-bone_u[1], bone_u[0]])
    bp = np.array([
        F + bone_perp * (bone_w / 2),
        F - bone_perp * (bone_w / 2),
        L_pos - bone_perp * (bone_w / 2),
        L_pos + bone_perp * (bone_w / 2),
    ])
    artists.append(plt.Polygon(bp, closed=True, facecolor=C_BONE,
                               edgecolor=C_BONE_EDGE, lw=1.2,
                               alpha=0.95, zorder=2))
    ax.add_patch(artists[-1])

    # ---- J pin arm (dorsal tab at L, in bone local frame) ----
    arm_w = 2.0
    arm_local = np.array([
        [L_FL - arm_w / 2, bone_w / 2],
        [L_FL - arm_w / 2, L_LJ - arm_w / 2],
        [L_FL + arm_w / 2, L_LJ - arm_w / 2],
        [L_FL + arm_w / 2, bone_w / 2],
    ])
    arm_pts = np.array([F + Rmat @ p for p in arm_local])
    artists.append(plt.Polygon(arm_pts, closed=True, facecolor=C_BONE,
                               edgecolor=C_BONE_EDGE, lw=1.0,
                               alpha=0.95, zorder=2))
    ax.add_patch(artists[-1])

    # ---- draw distal phalanx body ----
    d_w = 7.0
    dp_local = np.array([
        [0, d_w / 2],
        [0, -d_w / 2],
        [L_CE, -d_w / 2],
        [L_CE, d_w / 2],
    ])
    dp_pts = np.array([L_pos + Rmat2 @ p for p in dp_local])
    artists.append(plt.Polygon(dp_pts, closed=True, facecolor=C_BONE,
                               edgecolor=C_BONE_EDGE, lw=1.2,
                               alpha=0.95, zorder=2))
    ax.add_patch(artists[-1])

    # ---- B pin arm (dorsal tab at L_CG) ----
    arm_b_local = np.array([
        [L_CG - arm_w / 2, d_w / 2],
        [L_CG - arm_w / 2, d_w / 2 + L_BG - arm_w / 2],
        [L_CG + arm_w / 2, d_w / 2 + L_BG - arm_w / 2],
        [L_CG + arm_w / 2, d_w / 2],
    ])
    arm_b_pts = np.array([L_pos + Rmat2 @ p for p in arm_b_local])
    artists.append(plt.Polygon(arm_b_pts, closed=True, facecolor=C_BONE,
                               edgecolor=C_BONE_EDGE, lw=1.0,
                               alpha=0.95, zorder=2))
    ax.add_patch(artists[-1])

    # ---- solve both linkages ----
    I_pos = solve_floating(K, J_pos, l_ik, l_ji, prefer="upper")
    # D rides on the proximal phalanx fixture; its offset is relative to C
    # (= distal end of the proximal phalanx), and the whole assembly rotates
    # with the proximal bone.
    D_world = L_pos + Rmat @ D_OFFSET
    A_pos = solve_floating(D_world, B_pos, l_ad, l_ab, prefer="upper")

    # ---- MCP rod a (K->I) and rod b (I->J) ----
    if I_pos is not None:
        artists.append(ax.plot([K[0], I_pos[0]], [K[1], I_pos[1]],
                               color=C_LINK_A, lw=3.0, solid_capstyle="round",
                               zorder=4)[0])
        artists.append(ax.plot([I_pos[0], J_pos[0]], [I_pos[1], J_pos[1]],
                               color=C_LINK_BB, lw=7.5, solid_capstyle="round",
                               zorder=4)[0])
        artists.append(ax.plot(I_pos[0], I_pos[1], "o", color=C_PIN,
                               markersize=8, markeredgecolor="white",
                               markeredgewidth=1.4, zorder=6)[0])
        artists.append(ax.text(I_pos[0] + 1.8, I_pos[1] + 1.8, "I",
                               fontsize=13, fontweight="bold", color=C_TEXT,
                               zorder=7))

    # ---- PIP rod a (D_world->A) and rod b (A->B) ----
    if A_pos is not None:
        artists.append(ax.plot([D_world[0], A_pos[0]],
                               [D_world[1], A_pos[1]],
                               color=C_LINK_A, lw=3.0, solid_capstyle="round",
                               zorder=4)[0])
        artists.append(ax.plot([A_pos[0], B_pos[0]],
                               [A_pos[1], B_pos[1]],
                               color=C_LINK_BB, lw=7.5, solid_capstyle="round",
                               zorder=4)[0])
        artists.append(ax.plot(A_pos[0], A_pos[1], "o", color=C_PIN,
                               markersize=8, markeredgecolor="white",
                               markeredgewidth=1.4, zorder=6)[0])
        artists.append(ax.text(A_pos[0] + 1.8, A_pos[1] + 1.8, "A",
                               fontsize=13, fontweight="bold", color=C_TEXT,
                               zorder=7))

    # ---- ground fixture posts (K and D_world) ----
    for S in (K, D_world):
        artists.append(patches.Rectangle((S[0] - 1.6, S[1] - 1.2), 3.2, 6.0,
                                         facecolor="#5a5a5a", edgecolor="none",
                                         alpha=0.55, zorder=1))
        ax.add_patch(artists[-1])

    # ---- pin joints ----
    pin_specs = [
        (F[0],     F[1],     "F",   -2.0, -3.0, "right", "top"),
        (K[0],     K[1],     "K",   -2.0,  1.6, "right", "bottom"),
        (L_pos[0], L_pos[1], "L",   -2.0,  3.5, "right", "bottom"),
        (D_world[0], D_world[1], "D", 2.0,  1.6, "left",  "bottom"),
        (E_pos[0], E_pos[1], "E",    0.0, -3.0, "center", "top"),
        (J_pos[0], J_pos[1], "J",    2.0,  1.0, "left",  "bottom"),
        (B_pos[0], B_pos[1], "B",    2.0,  1.0, "left",  "bottom"),
    ]
    for (x, y, name, dx, dy, ha, va) in pin_specs:
        artists.append(ax.plot(x, y, "o", color=C_PIN, markersize=9,
                               markeredgecolor="white", markeredgewidth=1.4,
                               zorder=7)[0])
        artists.append(ax.text(x + dx, y + dy, name, fontsize=14,
                               fontweight="bold", color=C_TEXT, zorder=8,
                               ha=ha, va=va))

    # ===================================================================
    # Angle arcs -- only draw the joint we are currently animating
    # ===================================================================
    show_mcp = mode in ("mcp", "mcp_compact")
    show_pip = mode == "pip"

    # ---------------- MCP phi (input) and q (output) -----------------
    if show_mcp and I_pos is not None:
        phi_mcp = phi_from_vertical(K, I_pos)
        r = 12.0
        # vertical reference (dashed) at K, pointing straight up (+y)
        artists.append(ax.plot([K[0], K[0]], [K[1], K[1] + r * 1.3],
                               color=C_ARC_MCP, lw=1.2, ls=":", alpha=0.55,
                               zorder=3)[0])
        # rod direction (solid) at K, pointing to I
        artists.append(ax.plot([K[0], I_pos[0]], [K[1], I_pos[1]],
                               color=C_ARC_MCP, lw=1.2, ls=":", alpha=0.55,
                               zorder=3)[0])
        # arc sweeping CW from +y (world angle 90) to rod direction
        # world angle of rod = atan2(Iy-Ky, Ix-Kx)   <-- regular atan2
        rod_ang = math.atan2(I_pos[1] - K[1], I_pos[0] - K[0])
        th = np.linspace(math.pi / 2, rod_ang, 40)
        artists.append(ax.plot(K[0] + r * np.cos(th),
                               K[1] + r * np.sin(th),
                               color=C_ARC_MCP, lw=2.8, solid_capstyle="round",
                               zorder=3)[0])
        # label
        mid = 0.5 * (math.pi / 2 + rod_ang)
        lx, ly = K[0] + (r + 4.5) * math.cos(mid), K[1] + (r + 4.5) * math.sin(mid)
        artists.append(ax.text(lx, ly, r"$\varphi_{\rm MCP}$",
                               color=C_ARC_MCP, fontsize=13, fontweight="bold",
                               ha="center", va="center", zorder=9,
                               bbox=dict(boxstyle="round,pad=0.25",
                                         facecolor="white", edgecolor="none",
                                         alpha=0.95)))

        # q arc at F: from +x reference to current bone direction
        r = 12.0
        artists.append(ax.plot([F[0], F[0] + r * 1.3],
                               [F[1], F[1]],
                               color=C_ARC_MCP, lw=1.2, ls=":", alpha=0.55,
                               zorder=3)[0])
        bone_world_ang = math.atan2(L_pos[1] - F[1], L_pos[0] - F[0])
        th = np.linspace(0.0, bone_world_ang, 40)
        artists.append(ax.plot(F[0] + r * np.cos(th),
                               F[1] + r * np.sin(th),
                               color=C_ARC_MCP, lw=2.8, solid_capstyle="round",
                               zorder=3)[0])
        mid = 0.5 * bone_world_ang
        lx, ly = F[0] + (r + 4.5) * math.cos(mid), F[1] + (r + 4.5) * math.sin(mid)
        artists.append(ax.text(lx, ly, r"$q_{\rm MCP}$",
                               color=C_ARC_MCP, fontsize=13, fontweight="bold",
                               ha="center", va="center", zorder=9,
                               bbox=dict(boxstyle="round,pad=0.25",
                                         facecolor="white", edgecolor="none",
                                         alpha=0.95)))

    # ---------------- PIP phi (input) and q (output) -----------------
    if show_pip and A_pos is not None:
        phi_pip = phi_from_vertical(D_world, A_pos)
        r = 8.5
        # vertical reference (dashed) at D_world, pointing straight up
        artists.append(ax.plot([D_world[0], D_world[0]],
                               [D_world[1], D_world[1] + r * 1.3],
                               color=C_ARC_PIP, lw=1.2, ls=":", alpha=0.55,
                               zorder=3)[0])
        rod_ang = math.atan2(A_pos[1] - D_world[1], A_pos[0] - D_world[0])
        th = np.linspace(math.pi / 2, rod_ang, 40)
        artists.append(ax.plot(D_world[0] + r * np.cos(th),
                               D_world[1] + r * np.sin(th),
                               color=C_ARC_PIP, lw=2.4, solid_capstyle="round",
                               zorder=3)[0])
        mid = 0.5 * (math.pi / 2 + rod_ang)
        lx, ly = (D_world[0] + (r + 4.0) * math.cos(mid),
                  D_world[1] + (r + 4.0) * math.sin(mid))
        artists.append(ax.text(lx, ly, r"$\varphi_{\rm PIP}$",
                               color=C_ARC_PIP, fontsize=12, fontweight="bold",
                               ha="center", va="center", zorder=9,
                               bbox=dict(boxstyle="round,pad=0.25",
                                         facecolor="white", edgecolor="none",
                                         alpha=0.95)))

        # q arc at C = L_pos: from current proximal bone direction to distal
        r = 8.5
        prox_world_ang = math.atan2(L_pos[1] - F[1], L_pos[0] - F[0])
        dist_world_ang = math.atan2(E_pos[1] - L_pos[1], E_pos[0] - L_pos[0])
        # dashed reference along proximal bone
        artists.append(ax.plot([L_pos[0],
                                L_pos[0] + r * 1.4 * math.cos(prox_world_ang)],
                               [L_pos[1],
                                L_pos[1] + r * 1.4 * math.sin(prox_world_ang)],
                               color=C_ARC_PIP, lw=1.2, ls=":", alpha=0.55,
                               zorder=3)[0])
        th = np.linspace(prox_world_ang, dist_world_ang, 40)
        artists.append(ax.plot(L_pos[0] + r * np.cos(th),
                               L_pos[1] + r * np.sin(th),
                               color=C_ARC_PIP, lw=2.4, solid_capstyle="round",
                               zorder=3)[0])
        mid = 0.5 * (prox_world_ang + dist_world_ang)
        lx, ly = (L_pos[0] + (r + 4.0) * math.cos(mid),
                  L_pos[1] + (r + 4.0) * math.sin(mid))
        artists.append(ax.text(lx, ly, r"$q_{\rm PIP}$",
                               color=C_ARC_PIP, fontsize=12, fontweight="bold",
                               ha="center", va="center", zorder=9,
                               bbox=dict(boxstyle="round,pad=0.25",
                                         facecolor="white", edgecolor="none",
                                         alpha=0.95)))

    # ===================================================================
    # Title bar -- show only the active joint's two angles
    # ===================================================================
    if show_mcp and I_pos is not None:
        title = ax.text(0.5, 0.965,
                        rf"$\varphi_{{\rm MCP}}$ = {phi_from_vertical(K, I_pos):+6.1f}°      "
                        rf"$q_{{\rm MCP}}$ = {q_mcp:+6.1f}°",
                        transform=ax.transAxes, fontsize=14, fontweight="bold",
                        ha="center", va="top", color=C_TEXT,
                        bbox=dict(boxstyle="round,pad=0.5",
                                  facecolor="white", edgecolor=C_GROUND,
                                  alpha=0.9), zorder=10)
    elif show_pip and A_pos is not None:
        title = ax.text(0.5, 0.965,
                        rf"$\varphi_{{\rm PIP}}$ = {phi_from_vertical(D_world, A_pos):+6.1f}°      "
                        rf"$q_{{\rm PIP}}$ = {q_pip:+6.1f}°",
                        transform=ax.transAxes, fontsize=14, fontweight="bold",
                        ha="center", va="top", color=C_TEXT,
                        bbox=dict(boxstyle="round,pad=0.5",
                                  facecolor="white", edgecolor=C_GROUND,
                                  alpha=0.9), zorder=10)
    else:
        title = ax.text(0.5, 0.965, "", transform=ax.transAxes, zorder=10)
    artists.append(title)

    return artists


# ------------------------------------------------------------------ driver
def make_animation(out_path: Path, n_frames: int, mode: str):
    """
    mode = 'mcp' | 'mcp_compact' : q_mcp 0 -> 73, q_pip = 0
    mode = 'pip'                : q_pip 0 -> 86, q_mcp = 0
    """
    if mode in ("mcp", "mcp_compact"):
        q_mcp_max, q_pip_max = 73.0, 0.0
        l_ik, l_ji, l_ad, l_ab = (
            (L_IK_C, L_JI_C, L_AD, L_AB) if mode == "mcp_compact"
            else (L_IK, L_JI, L_AD, L_AB)
        )
    elif mode == "pip":
        q_mcp_max, q_pip_max = 0.0, 86.0
        l_ik, l_ji, l_ad, l_ab = L_IK, L_JI, L_AD, L_AB
    else:
        raise ValueError(mode)

    fig, ax = plt.subplots(figsize=(10.0, 6.5))
    ax.set_xlim(-22, 65)
    ax.set_ylim(-50, 65)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for s in ax.spines.values():
        s.set_visible(False)
    ax.grid(True, color="#dddddd", lw=0.5, alpha=0.6, zorder=0)
    ax.set_axisbelow(True)

    def frame(i):
        t = i / (n_frames - 1)
        s = 0.5 - 0.5 * math.cos(math.pi * t)        # ease-in-out
        q_mcp = s * q_mcp_max
        q_pip = s * q_pip_max
        for coll in (ax.patches, ax.lines, ax.texts):
            for a in coll:
                a.remove()
        return draw_finger(ax, q_mcp, q_pip, mode, l_ik, l_ji, l_ad, l_ab)

    anim = FuncAnimation(fig, frame, frames=n_frames, blit=False, interval=40)
    anim.save(out_path, writer=PillowWriter(fps=25))
    plt.close(fig)
    print(f"Saved {out_path}  ({n_frames} frames, mode={mode})")


# ------------------------------------------------------------------ main
if __name__ == "__main__":
    package_root = Path(__file__).resolve().parents[3]
    out_dir = package_root / "paper_work" / "modelling" / "revised"
    make_animation(out_dir / "anim_mcp_flexion.gif",         n_frames=120, mode="mcp")
    make_animation(out_dir / "anim_pip_flexion.gif",         n_frames=120, mode="pip")
    # The 'compact' MCP design (L_IK, L_JI) = (16.5, 29) is only feasible for
    # the original (theoretical) installation.  Under the measured
    # installation the motor pivot K is further from F, so d_max grows and
    # a+b = 45.5 mm can no longer span the full ROM.  Skip the animation
    # if the compact design is not assemblable over the target ROM.
    def _mcp_feasible(a, b, q_rom_deg=73.0):
        # d(q) = |p(q) - K|, p(q) = R(-q) p0_MCP  (q in degrees)
        ang = np.radians(np.linspace(0, q_rom_deg, 121))
        ca, sa = np.cos(ang), np.sin(ang)
        px =  L_FL * ca + L_LJ * sa
        py =  L_LJ * ca - L_FL * sa
        d  = np.hypot(px - K[0], py - K[1])
        return (d.min() >= abs(a - b) - 1e-6) and (d.max() <= a + b + 1e-6)
    if _mcp_feasible(L_IK_C, L_JI_C):
        make_animation(out_dir / "anim_mcp_compact_flexion.gif",
                       n_frames=120, mode="mcp_compact")
    else:
        print(f"# mcp_compact skipped: (L_IK_C, L_JI_C) = "
              f"({L_IK_C}, {L_JI_C}) is not assemblable over 0-73 deg "
              f"under the measured installation (K = {tuple(K.round(3))}).")
