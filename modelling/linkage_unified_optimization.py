# -*- coding: utf-8 -*-
"""
Exo-glove - Unified linkage parameter synthesis
===============================================
Two planar four-bar linkages, identical topology, identical synthesis method.

    MCP mechanism  F-K-I-J    design variables: L_IK (a), L_JI (b)
    PIP mechanism  D-A-B-C    design variables: L_AD (a), L_AB (b)

Unified four-bar roles
----------------------
    O : fixed joint centre          (F for MCP, C for PIP)  -- origin
    s : fixed actuator pivot        (K for MCP, D for PIP)
    P : output pin, at p0 in the zero pose, rotates about O with q (J/B)
    A : coupler point               (I for MCP, A for PIP)
    a : input link  |s-A|           (L_IK / L_AD)   <- design variable
    b : coupler     |A-P|           (L_JI / L_AB)   <- design variable
    p0 (zero-pose output pin) and s (actuator pivot) are INSTALLATION
    CONSTANTS;  R = |p0| is the output arm length.

Kinematic model (minimised, paper version)
------------------------------------------
    Local frame at O: +x = finger extension, +y = dorsal; q = 0 straight,
    q > 0 clockwise flexion toward the palm.
        p(q) = R(-q) p0 = [x0 cos q + y0 sin q ; y0 cos q - x0 sin q]
        d(q) = |p(q) - s|                       (diagonal s-P)
        gamma(q) = arccos((a^2 + b^2 - d^2)/(2 a b))   (inner angle at A)
        phi(q) = atan2(p_x - s_x, p_y - s_y)           (from +y, clockwise)
                 - arccos((a^2 + d^2 - b^2)/(2 a d))    [outer branch]
    q(phi) obtained by monotone numerical inversion of phi(q).

Synthesis method (identical for both mechanisms)
------------------------------------------------
    Step 1  Analytic seed by extreme-position (dead-centre) synthesis:
            the coupler chain A-S-P can span distances d = |S-P| only within
            [|b-a|, a+b]; matching the two extremes of d(q) over the target
            ROM gives   a* = (d_max - d_min)/2 ,  b* = (d_max + d_min)/2 .
    Step 2  Grid search around the seed subject to
            C1 assemblability   |b-a| <= d(q) <= a+b  for all q in [0, q_rom]
            C2 no singularity   gamma(q) in [gamma_lo, gamma_hi]
            C3 monotone input   phi(q) strictly monotone (bijective drive)
    Objective: maximise the end-to-end transmission quality
               T(a,b) = min_{q in [0,q_rom]} min(gamma(q), 180 - gamma(q)).

Outputs
-------
    mcp_pip_parameter_search.png / .pdf    design-space search (2 panels)
    mcp_pip_io_rom.png / .pdf              input-output flexion curves (2 panels)
    optimization_unified_summary.txt       all numbers quoted in the manuscript
    optimization_unified_results.json      machine-readable results
"""

import os
import json
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator

# ----------------------------------------------------------------------------
# Style (ICRA academic: thin lines, light background, no top/right spines)
# ----------------------------------------------------------------------------
plt.rcParams.update({
    'font.family': 'serif',
    'font.serif': ['Times New Roman', 'DejaVu Serif'],
    'mathtext.fontset': 'stix',
    'font.size': 9.5,
    'axes.linewidth': 0.8,
    'axes.labelsize': 10.5,
    'axes.titlesize': 11,
    'xtick.labelsize': 9,
    'ytick.labelsize': 9,
    'legend.fontsize': 8.5,
    'legend.frameon': False,
    'figure.dpi': 150,
    'savefig.dpi': 300,
    'savefig.bbox': 'tight',
})

C_MCP = '#2166ac'    # blue   - MCP
C_PIP = '#1b7837'    # green  - PIP
C_ACC = '#c51b1d'    # red    - emphasis / optimal
C_GREY = '#7f7f7f'   # grey   - mechanism / reference
C_BAND = '#1b7837'   # ROM band

OUT_DIR = os.path.dirname(os.path.abspath(__file__))

# ----------------------------------------------------------------------------
# Installation constants (pre-determined; NOT design variables)
# ----------------------------------------------------------------------------
# --- MCP mechanism F-K-I-J  (minimal p0 + s parameterisation) ---------------
# Installation constants from HAND calibration (user-provided, 2026-09-09):
#   raw J (output pin @ q=0) = (16.342, 3.471)   [relative to joint F]
#   raw K (motor fixed pivot) = (0, 8.391)        [relative to joint F]
#   scaled DIRECTLY by 4.2035 mm/unit (uniform).  User frame: +x = LEFT,
#   +y = UP, i.e. +x = distal, +y = dorsal in the schematic (finger drawn
#   pointing left) -- same as the model frame.  NO axis negation (matches
#   the cali3/cali4 sign convention: p0_x > 0 distal, s near-vertical).
MC = dict(
    name='MCP',
    tag='MCP (F-K-I-J)',
    O=np.array([0.0, 0.0]),        # F : MCP joint centre (origin)
    s=np.array([0.0, 35.28]),      # K : motor fixed pivot   (0, 8.391)*4.2035
    p0=np.array([68.70, 14.60]),   # J at q=0  (zero-pose output pin)  (16.342, 3.471)*4.2035
    var_a='L_IK', var_b='L_JI',
    q_rom=73.0,                    # target flexion ROM [deg]
    ref=(19.50, 21.33),            # reference design, index_m2.py
    ref_src='index_m2.py',
    color=C_MCP,
)
# output arm length R = |p0|
MC['R'] = float(np.hypot(*MC['p0']))

# --- PIP mechanism D-A-B-C  (minimal p0 + s parameterisation) ----------------
# Installation constants from HAND calibration (user-provided, 2026-09-09):
#   raw B (output pin @ q=0) = (1.306, 5)       [relative to joint C]
#   raw D (motor fixed pivot) = (-0.723, 2.528)  [relative to joint C]
#   scaled DIRECTLY by 4.2035 mm/unit (uniform); NO axis negation (same
#   frame reasoning as MCP above): B is distal+dorsal of C (p0_x > 0),
#   D is slightly proximal+dorsal (s_x < 0).
PP = dict(
    name='PIP',
    tag='PIP (D-A-B-C)',
    O=np.array([0.0, 0.0]),        # C : PIP joint centre (origin)
    s=np.array([-3.04, 10.63]),    # D : actuator pivot   (-0.723, 2.528)*4.2035
    p0=np.array([5.49, 21.02]),    # B at q=0  (zero-pose output pin)  (1.306, 5)*4.2035
    var_a='L_AD', var_b='L_AB',
    q_rom=86.0,                    # target flexion ROM [deg]  (user-specified)
    ref=(13.87, 13.79),            # reference design, linkss3.4 global optimum
    ref_src='linkss3.4.py',
    color=C_PIP,
)
# output arm length R = |p0|
PP['R'] = float(np.hypot(*PP['p0']))

MECHS = [MC, PP]

# ----------------------------------------------------------------------------
# Optional override: load installation constants from a JSON file so the
# synthesis can be re-run against a measured frame (e.g. from a calibrated
# photo).  Two formats are accepted:
#
#   1. Legacy (MCP/PIP blocks):
#        {"MCP": {"s": [FK_x, FK_y], "p0": [FJ_x, FJ_y]},
#         "PIP": {"s": [CD_x, CD_y], "p0": [CB_x, CB_y]}}
#
#   2. Canonical measurement (extract_installation.py):
#        {"installation_constants": {
#            "MCP_s_mm": [FK_x, FK_y], "MCP_p0_mm": [FJ_x, FJ_y],
#            "PIP_s_mm": [CD_x, CD_y], "PIP_p0_mm": [CB_x, CB_y]}}
#
# Convention: (x, y) = (axial=distal, radial=dorsal) in mm, exactly the
# local-frame coordinates the p0+s parameterisation expects.  Activate with:
#     python linkage_unified_optimization.py --install-from install.json
# ----------------------------------------------------------------------------
_INSTALL_SOURCE = "hard-coded (theoretical)"
_INSTALL_PATH = None
_argv = sys.argv[1:]
for _i, _arg in enumerate(_argv):
    if _arg == "--install-from" and _i + 1 < len(_argv):
        _INSTALL_PATH = _argv[_i + 1]
    elif _arg in ("-h", "--help"):
        print(__doc__); sys.exit(0)
if _INSTALL_PATH is not None:
    _install = json.loads(Path(_INSTALL_PATH).read_text(encoding="utf-8"))
    if "installation_constants" in _install:
        # canonical measurement format
        _ic = _install["installation_constants"]
        MC["s"]  = np.array(_ic["MCP_s_mm"],  dtype=float)
        MC["p0"] = np.array(_ic["MCP_p0_mm"], dtype=float)
        MC["R"]  = float(np.hypot(*MC["p0"]))
        PP["s"]  = np.array(_ic["PIP_s_mm"],  dtype=float)
        PP["p0"] = np.array(_ic["PIP_p0_mm"], dtype=float)
        PP["R"]  = float(np.hypot(*PP["p0"]))
    else:
        # legacy MCP/PIP blocks
        for _name, _mech in (("MCP", MC), ("PIP", PP)):
            _block = _install[_name]
            _mech["s"]  = np.array(_block["s"],  dtype=float)
            _mech["p0"] = np.array(_block["p0"], dtype=float)
            _mech["R"]  = float(np.hypot(*_mech["p0"]))
    _INSTALL_SOURCE = _INSTALL_PATH
    print(f"# installation constants overridden from: {_INSTALL_PATH}")
    print(f"#   MCP: s={tuple(MC['s'])}  p0={tuple(MC['p0'])}  R={MC['R']:.3f}")
    print(f"#   PIP: s={tuple(PP['s'])}  p0={tuple(PP['p0'])}  R={PP['R']:.3f}")

# ----------------------------------------------------------------------------
# ADOPTED design points -- MUST stay in sync with animate_linkage.py (GIFs).
#   MCP : best transmission quality over the full ROM (min(gamma,180-gamma)=49.10 deg)
#   PIP : best transmission quality over the full ROM (min(gamma,180-gamma)=38.80 deg)
# The "reference" curves are the hand-picked parameters used in index_m2.py
# (19.50/21.33) and linkss3.4.py (13.87/13.79); the "most compact" solutions
# (11.75/31.25 and 9.00/18.00) are reported in the results table only -- their
# transmission angle collapses to 6.85 deg / 14.45 deg (next to a dead centre).
# ----------------------------------------------------------------------------
ADOPTED = {
    'MCP': (23.50, 23.75),   # best transmission quality, gamma in [49.10, 130.71]
    'PIP': (14.25, 14.50),   # best transmission quality, gamma in [38.80, 138.75]
}
# hand-picked parameters in the original design scripts (reference curves)
REFERENCE = {
    'MCP': (19.50, 21.33),   # index_m2.py  -- reaches only 63.5 deg
    'PIP': (13.87, 13.79),   # linkss3.4.py -- reaches 91.6 deg
}

# singularity guard + search settings
GAMMA_LO, GAMMA_HI = 5.0, 175.0      # hard guard: no dead-centre (user criterion)
GAMMA_ROBUST = 40.0                  # engineering check: transmission angle >= 40 deg
# Grids chosen to comfortably enclose the feasibility envelope for the
# HAND-calibrated installation constants (2026-09-09, x4.2035).  The
# calibrated MCP frame gives d in [71.7, 102.5] mm (output arm R ~ 70 mm);
# the unconstrained tq-optimum sits near a ~ b ~ 63 mm, so the grid must
# extend past the earlier 4-56 x 4-66 window (which pinned the MCP optimum
# at its boundary).  The PIP frame gives d in [13.4, 28.4] mm.  Step
# 0.25 mm keeps the angular resolution fine (~ 209k nodes).
A_GRID = np.arange(4.0, 72.01, 0.25)
B_GRID = np.arange(4.0, 72.01, 0.25)
N_SCAN = 61          # points per candidate during search
N_FINE = 361         # points for final verification / plotting


# ----------------------------------------------------------------------------
# Geometry (minimised model: p0 + s parameterisation, closed form)
# ----------------------------------------------------------------------------
def pin_position(mech, q_deg):
    """Output pin P(q): rotate the zero-pose pin position p0 clockwise by q.

        p(q) = [x0 cos q + y0 sin q ; y0 cos q - x0 sin q]   (q in degrees)

    verified to reproduce the adopted diagonal / angle values exactly.
    """
    q = np.radians(np.asarray(q_deg, dtype=float))
    x0, y0 = mech['p0']
    px = x0 * np.cos(q) + y0 * np.sin(q)
    py = y0 * np.cos(q) - x0 * np.sin(q)
    return px, py


def couple_distance(mech, q_deg):
    """Diagonal d(q) = |s - P(q)| between actuator pivot and output pin."""
    px, py = pin_position(mech, q_deg)
    return np.hypot(px - mech['s'][0], py - mech['s'][1])


def solve_chain(mech, a, b, q_arr):
    """Forward kinematics for the whole ROM.

    Returns (ok, phi[rad, unwrapped], gamma[deg]).  Uses the closed-form
    outer branch, so no circle intersection / branch tracking is needed:
        d   = |p(q) - s|
        gamma = arccos((a^2 + b^2 - d^2) / (2 a b))           inner angle at A
        phi   = atan2(p_x - s_x, p_y - s_y)
                - arccos((a^2 + d^2 - b^2) / (2 a d))         input angle
    """
    s = mech['s']
    phis, gammas = [], []
    for q in q_arr:
        px, py = pin_position(mech, q)
        dx, dy = px - s[0], py - s[1]
        d = np.hypot(dx, dy)
        gam = np.degrees(np.arccos(
            np.clip((a * a + b * b - d * d) / (2.0 * a * b), -1.0, 1.0)))
        beta = np.degrees(np.arccos(
            np.clip((a * a + d * d - b * b) / (2.0 * a * d), -1.0, 1.0)))
        phi = np.degrees(np.arctan2(dx, dy)) - beta        # atan2(dx, dy)
        phis.append(np.radians(phi))
        gammas.append(gam)
    return True, np.unwrap(np.array(phis)), np.array(gammas)


def evaluate(mech, a, b, n=N_SCAN, glo=GAMMA_LO, ghi=GAMMA_HI):
    """Full constraint check over the target ROM [0, q_rom]."""
    q_arr = np.linspace(0.0, mech['q_rom'], n)
    ok, phi, gamma = solve_chain(mech, a, b, q_arr)
    if not ok:
        return None
    if gamma.min() < glo or gamma.max() > ghi:
        return None
    dphi = np.diff(phi)
    if not (np.all(dphi > 0) or np.all(dphi < 0)):
        return None                      # non-monotone -> not bijectively driven
    return dict(a=float(a), b=float(b),
                gamma_lo=float(gamma.min()), gamma_hi=float(gamma.max()),
                phi_span=float(np.degrees(abs(phi[-1] - phi[0]))),
                monotone=bool(np.all(dphi > 0)))


# ----------------------------------------------------------------------------
# Step 1 - analytic seed (extreme-position synthesis)
# ----------------------------------------------------------------------------
def analytic_seed(mech):
    q_fine = np.linspace(0.0, mech['q_rom'], 721)
    d = couple_distance(mech, q_fine)
    d_min, d_max = float(d.min()), float(d.max())
    return dict(a_star=0.5 * (d_max - d_min),
                b_star=0.5 * (d_max + d_min),
                d_min=d_min, d_max=d_max,
                d_at_zero=float(d[0]), d_at_rom=float(d[-1]))


# ----------------------------------------------------------------------------
# Step 2 - grid search, objective min a
# ----------------------------------------------------------------------------
def grid_search(mech, glo=GAMMA_LO, ghi=GAMMA_HI, track_tq=False):
    seed = analytic_seed(mech)
    d_min, d_max = seed['d_min'], seed['d_max']
    feas = np.zeros((len(A_GRID), len(B_GRID)), dtype=bool)
    # scalar field of the transmission-quality objective min(gamma, 180-gamma),
    # NaN outside the feasible region -- used by the design-space figure.
    tq_field = np.full((len(A_GRID), len(B_GRID)), np.nan) if track_tq else None
    best_tq = None   # single objective: maximise min(gamma, 180-gamma)
    for i, a in enumerate(A_GRID):
        for j, b in enumerate(B_GRID):
            # cheap necessary condition (assemblability over the whole ROM)
            if abs(a - b) > d_min or (a + b) < d_max:
                continue
            res = evaluate(mech, a, b, glo=glo, ghi=ghi)
            if res is None:
                continue
            feas[i, j] = True
            res['tq'] = float(min(res['gamma_lo'], 180.0 - res['gamma_hi']))
            if tq_field is not None:
                tq_field[i, j] = res['tq']
            if best_tq is None or res['tq'] > best_tq['tq'] + 1e-12 or \
               (abs(res['tq'] - best_tq['tq']) < 1e-12 and a < best_tq['a']):
                best_tq = res
    return seed, feas, best_tq, tq_field


def compute_c1_relaxed(mech, n=N_SCAN):
    """C1-feasibility + relaxed transmission-quality scalar over the full grid.

    Relaxed = no singularity guard (C2) and no monotonicity guard (C3), so the
    scalar is defined for *every* C1-feasible cell.  Near the ``a - b = d_min``
    singularity line the relaxed tq collapses to ~0 deg, giving the colour
    wedge its natural dark rim.  Used by the design-space figure to colour the
    entire C1 wedge (the region bounded by the three ROM-feasibility lines)
    without the uncoloured patches seen when C2/C3 failures leave otherwise-
    feasible cells blank.
    """
    seed = analytic_seed(mech)
    d_min, d_max = seed['d_min'], seed['d_max']
    c1_feas = np.zeros((len(A_GRID), len(B_GRID)), dtype=bool)
    tq_relaxed = np.full((len(A_GRID), len(B_GRID)), np.nan)
    q_arr = np.linspace(0.0, mech['q_rom'], n)
    for i, a in enumerate(A_GRID):
        for j, b in enumerate(B_GRID):
            # C1 necessary condition (assemblability over the whole ROM)
            if abs(a - b) > d_min or (a + b) < d_max:
                continue
            c1_feas[i, j] = True
            ok, phi, gamma = solve_chain(mech, a, b, q_arr)
            if not ok:
                continue
            g_lo, g_hi = float(gamma.min()), float(gamma.max())
            tq_relaxed[i, j] = float(min(g_lo, 180.0 - g_hi))
    return c1_feas, tq_relaxed


def max_reachable_q(mech, a, b, q_ceiling=140.0):
    """Largest flexion angle reachable by a given (a, b) pair."""
    q_arr = np.linspace(0.0, q_ceiling, 400)
    lo, hi = 0.0, 0.0
    for q in q_arr:
        ok, phi, gamma = solve_chain(mech, a, b, np.array([q]))
        if not ok or gamma[0] < GAMMA_LO or gamma[0] > GAMMA_HI:
            break
        hi = q
    return hi


# ----------------------------------------------------------------------------
# Run
# ----------------------------------------------------------------------------
results = {}
for mech in MECHS:
    seed, feas, best_tq, tq_field = grid_search(mech, track_tq=True)
    _, feas_r, best_r, _ = grid_search(mech, GAMMA_ROBUST, 180.0 - GAMMA_ROBUST)
    c1_feas, tq_relaxed = compute_c1_relaxed(mech)
    n_feas = int(feas.sum())
    entry = dict(
        tag=mech['tag'],
        install=dict(
            O=mech['O'].tolist(), s=mech['s'].tolist(),
            R=mech['R'], p0=mech['p0'].tolist(),
            base=float(np.hypot(*(mech['s'] - mech['O']))),
        ),
        q_rom=mech['q_rom'],
        var_a=mech['var_a'], var_b=mech['var_b'],
        seed=seed,
        n_feasible=n_feas,
        n_feasible_robust=int(feas_r.sum()),
        n_total=int(feas.size),
        best=best_tq,
        best_tq=best_tq,
        best_robust=best_r,
        feas=feas.tolist(),
        feas_robust=feas_r.tolist(),
        c1_feas=c1_feas.tolist(),
        tq_field=[[None if np.isnan(v) else float(v) for v in row]
                  for row in tq_field],
        tq_relaxed=[[None if np.isnan(v) else float(v) for v in row]
                    for row in tq_relaxed],
    )
    # reference design point: feasibility + reachable ROM
    ra, rb = mech['ref']
    ref_res = evaluate(mech, ra, rb, n=N_FINE)
    ref_q = max_reachable_q(mech, ra, rb)
    entry['reference'] = dict(a=float(ra), b=float(rb), src=mech['ref_src'],
                              feasible=ref_res is not None,
                              reachable_q=float(ref_q),
                              detail=ref_res)
    # final verification of the optimum on a fine grid
    if best_tq is not None:
        entry['best_fine'] = evaluate(mech, best_tq['a'], best_tq['b'], n=N_FINE)
    results[mech['name']] = entry

# ----------------------------------------------------------------------------
# Console / text summary
# ----------------------------------------------------------------------------
lines = []
def emit(s=''):
    print(s)
    lines.append(s)

emit('=' * 78)
emit('Exo-glove - unified linkage parameter synthesis')
emit('=' * 78)
for name in ['MCP', 'PIP']:
    e = results[name]
    m = MC if name == 'MCP' else PP
    emit('')
    emit(f'--- {e["tag"]} ---')
    emit(f'  installation constants (pre-determined)')
    emit(f'    O (joint centre)  = ({e["install"]["O"][0]:.2f}, {e["install"]["O"][1]:.2f})')
    emit(f'    s (actuator pivot)= ({e["install"]["s"][0]:.2f}, {e["install"]["s"][1]:.2f})')
    emit(f'    |O-s| (base)      = {e["install"]["base"]:.4f} mm')
    emit(f'    p0 (pin @ q=0)    = ({e["install"]["p0"][0]:.2f}, {e["install"]["p0"][1]:.2f}) mm')
    emit(f'    R (output arm)    = {e["install"]["R"]:.4f} mm')
    emit(f'  target flexion ROM  = [0, {e["q_rom"]:.0f}] deg')
    emit(f'  design variables    = {e["var_a"]} (a), {e["var_b"]} (b)')
    s = e['seed']
    emit(f'  step 1 analytic seed (extreme-position synthesis)')
    emit(f'    d(q) range over ROM : [{s["d_min"]:.4f}, {s["d_max"]:.4f}] mm')
    emit(f'    a* = {s["a_star"]:.4f} mm,  b* = {s["b_star"]:.4f} mm')
    emit(f'  step 2 grid search    : {e["n_feasible"]} / {e["n_total"]} feasible '
         f'(hard guard)')
    b = e['best']
    if b is None:
        emit('    NO feasible solution found')
    else:
        emit(f'    OPTIMUM (max transmission quality): {e["var_a"]} = {b["a"]:.2f} mm, '
             f'{e["var_b"]} = {b["b"]:.2f} mm')
        emit(f'      inner angle gamma : [{b["gamma_lo"]:.2f}, {b["gamma_hi"]:.2f}] deg')
        emit(f'      input sweep phi   : {b["phi_span"]:.2f} deg')
        bf = e.get('best_fine')
        if bf:
            emit(f'      fine re-check     : gamma [{bf["gamma_lo"]:.2f}, '
                 f'{bf["gamma_hi"]:.2f}], phi span {bf["phi_span"]:.2f} deg')
    br = e['best_robust']
    emit(f'  engineering check (transmission angle >= {GAMMA_ROBUST:.0f} deg): '
         f'{e["n_feasible_robust"]} / {e["n_total"]} feasible')
    if br is None:
        emit('    NO solution satisfies the transmission-angle check')
    else:
        emit(f'    ROBUST (min a)      : {e["var_a"]} = {br["a"]:.2f} mm, '
             f'{e["var_b"]} = {br["b"]:.2f} mm')
        emit(f'      inner angle gamma : [{br["gamma_lo"]:.2f}, {br["gamma_hi"]:.2f}] deg')
        emit(f'      input sweep phi   : {br["phi_span"]:.2f} deg')
    tq = e['best_tq']
    if tq is not None:
        emit(f'  best attainable transmission quality over the full ROM:')
        emit(f'      min(gamma, 180-gamma) = {tq["tq"]:.2f} deg  at '
             f'{e["var_a"]}={tq["a"]:.2f} mm, {e["var_b"]}={tq["b"]:.2f} mm')
        emit(f'      (gamma range [{tq["gamma_lo"]:.2f}, {tq["gamma_hi"]:.2f}] deg, '
             f'phi span {tq["phi_span"]:.2f} deg)')
    r = e['reference']
    emit(f'  reference point ({r["src"]}) : {e["var_a"]} = {r["a"]:.2f}, '
         f'{e["var_b"]} = {r["b"]:.2f} mm')
    emit(f'      covers full target ROM : {"YES" if r["feasible"] else "NO"}')
    emit(f'      max reachable flexion  : {r["reachable_q"]:.1f} deg '
         f'(target {e["q_rom"]:.0f} deg)')
    if r['detail'] is not None:
        rd = r['detail']
        emit(f'      inner angle gamma     : [{rd["gamma_lo"]:.2f}, '
             f'{rd["gamma_hi"]:.2f}] deg')

with open(os.path.join(OUT_DIR, 'optimization_unified_summary.txt'), 'w',
          encoding='utf-8') as f:
    f.write('\n'.join(lines) + '\n')

with open(os.path.join(OUT_DIR, 'optimization_unified_results.json'), 'w',
          encoding='utf-8') as f:
    json.dump(results, f, indent=2, ensure_ascii=False)

# ----------------------------------------------------------------------------
# Figure 1 - design-space search (two panels)
# ----------------------------------------------------------------------------
TQ_VMIN, TQ_VMAX = 0.0, 60.0            # shared colour scale for both panels
C_ADOPT = '#ffd60a'                     # gold marker for the adopted design

# ---------------------------------------------------------------------------
# Figure 1 -- parameter synthesis space.
#   Style follows paper_work/figure/fig6_synthesis_panels.py:
#     * compact 2-panel layout, equal aspect, no top/right spines
#     * light-grey fill  = infeasible
#     * contourf field   = transmission quality min(gamma, 180-gamma)
#     * red dashed       = ROM feasibility (a+b >= d_max, |a-b| <= d_min)
#     * red x            = adopted design (the only design point drawn)
#     * one colourbar per panel, on the right
#   Plot windows are square (equal aspect) and wide enough to contain both the
#   adopted point and the apex of the feasible wedge.  They are a *view* of the
#   search grid, so the optimisation result is unaffected.
# ---------------------------------------------------------------------------
# Square view windows, wide enough to contain both |a-b| = d_min branches, the
# a+b = d_max branch, the wedge apex and the adopted point.  5 mm tick pitch on
# both axes in both panels.
PLOT_WIN = {'MCP': ((5.0, 75.0), (5.0, 75.0)),
            'PIP': ((5.0, 40.0), (5.0, 40.0))}
TICK_STEP = 5.0                  # mm, identical pitch on x and y

fig = plt.figure(figsize=(7.0, 3.2))
gs = fig.add_gridspec(1, 2, width_ratios=[1, 1], wspace=0.34,
                      left=0.07, right=0.985, top=0.84, bottom=0.27)

panel_cmap = {'MCP': 'Blues', 'PIP': 'Greens'}
for idx, mech in enumerate(MECHS):
    e = results[mech['name']]
    s, tq = e['seed'], e['best_tq']
    c1_mask = np.array(e['c1_feas'], dtype=bool)
    tqr = np.array(e['tq_relaxed'], dtype=float)
    ax = fig.add_subplot(gs[idx])
    cmap = panel_cmap[mech['name']]

    AA, BB = np.meshgrid(A_GRID, B_GRID, indexing='ij')
    Z = np.where(c1_mask, tqr, np.nan)

    # infeasible background (light grey)
    ax.contourf(AA, BB, (~c1_mask).astype(float), levels=[0.5, 1.5],
                colors=['#ededed'])
    # transmission-quality scalar field, covering the full C1 wedge (relaxed tq
    # so cells near the a-b = d_min singularity line still receive a colour)
    cf = ax.contourf(AA, BB, np.ma.masked_invalid(Z), levels=11,
                     cmap=cmap, vmin=TQ_VMIN, vmax=TQ_VMAX)

    # ---- ROM feasibility boundaries (black dashed, original style) --------
    a_line = np.linspace(A_GRID[0], A_GRID[-1], 300)
    ax.plot(a_line, s['d_max'] - a_line, color='#333333', ls='--', lw=1.0,
            zorder=4)                                   # a + b = d_max
    ax.plot(a_line, a_line + s['d_min'], color='#333333', ls='--', lw=1.0,
            zorder=4)                                   # b - a = d_min
    ax.plot(a_line, a_line - s['d_min'], color='#333333', ls='--', lw=1.0,
            zorder=4)                                   # a - b = d_min

    # ---- adopted design point (the only one shown) ------------------------
    if tq is not None:
        ax.plot(tq['a'], tq['b'], 'x', color=C_ACC, ms=10, mew=2.4, zorder=6)
        # coordinates + tq only, no arrow, no 'optimized design' label
        ax.annotate(f"({tq['a']:.2f}, {tq['b']:.2f}) mm\n"
                    f"tq = {tq['tq']:.2f}°",
                    xy=(0.04, 0.04), xycoords='axes fraction',
                    fontsize=7.0, color=C_ACC, ha='left', va='bottom',
                    bbox=dict(boxstyle='round,pad=0.30', fc='white',
                              ec='#dddddd', lw=0.5, alpha=0.94))

    (xlo, xhi), (ylo, yhi) = PLOT_WIN[mech['name']]
    ax.set_xlim(xlo, xhi)
    ax.set_ylim(ylo, yhi)
    ax.set_aspect('equal')
    # identical 5 mm tick pitch on both axes (same style in every panel)
    ax.xaxis.set_major_locator(MultipleLocator(TICK_STEP))
    ax.yaxis.set_major_locator(MultipleLocator(TICK_STEP))
    ax.set_xlabel(f"{mech['var_a']} (mm)")
    ax.set_ylabel(f"{mech['var_b']} (mm)")
    ax.spines[['top', 'right']].set_visible(False)
    ax.set_title(f"({'ab'[idx]}) {mech['name']} synthesis space "
                 f"— ({mech['var_a']}, {mech['var_b']})",
                 loc='left', fontweight='bold', pad=4)
    cb = fig.colorbar(cf, ax=ax, fraction=0.046, pad=0.06)
    cb.set_label('transmission quality  min($\\gamma$, 180°$-\\gamma$)  (deg)',
                 fontsize=6.2)
    cb.ax.tick_params(labelsize=5.5)
    cb.outline.set_linewidth(0.6)

handles = [
    plt.Line2D([0], [0], color='#333333', lw=1.0, ls='--',
               label='ROM feasibility  ($a{+}b{\\geq}d_\\mathrm{max}$, '
                     '$|a{-}b|{\\leq}d_\\mathrm{min}$)'),
    plt.Line2D([0], [0], marker='x', color=C_ACC, ms=8, mew=2.0, ls='none',
               label='adopted design (coordinates & tq in box)'),
    plt.Line2D([0], [0], color='#d0d0d0', lw=6,
               label='infeasible (C1 violated)'),
]
fig.legend(handles=handles, loc='lower center', ncol=3, fontsize=6.6,
           bbox_to_anchor=(0.5, 0.015), columnspacing=1.3, handlelength=1.8)
for ext in ('.png', '.pdf'):
    fig.savefig(os.path.join(OUT_DIR, 'mcp_pip_parameter_search' + ext))
plt.close(fig)

# ----------------------------------------------------------------------------
# Sync ADOPTED (used by Figure 2) to the freshly computed optima, so the
# input-output curves always reflect the current installation constants.
# ----------------------------------------------------------------------------
for mech in MECHS:
    bt = results[mech['name']].get('best_tq')
    if bt is not None:
        ADOPTED[mech['name']] = (float(bt['a']), float(bt['b']))

# ----------------------------------------------------------------------------
# Figure 2 - input-output flexion curves (two panels).
#   Compact 2-panel layout matching Figure 1.  Only the adopted design is
#   drawn (no reference / most-compact / robust curves).
# ----------------------------------------------------------------------------
fig = plt.figure(figsize=(7.0, 3.0))
gs = fig.add_gridspec(1, 2, width_ratios=[1, 1], wspace=0.30,
                      left=0.08, right=0.985, top=0.84, bottom=0.20)

for idx, mech in enumerate(MECHS):
    ax = fig.add_subplot(gs[idx])
    a_ad, b_ad = ADOPTED[mech['name']]
    q_arr = np.linspace(0.0, mech['q_rom'], N_FINE)

    # target ROM band + upper bound
    ax.axhspan(0.0, mech['q_rom'], color=C_BAND, alpha=0.10, zorder=0)
    ax.axhline(mech['q_rom'], color=C_ACC, ls='--', lw=1.0, zorder=1)

    # adopted design only
    ok, ph, _ = solve_chain(mech, a_ad, b_ad, q_arr)
    if ok:
        phd = np.degrees(ph)
        # chord (ideal straight line between the two ROM endpoints) -- the
        # curve is monotonic but NOT exactly linear; the chord makes the
        # (small) residual curvature explicit and quantifiable.
        chord = phd[0] + (phd[-1] - phd[0]) * q_arr / mech['q_rom']
        dev = float(np.abs(phd - chord).max())
        ratio = np.gradient(phd, q_arr)
        ax.plot(chord, q_arr, '--', color='#999999', lw=0.9, zorder=2,
                label='linear chord (reference)')
        ax.plot(phd, q_arr, '-', color=mech['color'], lw=1.6,
                label=f"adopted  $a$={a_ad:.2f}, $b$={b_ad:.2f} mm\n"
                      f"$\\varphi$ {phd[0]:+.1f}° $\\rightarrow$ "
                      f"{phd[-1]:+.1f}°  (span "
                      f"{abs(phd[-1] - phd[0]):.1f}°)\n"
                      f"$d\\varphi/dq\\in$[{ratio.min():.2f}, "
                      f"{ratio.max():.2f}],  dev.$\\leq${dev:.2f}°")
        ax.plot([phd[0], phd[-1]], [0.0, mech['q_rom']], 'o',
                color=mech['color'], ms=4.5, zorder=5)

    ax.set_xlabel(r'input angle $\varphi$ from vertical (deg)')
    if idx == 0:
        ax.set_ylabel('joint flexion $q$ (deg)')
    ax.set_ylim(-5, mech['q_rom'] + 12)
    ax.grid(True, ls=':', alpha=0.35, lw=0.5)
    ax.xaxis.set_major_locator(MultipleLocator(20.0))
    ax.yaxis.set_major_locator(MultipleLocator(20.0))
    ax.spines[['top', 'right']].set_visible(False)
    ax.set_title(f"({'ab'[idx]}) {mech['name']} — input–output map",
                 loc='left', fontweight='bold', pad=4)
    ax.legend(loc='lower right', fontsize=5.9, framealpha=0.9)

for ext in ('.png', '.pdf'):
    fig.savefig(os.path.join(OUT_DIR, 'mcp_pip_io_rom' + ext))
plt.close(fig)

print('\nFigures written to', OUT_DIR)
