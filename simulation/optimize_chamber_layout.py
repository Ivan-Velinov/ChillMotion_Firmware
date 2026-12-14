"""2D Optimization of (WAFER_CENTER_Y, CHAMBER_CENTER_Y) Inside the 500 mm Chamber.

Non-destructively searches over ``WAFER_CENTER_Y`` (160.0 .. 204.3 mm, 0.5 mm steps)
and optimizes ``CHAMBER_CENTER_Y`` at each wafer position to maximize minimum radial
wall clearance inside the 500 mm circular chamber (R = 250.0 mm) under both:
  1. Kinematic centerline model: 300 mm wafer (R=150), 320 mm cold plate (R=160),
     base motors (+/-155, 0), all swept elbows (eL, eR), and all 657 pad probes P.
  2. Real CAD physical-envelope model: 320 mm cold plate (R=160), Bearing Endcap
     housing radius (20.0 mm around eL/eR & P), Base:1 (+/-182.68, -22.54..+22.54),
     and Xurui XV-156 homing switches (+/-217.30, -3.80..+26.03).

Does NOT modify ``cad_parameters.py``.

Run with:
    .venv\\Scripts\\python.exe simulation/optimize_chamber_layout.py
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
import numpy as np

import cad_parameters as cad
from simulation import config as cfg
from simulation.kinematics import (
    _sample_continuous_wafer_circle,
    generate_wafer_pad_centers,
    solve_fk,
    solve_ik,
)

PLOTS_DIR = Path(__file__).resolve().parent / "plots"

# =============================================================================
# REAL CAD PHYSICAL OUTER ENVELOPE CONSTANTS (mm, IK frame: Y_ik = Z_fusion - 7.5)
# =============================================================================
COLD_PLATE_RADIUS_MM: float = cad.COLD_PLATE_DIAMETER_MM / 2.0  # 160.0 mm
ENDCAP_HOUSING_RADIUS_MM: float = 20.0                          # Bearing Endcap outer radius

# Base:1 outer bounding box corners (X = +/-182.68, Y_ik = -22.54 .. +22.54 mm)
BASE_ENVELOPE_X_MM: float = 182.68
BASE_ENVELOPE_Y_MIN_MM: float = -22.54
BASE_ENVELOPE_Y_MAX_MM: float = 22.54
BASE_CORNERS_MM: tuple[tuple[float, float], ...] = (
    (-BASE_ENVELOPE_X_MM, BASE_ENVELOPE_Y_MIN_MM),
    (BASE_ENVELOPE_X_MM, BASE_ENVELOPE_Y_MIN_MM),
    (-BASE_ENVELOPE_X_MM, BASE_ENVELOPE_Y_MAX_MM),
    (BASE_ENVELOPE_X_MM, BASE_ENVELOPE_Y_MAX_MM),
)

# Xurui XV-156 homing switches outer bounding box corners (X = +/-217.30, Y_ik = -3.80 .. +26.03 mm)
SWITCH_ENVELOPE_X_MM: float = 217.30
SWITCH_ENVELOPE_Y_MIN_MM: float = -3.80
SWITCH_ENVELOPE_Y_MAX_MM: float = 26.03
SWITCH_CORNERS_MM: tuple[tuple[float, float], ...] = (
    (-SWITCH_ENVELOPE_X_MM, SWITCH_ENVELOPE_Y_MIN_MM),
    (SWITCH_ENVELOPE_X_MM, SWITCH_ENVELOPE_Y_MIN_MM),
    (-SWITCH_ENVELOPE_X_MM, SWITCH_ENVELOPE_Y_MAX_MM),
    (SWITCH_ENVELOPE_X_MM, SWITCH_ENVELOPE_Y_MAX_MM),
)

GEAR_RATIOS: tuple[float, ...] = (1.0, 3.0, 4.0, 5.0, 6.0)
MICROSTEPS_LIST: tuple[int, ...] = (16, 32)


@dataclass(frozen=True)
class CandidateLayout:
    """Evaluated layout metrics for a single WAFER_CENTER_Y with optimal CHAMBER_CENTER_Y."""

    wafer_center_y_mm: float
    base_to_wafer_gap_mm: float
    base_to_cold_plate_gap_mm: float
    reachable_pads: int
    total_pads: int
    reachable_rim_all: bool
    # Optimal CHAMBER_CENTER_Y under kinematic centerline model
    opt_cy_centerline_mm: float
    min_clr_centerline_mm: float
    # Optimal CHAMBER_CENTER_Y under real CAD physical-envelope model
    opt_cy_physical_mm: float
    min_clr_physical_mm: float
    clr_cold_plate_mm: float
    clr_base_mm: float
    clr_switches_mm: float
    clr_elbows_phys_mm: float
    clr_probe_phys_mm: float
    clr_centerline_at_phys_cy_mm: float
    # Accuracy & transmission angle
    min_gamma_pads_deg: float
    min_gamma_rim_deg: float
    pads_gamma_lt_25: int
    # Keyed by (microstepping, gear_ratio) -> (pad_max, pad_mean, rim_max, rim_mean)
    errors: dict[tuple[int, float], tuple[float, float, float, float]]
    # Swept elbow coordinates for plotting
    elbow_l_pts: np.ndarray
    elbow_r_pts: np.ndarray
    pad_pts: np.ndarray


def _min_clearance_centerline(
    cy: float,
    wafer_y: float,
    elbow_pts: np.ndarray,
    pad_pts: np.ndarray,
) -> float:
    """Minimum radial clearance inside R=250 mm chamber for kinematic centerline model."""
    r_ch = cfg.CHAMBER_RADIUS_MM
    # 300 mm wafer (R=150) & 320 mm cold plate (R=160) centered at (0, wafer_y)
    clr_wafer = r_ch - (abs(wafer_y - cy) + cfg.WAFER_RADIUS_MM)
    clr_plate = r_ch - (abs(wafer_y - cy) + COLD_PLATE_RADIUS_MM)
    # Base motors (+/-155, 0)
    clr_motors = r_ch - math.hypot(cfg.D_MM / 2.0, 0.0 - cy)
    # Swept elbows and probes
    clr_elbows = float(r_ch - np.max(np.hypot(elbow_pts[:, 0], elbow_pts[:, 1] - cy)))
    clr_probes = float(r_ch - np.max(np.hypot(pad_pts[:, 0], pad_pts[:, 1] - cy)))
    return min(clr_wafer, clr_plate, clr_motors, clr_elbows, clr_probes)


def _physical_clearances(
    cy: float,
    wafer_y: float,
    elbow_pts: np.ndarray,
    pad_pts: np.ndarray,
) -> tuple[float, float, float, float, float, float]:
    """Return (min_all, clr_plate, clr_base, clr_switches, clr_elbows_phys, clr_probe_phys)."""
    r_ch = cfg.CHAMBER_RADIUS_MM
    clr_plate = r_ch - (abs(wafer_y - cy) + COLD_PLATE_RADIUS_MM)
    clr_base = min(r_ch - math.hypot(x, y - cy) for x, y in BASE_CORNERS_MM)
    clr_switches = min(r_ch - math.hypot(x, y - cy) for x, y in SWITCH_CORNERS_MM)
    clr_elbows_phys = float(
        r_ch - (np.max(np.hypot(elbow_pts[:, 0], elbow_pts[:, 1] - cy)) + ENDCAP_HOUSING_RADIUS_MM)
    )
    clr_probe_phys = float(
        r_ch - (np.max(np.hypot(pad_pts[:, 0], pad_pts[:, 1] - cy)) + ENDCAP_HOUSING_RADIUS_MM)
    )
    min_all = min(clr_plate, clr_base, clr_switches, clr_elbows_phys, clr_probe_phys)
    return min_all, clr_plate, clr_base, clr_switches, clr_elbows_phys, clr_probe_phys


def _maximize_1d(fn, lo: float, hi: float, coarse_steps: int = 160) -> tuple[float, float]:
    """Maximize a unimodal/concave 1D clearance function via coarse grid + golden-section polish."""
    grid = np.linspace(lo, hi, coarse_steps)
    vals = [fn(float(x)) for x in grid]
    best_i = int(np.argmax(vals))
    a = float(grid[max(0, best_i - 2)])
    b = float(grid[min(len(grid) - 1, best_i + 2)])
    phi = (math.sqrt(5.0) - 1.0) / 2.0
    c = b - phi * (b - a)
    d = a + phi * (b - a)
    fc = fn(c)
    fd = fn(d)
    for _ in range(36):
        if fc < fd:
            a, c, fc = c, d, fd
            d = a + phi * (b - a)
            fd = fn(d)
        else:
            b, d, fd = d, c, fc
            c = b - phi * (b - a)
            fc = fn(c)
    best_x = 0.5 * (a + b)
    return best_x, fn(best_x)


def _worst_box_err(x: float, y: float, tl: float, tr: float, half_deg: float) -> float:
    worst = 0.0
    for dl in (-half_deg, half_deg):
        for dr in (-half_deg, half_deg):
            fk = solve_fk(tl + dl, tr + dr)
            err = math.hypot(fk.x_mm - x, fk.y_mm - y)
            if err > worst:
                worst = err
    return worst


def evaluate_candidate(
    wafer_y: float,
    base_pad_offsets: Sequence[tuple[float, float]],
    compute_all_gears: bool = True,
) -> CandidateLayout:
    """Evaluate a single WAFER_CENTER_Y candidate and optimize CHAMBER_CENTER_Y."""
    pad_pts_list = [(cfg.WAFER_CENTER_X_MM + dx, wafer_y + dy) for dx, dy in base_pad_offsets]
    rim_pts_list = _sample_continuous_wafer_circle(wafer_center_y_mm=wafer_y)

    pad_ik: list[tuple[float, float, float, float, float]] = []
    el_list: list[tuple[float, float]] = []
    er_list: list[tuple[float, float]] = []
    p_valid: list[tuple[float, float]] = []

    for px, py in pad_pts_list:
        try:
            ik = solve_ik(px, py, check_chamber=False)
        except ValueError:
            continue
        pad_ik.append((px, py, ik.theta_l_deg, ik.theta_r_deg, ik.transmission_deg))
        el_list.append(ik.elbow_l_mm)
        er_list.append(ik.elbow_r_mm)
        p_valid.append((px, py))

    rim_ik: list[tuple[float, float, float, float, float]] = []
    rim_all_ok = True
    for px, py in rim_pts_list:
        try:
            ik = solve_ik(px, py, check_chamber=False)
            rim_ik.append((px, py, ik.theta_l_deg, ik.theta_r_deg, ik.transmission_deg))
        except ValueError:
            rim_all_ok = False

    el_arr = np.array(el_list, dtype=float)
    er_arr = np.array(er_list, dtype=float)
    elbow_all = np.vstack([el_arr, er_arr])
    pad_arr = np.array(p_valid, dtype=float)

    # Optimize CHAMBER_CENTER_Y for centerline and for real physical CAD envelope
    opt_cy_cl, min_clr_cl = _maximize_1d(
        lambda cy: _min_clearance_centerline(cy, wafer_y, elbow_all, pad_arr),
        40.0,
        140.0,
    )
    opt_cy_ph, _ = _maximize_1d(
        lambda cy: _physical_clearances(cy, wafer_y, elbow_all, pad_arr)[0],
        40.0,
        140.0,
    )
    min_clr_ph, clr_plate, clr_base, clr_sw, clr_elb, clr_prb = _physical_clearances(
        opt_cy_ph, wafer_y, elbow_all, pad_arr
    )
    clr_cl_at_ph = _min_clearance_centerline(opt_cy_ph, wafer_y, elbow_all, pad_arr)

    pad_gammas = [g for _, _, _, _, g in pad_ik]
    rim_gammas = [g for _, _, _, _, g in rim_ik]
    min_g_pads = min(pad_gammas)
    min_g_rim = min(rim_gammas) if rim_gammas else 0.0
    n_lt_25 = sum(1 for g in pad_gammas if g < 25.0)

    errors: dict[tuple[int, float], tuple[float, float, float, float]] = {}
    gears_to_run = GEAR_RATIOS if compute_all_gears else (1.0, 3.0, 4.0, 5.0, 6.0)
    ms_to_run = MICROSTEPS_LIST if compute_all_gears else (16,)

    for ms in ms_to_run:
        for gr in gears_to_run:
            half_deg = 0.5 / ((cfg.FULL_STEPS_PER_REV * ms * gr) / 360.0)
            p_errs = [_worst_box_err(px, py, tl, tr, half_deg) for px, py, tl, tr, _ in pad_ik]
            r_errs = (
                [_worst_box_err(px, py, tl, tr, half_deg) for px, py, tl, tr, _ in rim_ik]
                if rim_ik
                else [float("inf")]
            )
            errors[(ms, gr)] = (
                max(p_errs),
                float(np.mean(p_errs)),
                max(r_errs),
                float(np.mean(r_errs)),
            )

    return CandidateLayout(
        wafer_center_y_mm=wafer_y,
        base_to_wafer_gap_mm=wafer_y - cfg.WAFER_RADIUS_MM,
        base_to_cold_plate_gap_mm=wafer_y - COLD_PLATE_RADIUS_MM,
        reachable_pads=len(pad_ik),
        total_pads=len(pad_pts_list),
        reachable_rim_all=rim_all_ok,
        opt_cy_centerline_mm=opt_cy_cl,
        min_clr_centerline_mm=min_clr_cl,
        opt_cy_physical_mm=opt_cy_ph,
        min_clr_physical_mm=min_clr_ph,
        clr_cold_plate_mm=clr_plate,
        clr_base_mm=clr_base,
        clr_switches_mm=clr_sw,
        clr_elbows_phys_mm=clr_elb,
        clr_probe_phys_mm=clr_prb,
        clr_centerline_at_phys_cy_mm=clr_cl_at_ph,
        min_gamma_pads_deg=min_g_pads,
        min_gamma_rim_deg=min_g_rim,
        pads_gamma_lt_25=n_lt_25,
        errors=errors,
        elbow_l_pts=el_arr,
        elbow_r_pts=er_arr,
        pad_pts=pad_arr,
    )


def _save_optimal_layout_plot(
    sweep: list[CandidateLayout],
    optimal: CandidateLayout,
    out_path: Path,
) -> None:
    """Save 2-panel figure: (a) metrics vs WAFER_CENTER_Y; (b) top-down optimal footprint."""
    fig, (ax_left, ax_right) = plt.subplots(1, 2, figsize=(15.0, 6.6))

    # --- Panel (a): Accuracy, Min Gamma, & Movable-Chamber Clearance vs WAFER_CENTER_Y ---
    wys = [c.wafer_center_y_mm for c in sweep]
    err_3 = [c.errors[(16, 3.0)][0] for c in sweep]
    err_4 = [c.errors[(16, 4.0)][0] for c in sweep]
    err_5 = [c.errors[(16, 5.0)][0] for c in sweep]
    err_6 = [c.errors[(16, 6.0)][0] for c in sweep]
    clr_cl = [c.min_clr_centerline_mm for c in sweep]
    clr_ph = [c.min_clr_physical_mm for c in sweep]
    min_g = [c.min_gamma_pads_deg for c in sweep]

    # Mark inner reach dead-zone (where < 657 pads reachable)
    dead_ys = [c.wafer_center_y_mm for c in sweep if c.reachable_pads < c.total_pads]
    if dead_ys:
        ax_left.axvspan(
            min(wys) - 1.0,
            max(dead_ys) + 0.25,
            color="#d62728",
            alpha=0.12,
            label=f"Inner Reach Dead-Zone (< 657 pads, Y <= {max(dead_ys):.1f})",
        )

    ax_left.axvline(
        optimal.wafer_center_y_mm,
        color="#2ca02c",
        linestyle="-.",
        lw=2.0,
        label=f"Global Optimum (Y = {optimal.wafer_center_y_mm:.1f} mm)",
    )
    ax_left.plot(wys, err_3, "--", color="#d62728", lw=2.0, label="1/16 + 3:1 Max Pad Err (mm)")
    ax_left.plot(wys, err_4, "-", color="#ff7f0e", lw=2.2, label="1/16 + 4:1 Max Pad Err (mm)")
    ax_left.plot(wys, err_5, "-", color="#1f77b4", lw=2.0, label="1/16 + 5:1 Max Pad Err (mm)")
    ax_left.plot(wys, err_6, "-", color="#2ca02c", lw=2.0, label="1/16 + 6:1 Max Pad Err (mm)")
    ax_left.axhline(0.25, color="#222222", linestyle=":", lw=1.8, label="Spec Limit (0.25 mm)")

    ax_left.set_xlabel("WAFER_CENTER_Y (mm)  [CAD Baseline = 204.3 mm -> Closer to Base]")
    ax_left.set_ylabel("Max 657-Pad Worst-Case Error (mm)")
    ax_left.set_xlim(max(wys) + 1.5, min(wys) - 1.5)
    ax_left.set_ylim(0.10, 0.40)
    ax_left.grid(True, linestyle="--", alpha=0.35)
    ax_left.set_title("(a) Accuracy, Min gamma & Movable-Chamber Clearance vs. Wafer Y")

    ax_r2 = ax_left.twinx()
    ax_r2.plot(wys, min_g, ":", color="#9467bd", lw=2.2, label="Min gamma (deg, right axis)")
    ax_r2.plot(wys, clr_cl, "-.", color="#17becf", lw=1.8, label="Max Centerline Clr (mm, right)")
    ax_r2.plot(wys, clr_ph, "-", color="#8c564b", lw=1.8, label="Max Physical CAD Clr (mm, right)")
    ax_r2.axhline(0.0, color="#8c564b", linestyle=":", lw=1.0, alpha=0.6)
    ax_r2.set_ylabel("Min gamma (deg) / Wall Clearance (mm)")
    ax_r2.set_ylim(-5.0, 48.0)

    h1, l1 = ax_left.get_legend_handles_labels()
    h2, l2 = ax_r2.get_legend_handles_labels()
    ax_left.legend(h1 + h2, l1 + l2, loc="upper left", fontsize=7.4, framealpha=0.92, ncol=1)

    # --- Panel (b): Top-Down Physical Footprint of Optimal Layout inside 500 mm Chamber ---
    cy = optimal.opt_cy_physical_mm
    wy = optimal.wafer_center_y_mm
    r_ch = cfg.CHAMBER_RADIUS_MM

    # 500 mm chamber
    ax_right.add_patch(
        Circle(
            (0.0, cy),
            r_ch,
            facecolor="#f7f9fc",
            edgecolor="#111111",
            lw=2.4,
            zorder=0,
            label=f"500 mm Chamber (center Y={cy:.1f} mm)",
        )
    )
    # 320 mm copper cold plate
    ax_right.add_patch(
        Circle(
            (0.0, wy),
            COLD_PLATE_RADIUS_MM,
            facecolor="#f4d7c4",
            edgecolor="#b86b35",
            lw=1.6,
            zorder=1,
            label=f"320 mm Cold Plate (center Y={wy:.1f} mm)",
        )
    )
    # 300 mm silicon wafer
    ax_right.add_patch(
        Circle(
            (0.0, wy),
            cfg.WAFER_RADIUS_MM,
            facecolor="#dce8f7",
            edgecolor="#3a6ea5",
            lw=1.6,
            zorder=2,
            label="300 mm Silicon Wafer (657 pads)",
        )
    )
    # 657 pad centers
    ax_right.scatter(optimal.pad_pts[:, 0], optimal.pad_pts[:, 1], s=4, color="#6d8eb5", alpha=0.55, zorder=3)

    # Swept elbow clouds (left & right chains)
    ax_right.scatter(
        optimal.elbow_l_pts[:, 0],
        optimal.elbow_l_pts[:, 1],
        s=7,
        color="#1f77b4",
        alpha=0.35,
        zorder=4,
        label="Swept Elbows (eL / eR)",
    )
    ax_right.scatter(
        optimal.elbow_r_pts[:, 0],
        optimal.elbow_r_pts[:, 1],
        s=7,
        color="#d62728",
        alpha=0.35,
        zorder=4,
    )

    # Base:1 outer envelope & Xurui XV-156 homing switches
    ax_right.add_patch(
        Rectangle(
            (-BASE_ENVELOPE_X_MM, BASE_ENVELOPE_Y_MIN_MM),
            2.0 * BASE_ENVELOPE_X_MM,
            BASE_ENVELOPE_Y_MAX_MM - BASE_ENVELOPE_Y_MIN_MM,
            facecolor="#bbbbbb",
            edgecolor="#333333",
            lw=1.4,
            alpha=0.75,
            zorder=5,
            label="Base:1 Envelope (+/-182.7 mm)",
        )
    )
    # Left & right Xurui homing switch envelopes
    for sx_lo in (-SWITCH_ENVELOPE_X_MM, BASE_ENVELOPE_X_MM):
        ax_right.add_patch(
            Rectangle(
                (sx_lo, SWITCH_ENVELOPE_Y_MIN_MM),
                SWITCH_ENVELOPE_X_MM - BASE_ENVELOPE_X_MM,
                SWITCH_ENVELOPE_Y_MAX_MM - SWITCH_ENVELOPE_Y_MIN_MM,
                facecolor="#ff9896",
                edgecolor="#a50f15",
                lw=1.2,
                alpha=0.85,
                zorder=6,
                label="Xurui XV-156 Switches (+/-217.3 mm)" if sx_lo < 0 else None,
            )
        )

    # Motor shafts & linkage pose at wafer center
    m_l = (-cfg.D_MM / 2.0, 0.0)
    m_r = (cfg.D_MM / 2.0, 0.0)
    ik_c = solve_ik(0.0, wy, check_chamber=False)
    ax_right.plot(
        [m_l[0], ik_c.elbow_l_mm[0], 0.0],
        [m_l[1], ik_c.elbow_l_mm[1], wy],
        "o-",
        color="#1f77b4",
        lw=2.6,
        zorder=7,
        label="5-Bar Pose @ Wafer Center",
    )
    ax_right.plot(
        [m_r[0], ik_c.elbow_r_mm[0], 0.0],
        [m_r[1], ik_c.elbow_r_mm[1], wy],
        "o-",
        color="#d62728",
        lw=2.6,
        zorder=7,
    )
    ax_right.scatter([0.0], [cy], marker="+", s=90, color="#111111", lw=2.0, zorder=8)

    ax_right.set_aspect("equal")
    ax_right.set_xlim(-270.0, 270.0)
    ax_right.set_ylim(cy - 270.0, cy + 270.0)
    ax_right.set_xlabel("X (mm)")
    ax_right.set_ylabel("Y (mm)")
    ax_right.grid(True, linestyle="--", alpha=0.35)
    ax_right.set_title(
        f"(b) Optimal Movable-Chamber Layout: Wafer Y={wy:.1f}, Chamber Y={cy:.1f} mm\n"
        f"(Phys Clr={optimal.min_clr_physical_mm:.2f} mm, Centerline Clr={optimal.clr_centerline_at_phys_cy_mm:.2f} mm)"
    )
    ax_right.legend(loc="lower right", fontsize=7.6, framealpha=0.92)

    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def run_optimization(save_plot: bool = True) -> tuple[CandidateLayout, CandidateLayout, CandidateLayout, list[CandidateLayout]]:
    """Run full 2D sweep and return (optimal_layout, baseline_204_3, fixed_194_3, sweep)."""
    base_pad_offsets = [
        (x - cfg.WAFER_CENTER_X_MM, y - cfg.WAFER_CENTER_Y_MM)
        for x, y in generate_wafer_pad_centers()
    ]

    # Fine 0.5 mm sweep from 160.0 to 204.0 plus exact 204.3 CAD baseline & 194.3 fixed optimum
    y_vals = sorted(
        set([round(160.0 + 0.5 * k, 1) for k in range(89)] + [194.3, 204.3])
    )
    sweep = [
        evaluate_candidate(wy, base_pad_offsets, compute_all_gears=False)
        for wy in y_vals
    ]

    # Feasible candidates: 657/657 pads reachable AND positive physical CAD clearance (> 0 mm)
    feasible_phys = [
        c
        for c in sweep
        if c.reachable_pads == c.total_pads and c.min_clr_physical_mm >= 0.0
    ]
    # Primary accuracy objective: minimize worst-case quantization error while keeping 657/657
    # pads reachable AND full physical CAD envelope strictly inside the 500 mm chamber (>= 0 mm)
    optimal_raw = min(feasible_phys, key=lambda c: c.errors[(16, 1.0)][0])

    # Re-evaluate optimal, baseline (204.3), and -10 mm (194.3) with full 1/16 + 1/32 gear tables
    optimal = evaluate_candidate(optimal_raw.wafer_center_y_mm, base_pad_offsets, compute_all_gears=True)
    baseline = evaluate_candidate(204.3, base_pad_offsets, compute_all_gears=True)
    minus10 = evaluate_candidate(194.3, base_pad_offsets, compute_all_gears=True)

    # Also find absolute minimum-Y where 657/657 pads are reachable (for reporting)
    min_reach_y = min(c.wafer_center_y_mm for c in sweep if c.reachable_pads == c.total_pads)
    min_phys_y = min(c.wafer_center_y_mm for c in feasible_phys)

    print("=" * 96)
    print("CHILLMOTION PROBER — 2D MOVABLE-CHAMBER (WAFER_CENTER_Y, CHAMBER_CENTER_Y) OPTIMIZATION")
    print("=" * 96)
    print(f"Search space: WAFER_CENTER_Y in [160.0, 204.3] mm ({len(sweep)} points, 0.5 mm step)")
    print(f"  Inner reach limit (657/657 pads reachable, r >= 86.5 mm) : WAFER_CENTER_Y >= {min_reach_y:.1f} mm")
    print(f"  Physical CAD envelope feasible (>= 0 mm wall clr)        : WAFER_CENTER_Y >= {min_phys_y:.1f} mm")
    print(f"  Global Accuracy Optimum (657/657 pads + phys clr >= 0)   : WAFER_CENTER_Y = {optimal.wafer_center_y_mm:.1f} mm")
    print(
        f"  -> Optimal CHAMBER_CENTER_Y = {optimal.opt_cy_physical_mm:.2f} mm (physical) / "
        f"{optimal.opt_cy_centerline_mm:.2f} mm (centerline)"
    )

    print("\n--- KEY SWEEP MILESTONES (MOVABLE CHAMBER) ---")
    print(
        f"{'Wafer Y':>8} {'Gap':>6} {'Reach':>8} {'MinGam':>7} {'OptCY_CL':>9} {'Clr_CL':>8} "
        f"{'OptCY_Ph':>9} {'Clr_Ph':>8} {'1/16 3:1':>9} {'1/16 4:1':>9} {'1/16 5:1':>9}"
    )
    milestones = [204.3, 194.3, 184.3, 174.3, 172.0, 170.0, 168.0, 167.5, 167.0, 166.0, 164.0]
    by_y = {c.wafer_center_y_mm: c for c in sweep}
    for wy in milestones:
        c = by_y.get(wy)
        if c is None:
            continue
        tag = " <-- OPT" if math.isclose(wy, optimal.wafer_center_y_mm) else ""
        print(
            f"{c.wafer_center_y_mm:7.1f}  {c.base_to_wafer_gap_mm:5.1f} "
            f"{c.reachable_pads:3d}/{c.total_pads:<3d} {c.min_gamma_pads_deg:6.2f}d "
            f"{c.opt_cy_centerline_mm:8.2f} {c.min_clr_centerline_mm:7.2f}m "
            f"{c.opt_cy_physical_mm:8.2f} {c.min_clr_physical_mm:7.2f}m "
            f"{c.errors[(16, 3.0)][0]:8.4f} {c.errors[(16, 4.0)][0]:8.4f} "
            f"{c.errors[(16, 5.0)][0]:8.4f}{tag}"
        )

    print("\n--- PHYSICAL ENVELOPE CLEARANCE BREAKDOWN AT OPTIMAL LAYOUT ---")
    print(f"  WAFER_CENTER_Y               : {optimal.wafer_center_y_mm:.2f} mm (Base-to-wafer gap = {optimal.base_to_wafer_gap_mm:.2f} mm, Cold-plate gap = {optimal.base_to_cold_plate_gap_mm:.2f} mm)")
    print(f"  Optimal CHAMBER_CENTER_Y     : {optimal.opt_cy_physical_mm:.2f} mm")
    print(f"  320 mm Cold Plate clearance  : {optimal.clr_cold_plate_mm:.2f} mm")
    print(f"  Base:1 (+/-182.68 mm) clr    : {optimal.clr_base_mm:.2f} mm")
    print(f"  Xurui XV-156 (+/-217.30) clr : {optimal.clr_switches_mm:.2f} mm")
    print(f"  Swept Elbows (+20mm endcap)  : {optimal.clr_elbows_phys_mm:.2f} mm")
    print(f"  Swept Probe (+20mm endcap)   : {optimal.clr_probe_phys_mm:.2f} mm")
    print(f"  Overall Min Physical Clr     : {optimal.min_clr_physical_mm:.2f} mm")
    print(f"  Centerline Clr @ same CY     : {optimal.clr_centerline_at_phys_cy_mm:.2f} mm (max centerline clr = {optimal.min_clr_centerline_mm:.2f} mm @ CY={optimal.opt_cy_centerline_mm:.2f} mm)")
    print(f"  Min gamma (657 pads / rim)   : {optimal.min_gamma_pads_deg:.2f} deg / {optimal.min_gamma_rim_deg:.2f} deg ({optimal.pads_gamma_lt_25} pads < 25 deg)")
    print(f"  300 mm continuous rim reach  : {optimal.reachable_rim_all}")

    print("\n--- GEAR-RATIO TABLE AT OPTIMAL LAYOUT (1/16 A4988 & 1/32 REF) ---")
    print(f"{'Mode':<8} {'Gear':>6} {'Steps/deg':>10} {'657-Pad Max (Mean)':>22} {'300mm Rim Max (Mean)':>22} {'<=0.25 Pads/Rim':>16}")
    for ms in MICROSTEPS_LIST:
        for gr in GEAR_RATIOS:
            spd = (cfg.FULL_STEPS_PER_REV * ms * gr) / 360.0
            pm, pmean, rm, rmean = optimal.errors[(ms, gr)]
            status = f"{'PASS' if pm <= 0.25 else 'FAIL'} / {'PASS' if rm <= 0.25 else 'FAIL'}"
            print(
                f"1/{ms:<6d} {gr:4.0f}:1 {spd:10.3f} "
                f"{pm:8.4f} ({pmean:.4f}) mm   {rm:8.4f} ({rmean:.4f}) mm   {status:>14}"
            )

    if save_plot:
        PLOTS_DIR.mkdir(parents=True, exist_ok=True)
        out_plot = PLOTS_DIR / "optimal_movable_chamber_layout.png"
        _save_optimal_layout_plot(sweep, optimal, out_plot)
        print(f"\nSaved optimal movable-chamber plot to: {out_plot}")

    return optimal, baseline, minus10, sweep


def main() -> None:
    parser = argparse.ArgumentParser(description="2D Movable-Chamber Layout Optimizer")
    parser.add_argument("--no-plot", action="store_true", help="Skip saving PNG plot")
    args = parser.parse_args()
    run_optimization(save_plot=not args.no_plot)


if __name__ == "__main__":
    main()
