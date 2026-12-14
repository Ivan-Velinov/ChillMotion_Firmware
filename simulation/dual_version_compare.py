"""Dual-Version Comparison: Version A (Baseline CAD 204.3 mm) vs Version B (-10 mm, 194.3 mm).

Non-destructively evaluates both wafer placements (without modifying ``cad_parameters.py``)
across:
  - All 657 10x10 mm wafer pads AND the continuous 300 mm wafer circle + rim
  - A4988 1/16 microstepping (and 1/32 reference) across gear ratios 1:1, 3:1, 4:1, 5:1, 6:1
  - Transmission angle gamma (min gamma and count/% of pads with gamma < 25 deg)
  - Chamber wall clearance (fixed 500 mm chamber @ Y=104.3 mm & flush chamber) and reachability
  - Sustained 10 mm move speed, dynamic torque margin, and dwell drift (energized vs disabled)

Generates 3 side-by-side comparison plots in ``simulation/plots/`` with identical
colorbars and axis scales:
  - ``comparison_wafer_heatmaps.png``
  - ``comparison_gear_ratios.png``
  - ``comparison_wafer_y_optimum.png``
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from simulation import config as cfg
from simulation.drift_model import simulate_dwell_drift
from simulation.kinematics import (
    WaferYSensitivityRow,
    _sample_continuous_wafer_circle,
    generate_wafer_pad_centers,
    run_wafer_y_sensitivity_sweep,
    solve_fk,
    solve_ik,
)
from simulation.motion_profile import simulate_coordinated_move

PLOTS_DIR = Path(__file__).resolve().parent / "plots"

VERSION_A_Y_MM: float = cfg.WAFER_CENTER_Y_MM          # 204.3 mm (Baseline CAD)
VERSION_B_Y_MM: float = cfg.WAFER_CENTER_Y_MM - 10.0   # 194.3 mm (Proposed -10 mm)
COMPARE_GEAR_RATIOS: tuple[float, ...] = (1.0, 3.0, 4.0, 5.0, 6.0)
COMPARE_MICROSTEPS: tuple[int, ...] = (16, 32)


@dataclass(frozen=True)
class GearRatioMetrics:
    """Quantization error metrics for one (microstepping, gear_ratio) pair at a wafer Y."""

    microstepping: int
    gear_ratio: float
    steps_per_deg: float
    pad_max_error_mm: float
    pad_mean_error_mm: float
    pad_pct_pass: float
    rim_max_error_mm: float
    rim_mean_error_mm: float
    rim_pct_pass: float


@dataclass(frozen=True)
class VersionEvaluation:
    """Complete simulation evaluation for a single WAFER_CENTER_Y placement."""

    name: str
    wafer_center_y_mm: float
    offset_from_cad_mm: float
    base_to_wafer_gap_mm: float
    reachable_pads: int
    total_pads: int
    pad_xs: np.ndarray
    pad_ys: np.ndarray
    pad_gammas: np.ndarray
    pad_errs_1_16_6to1: np.ndarray
    pad_errs_1_16_5to1: np.ndarray
    min_gamma_pads_deg: float
    min_gamma_rim_deg: float
    pads_gamma_lt_25_count: int
    pads_gamma_lt_25_pct: float
    min_wall_clearance_fixed_mm: float
    min_wall_clearance_flush_mm: float
    gear_metrics: tuple[GearRatioMetrics, ...]
    min_gear_1_16_pads: int | None
    min_gear_1_16_rim: int | None
    min_gear_1_32_pads: int | None
    min_gear_1_32_rim: int | None
    min_10mm_avg_speed_mm_s: float
    max_10mm_time_s: float
    min_torque_margin_ratio: float
    drift_30s_energized_mm: float
    drift_30s_disabled_mm: float
    drift_2s_energized_mm: float
    drift_2s_disabled_mm: float


@dataclass(frozen=True)
class DualVersionComparisonResult:
    """Container for Version A vs Version B metrics and sensitivity sweep."""

    version_a: VersionEvaluation
    version_b: VersionEvaluation
    sensitivity_rows: tuple[WaferYSensitivityRow, ...]
    all_passed: bool


def _worst_box_err(x: float, y: float, tl: float, tr: float, half_deg: float) -> float:
    worst = 0.0
    for dl in (-half_deg, half_deg):
        for dr in (-half_deg, half_deg):
            fk = solve_fk(tl + dl, tr + dr)
            err = math.hypot(fk.x_mm - x, fk.y_mm - y)
            if err > worst:
                worst = err
    return worst


def evaluate_wafer_version(
    name: str,
    wafer_center_y_mm: float,
    gear_ratios: Sequence[float] = COMPARE_GEAR_RATIOS,
    microstep_modes: Sequence[int] = COMPARE_MICROSTEPS,
) -> VersionEvaluation:
    """Run full kinematic, quantization, speed, torque, and drift evaluation at wafer_center_y_mm."""
    base_pad_offsets = [
        (x - cfg.WAFER_CENTER_X_MM, y - cfg.WAFER_CENTER_Y_MM)
        for x, y in generate_wafer_pad_centers()
    ]
    pad_pts = [(cfg.WAFER_CENTER_X_MM + dx, wafer_center_y_mm + dy) for dx, dy in base_pad_offsets]
    rim_pts = _sample_continuous_wafer_circle(wafer_center_y_mm=wafer_center_y_mm)

    cy_fixed = cfg.CHAMBER_CENTER_Y_MM
    cy_flush = wafer_center_y_mm + cfg.WAFER_RADIUS_MM - cfg.CHAMBER_RADIUS_MM
    motor_l = (-cfg.D_MM / 2.0, 0.0)
    motor_r = (cfg.D_MM / 2.0, 0.0)

    pad_ik: list[tuple[float, float, float, float, float]] = []
    min_clr_fixed = float("inf")
    min_clr_flush = float("inf")
    for px, py in pad_pts:
        try:
            ik = solve_ik(px, py, check_chamber=False)
        except ValueError:
            continue
        pad_ik.append((px, py, ik.theta_l_deg, ik.theta_r_deg, ik.transmission_deg))
        for jx, jy in (motor_l, motor_r, ik.elbow_l_mm, ik.elbow_r_mm, (px, py)):
            min_clr_fixed = min(
                min_clr_fixed,
                cfg.CHAMBER_RADIUS_MM - math.hypot(jx - cfg.CHAMBER_CENTER_X_MM, jy - cy_fixed),
            )
            min_clr_flush = min(
                min_clr_flush,
                cfg.CHAMBER_RADIUS_MM - math.hypot(jx - cfg.CHAMBER_CENTER_X_MM, jy - cy_flush),
            )

    rim_ik: list[tuple[float, float, float, float, float]] = []
    for px, py in rim_pts:
        ik = solve_ik(px, py, check_chamber=False)
        rim_ik.append((px, py, ik.theta_l_deg, ik.theta_r_deg, ik.transmission_deg))

    gear_metrics: list[GearRatioMetrics] = []
    pad_errs_16_6 = np.zeros(len(pad_ik), dtype=float)
    pad_errs_16_5 = np.zeros(len(pad_ik), dtype=float)

    for ms in microstep_modes:
        for gr in gear_ratios:
            steps_per_deg = (cfg.FULL_STEPS_PER_REV * ms * gr) / 360.0
            half_deg = 0.5 / steps_per_deg

            p_errs = [
                _worst_box_err(px, py, tl, tr, half_deg) for px, py, tl, tr, _ in pad_ik
            ]
            r_errs = [
                _worst_box_err(px, py, tl, tr, half_deg) for px, py, tl, tr, _ in rim_ik
            ]

            if ms == 16 and math.isclose(gr, 6.0):
                pad_errs_16_6 = np.array(p_errs, dtype=float)
            if ms == 16 and math.isclose(gr, 5.0):
                pad_errs_16_5 = np.array(p_errs, dtype=float)

            gear_metrics.append(
                GearRatioMetrics(
                    microstepping=ms,
                    gear_ratio=gr,
                    steps_per_deg=steps_per_deg,
                    pad_max_error_mm=max(p_errs),
                    pad_mean_error_mm=float(np.mean(p_errs)),
                    pad_pct_pass=100.0
                    * sum(1 for e in p_errs if e <= cfg.SPEC_MAX_POS_ERROR_MM)
                    / len(p_errs),
                    rim_max_error_mm=max(r_errs),
                    rim_mean_error_mm=float(np.mean(r_errs)),
                    rim_pct_pass=100.0
                    * sum(1 for e in r_errs if e <= cfg.SPEC_MAX_POS_ERROR_MM)
                    / len(r_errs),
                )
            )

    def _min_gear(ms: int, use_rim: bool) -> int | None:
        cands = [
            int(round(g.gear_ratio))
            for g in gear_metrics
            if g.microstepping == ms
            and (g.rim_max_error_mm if use_rim else g.pad_max_error_mm)
            <= cfg.SPEC_MAX_POS_ERROR_MM
        ]
        return min(cands) if cands else None

    pad_gammas = np.array([g for _, _, _, _, g in pad_ik], dtype=float)
    rim_gammas = np.array([g for _, _, _, _, g in rim_ik], dtype=float)
    n_lt_25 = int(np.sum(pad_gammas < 25.0))

    # 10 mm step moves & torque margin at this wafer placement
    wx = cfg.WAFER_CENTER_X_MM
    wy = wafer_center_y_mm
    moves_10mm = [
        simulate_coordinated_move(f"{name} 10mm +X Center", (wx, wy), (wx + 10.0, wy)),
        simulate_coordinated_move(f"{name} 10mm +Y Center", (wx, wy), (wx, wy + 10.0)),
        simulate_coordinated_move(f"{name} 10mm South +X", (wx, wy - 140.0), (wx + 10.0, wy - 140.0)),
        simulate_coordinated_move(f"{name} 10mm West +Y", (wx - 140.0, wy), (wx - 140.0, wy + 10.0)),
    ]
    min_10mm_speed = min(m.avg_cartesian_speed_mm_s for m in moves_10mm)
    max_10mm_time = max(m.total_time_s for m in moves_10mm)
    min_torque_margin = min(m.torque_margin_ratio for m in moves_10mm)

    # Dwell drift at this wafer center (30 s official and 2 s demo, energized vs disabled)
    d30_ena = simulate_dwell_drift(demo_mode=False, holding_torque_enabled=True, target_xy_mm=(wx, wy))
    d30_dis = simulate_dwell_drift(demo_mode=False, holding_torque_enabled=False, target_xy_mm=(wx, wy))
    d2_ena = simulate_dwell_drift(demo_mode=True, holding_torque_enabled=True, target_xy_mm=(wx, wy))
    d2_dis = simulate_dwell_drift(demo_mode=True, holding_torque_enabled=False, target_xy_mm=(wx, wy))

    return VersionEvaluation(
        name=name,
        wafer_center_y_mm=wafer_center_y_mm,
        offset_from_cad_mm=wafer_center_y_mm - cfg.WAFER_CENTER_Y_MM,
        base_to_wafer_gap_mm=wafer_center_y_mm - cfg.WAFER_RADIUS_MM,
        reachable_pads=len(pad_ik),
        total_pads=len(pad_pts),
        pad_xs=np.array([p[0] for p in pad_ik], dtype=float),
        pad_ys=np.array([p[1] for p in pad_ik], dtype=float),
        pad_gammas=pad_gammas,
        pad_errs_1_16_6to1=pad_errs_16_6,
        pad_errs_1_16_5to1=pad_errs_16_5,
        min_gamma_pads_deg=float(np.min(pad_gammas)),
        min_gamma_rim_deg=float(np.min(rim_gammas)),
        pads_gamma_lt_25_count=n_lt_25,
        pads_gamma_lt_25_pct=100.0 * n_lt_25 / max(1, len(pad_ik)),
        min_wall_clearance_fixed_mm=min_clr_fixed,
        min_wall_clearance_flush_mm=min_clr_flush,
        gear_metrics=tuple(gear_metrics),
        min_gear_1_16_pads=_min_gear(16, use_rim=False),
        min_gear_1_16_rim=_min_gear(16, use_rim=True),
        min_gear_1_32_pads=_min_gear(32, use_rim=False),
        min_gear_1_32_rim=_min_gear(32, use_rim=True),
        min_10mm_avg_speed_mm_s=min_10mm_speed,
        max_10mm_time_s=max_10mm_time,
        min_torque_margin_ratio=min_torque_margin,
        drift_30s_energized_mm=d30_ena.max_drift_during_dwell_mm,
        drift_30s_disabled_mm=d30_dis.max_drift_during_dwell_mm,
        drift_2s_energized_mm=d2_ena.max_drift_during_dwell_mm,
        drift_2s_disabled_mm=d2_dis.max_drift_during_dwell_mm,
    )


def _save_comparison_wafer_heatmaps(
    ver_a: VersionEvaluation,
    ver_b: VersionEvaluation,
    out_path: Path,
) -> None:
    """2x2 side-by-side heatmaps (Error + Gamma) with identical colorbars and axis scales."""
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 11.2), sharex=True, sharey=True)

    # Shared axis bounds & shared color limits across Version A and Version B
    xlim = (-165.0, 165.0)
    ylim = (30.0, 368.0)
    err_vmin, err_vmax = 0.0, 0.25
    gam_vmin, gam_vmax = 18.0, 95.0

    rows = (
        (0, ver_a, "Version A: Baseline CAD (WAFER_CENTER_Y = 204.3 mm)"),
        (1, ver_b, "Version B: Proposed -10 mm (WAFER_CENTER_Y = 194.3 mm)"),
    )
    sc_err = None
    sc_gam = None

    for row_idx, ver, row_title in rows:
        ax_e = axes[row_idx, 0]
        ax_g = axes[row_idx, 1]

        # Left column: Quantization error at A4988 1/16 + 6:1
        sc_err = ax_e.scatter(
            ver.pad_xs,
            ver.pad_ys,
            c=ver.pad_errs_1_16_6to1,
            cmap="viridis",
            s=16,
            vmin=err_vmin,
            vmax=err_vmax,
        )
        ax_e.add_patch(
            plt.Circle(
                (cfg.WAFER_CENTER_X_MM, ver.wafer_center_y_mm),
                cfg.WAFER_RADIUS_MM,
                fill=False,
                edgecolor="#222222",
                lw=1.6,
            )
        )
        ax_e.set_aspect("equal")
        ax_e.set_xlim(*xlim)
        ax_e.set_ylim(*ylim)
        ax_e.grid(True, linestyle="--", alpha=0.35)
        ax_e.set_title(
            f"{row_title}\n1/16 + 6:1 Max Pad Error = {float(np.max(ver.pad_errs_1_16_6to1)):.4f} mm",
            fontsize=10,
        )
        ax_e.set_ylabel("Y (mm)")
        if row_idx == 1:
            ax_e.set_xlabel("X (mm)")

        # Right column: Transmission angle gamma with gamma < 25 deg contour/rings
        sc_gam = ax_g.scatter(
            ver.pad_xs,
            ver.pad_ys,
            c=ver.pad_gammas,
            cmap="plasma",
            s=16,
            vmin=gam_vmin,
            vmax=gam_vmax,
        )
        low_mask = ver.pad_gammas < 25.0
        if np.any(low_mask):
            ax_g.scatter(
                ver.pad_xs[low_mask],
                ver.pad_ys[low_mask],
                facecolors="none",
                edgecolors="#ff0000",
                linewidths=1.5,
                s=44,
                label=f"gamma < 25 deg ({ver.pads_gamma_lt_25_count} pads)",
                zorder=5,
            )
            ax_g.legend(loc="lower right", fontsize=8.5, framealpha=0.92)
        else:
            ax_g.text(
                0.97,
                0.05,
                "0 pads with gamma < 25 deg",
                transform=ax_g.transAxes,
                ha="right",
                va="bottom",
                fontsize=8.8,
                fontweight="bold",
                color="#1b7837",
                bbox=dict(boxstyle="round,pad=0.3", facecolor="white", edgecolor="#1b7837", alpha=0.92),
            )
        ax_g.add_patch(
            plt.Circle(
                (cfg.WAFER_CENTER_X_MM, ver.wafer_center_y_mm),
                cfg.WAFER_RADIUS_MM,
                fill=False,
                edgecolor="#222222",
                lw=1.6,
            )
        )
        ax_g.set_aspect("equal")
        ax_g.set_xlim(*xlim)
        ax_g.set_ylim(*ylim)
        ax_g.grid(True, linestyle="--", alpha=0.35)
        ax_g.set_title(
            f"{row_title}\nMin gamma = {ver.min_gamma_pads_deg:.2f} deg (Pads), {ver.min_gamma_rim_deg:.2f} deg (Rim)",
            fontsize=10,
        )
        if row_idx == 1:
            ax_g.set_xlabel("X (mm)")

    fig.subplots_adjust(left=0.06, right=0.91, top=0.93, bottom=0.06, wspace=0.22, hspace=0.20)
    cbar_ax1 = fig.add_axes([0.465, 0.12, 0.015, 0.76])
    cbar1 = fig.colorbar(sc_err, cax=cbar_ax1)
    cbar1.set_label("Worst-Case Position Error (mm) [1/16 + 6:1]")

    cbar_ax2 = fig.add_axes([0.925, 0.12, 0.015, 0.76])
    cbar2 = fig.colorbar(sc_gam, cax=cbar_ax2)
    cbar2.set_label("Transmission Angle gamma (deg)")

    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def _save_comparison_gear_ratios(
    ver_a: VersionEvaluation,
    ver_b: VersionEvaluation,
    out_path: Path,
) -> None:
    """Side-by-side max error vs gear ratio for Version A vs Version B against 0.25 mm spec."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.4, 5.4), sharey=True)

    ratios = list(COMPARE_GEAR_RATIOS)
    x_pos = np.arange(len(ratios))

    def _series(ver: VersionEvaluation, ms: int, use_rim: bool) -> list[float]:
        return [
            (g.rim_max_error_mm if use_rim else g.pad_max_error_mm)
            for g in ver.gear_metrics
            if g.microstepping == ms
        ]

    y_max = max(max(_series(ver_a, 16, True)), max(_series(ver_b, 16, True))) * 1.12

    for ax, use_rim, title in (
        (ax1, False, "657 Wafer Pad Centers — Max Worst-Case Error"),
        (ax2, True, "Full Continuous 300 mm Wafer Rim — Max Worst-Case Error"),
    ):
        ax.plot(x_pos, _series(ver_a, 16, use_rim), "o-", color="#d62728", lw=2.2, label="Version A (204.3 mm) — 1/16 A4988")
        ax.plot(x_pos, _series(ver_b, 16, use_rim), "s-", color="#2ca02c", lw=2.2, label="Version B (194.3 mm) — 1/16 A4988")
        ax.plot(x_pos, _series(ver_a, 32, use_rim), "^--", color="#ff7f0e", lw=1.6, alpha=0.85, label="Version A (204.3 mm) — 1/32 Ref")
        ax.plot(x_pos, _series(ver_b, 32, use_rim), "v--", color="#1f77b4", lw=1.6, alpha=0.85, label="Version B (194.3 mm) — 1/32 Ref")
        ax.axhline(
            cfg.SPEC_MAX_POS_ERROR_MM,
            color="#222222",
            linestyle=":",
            lw=2.0,
            label="Spec Threshold (0.25 mm)",
        )
        # Annotate 5:1 and 6:1 values for 1/16 A4988
        s_a16 = _series(ver_a, 16, use_rim)
        s_b16 = _series(ver_b, 16, use_rim)
        for idx in (2, 3, 4):  # 4:1, 5:1, 6:1
            ax.annotate(f"{s_a16[idx]:.3f}", (x_pos[idx], s_a16[idx]), textcoords="offset points", xytext=(0, 7), ha="center", fontsize=7.8, color="#d62728")
            ax.annotate(f"{s_b16[idx]:.3f}", (x_pos[idx], s_b16[idx]), textcoords="offset points", xytext=(0, -13), ha="center", fontsize=7.8, color="#2ca02c")

        ax.set_title(title)
        ax.set_xlabel("Gear Ratio (N:1)")
        ax.set_xticks(x_pos)
        ax.set_xticklabels([f"{int(r)}:1" for r in ratios])
        ax.set_ylim(0.0, y_max)
        ax.grid(True, linestyle="--", alpha=0.35)
        ax.legend(loc="upper right", fontsize=8.2, framealpha=0.92)

    ax1.set_ylabel("Max Worst-Case Positioning Error (mm)")
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def _save_comparison_wafer_y_optimum(
    rows: Sequence[WaferYSensitivityRow],
    out_path: Path,
) -> None:
    """3-panel optimum justification across offsets 0, -10, -20, -30, -40 mm."""
    fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(15.2, 4.9))

    offsets = [r.wafer_center_y_mm - cfg.WAFER_CENTER_Y_MM for r in rows]
    x_pos = np.arange(len(offsets))
    x_labels = [f"{int(round(o)):+d} mm\n({r.wafer_center_y_mm:.1f})" for o, r in zip(offsets, rows)]

    min_g = [r.min_gamma_deg for r in rows]
    err_6 = [r.max_error_1_16_geared_mm for r in rows]
    err_5 = [r.max_error_1_16_direct_mm / 5.0 for r in rows]
    err_4 = [r.max_error_1_16_direct_mm / 4.0 for r in rows]
    clr = [r.min_chamber_clearance_mm for r in rows]

    # Highlight the -10 mm optimum column (index 1) in all 3 panels
    for ax in (ax1, ax2, ax3):
        ax.axvspan(0.65, 1.35, color="#2ca02c", alpha=0.12, label="Recommended (-10 mm)")
        ax.set_xticks(x_pos)
        ax.set_xticklabels(x_labels, fontsize=8.5)
        ax.set_xlabel("Wafer Y Shift from CAD (mm)")
        ax.grid(True, linestyle="--", alpha=0.35)

    # Panel 1: Min transmission angle gamma
    ax1.plot(x_pos, min_g, "o-", color="#9467bd", lw=2.2, label="Min gamma (657 pads)")
    ax1.axhline(25.0, color="#d62728", linestyle="--", lw=1.5, label="Warning (25 deg)")
    ax1.set_title("Min Transmission Angle gamma")
    ax1.set_ylabel("Min gamma (deg)")
    ax1.legend(loc="lower right", fontsize=8.0)

    # Panel 2: Max pad error at 1/16 A4988 for 4:1, 5:1, 6:1
    ax2.plot(x_pos, err_4, "^--", color="#ff7f0e", lw=1.8, label="1/16 + 4:1 Gear")
    ax2.plot(x_pos, err_5, "s-", color="#1f77b4", lw=2.0, label="1/16 + 5:1 Gear")
    ax2.plot(x_pos, err_6, "o-", color="#2ca02c", lw=2.2, label="1/16 + 6:1 Gear")
    ax2.axhline(0.25, color="#222222", linestyle=":", lw=1.8, label="Spec Limit (0.25 mm)")
    ax2.set_title("Max 657-Pad Error (A4988 1/16)")
    ax2.set_ylabel("Max Position Error (mm)")
    ax2.legend(loc="upper right", fontsize=8.0)

    # Panel 3: Fixed-chamber wall clearance (peaks at 18.05 mm at -10 mm!)
    bars = ax3.bar(
        x_pos,
        clr,
        color=["#2ca02c" if c >= 15.0 else ("#1f77b4" if c >= 0.0 else "#d62728") for c in clr],
        edgecolor="#222222",
        width=0.52,
    )
    ax3.axhline(0.0, color="#222222", lw=1.4)
    for bar, val, r in zip(bars, clr, rows):
        y_txt = val + 0.8 if val >= 0 else val - 2.2
        tag = f"{val:.1f} mm" + ("" if r.feasible_100pct else "\n(DEAD-ZONE)")
        ax3.text(bar.get_x() + bar.get_width() / 2.0, y_txt, tag, ha="center", va="bottom" if val >= 0 else "top", fontsize=8.0, fontweight="bold")
    ax3.set_title("Fixed-Chamber Wall Clearance (Peak @ -10 mm)")
    ax3.set_ylabel("Min Wall Clearance (mm)")
    ax3.set_ylim(-11.0, 22.5)

    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def run_dual_version_comparison(save_plots: bool = True) -> DualVersionComparisonResult:
    """Execute full Version A (204.3 mm) vs Version B (194.3 mm) comparison and save plots."""
    ver_a = evaluate_wafer_version("Version A (Baseline CAD 204.3 mm)", VERSION_A_Y_MM)
    ver_b = evaluate_wafer_version("Version B (Proposed -10 mm 194.3 mm)", VERSION_B_Y_MM)
    sens_rows = tuple(
        run_wafer_y_sensitivity_sweep(
            wafer_y_values_mm=(204.3, 194.3, 184.3, 174.3, 164.3),
            geared_ratio=cfg.GEAR_RATIO,
        )
    )

    if save_plots:
        PLOTS_DIR.mkdir(parents=True, exist_ok=True)
        _save_comparison_wafer_heatmaps(ver_a, ver_b, PLOTS_DIR / "comparison_wafer_heatmaps.png")
        _save_comparison_gear_ratios(ver_a, ver_b, PLOTS_DIR / "comparison_gear_ratios.png")
        _save_comparison_wafer_y_optimum(sens_rows, PLOTS_DIR / "comparison_wafer_y_optimum.png")

    all_passed = (
        ver_a.reachable_pads == ver_a.total_pads
        and ver_b.reachable_pads == ver_b.total_pads
        and ver_a.min_10mm_avg_speed_mm_s >= cfg.SPEC_MIN_TRAVEL_SPEED_MM_S
        and ver_b.min_10mm_avg_speed_mm_s >= cfg.SPEC_MIN_TRAVEL_SPEED_MM_S
        and ver_a.drift_30s_energized_mm == 0.0
        and ver_b.drift_30s_energized_mm == 0.0
        and ver_a.drift_30s_disabled_mm >= cfg.SPEC_MIN_DRIFT_DISABLED_MM
        and ver_b.drift_30s_disabled_mm >= cfg.SPEC_MIN_DRIFT_DISABLED_MM
        and ver_b.pads_gamma_lt_25_count == 0
        and ver_b.min_wall_clearance_fixed_mm > ver_a.min_wall_clearance_fixed_mm
    )
    return DualVersionComparisonResult(
        version_a=ver_a,
        version_b=ver_b,
        sensitivity_rows=sens_rows,
        all_passed=all_passed,
    )
