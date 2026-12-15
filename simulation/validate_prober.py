"""ChillMotion Prober — Deterministic Simulation & Validation Suite.

Run with:
    .venv\\Scripts\\python.exe simulation/validate_prober.py
    .venv\\Scripts\\python.exe simulation/validate_prober.py --no-plots
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

# Ensure repo root is on sys.path when executed as `python simulation/validate_prober.py`
REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from simulation import config as cfg
from simulation.drift_model import DriftSimulationResult, simulate_dwell_drift
from simulation.dual_version_compare import run_dual_version_comparison
from simulation.gcode_validator import (
    validate_firmware_gcode_controller,
    validate_geared_accuracy_gcode,
)
from simulation.kinematics import (
    GearRatioStudyRow,
    QuantizationSample,
    WaferYSensitivityRow,
    evaluate_wafer_workspace,
    run_microstep_gear_ratio_study,
    run_wafer_y_sensitivity_sweep,
)
from simulation.motion_profile import (
    DwellCycleResult,
    MoveSimulationResult,
    simulate_coordinated_move,
    simulate_nonblocking_dwell_fsm,
)

PLOTS_DIR = Path(__file__).resolve().parent / "plots"


def _status_str(ok: bool) -> str:
    return "PASS" if ok else "FAIL"


def _save_quantization_and_gamma_plot(
    grid_samples: list[QuantizationSample],
    out_path: Path,
) -> None:
    """Plot worst-case quantization error AND transmission angle gamma (highlighting gamma < 25 deg)."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.6))

    xs = [s.x_mm for s in grid_samples]
    ys = [s.y_mm for s in grid_samples]
    errs = [s.worst_case_box_error_mm for s in grid_samples]
    gammas = [s.transmission_deg for s in grid_samples]

    # Panel 1: Quantization error heatmap (A4988 1/16 + 6:1)
    sc1 = ax1.scatter(xs, ys, c=errs, cmap="viridis", s=16, vmin=0.0, vmax=cfg.SPEC_MAX_POS_ERROR_MM)
    ax1.add_patch(
        plt.Circle(
            (cfg.WAFER_CENTER_X_MM, cfg.WAFER_CENTER_Y_MM),
            cfg.WAFER_RADIUS_MM,
            fill=False,
            edgecolor="#222222",
            linewidth=1.6,
        )
    )
    ax1.set_aspect("equal")
    ax1.set_title(
        f"Worst-Case Error (A4988 1/{cfg.MICROSTEPPING} + {cfg.GEAR_RATIO:.0f}:1 Gear)"
    )
    ax1.set_xlabel("X (mm)")
    ax1.set_ylabel("Y (mm)")
    ax1.grid(True, linestyle="--", alpha=0.35)
    cbar1 = fig.colorbar(sc1, ax=ax1)
    cbar1.set_label("Worst-Case Position Error (mm)")

    # Panel 2: Transmission angle gamma across the 300 mm wafer, highlighting gamma < 25 deg
    sc2 = ax2.scatter(xs, ys, c=gammas, cmap="plasma", s=16, vmin=15.0, vmax=95.0)
    low_gamma = [s for s in grid_samples if s.transmission_deg < 25.0]
    if low_gamma:
        ax2.scatter(
            [s.x_mm for s in low_gamma],
            [s.y_mm for s in low_gamma],
            facecolors="none",
            edgecolors="#ff0000",
            linewidths=1.4,
            s=42,
            label=f"gamma < 25 deg ({len(low_gamma)} pads)",
            zorder=5,
        )
    ax2.add_patch(
        plt.Circle(
            (cfg.WAFER_CENTER_X_MM, cfg.WAFER_CENTER_Y_MM),
            cfg.WAFER_RADIUS_MM,
            fill=False,
            edgecolor="#222222",
            linewidth=1.6,
        )
    )
    ax2.set_aspect("equal")
    ax2.set_title("Transmission Angle gamma (< 25 deg Highlighted)")
    ax2.set_xlabel("X (mm)")
    ax2.set_ylabel("Y (mm)")
    ax2.grid(True, linestyle="--", alpha=0.35)
    if low_gamma:
        ax2.legend(loc="lower right", fontsize=8.5, framealpha=0.92)
    cbar2 = fig.colorbar(sc2, ax=ax2)
    cbar2.set_label("Transmission Angle gamma (deg)")

    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def _save_gear_ratio_trade_plot(
    study_rows: list[GearRatioStudyRow],
    out_path: Path,
) -> None:
    """Plot max wafer error & % coverage <= 0.25 mm vs gear ratio for 1/16 and 1/32 microstepping."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.2, 5.2))

    rows_16 = [r for r in study_rows if r.microstepping == 16]
    rows_32 = [r for r in study_rows if r.microstepping == 32]
    ratios = [r.gear_ratio for r in rows_16]

    # Left: Worst-case error (continuous 300 mm circle & 657 pads) vs gear ratio
    ax1.plot(
        ratios,
        [r.max_error_full_circle_mm for r in rows_16],
        "o-",
        color="#d62728",
        lw=2.2,
        label="1/16 A4988 — Full 300 mm Circle",
    )
    ax1.plot(
        ratios,
        [r.max_error_657_pads_mm for r in rows_16],
        "s--",
        color="#ff7f0e",
        lw=1.8,
        label="1/16 A4988 — 657 Pad Centers",
    )
    ax1.plot(
        ratios,
        [r.max_error_full_circle_mm for r in rows_32],
        "^-",
        color="#1f77b4",
        lw=2.0,
        label="1/32 DRV8825 — Full 300 mm Circle",
    )
    ax1.axhline(
        cfg.SPEC_MAX_POS_ERROR_MM,
        color="#2ca02c",
        linestyle="--",
        lw=1.8,
        label=f"Spec Limit ({cfg.SPEC_MAX_POS_ERROR_MM:.2f} mm)",
    )
    ax1.set_title("Worst-Case Position Error vs. Gear Ratio")
    ax1.set_xlabel("Gear Ratio (N:1)")
    ax1.set_ylabel("Max Worst-Case Error (mm)")
    ax1.set_xticks(ratios)
    ax1.set_xticklabels([f"{int(r)}:1" for r in ratios])
    ax1.grid(True, linestyle="--", alpha=0.35)
    ax1.legend(loc="upper right", fontsize=8.5)

    # Right: % of 300 mm wafer meeting <= 0.25 mm spec vs gear ratio
    ax2.plot(
        ratios,
        [r.pct_full_circle_pass for r in rows_16],
        "o-",
        color="#d62728",
        lw=2.2,
        label="1/16 A4988 — Full 300 mm Circle",
    )
    ax2.plot(
        ratios,
        [r.pct_657_pads_pass for r in rows_16],
        "s--",
        color="#ff7f0e",
        lw=1.8,
        label="1/16 A4988 — 657 Pad Centers",
    )
    ax2.plot(
        ratios,
        [r.pct_full_circle_pass for r in rows_32],
        "^-",
        color="#1f77b4",
        lw=2.0,
        label="1/32 DRV8825 — Full 300 mm Circle",
    )
    ax2.axhline(100.0, color="#2ca02c", linestyle="--", lw=1.6, label="100% Coverage Target")
    ax2.set_title("Wafer Area Meeting <= 0.25 mm Spec vs. Gear Ratio")
    ax2.set_xlabel("Gear Ratio (N:1)")
    ax2.set_ylabel("Wafer Coverage <= 0.25 mm (%)")
    ax2.set_xticks(ratios)
    ax2.set_xticklabels([f"{int(r)}:1" for r in ratios])
    ax2.set_ylim(0.0, 106.0)
    ax2.grid(True, linestyle="--", alpha=0.35)
    ax2.legend(loc="lower right", fontsize=8.5)

    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def _save_wafer_y_sensitivity_plot(
    rows: list[WaferYSensitivityRow],
    out_path: Path,
) -> None:
    """Plot non-destructive WAFER_CENTER_Y sensitivity sweep (min gamma & worst-case error)."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.0, 5.0))

    wys = [r.wafer_center_y_mm for r in rows]
    gaps = [r.base_to_wafer_gap_mm for r in rows]
    min_g = [r.min_gamma_deg for r in rows]
    err_dir = [r.max_error_1_16_direct_mm for r in rows]
    err_gear = [r.max_error_1_16_geared_mm for r in rows]

    ax1.plot(wys, min_g, "o-", color="#9467bd", lw=2.2, label="Min Transmission Angle gamma (deg)")
    ax1.axhline(25.0, color="#d62728", linestyle="--", lw=1.5, label="Low-gamma Warning (25 deg)")
    ax1.axhline(30.0, color="#2ca02c", linestyle=":", lw=1.5, label="Preferred Floor (30 deg)")
    for wy, gap, g in zip(wys, gaps, min_g):
        ax1.annotate(f"gap={gap:.1f}", (wy, g), textcoords="offset points", xytext=(0, 8), ha="center", fontsize=8)
    ax1.invert_xaxis()
    ax1.set_title("Non-Destructive WAFER_CENTER_Y Sweep: Min gamma")
    ax1.set_xlabel("WAFER_CENTER_Y (mm)  [CAD Baseline = 204.3 mm -> Closer to Base]")
    ax1.set_ylabel("Min Transmission Angle gamma (deg)")
    ax1.grid(True, linestyle="--", alpha=0.35)
    ax1.legend(loc="lower right", fontsize=8.5)

    ax2.plot(wys, err_dir, "o-", color="#d62728", lw=2.2, label="1/16 Direct Drive (1:1)")
    ax2.plot(wys, err_gear, "s-", color="#2ca02c", lw=2.2, label=f"1/16 Geared ({cfg.GEAR_RATIO:.0f}:1)")
    ax2.axhline(
        cfg.SPEC_MAX_POS_ERROR_MM,
        color="#1f77b4",
        linestyle="--",
        lw=1.6,
        label=f"Spec Limit ({cfg.SPEC_MAX_POS_ERROR_MM:.2f} mm)",
    )
    ax2.invert_xaxis()
    ax2.set_title("Non-Destructive WAFER_CENTER_Y Sweep: Max Pad Error")
    ax2.set_xlabel("WAFER_CENTER_Y (mm)  [CAD Baseline = 204.3 mm -> Closer to Base]")
    ax2.set_ylabel("Max Worst-Case Pad Error (mm)")
    ax2.grid(True, linestyle="--", alpha=0.35)
    ax2.legend(loc="upper right", fontsize=8.5)

    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def _save_motion_profile_plot(move: MoveSimulationResult, out_path: Path) -> None:
    fig, axes = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True)

    axes[0].plot(move.time_s, move.vel_l_deg_s, label="Left Joint Vel (deg/s)", color="#1f77b4", lw=2.0)
    axes[0].plot(move.time_s, move.vel_r_deg_s, label="Right Joint Vel (deg/s)", color="#d62728", lw=2.0, ls="--")
    axes[0].set_ylabel("Joint Speed (deg/s)")
    axes[0].set_title(
        f"Coordinated Trapezoidal Profile: {move.label} "
        f"({move.cartesian_dist_mm:.1f} mm in {move.total_time_s:.3f} s, "
        f"avg {move.avg_cartesian_speed_mm_s:.1f} mm/s)"
    )
    axes[0].grid(True, linestyle="--", alpha=0.35)
    axes[0].legend(loc="upper right")

    axes[1].plot(move.time_s, move.accel_l_deg_s2, label="Left Joint Accel (deg/s^2)", color="#1f77b4", lw=1.8)
    axes[1].plot(move.time_s, move.accel_r_deg_s2, label="Right Joint Accel (deg/s^2)", color="#d62728", lw=1.8, ls="--")
    axes[1].set_ylabel("Joint Accel (deg/s^2)")
    axes[1].grid(True, linestyle="--", alpha=0.35)
    axes[1].legend(loc="upper right")

    axes[2].plot(move.time_s, move.cartesian_speed_mm_s, label="Cartesian Probe Speed (mm/s)", color="#2ca02c", lw=2.2)
    axes[2].axhline(
        cfg.SPEC_MIN_TRAVEL_SPEED_MM_S,
        color="#ff7f0e",
        linestyle="--",
        lw=1.6,
        label=f"Min Spec ({cfg.SPEC_MIN_TRAVEL_SPEED_MM_S:.0f} mm/s)",
    )
    axes[2].set_xlabel("Time (s)")
    axes[2].set_ylabel("Probe Speed (mm/s)")
    axes[2].grid(True, linestyle="--", alpha=0.35)
    axes[2].legend(loc="upper right")

    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def _save_drift_plot(
    official_disabled: DriftSimulationResult,
    official_enabled: DriftSimulationResult,
    demo_disabled: DriftSimulationResult,
    demo_enabled: DriftSimulationResult,
    out_path: Path,
) -> None:
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.2))

    for ax, dis, ena, title in (
        (ax1, official_disabled, official_enabled, "Official Mode (30.0 s Dwell + 0.5 s Post-Hold)"),
        (ax2, demo_disabled, demo_enabled, "DEMO_MODE (2.0 s Dwell + 0.5 s Post-Hold)"),
    ):
        ax.plot(
            dis.time_s,
            dis.cartesian_drift_mm,
            color="#d62728",
            lw=2.0,
            label=f"Holding Torque DISABLED (max {dis.max_drift_during_dwell_mm:.3f} mm)",
        )
        ax.plot(
            ena.time_s,
            ena.cartesian_drift_mm,
            color="#2ca02c",
            lw=2.4,
            label=f"Holding Torque ENERGIZED (max {ena.max_drift_during_dwell_mm:.3f} mm)",
        )
        ax.axhline(
            cfg.SPEC_MAX_POS_ERROR_MM,
            color="#1f77b4",
            linestyle="--",
            lw=1.5,
            label=f"Position Tolerance ({cfg.SPEC_MAX_POS_ERROR_MM:.2f} mm)",
        )
        ax.axvspan(
            ena.dwell_duration_s,
            ena.total_window_s,
            color="#ff7f0e",
            alpha=0.16,
            label=f"POST_DWELL_HOLD ({cfg.POST_DWELL_HOLD_MS} ms)",
        )
        ax.set_title(title)
        ax.set_xlabel("Time After Move Completion (s)")
        ax.set_ylabel("Cartesian Probe Tip Drift (mm)")
        ax.grid(True, linestyle="--", alpha=0.35)
        ax.legend(loc="center right", fontsize=8.5, framealpha=0.92)

    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def run_validation(save_plots: bool = True) -> bool:
    """Execute all validation checks, print report, optionally save plots, return pass bool."""
    print("=" * 92)
    print(
        f"CHILLMOTION PROBER — 5-BAR LINKAGE SIMULATION & VALIDATION REPORT "
        f"(A4988 1/{cfg.MICROSTEPPING} + {cfg.GEAR_RATIO:g}:1)"
    )
    print("=" * 92)
    print(
        f"Kinematics: D={cfg.D_MM:.1f} mm, L1={cfg.L1_MM:.1f} mm, L2={cfg.L2_MM:.1f} mm, "
        f"ELBOW_L={cfg.ELBOW_L:+d}, ELBOW_R={cfg.ELBOW_R:+d}"
    )
    print(
        f"Wafer: {cfg.WAFER_DIAMETER_MM:.0f} mm dia @ ({cfg.WAFER_CENTER_X_MM:.1f}, "
        f"{cfg.WAFER_CENTER_Y_MM:.1f}) mm | Chamber: {cfg.CHAMBER_DIAMETER_MM:.0f} mm dia @ "
        f"({cfg.CHAMBER_CENTER_X_MM:.1f}, {cfg.CHAMBER_CENTER_Y_MM:.1f}) mm"
    )
    print(
        f"Hardware: Arduino Uno + CNC Shield v3 + A4988 (1/{cfg.MICROSTEPPING} microstepping) + "
        f"{cfg.GEAR_RATIO:.0f}:1 gear ratio -> {cfg.STEPS_PER_REV} steps/rev ({cfg.STEPS_PER_DEG:.3f} steps/deg)"
    )
    print(
        f"Motion: v_max={cfg.MAX_JOINT_SPEED_DEG_S:.1f} deg/s ({cfg.MAX_JOINT_SPEED_DEG_S * cfg.STEPS_PER_DEG:.1f} Hz "
        f"<= {cfg.ARDUINO_UNO_GRBL_MAX_STEP_HZ:.0f} Hz), a_max={cfg.MAX_JOINT_ACCEL_DEG_S2:.1f} deg/s^2 | "
        f"Dwell: Official={cfg.DWELL_OFFICIAL_MS} ms, Demo={cfg.DWELL_DEMO_MS} ms, "
        f"Settle={cfg.SETTLE_TIME_MS} ms, Post-Hold={cfg.POST_DWELL_HOLD_MS} ms"
    )

    fw_sync = cfg.check_firmware_config_sync()
    if fw_sync.found:
        print(
            f"Firmware config.h sync: {_status_str(fw_sync.matched)}"
            + ("" if fw_sync.matched else f" ({'; '.join(fw_sync.mismatches)})")
        )
    else:
        print("Firmware config.h sync: SKIPPED (firmware/config.h not found yet)")

    # -------------------------------------------------------------------------
    # 1. IK / FK & QUANTIZED STEPPER POSITIONING ACCURACY
    # -------------------------------------------------------------------------
    print(
        f"\n--- 1. 5-BAR IK/FK & QUANTIZED POSITIONING ACCURACY "
        f"(A4988 1/{cfg.MICROSTEPPING} + {cfg.GEAR_RATIO:g}:1) ---"
    )
    rep_samples, grid_samples = evaluate_wafer_workspace(
        microsteps=cfg.MICROSTEPPING, gear_ratio=cfg.GEAR_RATIO
    )

    print(
        f"{'Target':<28} {'(X, Y) mm':>16} {'Gamma':>7} {'IK-FK':>10} "
        f"{'Discrete':>10} {'WorstBox':>10} {'J_max':>9}"
    )
    for s in rep_samples:
        print(
            f"{s.label:<28} ({s.x_mm:6.1f},{s.y_mm:6.1f}) {s.transmission_deg:6.1f}d "
            f"{s.ik_fk_roundtrip_mm:9.2e} {s.discrete_step_error_mm:9.4f} "
            f"{s.worst_case_box_error_mm:9.4f} {s.jacobian_sigma_max_mm_per_deg:8.2f}"
        )

    max_rt_err = max(s.ik_fk_roundtrip_mm for s in grid_samples)
    max_disc_err = max(s.discrete_step_error_mm for s in grid_samples)
    worst_grid_sample = max(grid_samples, key=lambda s: s.worst_case_box_error_mm)
    min_gamma_sample = min(grid_samples, key=lambda s: s.transmission_deg)
    low_gamma_count = sum(1 for s in grid_samples if s.transmission_deg < 25.0)
    min_clearance = min(s.wall_clearance_mm for s in grid_samples)

    print(
        f"\nFull 300 mm Wafer Sweep ({len(grid_samples)} pads @ 1/{cfg.MICROSTEPPING} + {cfg.GEAR_RATIO:.0f}:1):"
    )
    print(f"  Max IK<->FK round-trip error : {max_rt_err:.3e} mm")
    print(f"  Max discrete step error      : {max_disc_err:.4f} mm")
    print(
        f"  Max worst-case box error     : {worst_grid_sample.worst_case_box_error_mm:.4f} mm "
        f"at ({worst_grid_sample.x_mm:.1f}, {worst_grid_sample.y_mm:.1f}) mm "
        f"(gamma={worst_grid_sample.transmission_deg:.2f} deg)"
    )
    print(
        f"  Min transmission angle gamma : {min_gamma_sample.transmission_deg:.2f} deg "
        f"({low_gamma_count}/{len(grid_samples)} pads < 25 deg; hard limit >= {cfg.GAMMA_HARD_MIN_DEG:.1f} deg)"
    )
    print(f"  Min chamber wall clearance   : {min_clearance:.2f} mm")

    # -------------------------------------------------------------------------
    # 1B. MICROSTEPPING & GEAR RATIO TRADE STUDY (1/16 & 1/32 x 1:1..6:1)
    # -------------------------------------------------------------------------
    print("\n--- 1B. HARDWARE MICROSTEPPING & GEAR-RATIO TRADE STUDY (SPEC <= 0.25 mm) ---")
    study_rows = run_microstep_gear_ratio_study(
        microstepping_modes=(16, 32),
        gear_ratios=(1.0, 2.0, 3.0, 4.0, 5.0, 6.0),
    )
    print(
        f"{'Mode':<10} {'Gear':>6} {'Steps/deg':>10} {'657-Pad Max':>12} {'657-Pad %<=0.25':>16} "
        f"{'Full-300mm Max':>15} {'Full-300mm %<=0.25':>19}"
    )
    for r in study_rows:
        tag = "  <-- SELECTED" if (r.microstepping == cfg.MICROSTEPPING and math.isclose(r.gear_ratio, cfg.GEAR_RATIO)) else ""
        print(
            f"1/{r.microstepping:<8d} {r.gear_ratio:4.0f}:1 {r.steps_per_deg:10.3f} "
            f"{r.max_error_657_pads_mm:10.4f}mm {r.pct_657_pads_pass:14.1f}% "
            f"{r.max_error_full_circle_mm:13.4f}mm {r.pct_full_circle_pass:17.1f}%{tag}"
        )

    selected_row = next(
        r
        for r in study_rows
        if r.microstepping == cfg.MICROSTEPPING and math.isclose(r.gear_ratio, cfg.GEAR_RATIO)
    )
    geared_spec_row = next(
        r
        for r in study_rows
        if r.microstepping == cfg.MICROSTEPPING and math.isclose(r.gear_ratio, 6.0)
    )
    check_ik_fk = max_rt_err < 1e-9
    check_pos_err = (
        geared_spec_row.passes_100pct_pads and geared_spec_row.passes_100pct_circle
    )

    # -------------------------------------------------------------------------
    # 1C. NON-DESTRUCTIVE WAFER_CENTER_Y SENSITIVITY SWEEP
    # -------------------------------------------------------------------------
    print("\n--- 1C. NON-DESTRUCTIVE WAFER_CENTER_Y SENSITIVITY SWEEP (cad_parameters.py UNCHANGED) ---")
    wafer_y_rows = run_wafer_y_sensitivity_sweep(
        wafer_y_values_mm=(204.3, 194.3, 184.3, 174.3, 164.3),
        geared_ratio=6.0,
    )
    print(
        f"{'WAFER_CENTER_Y':>15} {'Base Gap':>10} {'Reachable':>11} {'Min Gamma':>10} "
        f"{'% gamma<25d':>12} {'1/16 1:1 Max':>13} {'1/16 6:1 Max':>13} {'Wall Clr':>10}"
    )
    for w in wafer_y_rows:
        note = "*" if math.isclose(w.wafer_center_y_mm, cfg.WAFER_CENTER_Y_MM) else " "
        feas = "" if w.feasible_100pct else " (DEAD-ZONE)"
        print(
            f"{w.wafer_center_y_mm:11.1f}mm{note} {w.base_to_wafer_gap_mm:8.1f}mm "
            f"{w.reachable_pads:4d}/{w.total_pads:<4d} {w.min_gamma_deg:9.2f}d "
            f"{w.pct_pads_gamma_lt_25:11.1f}% {w.max_error_1_16_direct_mm:11.4f}mm "
            f"{w.max_error_1_16_geared_mm:11.4f}mm {w.min_chamber_clearance_mm:8.2f}mm{feas}"
        )

    # -------------------------------------------------------------------------
    # 2. VELOCITY / ACCELERATION PROFILE & 10 MM STEP SPEED
    # -------------------------------------------------------------------------
    print("\n--- 2. MOTION PROFILE, 10 MM STEP SPEED, STEP RATE & TORQUE MARGIN ---")
    wx, wy = cfg.WAFER_CENTER_X_MM, cfg.WAFER_CENTER_Y_MM
    test_moves = [
        ("10 mm Step (+X at Center)", (wx, wy), (wx + 10.0, wy)),
        ("10 mm Step (+Y at Center)", (wx, wy), (wx, wy + 10.0)),
        ("10 mm Step (South Edge +X)", (wx, wy - 140.0), (wx + 10.0, wy - 140.0)),
        ("10 mm Step (West Edge +Y)", (wx - 140.0, wy), (wx - 140.0, wy + 10.0)),
        ("100 mm Cross-Wafer Move", (wx - 50.0, wy - 50.0), (wx + 50.0, wy - 50.0)),
    ]
    move_results: list[MoveSimulationResult] = [
        simulate_coordinated_move(lbl, p0, p1) for lbl, p0, p1 in test_moves
    ]

    print(
        f"{'Move':<28} {'Dist':>7} {'Time':>7} {'AvgSpd':>10} {'PkSpd':>8} "
        f"{'StepHz':>8} {'TrqMgn':>7} {'Smooth':>7}"
    )
    for m in move_results:
        print(
            f"{m.label:<28} {m.cartesian_dist_mm:5.1f}mm {m.total_time_s:6.3f}s "
            f"{m.avg_cartesian_speed_mm_s:6.2f}mm/s {m.peak_cartesian_speed_mm_s:6.1f} "
            f"{m.peak_step_rate_hz:7.1f} {m.torque_margin_ratio:6.2f}x "
            f"{'OK' if m.smooth_profile_ok else 'FAIL':>7}"
        )

    moves_10mm = [m for m in move_results if math.isclose(m.cartesian_dist_mm, 10.0, abs_tol=1e-6)]
    max_10mm_time = max(m.total_time_s for m in moves_10mm)
    min_10mm_speed = min(m.avg_cartesian_speed_mm_s for m in moves_10mm)
    max_step_hz = max(m.peak_step_rate_hz for m in move_results)
    min_torque_margin = min(m.torque_margin_ratio for m in move_results)
    all_smooth = all(m.smooth_profile_ok for m in move_results)

    check_speed = (
        (min_10mm_speed >= cfg.SPEC_MIN_TRAVEL_SPEED_MM_S)
        and (max_10mm_time <= cfg.SPEC_MAX_10MM_MOVE_TIME_S)
        and (max_step_hz <= cfg.ARDUINO_UNO_GRBL_MAX_STEP_HZ)
    )
    check_no_skip = all_smooth and (min_torque_margin >= cfg.SPEC_MIN_TORQUE_MARGIN)

    # -------------------------------------------------------------------------
    # 3. NON-BLOCKING DWELL TIMER ACCURACY (OFFICIAL 30 s & DEMO 2 s)
    # -------------------------------------------------------------------------
    print("\n--- 3. NON-BLOCKING DWELL TIMER & POST-DWELL HOLD FSM ---")
    dwell_official: DwellCycleResult = simulate_nonblocking_dwell_fsm(demo_mode=False)
    dwell_demo: DwellCycleResult = simulate_nonblocking_dwell_fsm(demo_mode=True)

    for d in (dwell_official, dwell_demo):
        print(
            f"  {d.mode_name:<16} | target={d.target_dwell_ms:5d} ms, "
            f"measured={d.measured_dwell_ms:7.1f} ms (err={d.dwell_error_ms:.2f} ms) | "
            f"coils ON dwell={d.coils_energized_during_entire_dwell}, "
            f"post-hold({d.post_dwell_hold_ms} ms)={d.coils_energized_during_post_hold}, "
            f"released_after={d.coils_released_after_post_hold}"
        )

    check_dwell_official = (
        dwell_official.dwell_error_ms <= cfg.SPEC_DWELL_TOLERANCE_MS
        and dwell_official.coils_energized_during_entire_dwell
        and dwell_official.coils_energized_during_post_hold
        and dwell_official.coils_released_after_post_hold
        and not dwell_official.used_blocking_delay
    )
    check_dwell_demo = (
        dwell_demo.dwell_error_ms <= cfg.SPEC_DWELL_TOLERANCE_MS
        and dwell_demo.coils_energized_during_entire_dwell
        and dwell_demo.coils_energized_during_post_hold
        and dwell_demo.coils_released_after_post_hold
        and not dwell_demo.used_blocking_delay
    )

    # -------------------------------------------------------------------------
    # 4. MOTOR DRIFT MODEL DURING DWELL (DISABLED VS ENERGIZED)
    # -------------------------------------------------------------------------
    print("\n--- 4. MOTOR DRIFT DURING DWELL (HOLDING TORQUE DISABLED vs ENERGIZED) ---")
    off_dis = simulate_dwell_drift(demo_mode=False, holding_torque_enabled=False)
    off_ena = simulate_dwell_drift(demo_mode=False, holding_torque_enabled=True)
    dem_dis = simulate_dwell_drift(demo_mode=True, holding_torque_enabled=False)
    dem_ena = simulate_dwell_drift(demo_mode=True, holding_torque_enabled=True)

    for res in (off_dis, off_ena, dem_dis, dem_ena):
        tag = "ENERGIZED" if res.holding_torque_enabled else "DISABLED "
        print(
            f"  {res.mode_name:<16} [{tag}] | max_ang_drift={res.max_angular_drift_deg:7.3f} deg | "
            f"max_dwell_drift={res.max_drift_during_dwell_mm:7.4f} mm | "
            f"post_hold_drift={res.max_drift_during_post_hold_mm:7.4f} mm"
        )

    check_drift_energized = (
        off_ena.max_drift_during_dwell_mm <= cfg.SPEC_MAX_DRIFT_ENERGIZED_MM
        and off_ena.max_drift_during_post_hold_mm <= cfg.SPEC_MAX_DRIFT_ENERGIZED_MM
        and dem_ena.max_drift_during_dwell_mm <= cfg.SPEC_MAX_DRIFT_ENERGIZED_MM
        and dem_ena.max_drift_during_post_hold_mm <= cfg.SPEC_MAX_DRIFT_ENERGIZED_MM
    )
    check_drift_disabled_demonstrated = (
        off_dis.max_drift_during_dwell_mm >= cfg.SPEC_MIN_DRIFT_DISABLED_MM
        and dem_dis.max_drift_during_dwell_mm >= cfg.SPEC_MIN_DRIFT_DISABLED_MM
    )

    # -------------------------------------------------------------------------
    # 5. FIRMWARE PYTHON GRBL G-CODE CONTROLLER DIRECT VALIDATION (204.3 & 194.3 mm)
    # -------------------------------------------------------------------------
    print("\n--- 5. FIRMWARE PYTHON GRBL G-CODE CONTROLLER AUDIT (VERSION A 204.3 & VERSION B 194.3) ---")
    gcode_audits = validate_firmware_gcode_controller()
    gcode_geared = validate_geared_accuracy_gcode(gear_ratio=6.0)
    gcode_a_off, gcode_a_demo, gcode_a_rel, gcode_b_off, gcode_b_demo, gcode_b_rel = gcode_audits
    all_gcode_audits = (*gcode_audits, gcode_geared)
    for gc in all_gcode_audits:
        print(
            f"  {gc.mode_name:<40} | settings={_status_str(gc.grbl_settings_ok)} | "
            f"midrun_$1={gc.midrun_dollar1_count} | probe_safe={gc.all_g1_moves_retracted and gc.waypoint_probe_sequences_ok} | "
            f"G1={gc.g1_count:3d} (max_q={gc.max_g1_quantized_error_mm:.4f}mm, {gc.peak_step_rate_hz:.0f}Hz) | "
            f"stream={gc.streamer_commands_sent} cmds"
        )
    check_gcode_a_official = gcode_a_off.all_passed
    check_gcode_a_demo = gcode_a_demo.all_passed
    check_gcode_b_official = gcode_b_off.all_passed
    check_gcode_b_demo = gcode_b_demo.all_passed
    check_gcode_release_at_end = gcode_a_rel.all_passed and gcode_b_rel.all_passed
    check_gcode_geared_accuracy = gcode_geared.all_passed
    check_zero_midrun_eeprom = all(gc.zero_midrun_eeprom_writes_ok for gc in all_gcode_audits)
    check_probe_retract_safety = all(
        gc.probe_retract_before_first_g1
        and gc.all_g1_moves_retracted
        and gc.waypoint_probe_sequences_ok
        and gc.probe_guard_raises_on_deployed_g1
        for gc in all_gcode_audits
    )

    # -------------------------------------------------------------------------
    # 6. DUAL-VERSION COMPARISON: VERSION A (204.3 mm) VS VERSION B (194.3 mm)
    # -------------------------------------------------------------------------
    print("\n--- 6. DUAL-VERSION COMPARISON: VERSION A (204.3 mm) VS VERSION B (-10 mm, 194.3 mm) ---")
    dual = run_dual_version_comparison(save_plots=save_plots)
    va, vb = dual.version_a, dual.version_b
    print(
        f"  {'Metric':<42} {'Version A (204.3)':>20} {'Version B (194.3)':>20}"
    )
    print(f"  {'Base-to-wafer gap (mm)':<42} {va.base_to_wafer_gap_mm:>20.1f} {vb.base_to_wafer_gap_mm:>20.1f}")
    print(f"  {'Reachable pads':<42} {f'{va.reachable_pads}/{va.total_pads}':>20} {f'{vb.reachable_pads}/{vb.total_pads}':>20}")
    print(f"  {'Min gamma — 657 pads (deg)':<42} {va.min_gamma_pads_deg:>20.2f} {vb.min_gamma_pads_deg:>20.2f}")
    print(f"  {'Min gamma — 300 mm rim (deg)':<42} {va.min_gamma_rim_deg:>20.2f} {vb.min_gamma_rim_deg:>20.2f}")
    print(
        f"  {'Pads with gamma < 25 deg':<42} "
        f"{f'{va.pads_gamma_lt_25_count} ({va.pads_gamma_lt_25_pct:.2f}%)':>20} "
        f"{f'{vb.pads_gamma_lt_25_count} ({vb.pads_gamma_lt_25_pct:.2f}%)':>20}"
    )
    print(f"  {'Min wall clearance — fixed chamber (mm)':<42} {va.min_wall_clearance_fixed_mm:>20.2f} {vb.min_wall_clearance_fixed_mm:>20.2f}")
    print(f"  {'Min wall clearance — flush chamber (mm)':<42} {va.min_wall_clearance_flush_mm:>20.2f} {vb.min_wall_clearance_flush_mm:>20.2f}")
    print(f"  {'Min gear ratio @ 1/16 (657 pads <=0.25mm)':<42} {f'{va.min_gear_1_16_pads}:1':>20} {f'{vb.min_gear_1_16_pads}:1':>20}")
    print(f"  {'Min gear ratio @ 1/16 (300mm rim <=0.25mm)':<42} {f'{va.min_gear_1_16_rim}:1':>20} {f'{vb.min_gear_1_16_rim}:1':>20}")
    print(f"  {'Min 10 mm avg speed (mm/s)':<42} {va.min_10mm_avg_speed_mm_s:>20.2f} {vb.min_10mm_avg_speed_mm_s:>20.2f}")
    print(f"  {'Min dynamic torque margin':<42} {f'{va.min_torque_margin_ratio:.2f}x':>20} {f'{vb.min_torque_margin_ratio:.2f}x':>20}")
    print(f"  {'Dwell drift 30 s — ENERGIZED (mm)':<42} {va.drift_30s_energized_mm:>20.4f} {vb.drift_30s_energized_mm:>20.4f}")
    print(f"  {'Dwell drift 30 s — DISABLED (mm)':<42} {va.drift_30s_disabled_mm:>20.3f} {vb.drift_30s_disabled_mm:>20.3f}")

    # -------------------------------------------------------------------------
    # 7. SAVE VALIDATION PLOTS
    # -------------------------------------------------------------------------
    if save_plots:
        PLOTS_DIR.mkdir(parents=True, exist_ok=True)
        p_quant = PLOTS_DIR / "wafer_quantization_heatmap.png"
        p_gear = PLOTS_DIR / "gear_ratio_trade_study.png"
        p_wy = PLOTS_DIR / "wafer_y_sensitivity.png"
        p_motion = PLOTS_DIR / "motion_profile_10mm.png"
        p_drift = PLOTS_DIR / "dwell_drift_comparison.png"

        _save_quantization_and_gamma_plot(grid_samples, p_quant)
        _save_gear_ratio_trade_plot(study_rows, p_gear)
        _save_wafer_y_sensitivity_plot(wafer_y_rows, p_wy)
        _save_motion_profile_plot(move_results[0], p_motion)
        _save_drift_plot(off_dis, off_ena, dem_dis, dem_ena, p_drift)
        print(f"\nSaved 8 validation & dual-version comparison plots to: {PLOTS_DIR}")

    # -------------------------------------------------------------------------
    # 8. FINAL PASS / FAIL SUMMARY
    # -------------------------------------------------------------------------
    checks = [
        (f"Firmware config.h sync (1/{cfg.MICROSTEPPING} + {cfg.GEAR_RATIO:.0f}:1)", fw_sync.matched, "matched" if fw_sync.found else "skipped"),
        ("IK/FK round-trip accuracy (< 1e-9 mm)", check_ik_fk, f"max={max_rt_err:.2e} mm"),
        (
            f"Max positioning error <= {cfg.SPEC_MAX_POS_ERROR_MM:.2f} mm (100% 300 mm wafer)",
            check_pos_err,
            f"6:1={geared_spec_row.max_error_657_pads_mm:.4f}/{geared_spec_row.max_error_full_circle_mm:.4f} mm "
            f"(active 1/{cfg.MICROSTEPPING}+{cfg.GEAR_RATIO:g}:1={selected_row.max_error_657_pads_mm:.4f} mm)",
        ),
        (
            f"Travel speed >= 10 mm/s & Uno step rate <= 30 kHz",
            check_speed,
            f"min_10mm={min_10mm_speed:.2f} mm/s ({max_10mm_time:.3f} s), peak={max_step_hz:.0f} Hz",
        ),
        (
            f"Smooth accel/decel & torque margin >= {cfg.SPEC_MIN_TORQUE_MARGIN:.1f}x",
            check_no_skip,
            f"smooth={all_smooth}, min_margin={min_torque_margin:.2f}x",
        ),
        (
            "Dwell timer accuracy — Official (30,000 ms) + post-hold",
            check_dwell_official,
            f"measured={dwell_official.measured_dwell_ms:.1f} ms, err={dwell_official.dwell_error_ms:.2f} ms",
        ),
        (
            "Dwell timer accuracy — DEMO_MODE (2,000 ms) + post-hold",
            check_dwell_demo,
            f"measured={dwell_demo.measured_dwell_ms:.1f} ms, err={dwell_demo.dwell_error_ms:.2f} ms",
        ),
        (
            "Zero drift during dwell + post-hold (holding torque ENERGIZED)",
            check_drift_energized,
            f"30s={off_ena.max_drift_during_dwell_mm:.4f} mm, 2s={dem_ena.max_drift_during_dwell_mm:.4f} mm",
        ),
        (
            "Non-zero drift demonstrated when holding torque DISABLED",
            check_drift_disabled_demonstrated,
            f"30s={off_dis.max_drift_during_dwell_mm:.3f} mm, 2s={dem_dis.max_drift_during_dwell_mm:.3f} mm",
        ),
        (
            "GRBL G-code — Version A (204.3 mm) Official (30 s) & Demo (2 s)",
            check_gcode_a_official and check_gcode_a_demo,
            f"G1={gcode_a_off.g1_count}, max_q={gcode_a_off.max_g1_quantized_error_mm:.4f} mm, 10mm={gcode_a_off.step_10mm_speed_mm_s:.1f} mm/s",
        ),
        (
            "GRBL G-code — Version B (194.3 mm) Official (30 s) & Demo (2 s)",
            check_gcode_b_official and check_gcode_b_demo,
            f"G1={gcode_b_off.g1_count}, max_q={gcode_b_off.max_g1_quantized_error_mm:.4f} mm, 10mm={gcode_b_off.step_10mm_speed_mm_s:.1f} mm/s",
        ),
        (
            "GRBL G-code — Release-at-end ($1=25 once at job end, A & B)",
            check_gcode_release_at_end,
            f"A_ok={gcode_a_rel.end_release_ok}, B_ok={gcode_b_rel.end_release_ok}, midrun_$1=0",
        ),
        (
            "GRBL G-code — Geared 1/16 + 6:1 Accuracy Spec (<= 0.25 mm)",
            check_gcode_geared_accuracy,
            f"G1={gcode_geared.g1_count}, max_q={gcode_geared.max_g1_quantized_error_mm:.4f} mm, 10mm={gcode_geared.step_10mm_speed_mm_s:.1f} mm/s",
        ),
        (
            "GRBL G-code — Zero mid-run $1= EEPROM writes (all 7 runs)",
            check_zero_midrun_eeprom,
            "0 mid-run $1= commands across all modes & versions",
        ),
        (
            "GRBL G-code — Probe-retraction safety & ProbeSafetyError guard",
            check_probe_retract_safety,
            "startup M3 S0, all G1 retracted, deployed G1 rejected",
        ),
        (
            "Dual-version comparison (204.3 vs 194.3 mm, 3 plots generated)",
            dual.all_passed,
            f"min_gear 1/16: A={va.min_gear_1_16_pads}:1/{va.min_gear_1_16_rim}:1 -> B={vb.min_gear_1_16_pads}:1/{vb.min_gear_1_16_rim}:1",
        ),
    ]

    print("\n" + "=" * 92)
    print("VALIDATION SUMMARY")
    print("=" * 92)
    all_passed = True
    for name, ok, detail in checks:
        all_passed = all_passed and ok
        print(f"  [{_status_str(ok)}] {name:<62} | {detail}")
    print("=" * 92)
    print(f"OVERALL RESULT: {_status_str(all_passed)}")
    print("=" * 92)
    return all_passed


def main() -> None:
    parser = argparse.ArgumentParser(description="ChillMotion Prober Simulation & Validation Suite")
    parser.add_argument(
        "--no-plots",
        action="store_true",
        help="Run numerical validation without saving PNG plots",
    )
    args = parser.parse_args()
    ok = run_validation(save_plots=not args.no_plots)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
