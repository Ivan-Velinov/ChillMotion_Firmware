"""Workspace Quantization, Gear-Ratio Trade Study, and Wafer-Y Sensitivity Analysis.

Delegates all 5-bar IK, FK, Jacobian, step conversion, chamber bounds, and pad-grid
calculations to the canonical ``chillmotion.kinematics`` module (zero duplicated math).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np

from chillmotion.kinematics import (
    FKResult,
    IKResult,
    angle_to_steps,
    check_chamber_bounds,
    compute_jacobian_mm_per_deg,
    generate_wafer_pad_grid,
    solve_fk,
    solve_ik,
    steps_to_angle,
    worst_case_box_error_mm,
)
from simulation import config as cfg


@dataclass(frozen=True)
class QuantizationSample:
    """Positioning error metrics at a single target coordinate."""

    label: str
    x_mm: float
    y_mm: float
    theta_l_deg: float
    theta_r_deg: float
    steps_l: int
    steps_r: int
    transmission_deg: float
    wall_clearance_mm: float
    ik_fk_roundtrip_mm: float
    discrete_step_error_mm: float
    worst_case_box_error_mm: float
    jacobian_sigma_max_mm_per_deg: float
    jacobian_cond: float


@dataclass(frozen=True)
class GearRatioStudyRow:
    """Quantization performance across the 300 mm wafer for a (microstepping, gear_ratio) pair."""

    microstepping: int
    gear_ratio: float
    steps_per_deg: float
    max_error_657_pads_mm: float
    pct_657_pads_pass: float
    max_error_full_circle_mm: float
    pct_full_circle_pass: float
    passes_100pct_pads: bool
    passes_100pct_circle: bool


@dataclass(frozen=True)
class WaferYSensitivityRow:
    """Non-destructive sensitivity sweep row for shifting WAFER_CENTER_Y closer to base."""

    wafer_center_y_mm: float
    base_to_wafer_gap_mm: float
    reachable_pads: int
    total_pads: int
    min_gamma_deg: float
    pct_pads_gamma_lt_25: float
    max_error_1_16_direct_mm: float
    max_error_1_16_geared_mm: float
    min_chamber_clearance_mm: float
    feasible_100pct: bool


def generate_wafer_pad_centers(
    wafer_center_y_mm: float = cfg.WAFER_CENTER_Y_MM,
) -> list[tuple[float, float]]:
    """Return all ``(cx, cy)`` centers for 10x10 mm pads fitting inside the 300 mm wafer."""
    return generate_wafer_pad_grid(wafer_center_y_mm=wafer_center_y_mm)


def evaluate_point_quantization(
    label: str,
    x_mm: float,
    y_mm: float,
    microsteps: int = cfg.MICROSTEPPING,
    gear_ratio: float = cfg.GEAR_RATIO,
) -> QuantizationSample:
    """Evaluate IK/FK round-trip, discrete step error, and worst-case box error at ``(x, y)``."""
    steps_per_deg = (cfg.FULL_STEPS_PER_REV * microsteps * gear_ratio) / 360.0
    half_step_deg = 0.5 / steps_per_deg

    ik = solve_ik(x_mm, y_mm)
    fk_exact = solve_fk(ik.theta_l_deg, ik.theta_r_deg)
    roundtrip_err = math.hypot(fk_exact.x_mm - x_mm, fk_exact.y_mm - y_mm)

    steps_l = angle_to_steps(ik.theta_l_deg, cfg.IK_HOME_ANGLE_LEFT_DEG, steps_per_deg)
    steps_r = angle_to_steps(ik.theta_r_deg, cfg.IK_HOME_ANGLE_RIGHT_DEG, steps_per_deg)
    q_tl = steps_to_angle(steps_l, cfg.IK_HOME_ANGLE_LEFT_DEG, steps_per_deg)
    q_tr = steps_to_angle(steps_r, cfg.IK_HOME_ANGLE_RIGHT_DEG, steps_per_deg)
    fk_q = solve_fk(q_tl, q_tr)
    discrete_err = math.hypot(fk_q.x_mm - x_mm, fk_q.y_mm - y_mm)

    worst_box_err = worst_case_box_error_mm(
        x_mm, y_mm, ik.theta_l_deg, ik.theta_r_deg, half_step_deg
    )

    J = compute_jacobian_mm_per_deg(ik.theta_l_deg, ik.theta_r_deg)
    sv = np.linalg.svd(J, compute_uv=False)
    sigma_max = float(sv[0])
    cond = float(sv[0] / sv[1]) if sv[1] > 1e-12 else float("inf")

    return QuantizationSample(
        label=label,
        x_mm=x_mm,
        y_mm=y_mm,
        theta_l_deg=ik.theta_l_deg,
        theta_r_deg=ik.theta_r_deg,
        steps_l=steps_l,
        steps_r=steps_r,
        transmission_deg=ik.transmission_deg,
        wall_clearance_mm=ik.wall_clearance_mm,
        ik_fk_roundtrip_mm=roundtrip_err,
        discrete_step_error_mm=discrete_err,
        worst_case_box_error_mm=worst_box_err,
        jacobian_sigma_max_mm_per_deg=sigma_max,
        jacobian_cond=cond,
    )


def representative_wafer_targets() -> list[tuple[str, float, float]]:
    """Representative targets spanning home, center, cardinal edges, quadrants, and 10 mm step."""
    wx = cfg.WAFER_CENTER_X_MM
    wy = cfg.WAFER_CENTER_Y_MM
    return [
        ("Home (stacked base datum)", cfg.HOME_END_EFFECTOR_X_MM, cfg.HOME_END_EFFECTOR_Y_MM),
        ("Wafer Center", wx, wy),
        ("10 mm Step (+X from Center)", wx + 10.0, wy),
        ("10 mm Step (+Y from Center)", wx, wy + 10.0),
        ("Cardinal South Edge", wx, wy - 140.0),
        ("Cardinal North Edge", wx, wy + 140.0),
        ("Cardinal West Edge", wx - 140.0, wy),
        ("Cardinal East Edge", wx + 140.0, wy),
        ("Quadrant NE (+90, +90)", wx + 90.0, wy + 90.0),
        ("Quadrant NW (-90, +90)", wx - 90.0, wy + 90.0),
        ("Quadrant SW (-90, -90)", wx - 90.0, wy - 90.0),
        ("Quadrant SE (+90, -90)", wx + 90.0, wy - 90.0),
    ]


def evaluate_wafer_workspace(
    targets: Sequence[tuple[str, float, float]] | None = None,
    microsteps: int = cfg.MICROSTEPPING,
    gear_ratio: float = cfg.GEAR_RATIO,
) -> tuple[list[QuantizationSample], list[QuantizationSample]]:
    """Evaluate both representative targets and the full 657-pad wafer grid."""
    rep_targets = list(targets) if targets is not None else representative_wafer_targets()
    rep_results = [
        evaluate_point_quantization(label, x, y, microsteps=microsteps, gear_ratio=gear_ratio)
        for label, x, y in rep_targets
    ]
    pad_centers = generate_wafer_pad_centers()
    grid_results = [
        evaluate_point_quantization(
            f"Pad({x:.0f},{y:.1f})", x, y, microsteps=microsteps, gear_ratio=gear_ratio
        )
        for x, y in pad_centers
    ]
    return rep_results, grid_results


def _sample_continuous_wafer_circle(
    wafer_center_y_mm: float = cfg.WAFER_CENTER_Y_MM,
    grid_step_mm: float = 5.0,
    rim_samples: int = 360,
) -> list[tuple[float, float]]:
    """Sample interior + exact 300 mm rim (including top apex (0, wy+150)) of the wafer."""
    pts: list[tuple[float, float]] = []
    r = cfg.WAFER_RADIUS_MM
    wx = cfg.WAFER_CENTER_X_MM
    n = int(math.floor(r / grid_step_mm))
    for ix in range(-n, n + 1):
        for iy in range(-n, n + 1):
            dx = ix * grid_step_mm
            dy = iy * grid_step_mm
            if dx * dx + dy * dy <= r * r + 1e-9:
                pts.append((wx + dx, wafer_center_y_mm + dy))
    for k in range(rim_samples):
        ang = 2.0 * math.pi * k / rim_samples
        pts.append((wx + r * math.cos(ang), wafer_center_y_mm + r * math.sin(ang)))
    pts.extend(
        [
            (wx, wafer_center_y_mm + r),
            (wx, wafer_center_y_mm - r),
            (wx - r, wafer_center_y_mm),
            (wx + r, wafer_center_y_mm),
        ]
    )
    return pts


def run_microstep_gear_ratio_study(
    microstepping_modes: Sequence[int] = (16, 32),
    gear_ratios: Sequence[float] = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0),
    spec_limit_mm: float = cfg.SPEC_MAX_POS_ERROR_MM,
) -> list[GearRatioStudyRow]:
    """Compare worst-case error and % wafer <= 0.25 mm across microstepping & gear ratios."""
    pad_centers = generate_wafer_pad_centers()
    circle_pts = _sample_continuous_wafer_circle()

    pad_ik = [(x, y, solve_ik(x, y)) for x, y in pad_centers]
    circle_ik = [(x, y, solve_ik(x, y, check_chamber=False)) for x, y in circle_pts]

    rows: list[GearRatioStudyRow] = []
    for ms in microstepping_modes:
        for gr in gear_ratios:
            steps_per_deg = (cfg.FULL_STEPS_PER_REV * ms * gr) / 360.0
            half_deg = 0.5 / steps_per_deg

            pad_errs = [
                worst_case_box_error_mm(x, y, ik.theta_l_deg, ik.theta_r_deg, half_deg)
                for x, y, ik in pad_ik
            ]
            circ_errs = [
                worst_case_box_error_mm(x, y, ik.theta_l_deg, ik.theta_r_deg, half_deg)
                for x, y, ik in circle_ik
            ]

            max_pad = max(pad_errs)
            pct_pad = 100.0 * sum(1 for e in pad_errs if e <= spec_limit_mm) / len(pad_errs)
            max_circ = max(circ_errs)
            pct_circ = 100.0 * sum(1 for e in circ_errs if e <= spec_limit_mm) / len(circ_errs)

            rows.append(
                GearRatioStudyRow(
                    microstepping=ms,
                    gear_ratio=gr,
                    steps_per_deg=steps_per_deg,
                    max_error_657_pads_mm=max_pad,
                    pct_657_pads_pass=pct_pad,
                    max_error_full_circle_mm=max_circ,
                    pct_full_circle_pass=pct_circ,
                    passes_100pct_pads=max_pad <= spec_limit_mm,
                    passes_100pct_circle=max_circ <= spec_limit_mm,
                )
            )
    return rows


def run_wafer_y_sensitivity_sweep(
    wafer_y_values_mm: Sequence[float] = (204.3, 194.3, 184.3, 174.3, 164.3),
    geared_ratio: float = 6.0,
) -> list[WaferYSensitivityRow]:
    """Non-destructive sweep shifting WAFER_CENTER_Y closer to the motor baseline."""
    half_direct = 0.5 / ((cfg.FULL_STEPS_PER_REV * 16 * 1.0) / 360.0)
    half_geared = 0.5 / ((cfg.FULL_STEPS_PER_REV * 16 * geared_ratio) / 360.0)

    base_pads = generate_wafer_pad_grid(wafer_center_y_mm=0.0)
    rows: list[WaferYSensitivityRow] = []

    for wy in wafer_y_values_mm:
        gap = wy - cfg.WAFER_RADIUS_MM
        min_gamma = float("inf")
        min_clr = float("inf")
        n_lt_25 = 0
        n_reachable = 0
        max_err_direct = 0.0
        max_err_geared = 0.0

        for dx, dy in base_pads:
            px = cfg.WAFER_CENTER_X_MM + dx
            py = wy + dy
            try:
                ik = solve_ik(px, py, check_chamber=False)
            except ValueError:
                continue
            n_reachable += 1
            _, clr = check_chamber_bounds((px, py), ik.elbow_l, ik.elbow_r)
            min_clr = min(min_clr, clr)
            min_gamma = min(min_gamma, ik.transmission_deg)
            if ik.transmission_deg < 25.0:
                n_lt_25 += 1

            max_err_direct = max(
                max_err_direct,
                worst_case_box_error_mm(px, py, ik.theta_l_deg, ik.theta_r_deg, half_direct),
            )
            max_err_geared = max(
                max_err_geared,
                worst_case_box_error_mm(px, py, ik.theta_l_deg, ik.theta_r_deg, half_geared),
            )

        rows.append(
            WaferYSensitivityRow(
                wafer_center_y_mm=wy,
                base_to_wafer_gap_mm=gap,
                reachable_pads=n_reachable,
                total_pads=len(base_pads),
                min_gamma_deg=min_gamma,
                pct_pads_gamma_lt_25=100.0 * n_lt_25 / max(1, n_reachable),
                max_error_1_16_direct_mm=max_err_direct,
                max_error_1_16_geared_mm=max_err_geared,
                min_chamber_clearance_mm=min_clr,
                feasible_100pct=(n_reachable == len(base_pads) and min_clr >= 0.0),
            )
        )
    return rows


__all__ = [
    "FKResult",
    "GearRatioStudyRow",
    "IKResult",
    "QuantizationSample",
    "WaferYSensitivityRow",
    "_sample_continuous_wafer_circle",
    "angle_to_steps",
    "check_chamber_bounds",
    "compute_jacobian_mm_per_deg",
    "evaluate_point_quantization",
    "evaluate_wafer_workspace",
    "generate_wafer_pad_centers",
    "representative_wafer_targets",
    "run_microstep_gear_ratio_study",
    "run_wafer_y_sensitivity_sweep",
    "solve_fk",
    "solve_ik",
    "steps_to_angle",
    "worst_case_box_error_mm",
]
