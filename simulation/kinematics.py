"""5-Bar Parallel Linkage Kinematics (IK, FK, Jacobian, and Step Quantization).

Implements the exact wide-base crossed-arm 5-bar linkage kinematics from
``cad_parameters.py`` and ``five_bar_prober.py``, plus forward kinematics,
analytical/numerical Jacobian analysis, and worst-case stepper quantization
error evaluation across the 300 mm wafer workspace.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

import numpy as np

from simulation import config as cfg


@dataclass(frozen=True)
class IKResult:
    """Result of solving 5-bar inverse kinematics for target (x, y) in mm."""

    x_mm: float
    y_mm: float
    theta_l_deg: float
    theta_r_deg: float
    elbow_l_mm: tuple[float, float]
    elbow_r_mm: tuple[float, float]
    transmission_deg: float
    wall_clearance_mm: float


@dataclass(frozen=True)
class FKResult:
    """Result of solving 5-bar forward kinematics for motor angles (theta_l, theta_r)."""

    x_mm: float
    y_mm: float
    elbow_l_mm: tuple[float, float]
    elbow_r_mm: tuple[float, float]
    transmission_deg: float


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


def check_chamber_bounds(
    px: float,
    py: float,
    elbow_l: tuple[float, float],
    elbow_r: tuple[float, float],
) -> float:
    """Verify all 5-bar joints stay inside the 500 mm chamber; return min wall clearance."""
    motor_l = (-cfg.D_MM / 2.0, 0.0)
    motor_r = (cfg.D_MM / 2.0, 0.0)
    points = (
        ("Left motor", motor_l),
        ("Right motor", motor_r),
        ("Left elbow", elbow_l),
        ("Right elbow", elbow_r),
        ("Probe tip", (px, py)),
    )
    min_clearance = float("inf")
    for name, (jx, jy) in points:
        dist = math.hypot(jx - cfg.CHAMBER_CENTER_X_MM, jy - cfg.CHAMBER_CENTER_Y_MM)
        clearance = cfg.CHAMBER_RADIUS_MM - dist
        min_clearance = min(min_clearance, clearance)
        if dist > cfg.CHAMBER_RADIUS_MM + 1e-9:
            raise ValueError(
                f"{name} at ({jx:.2f}, {jy:.2f}) mm exceeds {cfg.CHAMBER_DIAMETER_MM:.0f} mm "
                f"chamber radius (r={dist:.2f} > {cfg.CHAMBER_RADIUS_MM:.2f} mm)."
            )
    return min_clearance


def solve_ik(
    x_mm: float,
    y_mm: float,
    home_offset_l_deg: float = cfg.HOME_OFFSET_L_DEG,
    home_offset_r_deg: float = cfg.HOME_OFFSET_R_DEG,
    probe_offset_x_mm: float = cfg.PROBE_OFFSET_X_MM,
    probe_offset_y_mm: float = cfg.PROBE_OFFSET_Y_MM,
    check_chamber: bool = True,
) -> IKResult:
    """Solve 5-bar inverse kinematics matching ``cad_parameters.py`` and firmware."""
    if not all(
        math.isfinite(v)
        for v in (
            x_mm,
            y_mm,
            home_offset_l_deg,
            home_offset_r_deg,
            probe_offset_x_mm,
            probe_offset_y_mm,
        )
    ):
        raise ValueError(
            f"Non-finite input to solve_ik: target=({x_mm}, {y_mm}), "
            f"offsets=({home_offset_l_deg}, {home_offset_r_deg}, {probe_offset_x_mm}, {probe_offset_y_mm})."
        )

    # Apply probe-tip calibration offset to recover revolute joint center P
    px = x_mm - probe_offset_x_mm
    py = y_mm - probe_offset_y_mm

    motors = (
        (-cfg.D_MM / 2.0, 0.0, cfg.ELBOW_L),
        (cfg.D_MM / 2.0, 0.0, cfg.ELBOW_R),
    )
    angles_deg: list[float] = []
    elbows: list[tuple[float, float]] = []

    for xm, ym, sign in motors:
        dx = px - xm
        dy = py - ym
        r = math.hypot(dx, dy)
        if r <= 1e-9 or r < cfg.MIN_ARM_REACH_MM or r > cfg.MAX_ARM_REACH_MM:
            raise ValueError(
                f"Target ({x_mm:.2f}, {y_mm:.2f}) mm out of arm reach: "
                f"r={r:.3f} mm not in [{cfg.MIN_ARM_REACH_MM:.1f}, {cfg.MAX_ARM_REACH_MM:.1f}] mm."
            )

        phi = math.atan2(dy, dx)
        cos_beta = (cfg.L1_MM ** 2 + r ** 2 - cfg.L2_MM ** 2) / (2.0 * cfg.L1_MM * r)
        cos_beta = max(-1.0, min(1.0, cos_beta))
        theta = phi + sign * math.acos(cos_beta)

        ex = xm + cfg.L1_MM * math.cos(theta)
        ey = ym + cfg.L1_MM * math.sin(theta)
        angles_deg.append(math.degrees(theta))
        elbows.append((ex, ey))

    wall_clearance = (
        check_chamber_bounds(px, py, elbows[0], elbows[1])
        if check_chamber
        else float("inf")
    )

    v_l = (elbows[0][0] - px, elbows[0][1] - py)
    v_r = (elbows[1][0] - px, elbows[1][1] - py)
    denom = math.hypot(*v_l) * math.hypot(*v_r)
    if denom <= 1e-12:
        raise ValueError("Degenerate forearm length in IK transmission angle calculation.")
    cos_gamma = (v_l[0] * v_r[0] + v_l[1] * v_r[1]) / denom
    cos_gamma = max(-1.0, min(1.0, cos_gamma))
    gamma_deg = math.degrees(math.acos(cos_gamma))

    return IKResult(
        x_mm=x_mm,
        y_mm=y_mm,
        theta_l_deg=angles_deg[0] + home_offset_l_deg,
        theta_r_deg=angles_deg[1] + home_offset_r_deg,
        elbow_l_mm=elbows[0],
        elbow_r_mm=elbows[1],
        transmission_deg=gamma_deg,
        wall_clearance_mm=wall_clearance,
    )


def solve_fk(
    theta_l_deg: float,
    theta_r_deg: float,
    home_offset_l_deg: float = cfg.HOME_OFFSET_L_DEG,
    home_offset_r_deg: float = cfg.HOME_OFFSET_R_DEG,
    probe_offset_x_mm: float = cfg.PROBE_OFFSET_X_MM,
    probe_offset_y_mm: float = cfg.PROBE_OFFSET_Y_MM,
) -> FKResult:
    """Solve 5-bar forward kinematics for the crossed-arm upper-V branch.

    Given motor angles (theta_l_deg, theta_r_deg), computes elbows E_L and E_R
    and intersects the two L2 forearm circles selecting the upper (+Y) branch
    consistent with ELBOW_L = -1, ELBOW_R = +1.
    """
    if not all(
        math.isfinite(v)
        for v in (
            theta_l_deg,
            theta_r_deg,
            home_offset_l_deg,
            home_offset_r_deg,
            probe_offset_x_mm,
            probe_offset_y_mm,
        )
    ):
        raise ValueError(
            f"Non-finite input to solve_fk: angles=({theta_l_deg}, {theta_r_deg}), "
            f"offsets=({home_offset_l_deg}, {home_offset_r_deg}, {probe_offset_x_mm}, {probe_offset_y_mm})."
        )

    tl = math.radians(theta_l_deg - home_offset_l_deg)
    tr = math.radians(theta_r_deg - home_offset_r_deg)

    e_lx = -cfg.D_MM / 2.0 + cfg.L1_MM * math.cos(tl)
    e_ly = cfg.L1_MM * math.sin(tl)
    e_rx = cfg.D_MM / 2.0 + cfg.L1_MM * math.cos(tr)
    e_ry = cfg.L1_MM * math.sin(tr)

    dx = e_rx - e_lx
    dy = e_ry - e_ly
    c = math.hypot(dx, dy)
    if c <= 1e-9 or c > 2.0 * cfg.L2_MM:
        raise ValueError(
            f"FK elbow separation c={c:.3f} mm cannot be closed by two L2={cfg.L2_MM:.1f} mm forearms."
        )

    half_c = 0.5 * c
    h_sq = max(0.0, cfg.L2_MM ** 2 - half_c ** 2)
    h = math.sqrt(h_sq)

    mx = 0.5 * (e_lx + e_rx)
    my = 0.5 * (e_ly + e_ry)

    # For crossed arms (E_L on right, E_R on left -> dx < 0),
    # unit normal (+dy/c, -dx/c) points in +Y (toward wafer).
    px = mx + h * (dy / c)
    py = my - h * (dx / c)

    v_l = (e_lx - px, e_ly - py)
    v_r = (e_rx - px, e_ry - py)
    denom = math.hypot(*v_l) * math.hypot(*v_r)
    cos_gamma = max(-1.0, min(1.0, (v_l[0] * v_r[0] + v_l[1] * v_r[1]) / denom))
    gamma_deg = math.degrees(math.acos(cos_gamma))

    return FKResult(
        x_mm=px + probe_offset_x_mm,
        y_mm=py + probe_offset_y_mm,
        elbow_l_mm=(e_lx, e_ly),
        elbow_r_mm=(e_rx, e_ry),
        transmission_deg=gamma_deg,
    )


def compute_jacobian_mm_per_deg(
    theta_l_deg: float,
    theta_r_deg: float,
    eps_deg: float = 1e-5,
) -> np.ndarray:
    """Compute the 2x2 forward-kinematics Jacobian d(x, y)/d(theta_l, theta_r) in mm/deg."""
    fk_lp = solve_fk(theta_l_deg + eps_deg, theta_r_deg)
    fk_lm = solve_fk(theta_l_deg - eps_deg, theta_r_deg)
    fk_rp = solve_fk(theta_l_deg, theta_r_deg + eps_deg)
    fk_rm = solve_fk(theta_l_deg, theta_r_deg - eps_deg)

    inv_2eps = 1.0 / (2.0 * eps_deg)
    return np.array(
        [
            [(fk_lp.x_mm - fk_lm.x_mm) * inv_2eps, (fk_rp.x_mm - fk_rm.x_mm) * inv_2eps],
            [(fk_lp.y_mm - fk_lm.y_mm) * inv_2eps, (fk_rp.y_mm - fk_rm.y_mm) * inv_2eps],
        ],
        dtype=float,
    )


def angle_to_steps(angle_deg: float, home_angle_deg: float, steps_per_deg: float = cfg.STEPS_PER_DEG) -> int:
    """Convert a motor angle (deg) to integer microsteps relative to the home pose."""
    return int(round((angle_deg - home_angle_deg) * steps_per_deg))


def steps_to_angle(steps: int, home_angle_deg: float, steps_per_deg: float = cfg.STEPS_PER_DEG) -> float:
    """Convert integer microsteps relative to home back to motor angle (deg)."""
    return home_angle_deg + (steps / steps_per_deg)


def evaluate_point_quantization(
    label: str,
    x_mm: float,
    y_mm: float,
    microsteps: int = cfg.MICROSTEPPING,
    gear_ratio: float = cfg.GEAR_RATIO,
) -> QuantizationSample:
    """Evaluate IK/FK round-trip, discrete step error, and worst-case box error at (x, y)."""
    steps_per_deg = (cfg.FULL_STEPS_PER_REV * microsteps * gear_ratio) / 360.0
    half_step_deg = 0.5 / steps_per_deg

    ik = solve_ik(x_mm, y_mm)
    fk_exact = solve_fk(ik.theta_l_deg, ik.theta_r_deg)
    roundtrip_err = math.hypot(fk_exact.x_mm - x_mm, fk_exact.y_mm - y_mm)

    # Exact discrete stepper quantization relative to CAD homing pose
    steps_l = angle_to_steps(ik.theta_l_deg, cfg.IK_HOME_ANGLE_LEFT_DEG, steps_per_deg)
    steps_r = angle_to_steps(ik.theta_r_deg, cfg.IK_HOME_ANGLE_RIGHT_DEG, steps_per_deg)
    q_tl = steps_to_angle(steps_l, cfg.IK_HOME_ANGLE_LEFT_DEG, steps_per_deg)
    q_tr = steps_to_angle(steps_r, cfg.IK_HOME_ANGLE_RIGHT_DEG, steps_per_deg)
    fk_q = solve_fk(q_tl, q_tr)
    discrete_err = math.hypot(fk_q.x_mm - x_mm, fk_q.y_mm - y_mm)

    # Worst-case local quantization error across all 4 corners of [-half_step, +half_step]^2
    worst_box_err = 0.0
    for dl in (-half_step_deg, half_step_deg):
        for dr in (-half_step_deg, half_step_deg):
            fk_c = solve_fk(ik.theta_l_deg + dl, ik.theta_r_deg + dr)
            err = math.hypot(fk_c.x_mm - x_mm, fk_c.y_mm - y_mm)
            if err > worst_box_err:
                worst_box_err = err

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


def generate_wafer_pad_centers() -> list[tuple[float, float]]:
    """Return all (cx, cy) centers for 10x10 mm pads fitting inside the 300 mm wafer."""
    max_ix = int(math.ceil(cfg.WAFER_RADIUS_MM / cfg.PAD_WIDTH_MM))
    max_iy = int(math.ceil(cfg.WAFER_RADIUS_MM / cfg.PAD_HEIGHT_MM))
    centers: list[tuple[float, float]] = []
    for ix in range(-max_ix, max_ix + 1):
        for iy in range(-max_iy, max_iy + 1):
            cx = cfg.WAFER_CENTER_X_MM + ix * cfg.PAD_WIDTH_MM
            cy = cfg.WAFER_CENTER_Y_MM + iy * cfg.PAD_HEIGHT_MM
            x0 = cx - cfg.PAD_WIDTH_MM / 2.0
            y0 = cy - cfg.PAD_HEIGHT_MM / 2.0
            corners = (
                (x0, y0),
                (x0 + cfg.PAD_WIDTH_MM, y0),
                (x0, y0 + cfg.PAD_HEIGHT_MM),
                (x0 + cfg.PAD_WIDTH_MM, y0 + cfg.PAD_HEIGHT_MM),
            )
            if all(
                math.hypot(px - cfg.WAFER_CENTER_X_MM, py - cfg.WAFER_CENTER_Y_MM)
                <= cfg.WAFER_RADIUS_MM
                for px, py in corners
            ):
                centers.append((cx, cy))
    return centers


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
    # Explicitly include exact top/bottom/left/right rim apices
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

    # Pre-compute IK angles once for speed
    pad_ik = [(x, y, solve_ik(x, y)) for x, y in pad_centers]
    circle_ik = [(x, y, solve_ik(x, y, check_chamber=False)) for x, y in circle_pts]

    def worst_box_err(x: float, y: float, tl: float, tr: float, half_deg: float) -> float:
        worst = 0.0
        for dl in (-half_deg, half_deg):
            for dr in (-half_deg, half_deg):
                fk = solve_fk(tl + dl, tr + dr)
                err = math.hypot(fk.x_mm - x, fk.y_mm - y)
                if err > worst:
                    worst = err
        return worst

    rows: list[GearRatioStudyRow] = []
    for ms in microstepping_modes:
        for gr in gear_ratios:
            steps_per_deg = (cfg.FULL_STEPS_PER_REV * ms * gr) / 360.0
            half_deg = 0.5 / steps_per_deg

            pad_errs = [worst_box_err(x, y, ik.theta_l_deg, ik.theta_r_deg, half_deg) for x, y, ik in pad_ik]
            circ_errs = [worst_box_err(x, y, ik.theta_l_deg, ik.theta_r_deg, half_deg) for x, y, ik in circle_ik]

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
    """Non-destructive sweep shifting WAFER_CENTER_Y closer to the motor baseline.

    Does NOT modify cad_parameters.py; evaluates how min transmission angle gamma,
    % pads with gamma < 25 deg, worst-case positional error (1/16 1:1 vs 1/16 geared),
    and base-to-wafer gap improve when the wafer sits closer to the base.
    """
    half_direct = 0.5 / ((cfg.FULL_STEPS_PER_REV * 16 * 1.0) / 360.0)
    half_geared = 0.5 / ((cfg.FULL_STEPS_PER_REV * 16 * geared_ratio) / 360.0)

    max_ix = int(math.ceil(cfg.WAFER_RADIUS_MM / cfg.PAD_WIDTH_MM))
    max_iy = int(math.ceil(cfg.WAFER_RADIUS_MM / cfg.PAD_HEIGHT_MM))
    # Relative pad offsets from wafer center (same 657 pads regardless of wafer_y)
    rel_pads: list[tuple[float, float]] = []
    for ix in range(-max_ix, max_ix + 1):
        for iy in range(-max_iy, max_iy + 1):
            dx = ix * cfg.PAD_WIDTH_MM
            dy = iy * cfg.PAD_HEIGHT_MM
            corners = (
                (dx - cfg.PAD_WIDTH_MM / 2.0, dy - cfg.PAD_HEIGHT_MM / 2.0),
                (dx + cfg.PAD_WIDTH_MM / 2.0, dy - cfg.PAD_HEIGHT_MM / 2.0),
                (dx - cfg.PAD_WIDTH_MM / 2.0, dy + cfg.PAD_HEIGHT_MM / 2.0),
                (dx + cfg.PAD_WIDTH_MM / 2.0, dy + cfg.PAD_HEIGHT_MM / 2.0),
            )
            if all(math.hypot(cx, cy) <= cfg.WAFER_RADIUS_MM for cx, cy in corners):
                rel_pads.append((dx, dy))

    rows: list[WaferYSensitivityRow] = []
    for wy in wafer_y_values_mm:
        gap = wy - cfg.WAFER_RADIUS_MM
        min_gamma = float("inf")
        min_clr = float("inf")
        n_lt_25 = 0
        n_reachable = 0
        max_err_direct = 0.0
        max_err_geared = 0.0

        for dx, dy in rel_pads:
            px = cfg.WAFER_CENTER_X_MM + dx
            py = wy + dy
            try:
                ik = solve_ik(px, py, check_chamber=False)
            except ValueError:
                continue
            n_reachable += 1
            # Compute radial clearance inside 500 mm chamber without raising
            motor_l = (-cfg.D_MM / 2.0, 0.0)
            motor_r = (cfg.D_MM / 2.0, 0.0)
            for jx, jy in (motor_l, motor_r, ik.elbow_l_mm, ik.elbow_r_mm, (px, py)):
                clr = cfg.CHAMBER_RADIUS_MM - math.hypot(
                    jx - cfg.CHAMBER_CENTER_X_MM, jy - cfg.CHAMBER_CENTER_Y_MM
                )
                min_clr = min(min_clr, clr)
            min_gamma = min(min_gamma, ik.transmission_deg)
            if ik.transmission_deg < 25.0:
                n_lt_25 += 1

            for dl in (-half_direct, half_direct):
                for dr in (-half_direct, half_direct):
                    fk = solve_fk(ik.theta_l_deg + dl, ik.theta_r_deg + dr)
                    max_err_direct = max(max_err_direct, math.hypot(fk.x_mm - px, fk.y_mm - py))
            for dl in (-half_geared, half_geared):
                for dr in (-half_geared, half_geared):
                    fk = solve_fk(ik.theta_l_deg + dl, ik.theta_r_deg + dr)
                    max_err_geared = max(max_err_geared, math.hypot(fk.x_mm - px, fk.y_mm - py))

        rows.append(
            WaferYSensitivityRow(
                wafer_center_y_mm=wy,
                base_to_wafer_gap_mm=gap,
                reachable_pads=n_reachable,
                total_pads=len(rel_pads),
                min_gamma_deg=min_gamma,
                pct_pads_gamma_lt_25=100.0 * n_lt_25 / max(1, n_reachable),
                max_error_1_16_direct_mm=max_err_direct,
                max_error_1_16_geared_mm=max_err_geared,
                min_chamber_clearance_mm=min_clr,
                feasible_100pct=(n_reachable == len(rel_pads) and min_clr >= 0.0),
            )
        )
    return rows
