"""Canonical 5-Bar Parallel Linkage Kinematics, Workspace Guards, and Quantization Math.

Single Source of Truth for:
  - Inverse Kinematics (``solve_ik``) & Forward Kinematics (``solve_fk``)
  - Circular 500 mm chamber boundary & forearm transmission-angle singularity checks
  - Numerical Jacobian (``compute_jacobian_mm_per_deg``)
  - Continuous angle unwrapping (``unwrap_deg``), step <-> angle conversion, and GRBL angle mapping
  - 300 mm wafer 10x10 mm die-pad grid generation (``generate_wafer_pad_grid``)
  - Worst-case +/-0.5-step corner quantization error (``worst_case_box_error_mm``)
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from chillmotion import config as cfg


@dataclass(frozen=True)
class IKResult:
    """Result of solving 5-bar inverse kinematics for probe tip ``(x_mm, y_mm)``."""

    x_mm: float
    y_mm: float
    theta_l_deg: float
    theta_r_deg: float
    elbow_l: tuple[float, float]
    elbow_r: tuple[float, float]
    transmission_deg: float
    wall_clearance_mm: float
    near_singularity_warning: bool

    @property
    def elbow_l_mm(self) -> tuple[float, float]:
        return self.elbow_l

    @property
    def elbow_r_mm(self) -> tuple[float, float]:
        return self.elbow_r


@dataclass(frozen=True)
class FKResult:
    """Result of solving 5-bar forward kinematics from geometric motor angles."""

    probe_tip: tuple[float, float]
    joint_p: tuple[float, float]
    elbow_l: tuple[float, float]
    elbow_r: tuple[float, float]
    transmission_deg: float
    wall_clearance_mm: float
    inside_chamber: bool

    @property
    def x_mm(self) -> float:
        return self.probe_tip[0]

    @property
    def y_mm(self) -> float:
        return self.probe_tip[1]

    @property
    def elbow_l_mm(self) -> tuple[float, float]:
        return self.elbow_l

    @property
    def elbow_r_mm(self) -> tuple[float, float]:
        return self.elbow_r


def clamp_unit(value: float) -> float:
    if value < -1.0:
        return -1.0
    if value > 1.0:
        return 1.0
    return value


def unwrap_deg(prev_deg: float, new_deg: float) -> float:
    """Keep motor angles continuous across the +/-180 deg branch cut."""
    delta = (new_deg - prev_deg + 180.0) % 360.0 - 180.0
    return prev_deg + delta


def compute_chamber_center_y(wafer_center_y_mm: float | None = None) -> float:
    """Return 500 mm chamber center Y so the 300 mm wafer sits flush at the top."""
    if wafer_center_y_mm is None:
        return cfg.CHAMBER_CENTER_Y_MM
    return round(float(wafer_center_y_mm) + cfg.WAFER_RADIUS_MM - cfg.CHAMBER_RADIUS_MM, 4)


def check_chamber_bounds(
    joint_p: tuple[float, float],
    elbow_l: tuple[float, float],
    elbow_r: tuple[float, float],
    chamber_center_y_mm: float | None = None,
) -> tuple[bool, float]:
    """Verify all 5 linkage vertices stay inside the 500 mm circular chamber."""
    max_r = cfg.CHAMBER_RADIUS_MM - cfg.ARM_CLEARANCE_MM
    half_d = cfg.D_MM * 0.5
    cy = cfg.CHAMBER_CENTER_Y_MM if chamber_center_y_mm is None else float(chamber_center_y_mm)
    points = (
        (-half_d, 0.0),
        (half_d, 0.0),
        elbow_l,
        elbow_r,
        joint_p,
    )
    min_clearance = float("inf")
    all_inside = True
    for jx, jy in points:
        dist = math.hypot(jx - cfg.CHAMBER_CENTER_X_MM, jy - cy)
        clearance = cfg.CHAMBER_RADIUS_MM - dist
        if clearance < min_clearance:
            min_clearance = clearance
        if dist > max_r + cfg.EPSILON:
            all_inside = False
    return all_inside, min_clearance


def compute_transmission_angle(
    joint_p: tuple[float, float],
    elbow_l: tuple[float, float],
    elbow_r: tuple[float, float],
) -> float:
    """Compute interior transmission angle gamma (deg) between the two forearms at P."""
    vLx = elbow_l[0] - joint_p[0]
    vLy = elbow_l[1] - joint_p[1]
    vRx = elbow_r[0] - joint_p[0]
    vRy = elbow_r[1] - joint_p[1]

    denom = math.hypot(vLx, vLy) * math.hypot(vRx, vRy)
    if denom <= cfg.EPSILON:
        raise ValueError("Degenerate forearm vector (division by zero in transmission angle).")
    dot = vLx * vRx + vLy * vRy
    return math.degrees(math.acos(clamp_unit(dot / denom)))


def solve_ik(
    target_x_mm: float,
    target_y_mm: float,
    cal: cfg.Calibration = cfg.Calibration(),
    *,
    chamber_center_y_mm: float | None = None,
    check_chamber: bool = True,
    enforce_singularity: bool = True,
) -> IKResult:
    """Solve 5-bar Inverse Kinematics for probe tip ``(target_x_mm, target_y_mm)``.

    Returns geometric motor angles ``(theta_l_deg, theta_r_deg)``. Apply
    ``angle_to_grbl_deg`` or ``angle_to_steps`` to incorporate ``cal.home_offset_*_deg``.

    Raises ``ValueError`` on non-finite input, zero radius, out-of-reach, out-of-chamber
    (when ``check_chamber=True``), or hard singularity ``gamma not in [10, 170] deg``
    (when ``enforce_singularity=True``).
    """
    if not all(
        math.isfinite(v)
        for v in (
            target_x_mm,
            target_y_mm,
            cal.home_offset_l_deg,
            cal.home_offset_r_deg,
            cal.probe_offset_x_mm,
            cal.probe_offset_y_mm,
        )
    ):
        raise ValueError(
            f"Non-finite input to solve_ik: target=({target_x_mm}, {target_y_mm}), cal={cal}."
        )

    px = float(target_x_mm) - cal.probe_offset_x_mm
    py = float(target_y_mm) - cal.probe_offset_y_mm
    joint_p = (px, py)

    L1 = cfg.L1_MM
    L2 = cfg.L2_MM
    half_d = cfg.D_MM * 0.5
    motors = ((-half_d, 0.0, cfg.ELBOW_L), (half_d, 0.0, cfg.ELBOW_R))

    angles_deg: list[float] = []
    elbows: list[tuple[float, float]] = []

    for xm, ym, sign in motors:
        dx = px - xm
        dy = py - ym
        r = math.hypot(dx, dy)
        if r <= cfg.EPSILON:
            raise ValueError(f"Target ({target_x_mm:.3f}, {target_y_mm:.3f}) coincides with motor shaft.")
        if r < cfg.MIN_ARM_REACH_MM - cfg.EPSILON or r > cfg.MAX_ARM_REACH_MM + cfg.EPSILON:
            raise ValueError(
                f"Target ({target_x_mm:.2f}, {target_y_mm:.2f}) mm out of reach "
                f"(r={r:.2f} mm, valid [{cfg.MIN_ARM_REACH_MM:.1f}, {cfg.MAX_ARM_REACH_MM:.1f}] mm)."
            )

        phi = math.atan2(dy, dx)
        denom = 2.0 * L1 * r
        if denom <= cfg.EPSILON:
            raise ValueError("Division by zero in law-of-cosines IK.")
        cos_beta = clamp_unit((L1 * L1 + r * r - L2 * L2) / denom)
        theta = phi + sign * math.acos(cos_beta)

        angles_deg.append(math.degrees(theta))
        elbows.append((xm + L1 * math.cos(theta), ym + L1 * math.sin(theta)))

    inside, wall_clearance = check_chamber_bounds(
        joint_p, elbows[0], elbows[1], chamber_center_y_mm=chamber_center_y_mm
    )
    if check_chamber and not inside:
        raise ValueError(
            f"Target ({target_x_mm:.2f}, {target_y_mm:.2f}) mm violates 500 mm chamber wall "
            f"(min clearance {wall_clearance:.2f} mm)."
        )

    gamma_deg = compute_transmission_angle(joint_p, elbows[0], elbows[1])
    if enforce_singularity and (
        gamma_deg < cfg.GAMMA_HARD_MIN_DEG or gamma_deg > cfg.GAMMA_HARD_MAX_DEG
    ):
        raise ValueError(
            f"Target ({target_x_mm:.2f}, {target_y_mm:.2f}) mm hits kinematic singularity "
            f"(gamma={gamma_deg:.2f} deg, allowed [{cfg.GAMMA_HARD_MIN_DEG}, {cfg.GAMMA_HARD_MAX_DEG}] deg)."
        )

    warn = gamma_deg < cfg.GAMMA_WARN_MIN_DEG or gamma_deg > cfg.GAMMA_WARN_MAX_DEG
    return IKResult(
        x_mm=float(target_x_mm),
        y_mm=float(target_y_mm),
        theta_l_deg=angles_deg[0],
        theta_r_deg=angles_deg[1],
        elbow_l=elbows[0],
        elbow_r=elbows[1],
        transmission_deg=gamma_deg,
        wall_clearance_mm=wall_clearance,
        near_singularity_warning=warn,
    )


def solve_fk(
    theta_l_deg: float,
    theta_r_deg: float,
    cal: cfg.Calibration = cfg.Calibration(),
    *,
    chamber_center_y_mm: float | None = None,
) -> FKResult:
    """Solve 5-bar Forward Kinematics from geometric motor angles ``(theta_l_deg, theta_r_deg)``."""
    if not all(
        math.isfinite(v)
        for v in (
            theta_l_deg,
            theta_r_deg,
            cal.probe_offset_x_mm,
            cal.probe_offset_y_mm,
        )
    ):
        raise ValueError(f"Non-finite input to solve_fk: angles=({theta_l_deg}, {theta_r_deg}), cal={cal}.")

    L1 = cfg.L1_MM
    L2 = cfg.L2_MM
    half_d = cfg.D_MM * 0.5

    thL = math.radians(theta_l_deg)
    thR = math.radians(theta_r_deg)

    elbow_l = (-half_d + L1 * math.cos(thL), L1 * math.sin(thL))
    elbow_r = (half_d + L1 * math.cos(thR), L1 * math.sin(thR))

    dx = elbow_r[0] - elbow_l[0]
    dy = elbow_r[1] - elbow_l[1]
    d = math.hypot(dx, dy)
    if d <= cfg.EPSILON or d > 2.0 * L2 + cfg.EPSILON:
        raise ValueError(
            f"Disconnected elbows in FK (d={d:.3f} mm, max 2*L2={2.0 * L2:.1f} mm)."
        )

    a = 0.5 * d
    h = math.sqrt(max(0.0, L2 * L2 - a * a))
    mx = 0.5 * (elbow_l[0] + elbow_r[0])
    my = 0.5 * (elbow_l[1] + elbow_r[1])

    # Crossed-arm convention (ELBOW_L=-1, ELBOW_R=+1): elbow_l is to the right of
    # elbow_r (dx < 0), so (mx + h*dy/d, my - h*dx/d) selects the +Y upper branch.
    joint_p = (mx + h * (dy / d), my - h * (dx / d))
    probe_tip = (joint_p[0] + cal.probe_offset_x_mm, joint_p[1] + cal.probe_offset_y_mm)

    inside, wall_clearance = check_chamber_bounds(
        joint_p, elbow_l, elbow_r, chamber_center_y_mm=chamber_center_y_mm
    )
    gamma_deg = compute_transmission_angle(joint_p, elbow_l, elbow_r)
    return FKResult(
        probe_tip=probe_tip,
        joint_p=joint_p,
        elbow_l=elbow_l,
        elbow_r=elbow_r,
        transmission_deg=gamma_deg,
        wall_clearance_mm=wall_clearance,
        inside_chamber=inside,
    )


def compute_jacobian_mm_per_deg(
    theta_l_deg: float,
    theta_r_deg: float,
    cal: cfg.Calibration = cfg.Calibration(),
    eps_deg: float = 1e-5,
) -> np.ndarray:
    """Compute the 2x2 forward-kinematics Jacobian d(x, y)/d(theta_l, theta_r) in mm/deg."""
    fk_lp = solve_fk(theta_l_deg + eps_deg, theta_r_deg, cal=cal)
    fk_lm = solve_fk(theta_l_deg - eps_deg, theta_r_deg, cal=cal)
    fk_rp = solve_fk(theta_l_deg, theta_r_deg + eps_deg, cal=cal)
    fk_rm = solve_fk(theta_l_deg, theta_r_deg - eps_deg, cal=cal)

    inv_2eps = 1.0 / (2.0 * eps_deg)
    return np.array(
        [
            [(fk_lp.x_mm - fk_lm.x_mm) * inv_2eps, (fk_rp.x_mm - fk_rm.x_mm) * inv_2eps],
            [(fk_lp.y_mm - fk_lm.y_mm) * inv_2eps, (fk_rp.y_mm - fk_rm.y_mm) * inv_2eps],
        ],
        dtype=float,
    )


def angle_to_grbl_deg(
    theta_l_deg: float,
    theta_r_deg: float,
    cal: cfg.Calibration = cfg.Calibration(),
) -> tuple[float, float]:
    """Convert geometric IK angles to GRBL X/Y degrees using homing calibration offsets."""
    return (theta_l_deg - cal.home_offset_l_deg, theta_r_deg - cal.home_offset_r_deg)


def grbl_deg_to_angle(
    grbl_x_deg: float,
    grbl_y_deg: float,
    cal: cfg.Calibration = cfg.Calibration(),
) -> tuple[float, float]:
    """Convert GRBL X/Y work-coordinate degrees back to geometric IK angles."""
    return (grbl_x_deg + cal.home_offset_l_deg, grbl_y_deg + cal.home_offset_r_deg)


def angle_to_steps(
    angle_deg: float,
    home_angle_deg: float,
    steps_per_deg: float = cfg.STEPS_PER_DEG,
    home_offset_deg: float = 0.0,
) -> int:
    """Convert a geometric motor angle (deg) to integer microsteps relative to calibrated home."""
    calibrated_home = home_angle_deg + home_offset_deg
    return int(round((angle_deg - calibrated_home) * steps_per_deg))


def steps_to_angle(
    steps: int,
    home_angle_deg: float,
    steps_per_deg: float = cfg.STEPS_PER_DEG,
    home_offset_deg: float = 0.0,
) -> float:
    """Convert integer microsteps relative to calibrated home back to geometric motor angle."""
    calibrated_home = home_angle_deg + home_offset_deg
    return calibrated_home + (steps / steps_per_deg)


def worst_case_box_error_mm(
    target_x_mm: float,
    target_y_mm: float,
    theta_l_deg: float,
    theta_r_deg: float,
    half_step_deg: float,
    *,
    cal: cfg.Calibration = cfg.Calibration(),
    chamber_center_y_mm: float | None = None,
) -> float:
    """Return worst-case Cartesian error across the 4 corners of ``[-half_step, +half_step]^2``."""
    worst = 0.0
    for dl in (-half_step_deg, half_step_deg):
        for dr in (-half_step_deg, half_step_deg):
            try:
                fk_c = solve_fk(
                    theta_l_deg + dl,
                    theta_r_deg + dr,
                    cal=cal,
                    chamber_center_y_mm=chamber_center_y_mm,
                )
            except ValueError:
                continue
            err = math.hypot(fk_c.x_mm - target_x_mm, fk_c.y_mm - target_y_mm)
            if err > worst:
                worst = err
    return worst


def generate_wafer_pad_grid(
    wafer_center_y_mm: float = cfg.WAFER_CENTER_Y_MM,
    *,
    wafer_center_x_mm: float = cfg.WAFER_CENTER_X_MM,
    wafer_radius_mm: float = cfg.WAFER_RADIUS_MM,
    pad_width_mm: float = cfg.PAD_WIDTH_MM,
    pad_height_mm: float = cfg.PAD_HEIGHT_MM,
) -> list[tuple[float, float]]:
    """Return all ``(cx, cy)`` pad centers fitting completely inside the circular wafer."""
    max_ix = int(math.ceil(wafer_radius_mm / pad_width_mm))
    max_iy = int(math.ceil(wafer_radius_mm / pad_height_mm))
    half_w = pad_width_mm * 0.5
    half_h = pad_height_mm * 0.5

    pads: list[tuple[float, float]] = []
    for iy in range(-max_iy, max_iy + 1):
        for ix in range(-max_ix, max_ix + 1):
            cx = wafer_center_x_mm + ix * pad_width_mm
            cy = wafer_center_y_mm + iy * pad_height_mm
            corners = (
                (cx - half_w, cy - half_h),
                (cx + half_w, cy - half_h),
                (cx - half_w, cy + half_h),
                (cx + half_w, cy + half_h),
            )
            if all(
                math.hypot(px - wafer_center_x_mm, py - wafer_center_y_mm) <= wafer_radius_mm
                for px, py in corners
            ):
                pads.append((round(cx, 4), round(cy, 4)))
    return pads
