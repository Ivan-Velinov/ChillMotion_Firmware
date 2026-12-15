"""GRBL G-code motion-control generator and non-blocking streamer for ChillMotion Prober.

Provides:
  1. Exact 5-bar Inverse Kinematics (`solve_5bar_ik`) and Forward Kinematics (`solve_5bar_fk`)
     matching `cad_parameters.py` and `firmware/kinematics.h` 1-to-1, with full edge-case
     safety (NaN/Inf, division-by-zero, reach limits, 500 mm chamber bounds, singularity bounds)
     and calibration offsets (`HOME_OFFSET_L/R_DEG`, `PROBE_OFFSET_X/Y_MM`).
  2. `GrblGcodeController`: plans straight-line Cartesian trajectories and emits GRBL G-code
     configured for Arduino Uno + A4988 1/16 microstepping with 6:1 gear reduction
     (`$100=$101=53.333`), smooth trapezoidal accel/decel (`$110=$111=1800.0`,
     `$120=$121=120.0`, `F1800.0`), `DEMO_MODE` dwell (`G4 P2.00` vs `G4 P30.00`), strict
     Z-probe retraction safety (`PROBE_RETRACT_CMD` before any `G1`), and zero-EEPROM-wear
     motor drift prevention (`$1=255` emitted ONCE at startup, optional `$1=25` emitted ONCE
     at the very end of the job when `release_at_end=True`).
  3. `GrblNonBlockingStreamer`: event-driven, non-blocking G-code line pacer / serial streamer
     (zero `time.sleep` in core logic) for dry-run verification or `pyserial` transport.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import math
from pathlib import Path
import sys
from typing import Callable, Iterable, Sequence

# Support both package import (`from firmware.gcode_controller import ...`) and direct CLI execution
if __package__ in (None, ""):
    _REPO_ROOT = Path(__file__).resolve().parent.parent
    if str(_REPO_ROOT) not in sys.path:
        sys.path.insert(0, str(_REPO_ROOT))
    from firmware import gcode_config as cfg
else:
    from . import gcode_config as cfg


# =============================================================================
# 1. KINEMATICS DATA STRUCTURES & EXACT 5-BAR SOLVERS
# =============================================================================
@dataclass(frozen=True)
class IKResult:
    theta_l_deg: float
    theta_r_deg: float
    elbow_l: tuple[float, float]
    elbow_r: tuple[float, float]
    transmission_deg: float
    wall_clearance_mm: float
    near_singularity_warning: bool


@dataclass(frozen=True)
class FKResult:
    probe_tip: tuple[float, float]
    joint_p: tuple[float, float]
    elbow_l: tuple[float, float]
    elbow_r: tuple[float, float]
    transmission_deg: float
    wall_clearance_mm: float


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
    """Return 500 mm chamber center Y so the 300 mm wafer stays flush at the top."""
    if wafer_center_y_mm is None:
        return cfg.CHAMBER_CENTER_Y_MM
    return float(wafer_center_y_mm) + cfg.WAFER_RADIUS_MM - cfg.CHAMBER_RADIUS_MM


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


def solve_5bar_ik(
    target_x_mm: float,
    target_y_mm: float,
    cal: cfg.Calibration = cfg.Calibration(),
    chamber_center_y_mm: float | None = None,
) -> IKResult:
    """Solve 5-bar Inverse Kinematics for probe tip `(target_x_mm, target_y_mm)`.

    Raises `ValueError` on non-finite input, zero radius, out-of-reach, out-of-chamber,
    or hard singularity (`gamma < 10 deg` or `gamma > 170 deg`).
    """
    if not (math.isfinite(target_x_mm) and math.isfinite(target_y_mm)):
        raise ValueError(f"Non-finite target coordinate: ({target_x_mm}, {target_y_mm}).")

    px = target_x_mm - cal.probe_offset_x_mm
    py = target_y_mm - cal.probe_offset_y_mm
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
    if not inside:
        raise ValueError(
            f"Target ({target_x_mm:.2f}, {target_y_mm:.2f}) mm violates 500 mm chamber wall "
            f"(min clearance {wall_clearance:.2f} mm)."
        )

    gamma_deg = compute_transmission_angle(joint_p, elbows[0], elbows[1])
    if gamma_deg < cfg.GAMMA_HARD_MIN_DEG or gamma_deg > cfg.GAMMA_HARD_MAX_DEG:
        raise ValueError(
            f"Target ({target_x_mm:.2f}, {target_y_mm:.2f}) mm hits kinematic singularity "
            f"(gamma={gamma_deg:.2f} deg, allowed [{cfg.GAMMA_HARD_MIN_DEG}, {cfg.GAMMA_HARD_MAX_DEG}] deg)."
        )

    warn = gamma_deg < cfg.GAMMA_WARN_MIN_DEG or gamma_deg > cfg.GAMMA_WARN_MAX_DEG
    return IKResult(
        theta_l_deg=angles_deg[0],
        theta_r_deg=angles_deg[1],
        elbow_l=elbows[0],
        elbow_r=elbows[1],
        transmission_deg=gamma_deg,
        wall_clearance_mm=wall_clearance,
        near_singularity_warning=warn,
    )


def solve_5bar_fk(
    theta_l_deg: float,
    theta_r_deg: float,
    cal: cfg.Calibration = cfg.Calibration(),
    chamber_center_y_mm: float | None = None,
) -> FKResult:
    """Solve 5-bar Forward Kinematics from motor IK angles `(theta_l_deg, theta_r_deg)`."""
    if not (math.isfinite(theta_l_deg) and math.isfinite(theta_r_deg)):
        raise ValueError(f"Non-finite motor angles: ({theta_l_deg}, {theta_r_deg}).")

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

    joint_p = (mx + h * (dy / d), my - h * (dx / d))
    probe_tip = (joint_p[0] + cal.probe_offset_x_mm, joint_p[1] + cal.probe_offset_y_mm)

    _, wall_clearance = check_chamber_bounds(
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
    )


def angle_to_grbl_deg(theta_l_deg: float, theta_r_deg: float, cal: cfg.Calibration) -> tuple[float, float]:
    """Apply homing-switch calibration offsets to convert geometric IK angles to GRBL X/Y deg."""
    return (theta_l_deg - cal.home_offset_l_deg, theta_r_deg - cal.home_offset_r_deg)


# =============================================================================
# 2. GRBL G-CODE TRAJECTORY CONTROLLER
# =============================================================================
@dataclass(frozen=True)
class TrajectoryFrame:
    x_mm: float
    y_mm: float
    theta_l_deg: float
    theta_r_deg: float
    elbow_l: tuple[float, float]
    elbow_r: tuple[float, float]
    transmission_deg: float
    wall_clearance_mm: float


@dataclass
class GcodeProgram:
    lines: list[str]
    frames: list[TrajectoryFrame]
    demo_mode: bool
    dwell_s: float
    settle_s: float
    post_dwell_hold_s: float
    feed_deg_per_min: float
    steps_per_deg: float
    singularity_warnings: int = 0
    min_wall_clearance_mm: float = float("inf")
    min_gamma_deg: float = float("inf")
    max_gamma_deg: float = 0.0
    waypoint_cmd_ranges: list[tuple[int, int, int, int, int]] = field(default_factory=list)

    def to_text(self) -> str:
        return "\n".join(self.lines) + "\n"


class ProbeSafetyError(RuntimeError):
    """Raised if an XY `G1` move is attempted while the Z-probe is deployed."""


class GrblGcodeController:
    """Generates verified GRBL G-code for the 5-bar ChillMotion Prober."""

    def __init__(
        self,
        cal: cfg.Calibration = cfg.Calibration(),
        demo_mode: bool = cfg.DEMO_MODE,
        settle_time_s: float = cfg.SETTLE_TIME_S,
        post_dwell_hold_s: float = cfg.POST_DWELL_HOLD_S,
        feed_deg_per_min: float = cfg.FEED_DEG_PER_MIN,
        step_mm: float = cfg.STEP_MM,
        probe_retract_cmd: str = cfg.PROBE_RETRACT_CMD,
        probe_deploy_cmd: str = cfg.PROBE_DEPLOY_CMD,
        wafer_center_y_mm: float | None = None,
        max_joint_accel_deg_s2: float = cfg.MAX_JOINT_ACCEL_DEG_S2,
        microstepping: int = cfg.MICROSTEPPING,
        gear_ratio: float = cfg.GEAR_RATIO,
        dwell_s_override: float | None = None,
        chamber_center_y_mm: float | None = None,
        speed_scale: float = 1.0,
    ) -> None:
        if feed_deg_per_min <= 0.0:
            raise ValueError("feed_deg_per_min must be > 0.")
        if max_joint_accel_deg_s2 <= 0.0:
            raise ValueError("max_joint_accel_deg_s2 must be > 0.")
        if microstepping <= 0:
            raise ValueError("microstepping must be > 0.")
        if gear_ratio <= 0.0:
            raise ValueError("gear_ratio must be > 0.")
        if not (0.25 <= speed_scale <= 1.0):
            raise ValueError("speed_scale must be between 0.25 and 1.0.")
        if dwell_s_override is not None and dwell_s_override <= 0.0:
            raise ValueError("dwell_s_override must be > 0.")
        if settle_time_s < 0.0 or post_dwell_hold_s < 0.0:
            raise ValueError("settle_time_s and post_dwell_hold_s must be >= 0.")

        self.cal = cal
        self.demo_mode = demo_mode
        self.settle_time_s = float(settle_time_s)
        self.post_dwell_hold_s = float(post_dwell_hold_s)
        self.feed_deg_per_min = float(feed_deg_per_min)
        self.step_mm = float(step_mm)
        self.probe_retract_cmd = probe_retract_cmd
        self.probe_deploy_cmd = probe_deploy_cmd
        self.wafer_center_y_mm = (
            cfg.WAFER_CENTER_Y_MM if wafer_center_y_mm is None else float(wafer_center_y_mm)
        )
        self.max_joint_accel_deg_s2 = float(max_joint_accel_deg_s2)
        self.microstepping = int(microstepping)
        self.gear_ratio = float(gear_ratio)
        self.dwell_s_override = None if dwell_s_override is None else float(dwell_s_override)
        self.chamber_center_y_mm = (
            compute_chamber_center_y(self.wafer_center_y_mm)
            if chamber_center_y_mm is None
            else float(chamber_center_y_mm)
        )
        self.speed_scale = float(speed_scale)
        self._probe_deployed: bool = False

    @property
    def probe_deployed(self) -> bool:
        return self._probe_deployed

    @property
    def steps_per_rev(self) -> int:
        return int(round(cfg.FULL_STEPS_PER_REV * self.microstepping * self.gear_ratio))

    @property
    def steps_per_deg(self) -> float:
        return (cfg.FULL_STEPS_PER_REV * self.microstepping * self.gear_ratio) / 360.0

    @property
    def effective_feed_deg_per_min(self) -> float:
        return self.feed_deg_per_min * self.speed_scale

    @property
    def active_dwell_s(self) -> float:
        if self.dwell_s_override is not None:
            return self.dwell_s_override
        return cfg.get_active_dwell_s(self.demo_mode)

    def emit_probe_retract(self, lines: list[str]) -> None:
        """Emit Z-probe retract command and mark probe state SAFE for XY travel."""
        lines.append(f"{self.probe_retract_cmd} ; Retract Z-probe (SAFE for XY travel)")
        self._probe_deployed = False

    def emit_probe_deploy(self, lines: list[str]) -> None:
        """Emit Z-probe deploy command and mark probe state DEPLOYED (XY G1 blocked)."""
        lines.append(f"{self.probe_deploy_cmd} ; Deploy Z-probe onto pad")
        self._probe_deployed = True

    def emit_g1_move(
        self,
        lines: list[str],
        x_deg: float,
        y_deg: float,
        feed_deg_per_min: float | None = None,
    ) -> None:
        """Emit a joint-space G1 move; raises ProbeSafetyError if probe is deployed."""
        if self._probe_deployed:
            raise ProbeSafetyError(
                "Unsafe G1 move rejected: Z-probe is currently deployed! "
                "Emit PROBE_RETRACT_CMD before any XY travel."
            )
        feed = self.effective_feed_deg_per_min if feed_deg_per_min is None else feed_deg_per_min
        lines.append(f"G1 X{x_deg:.4f} Y{y_deg:.4f} F{feed:.1f}")

    def build_header(
        self,
        start_x_deg: float,
        start_y_deg: float,
        include_grbl_settings: bool = True,
        wafer_center_y_mm: float | None = None,
        chamber_center_y_mm: float | None = None,
    ) -> list[str]:
        """Emit GRBL startup header: calibration, accel/speed, single $1=255, and probe retract."""
        dwell_s = self.active_dwell_s
        if self.dwell_s_override is not None:
            mode_label = f"CUSTOM ({dwell_s:.2f} s)"
        else:
            mode_label = "DEMO (2.0 s)" if self.demo_mode else "OFFICIAL (30.0 s)"
        wy = self.wafer_center_y_mm if wafer_center_y_mm is None else float(wafer_center_y_mm)
        if chamber_center_y_mm is not None:
            cy = float(chamber_center_y_mm)
        elif wafer_center_y_mm is None:
            cy = self.chamber_center_y_mm
        else:
            cy = compute_chamber_center_y(wy)
        lines = [
            "; =============================================================================",
            "; ChillMotion Prober — 5-Bar Linkage GRBL G-Code (X = Left deg, Y = Right deg)",
            f"; Geometry: D={cfg.D_MM:.1f}, L1={cfg.L1_MM:.1f}, L2={cfg.L2_MM:.1f} mm, "
            f"ELBOW_L={cfg.ELBOW_L}, ELBOW_R={cfg.ELBOW_R:+d}",
            f"; Workspace: WaferCenterY={wy:.1f} mm, ChamberCenterY={cy:.1f} mm "
            f"(Base-to-Wafer Gap={wy - cfg.WAFER_RADIUS_MM:.1f} mm)",
            f"; Hardware: Arduino Uno + A4988 1/{self.microstepping} microstepping x "
            f"{self.gear_ratio:g}:1 gear ({self.steps_per_rev} steps/rev, {self.steps_per_deg:.3f} steps/deg)",
            f"; Motion: Vmax={self.feed_deg_per_min / 60.0:.1f} deg/s ($110={self.feed_deg_per_min:.1f}), "
            f"F={self.effective_feed_deg_per_min:.1f} deg/min ({self.speed_scale * 100.0:.0f}% scale), "
            f"Amax={self.max_joint_accel_deg_s2:.1f} deg/s^2",
            f"; Dwell Mode: {mode_label} | Settle={self.settle_time_s:.2f} s | "
            f"Post-Dwell Hold={self.post_dwell_hold_s:.2f} s",
            "; Drift Prevention: $1=255 emitted ONCE at startup (zero mid-run EEPROM writes)",
            f"; Probe Safety: Retract={self.probe_retract_cmd}, Deploy={self.probe_deploy_cmd}",
            "; =============================================================================",
        ]
        if include_grbl_settings:
            settings = cfg.get_grbl_settings_dict()
            settings["$100"] = round(self.steps_per_deg, 3)
            settings["$101"] = round(self.steps_per_deg, 3)
            settings["$110"] = round(self.feed_deg_per_min, 1)
            settings["$111"] = round(self.feed_deg_per_min, 1)
            settings["$120"] = round(self.max_joint_accel_deg_s2, 1)
            settings["$121"] = round(self.max_joint_accel_deg_s2, 1)
            for key, val in settings.items():
                if isinstance(val, int):
                    lines.append(f"{key}={val}")
                elif key in ("$100", "$101"):
                    lines.append(f"{key}={val:.3f}")
                else:
                    lines.append(f"{key}={val:.1f}")
        lines.extend(
            [
                "G21 ; Units mapped to degrees via $100/$101",
                "G90 ; Absolute positioning",
                f"G92 X{start_x_deg:.4f} Y{start_y_deg:.4f} ; Sync GRBL origin to current home pose",
            ]
        )
        self.emit_probe_retract(lines)
        lines.append("")
        return lines

    def plan_manual_jog(
        self,
        current_xy: tuple[float, float],
        target_xy: tuple[float, float],
        *,
        probe_currently_deployed: bool = False,
        prev_angles_deg: tuple[float, float] | None = None,
    ) -> tuple[list[str], IKResult]:
        """Plan a safe retracted manual jog from `current_xy` to `target_xy`."""
        ik_start = solve_5bar_ik(
            current_xy[0],
            current_xy[1],
            self.cal,
            chamber_center_y_mm=self.chamber_center_y_mm,
        )
        prev_tL, prev_tR = (
            (ik_start.theta_l_deg, ik_start.theta_r_deg)
            if prev_angles_deg is None
            else prev_angles_deg
        )

        lines: list[str] = []
        self._probe_deployed = bool(probe_currently_deployed)
        if self._probe_deployed:
            self.emit_probe_retract(lines)

        x0, y0 = float(current_xy[0]), float(current_xy[1])
        x1, y1 = float(target_xy[0]), float(target_xy[1])
        dist = math.hypot(x1 - x0, y1 - y0)
        n_steps = max(1, int(math.ceil(dist / self.step_mm)))

        last_ik = ik_start
        for k in range(1, n_steps + 1):
            frac = k / n_steps
            px = x0 + (x1 - x0) * frac
            py = y0 + (y1 - y0) * frac
            last_ik = solve_5bar_ik(
                px,
                py,
                self.cal,
                chamber_center_y_mm=self.chamber_center_y_mm,
            )
            tL = unwrap_deg(prev_tL, last_ik.theta_l_deg)
            tR = unwrap_deg(prev_tR, last_ik.theta_r_deg)
            prev_tL, prev_tR = tL, tR
            gL, gR = angle_to_grbl_deg(tL, tR, self.cal)
            self.emit_g1_move(lines, gL, gR)
        return lines, last_ik

    def plan_trajectory(
        self,
        waypoints: Sequence[tuple[float, float]],
        *,
        demo_mode: bool | None = None,
        include_grbl_settings: bool = True,
        release_at_end: bool = False,
        wafer_center_y_mm: float | None = None,
        chamber_center_y_mm: float | None = None,
        dwell_s_override: float | None = None,
    ) -> GcodeProgram:
        """Plan straight-line Cartesian segments and emit complete GRBL G-code program."""
        if len(waypoints) < 2:
            raise ValueError("At least 2 waypoints are required to plan a trajectory.")
        if self.step_mm <= 0.0:
            raise ValueError("step_mm must be > 0.")

        active_wy = (
            self.wafer_center_y_mm if wafer_center_y_mm is None else float(wafer_center_y_mm)
        )
        if chamber_center_y_mm is not None:
            active_chamber_y = float(chamber_center_y_mm)
        elif wafer_center_y_mm is None:
            active_chamber_y = self.chamber_center_y_mm
        else:
            active_chamber_y = compute_chamber_center_y(active_wy)

        active_demo = self.demo_mode if demo_mode is None else demo_mode
        prev_demo = self.demo_mode
        prev_dwell_override = self.dwell_s_override
        self.demo_mode = active_demo
        if dwell_s_override is not None:
            if dwell_s_override <= 0.0:
                raise ValueError("dwell_s_override must be > 0.")
            self.dwell_s_override = float(dwell_s_override)
        try:
            dwell_s = self.active_dwell_s

            ik0 = solve_5bar_ik(
                waypoints[0][0],
                waypoints[0][1],
                self.cal,
                chamber_center_y_mm=active_chamber_y,
            )
            prev_tL, prev_tR = ik0.theta_l_deg, ik0.theta_r_deg
            gL0, gR0 = angle_to_grbl_deg(prev_tL, prev_tR, self.cal)

            lines = self.build_header(
                gL0,
                gR0,
                include_grbl_settings=include_grbl_settings,
                wafer_center_y_mm=active_wy,
                chamber_center_y_mm=active_chamber_y,
            )
            # Track stripped executable GRBL command indices for exact pad-boundary sync
            cmd_count = sum(1 for raw in lines if raw.split(";", 1)[0].strip())
            waypoint_cmd_ranges: list[tuple[int, int, int, int, int]] = []

            frames: list[TrajectoryFrame] = [
                TrajectoryFrame(
                    x_mm=float(waypoints[0][0]),
                    y_mm=float(waypoints[0][1]),
                    theta_l_deg=prev_tL,
                    theta_r_deg=prev_tR,
                    elbow_l=ik0.elbow_l,
                    elbow_r=ik0.elbow_r,
                    transmission_deg=ik0.transmission_deg,
                    wall_clearance_mm=ik0.wall_clearance_mm,
                )
            ]

            singularity_warnings = 1 if ik0.near_singularity_warning else 0
            min_clearance = ik0.wall_clearance_mm
            min_gamma = ik0.transmission_deg
            max_gamma = ik0.transmission_deg

            for wp_idx in range(1, len(waypoints)):
                start_cmd_idx = cmd_count
                x0, y0 = waypoints[wp_idx - 1]
                x1, y1 = waypoints[wp_idx]
                dist = math.hypot(x1 - x0, y1 - y0)
                n_steps = max(1, int(math.ceil(dist / self.step_mm)))

                lines.append(
                    f"; --- Waypoint {wp_idx}: ({x1:.2f}, {y1:.2f}) mm (dist={dist:.2f} mm) ---"
                )

                for k in range(1, n_steps + 1):
                    frac = k / n_steps
                    px = x0 + (x1 - x0) * frac
                    py = y0 + (y1 - y0) * frac

                    ik = solve_5bar_ik(
                        px,
                        py,
                        self.cal,
                        chamber_center_y_mm=active_chamber_y,
                    )
                    tL = unwrap_deg(prev_tL, ik.theta_l_deg)
                    tR = unwrap_deg(prev_tR, ik.theta_r_deg)
                    prev_tL, prev_tR = tL, tR

                    if ik.near_singularity_warning:
                        singularity_warnings += 1
                    min_clearance = min(min_clearance, ik.wall_clearance_mm)
                    min_gamma = min(min_gamma, ik.transmission_deg)
                    max_gamma = max(max_gamma, ik.transmission_deg)

                    gL, gR = angle_to_grbl_deg(tL, tR, self.cal)
                    self.emit_g1_move(lines, gL, gR)
                    cmd_count += 1
                    frames.append(
                        TrajectoryFrame(
                            x_mm=px,
                            y_mm=py,
                            theta_l_deg=tL,
                            theta_r_deg=tR,
                            elbow_l=ik.elbow_l,
                            elbow_r=ik.elbow_r,
                            transmission_deg=ik.transmission_deg,
                            wall_clearance_mm=ik.wall_clearance_mm,
                        )
                    )

                # Safe probing sequence (motors continuously locked via startup $1=255):
                #   G1 (retracted) -> G4 settle -> DEPLOY -> G4 dwell -> RETRACT -> G4 post-dwell hold
                lines.append(
                    f"G4 P{self.settle_time_s:.2f} ; Pre-probe settle (holding torque LOCKED)"
                )
                cmd_count += 1
                deploy_cmd_idx = cmd_count
                self.emit_probe_deploy(lines)
                cmd_count += 1
                if self.dwell_s_override is not None:
                    dwell_tag = f"CUSTOM ({dwell_s:.2f} s)"
                else:
                    dwell_tag = "DEMO" if active_demo else "OFFICIAL"
                lines.append(
                    f"G4 P{dwell_s:.2f} ; Probe dwell ({dwell_tag} mode, holding torque LOCKED)"
                )
                cmd_count += 1
                retract_cmd_idx = cmd_count
                self.emit_probe_retract(lines)
                cmd_count += 1
                lines.append(
                    f"G4 P{self.post_dwell_hold_s:.2f} ; Post-dwell hold delay (holding torque LOCKED)"
                )
                cmd_count += 1
                end_cmd_idx = cmd_count
                waypoint_cmd_ranges.append(
                    (wp_idx, start_cmd_idx, deploy_cmd_idx, retract_cmd_idx, end_cmd_idx)
                )
                lines.append("")

            # Optional single end-of-job coil release (zero mid-run EEPROM writes)
            if release_at_end:
                lines.append(
                    f"$1={cfg.GRBL_POST_HOLD_IDLE_MS} ; Release coils ONCE at end of job (after final post-dwell hold)"
                )
            else:
                lines.append(
                    f"; [END-OF-JOB RELEASE HOOK: send $1={cfg.GRBL_POST_HOLD_IDLE_MS} to release coils when job finishes]"
                )

            return GcodeProgram(
                lines=lines,
                frames=frames,
                demo_mode=active_demo,
                dwell_s=dwell_s,
                settle_s=self.settle_time_s,
                post_dwell_hold_s=self.post_dwell_hold_s,
                feed_deg_per_min=self.effective_feed_deg_per_min,
                steps_per_deg=self.steps_per_deg,
                singularity_warnings=singularity_warnings,
                min_wall_clearance_mm=min_clearance,
                min_gamma_deg=min_gamma,
                max_gamma_deg=max_gamma,
                waypoint_cmd_ranges=waypoint_cmd_ranges,
            )
        finally:
            self.demo_mode = prev_demo
            self.dwell_s_override = prev_dwell_override

    @staticmethod
    def export_gcode(program: GcodeProgram, output_path: str | Path) -> Path:
        """Write a planned `GcodeProgram` to disk."""
        path = Path(output_path)
        path.write_text(program.to_text(), encoding="utf-8")
        return path


# =============================================================================
# 3. NON-BLOCKING GRBL STREAMER / DRY-RUN PACER (ZERO time.sleep)
# =============================================================================
@dataclass
class GrblNonBlockingStreamer:
    """Event-driven non-blocking GRBL line streamer (no `time.sleep` calls).

    Call `poll(now_s)` periodically from your main event loop / scheduler.
    In hardware mode, wire `send_fn` to `serial.write((line + "\\n").encode())`
    and call `ack_ok()` whenever GRBL returns `ok`.
    In dry-run mode (`auto_ack=True`), commands are paced non-blockingly using
    the monotonic timestamp `now_s`.
    """

    commands: list[str]
    send_fn: Callable[[str], None] | None = None
    auto_ack: bool = True
    index: int = 0
    awaiting_ok: bool = False
    sent_count: int = 0
    next_ready_s: float = 0.0
    sent_log: list[str] = field(default_factory=list)

    @classmethod
    def from_program(
        cls,
        program: GcodeProgram,
        send_fn: Callable[[str], None] | None = None,
        auto_ack: bool = True,
    ) -> "GrblNonBlockingStreamer":
        """Filter out pure comments/blank lines and strip inline comments for GRBL."""
        cleaned: list[str] = []
        for raw in program.lines:
            code = raw.split(";", 1)[0].strip()
            if code:
                cleaned.append(code)
        return cls(commands=cleaned, send_fn=send_fn, auto_ack=auto_ack)

    @property
    def is_done(self) -> bool:
        return self.index >= len(self.commands) and not self.awaiting_ok

    def ack_ok(self) -> None:
        """Signal that GRBL acknowledged the last transmitted command with `ok`."""
        self.awaiting_ok = False

    def poll(self, now_s: float) -> str | None:
        """Non-blocking step: transmit at most one command if ready, else return None."""
        if self.is_done:
            return None
        if self.awaiting_ok:
            if self.auto_ack and now_s >= self.next_ready_s:
                self.awaiting_ok = False
            else:
                return None
        if self.index >= len(self.commands):
            return None

        cmd = self.commands[self.index]
        self.index += 1
        self.sent_count += 1
        self.sent_log.append(cmd)
        if self.send_fn is not None:
            self.send_fn(cmd)

        self.awaiting_ok = True
        if self.auto_ack:
            # Parse G4 P<sec> dwell duration for accurate virtual pacing
            wait_s = 0.0
            if cmd.startswith("G4 P"):
                try:
                    wait_s = float(cmd[4:].strip())
                except ValueError:
                    wait_s = 0.0
            self.next_ready_s = now_s + wait_s
        return cmd


# =============================================================================
# 4. DEFAULT DEMO WAYPOINTS & CLI
# =============================================================================
def build_default_waypoints(
    wafer_center_y_mm: float | None = None,
) -> tuple[tuple[float, float], ...]:
    """Return representative wafer waypoints centered on `wafer_center_y_mm`."""
    wy = cfg.WAFER_CENTER_Y_MM if wafer_center_y_mm is None else float(wafer_center_y_mm)
    return (
        cfg.HOME_END_EFFECTOR_IK_XY_MM,
        (10.0, cfg.HOME_END_EFFECTOR_IK_XY_MM[1]),  # Exact 10 mm step test
        (0.0, wy),                                  # Wafer center
        (-140.0, wy),                               # Left edge
        (140.0, wy),                                # Right edge
        (0.0, wy + 140.0),                          # Top edge
        (0.0, wy - 140.0),                          # Bottom edge
        cfg.HOME_END_EFFECTOR_IK_XY_MM,             # Return home
    )


DEFAULT_WAYPOINTS: tuple[tuple[float, float], ...] = build_default_waypoints()


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="ChillMotion Prober — Python GRBL G-Code Controller"
    )
    mode_group = parser.add_mutually_exclusive_group()
    mode_group.add_argument(
        "--demo",
        action="store_true",
        help="Use DEMO_MODE dwell (2.0 s, G4 P2.00)",
    )
    mode_group.add_argument(
        "--official",
        action="store_true",
        help="Use OFFICIAL dwell (30.0 s, G4 P30.00)",
    )
    parser.add_argument(
        "--wafer-center-y",
        type=float,
        default=None,
        help=f"Override wafer center Y in mm (default: {cfg.WAFER_CENTER_Y_MM:.1f} mm from cad_parameters.py)",
    )
    parser.add_argument(
        "-o",
        "--output",
        default=None,
        help="Optional output path to save generated GRBL .gcode file",
    )
    parser.add_argument(
        "--release-at-end",
        action="store_true",
        help="Emit $1=25 ONCE at the very end of the job (after final post-dwell hold; zero mid-run EEPROM writes)",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Run non-blocking streamer simulation over generated G-code (no sleep)",
    )
    args = parser.parse_args(argv)

    demo_mode = cfg.DEMO_MODE
    if args.demo:
        demo_mode = True
    elif args.official:
        demo_mode = False

    wy = cfg.WAFER_CENTER_Y_MM if args.wafer_center_y is None else float(args.wafer_center_y)
    waypoints = build_default_waypoints(wy)

    controller = GrblGcodeController(demo_mode=demo_mode, wafer_center_y_mm=wy)
    program = controller.plan_trajectory(
        waypoints,
        demo_mode=demo_mode,
        release_at_end=args.release_at_end,
        wafer_center_y_mm=wy,
    )

    if args.output:
        saved = controller.export_gcode(program, args.output)
        print(f"Exported {len(program.lines)} G-code lines to '{saved}'.")

    print(
        f"Planned {len(program.frames)} trajectory points ({len(program.lines)} lines) | "
        f"WaferY={wy:.1f} mm (ChamberY={compute_chamber_center_y(wy):.1f} mm) | "
        f"Mode={'DEMO' if program.demo_mode else 'OFFICIAL'} (dwell={program.dwell_s:.2f} s, "
        f"settle={program.settle_s:.2f} s, post_hold={program.post_dwell_hold_s:.2f} s) | "
        f"1/{cfg.MICROSTEPPING} x {cfg.GEAR_RATIO:.0f}:1 ({cfg.STEPS_PER_DEG:.3f} steps/deg), "
        f"F{program.feed_deg_per_min:.1f} | "
        f"Gamma=[{program.min_gamma_deg:.1f}, {program.max_gamma_deg:.1f}] deg "
        f"({program.singularity_warnings} warn), MinWallClearance={program.min_wall_clearance_mm:.1f} mm."
    )

    if args.dry_run:
        streamer = GrblNonBlockingStreamer.from_program(program, auto_ack=True)
        virtual_t = 0.0
        while not streamer.is_done:
            streamer.poll(virtual_t)
            virtual_t = max(virtual_t + 0.001, streamer.next_ready_s)
        print(
            f"Dry-run non-blocking stream complete: {streamer.sent_count} GRBL commands "
            f"(virtual dwell+pacing time = {virtual_t:.2f} s)."
        )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
