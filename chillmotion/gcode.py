"""GRBL G-code trajectory controller and non-blocking streamer for ChillMotion Prober.

Provides:
  1. ``GrblGcodeController``: plans straight-line Cartesian trajectories using canonical
     ``chillmotion.kinematics`` solvers and emits GRBL 1.1 G-code with explicit
     per-waypoint probing flags (``probe_waypoints``) and travel-only ``return_to_home``,
     strict Z-probe retraction safety (``ProbeSafetyError``), and zero mid-run EEPROM writes.
  2. ``GrblNonBlockingStreamer``: event-driven, non-blocking G-code line pacer (zero
     ``time.sleep`` in core logic) for dry-run verification or serial streaming.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Callable, Sequence

from chillmotion import config as cfg
from chillmotion.kinematics import (
    IKResult,
    angle_to_grbl_deg,
    compute_chamber_center_y,
    solve_fk,
    solve_ik,
    unwrap_deg,
)

MAX_MOTOR_JOG_DEG = 5.0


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
    probed_waypoint_count: int = 0
    has_return_to_home: bool = False
    singularity_warnings: int = 0
    min_wall_clearance_mm: float = float("inf")
    min_gamma_deg: float = float("inf")
    max_gamma_deg: float = 0.0
    waypoint_cmd_ranges: list[tuple[int, int, int, int, int]] = field(default_factory=list)

    def to_text(self) -> str:
        return "\n".join(self.lines) + "\n"


class ProbeSafetyError(RuntimeError):
    """Raised if an XY ``G1`` move is attempted while the Z-probe is deployed."""


class GrblGcodeController:
    """Generates verified GRBL 1.1 G-code for the 5-bar ChillMotion Prober."""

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
        startup_energize_s: float = cfg.STARTUP_ENERGIZE_DWELL_S,
        scurve_ramp: bool = cfg.SCURVE_ENABLED,
        scurve_ramp_dist_mm: float = cfg.SCURVE_RAMP_DIST_MM,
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
        if settle_time_s < 0.0 or post_dwell_hold_s < 0.0 or startup_energize_s < 0.0:
            raise ValueError("settle_time_s, post_dwell_hold_s, and startup_energize_s must be >= 0.")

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
        self.startup_energize_s = float(startup_energize_s)
        self.scurve_ramp = bool(scurve_ramp)
        self.scurve_ramp_dist_mm = max(0.0, float(scurve_ramp_dist_mm))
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

    def _resolve_dwell(
        self,
        demo_mode: bool | None,
        dwell_s_override: float | None,
    ) -> tuple[bool, float, str]:
        active_demo = self.demo_mode if demo_mode is None else bool(demo_mode)
        override = self.dwell_s_override if dwell_s_override is None else float(dwell_s_override)
        if override is not None:
            if override <= 0.0:
                raise ValueError("dwell_s_override must be > 0.")
            return active_demo, override, f"CUSTOM ({override:.2f} s)"
        dwell_s = cfg.get_active_dwell_s(active_demo)
        label = "DEMO (2.0 s)" if active_demo else "OFFICIAL (30.0 s)"
        return active_demo, dwell_s, label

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
        x_deg: float | None,
        y_deg: float | None,
        feed_deg_per_min: float | None = None,
    ) -> None:
        """Emit a joint-space G1 move; raises ProbeSafetyError if probe is deployed."""
        if self._probe_deployed:
            raise ProbeSafetyError(
                "Unsafe G1 move rejected: Z-probe is currently deployed! "
                "Emit PROBE_RETRACT_CMD before any XY travel."
            )
        feed = self.effective_feed_deg_per_min if feed_deg_per_min is None else feed_deg_per_min
        axes = [
            f"{axis}{value:.4f}"
            for axis, value in (("X", x_deg), ("Y", y_deg))
            if value is not None
        ]
        lines.append(" ".join(["G1", *axes, f"F{feed:.1f}"]))

    def get_grbl_settings(self) -> dict[str, float | int]:
        """Return target GRBL EEPROM settings matching this controller's configuration."""
        return cfg.get_grbl_settings_dict(
            steps_per_deg=self.steps_per_deg,
            feed_deg_per_min=self.feed_deg_per_min,
            accel_deg_s2=self.max_joint_accel_deg_s2,
        )

    def _segment_feed_deg_per_min(self, seg_idx: int, n_steps: int, leg_dist_mm: float) -> float:
        """Compute raised-cosine S-curve feedrate for segment ``seg_idx`` (1-based) of a leg."""
        f_cruise = self.effective_feed_deg_per_min
        if not self.scurve_ramp or n_steps <= 1 or leg_dist_mm <= 1e-6 or self.scurve_ramp_dist_mm <= 0.0:
            return f_cruise

        ramp_mm = min(self.scurve_ramp_dist_mm, 0.5 * leg_dist_mm)
        if ramp_mm <= 1e-6:
            return f_cruise

        s_mid = (seg_idx - 0.5) * (leg_dist_mm / n_steps)
        d_edge = min(s_mid, leg_dist_mm - s_mid)
        if d_edge >= ramp_mm:
            return f_cruise

        u = max(0.0, min(1.0, d_edge / ramp_mm))
        ease = 0.5 * (1.0 - math.cos(math.pi * u))
        f_min = min(f_cruise, max(cfg.SCURVE_MIN_FEED_DEG_MIN, cfg.SCURVE_MIN_FEED_FRAC * f_cruise))
        return f_min + (f_cruise - f_min) * ease

    @staticmethod
    def format_grbl_setting(key: str, val: float | int) -> str:
        """Format a single GRBL ``$k=v`` setting line with canonical precision."""
        if isinstance(val, int):
            return f"{key}={val}"
        if key in ("$11", "$100", "$101"):
            return f"{key}={val:.3f}"
        return f"{key}={val:.1f}"

    def build_header(
        self,
        start_x_deg: float,
        start_y_deg: float,
        include_grbl_settings: bool = True,
        wafer_center_y_mm: float | None = None,
        chamber_center_y_mm: float | None = None,
        *,
        mode_label: str | None = None,
    ) -> list[str]:
        """Emit GRBL startup header: calibration, accel/speed, single $1=255, and probe retract."""
        if mode_label is None:
            _, _, mode_label = self._resolve_dwell(None, None)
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
            for key, val in self.get_grbl_settings().items():
                lines.append(self.format_grbl_setting(key, val))
        lines.extend(
            [
                "G21 ; Units mapped to degrees via $100/$101",
                "G90 ; Absolute positioning",
                f"G92 X{start_x_deg:.4f} Y{start_y_deg:.4f} ; Sync GRBL origin to current home pose",
            ]
        )
        self.emit_probe_retract(lines)
        if self.startup_energize_s > 0.0:
            lines.append(
                f"G4 P{self.startup_energize_s:.2f} ; Pre-start motor energize & stabilization dwell"
            )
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
        """Plan a safe retracted manual jog from ``current_xy`` to ``target_xy``."""
        ik_start = solve_ik(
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
        # Defense-in-depth: ALWAYS emit probe retract before any manual XY travel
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
            last_ik = solve_ik(
                px,
                py,
                self.cal,
                chamber_center_y_mm=self.chamber_center_y_mm,
            )
            tL = unwrap_deg(prev_tL, last_ik.theta_l_deg)
            tR = unwrap_deg(prev_tR, last_ik.theta_r_deg)
            prev_tL, prev_tR = tL, tR
            gL, gR = angle_to_grbl_deg(tL, tR, self.cal)
            seg_feed = self._segment_feed_deg_per_min(k, n_steps, dist)
            self.emit_g1_move(lines, gL, gR, feed_deg_per_min=seg_feed)
        return lines, last_ik

    @staticmethod
    def _motor_jog_axis(motor: str, delta_deg: float) -> str:
        if motor not in ("left", "right"):
            raise ValueError(f"Unknown motor {motor!r}.")
        if not math.isfinite(delta_deg) or not 0 < abs(delta_deg) <= MAX_MOTOR_JOG_DEG:
            raise ValueError(f"Motor jog needs a nonzero step of at most {MAX_MOTOR_JOG_DEG:g}°.")
        return "X" if motor == "left" else "Y"

    def plan_unhomed_motor_jog(self, motor: str, delta_deg: float) -> list[str]:
        """Jog one axis relative to its current position before establishing a linkage pose."""
        axis = self._motor_jog_axis(motor, delta_deg)
        feed = min(60.0, self.effective_feed_deg_per_min)
        lines: list[str] = []
        self.emit_probe_retract(lines)
        lines.append(f"$J=G21 G91 {axis}{delta_deg:.4f} F{feed:.1f}")
        return lines

    def plan_motor_jog(
        self,
        current_angles_deg: tuple[float, float],
        motor: str,
        delta_deg: float,
    ) -> list[str]:
        """Validate a small one-motor rotation on the crossed linkage branch."""
        move_left = self._motor_jog_axis(motor, delta_deg) == "X"
        start_left, start_right = current_angles_deg
        samples = math.ceil(abs(delta_deg) / 0.25)
        for i in range(samples + 1):
            rotation = delta_deg * i / samples
            left = start_left + (rotation if move_left else 0.0)
            right = start_right + (0.0 if move_left else rotation)
            fk = solve_fk(left, right, self.cal, chamber_center_y_mm=self.chamber_center_y_mm)
            ik = solve_ik(*fk.probe_tip, self.cal, chamber_center_y_mm=self.chamber_center_y_mm)
            if fk.probe_tip[1] < 0 or any(
                abs(unwrap_deg(theta, solved) - theta) > 1e-4
                for theta, solved in zip((left, right), (ik.theta_l_deg, ik.theta_r_deg))
            ):
                raise ValueError("Motor jog would leave the configured linkage branch.")

        lines = ["G21 G90 G94"]
        self.emit_probe_retract(lines)
        g_left, g_right = angle_to_grbl_deg(left, right, self.cal)
        self.emit_g1_move(lines, g_left if move_left else None, None if move_left else g_right)
        return lines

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
        return_to_home: bool = False,
        probe_waypoints: Sequence[bool] | None = None,
    ) -> GcodeProgram:
        """Plan straight-line Cartesian segments and emit a complete GRBL G-code program.

        Args:
            waypoints: Ordered coordinates ``[start_anchor, wp_1, wp_2, ...]`` in mm.
                ``waypoints[0]`` defines the initial ``G92`` origin pose (not probed).
            return_to_home: If ``True``, appends a final retracted travel-only leg back to
                ``waypoints[0]`` (zero probe deploy or dwell at home).
            probe_waypoints: Optional explicit per-waypoint boolean mask of length
                ``len(waypoints) - 1`` controlling whether each destination ``waypoints[1:]``
                executes a settle/deploy/dwell/retract/post-hold cycle (defaults to all ``True``).
        """
        if len(waypoints) < 2:
            raise ValueError("At least 2 waypoints are required to plan a trajectory.")
        if self.step_mm <= 0.0:
            raise ValueError("step_mm must be > 0.")

        leg_targets = list(waypoints[1:])
        if probe_waypoints is not None:
            if len(probe_waypoints) != len(leg_targets):
                raise ValueError(
                    f"probe_waypoints length ({len(probe_waypoints)}) must match "
                    f"len(waypoints) - 1 ({len(leg_targets)})."
                )
            leg_probe_flags = [bool(p) for p in probe_waypoints]
        else:
            leg_probe_flags = [True] * len(leg_targets)

        if return_to_home:
            leg_targets.append(waypoints[0])
            leg_probe_flags.append(False)

        active_wy = (
            self.wafer_center_y_mm if wafer_center_y_mm is None else float(wafer_center_y_mm)
        )
        if chamber_center_y_mm is not None:
            active_chamber_y = float(chamber_center_y_mm)
        elif wafer_center_y_mm is None:
            active_chamber_y = self.chamber_center_y_mm
        else:
            active_chamber_y = compute_chamber_center_y(active_wy)

        active_demo, dwell_s, mode_label = self._resolve_dwell(demo_mode, dwell_s_override)

        ik0 = solve_ik(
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
            mode_label=mode_label,
        )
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

        dwell_tag = (
            f"CUSTOM ({dwell_s:.2f} s)"
            if (dwell_s_override is not None or self.dwell_s_override is not None)
            else ("DEMO" if active_demo else "OFFICIAL")
        )

        prev_xy = (float(waypoints[0][0]), float(waypoints[0][1]))
        probed_idx = 0

        for leg_i, ((x1, y1), should_probe) in enumerate(zip(leg_targets, leg_probe_flags), start=1):
            start_cmd_idx = cmd_count
            x0, y0 = prev_xy
            x1_f, y1_f = float(x1), float(y1)
            dist = math.hypot(x1_f - x0, y1_f - y0)
            n_steps = max(1, int(math.ceil(dist / self.step_mm)))

            is_final_home_leg = return_to_home and leg_i == len(leg_targets) and not should_probe
            if should_probe:
                probed_idx += 1
                lines.append(
                    f"; --- Waypoint {probed_idx}: ({x1_f:.2f}, {y1_f:.2f}) mm (dist={dist:.2f} mm) ---"
                )
            elif is_final_home_leg:
                lines.append(
                    f"; --- Return Home: ({x1_f:.2f}, {y1_f:.2f}) mm (dist={dist:.2f} mm, retracted travel only) ---"
                )
            else:
                lines.append(
                    f"; --- Travel Waypoint {leg_i}: ({x1_f:.2f}, {y1_f:.2f}) mm (dist={dist:.2f} mm, no probe) ---"
                )

            for k in range(1, n_steps + 1):
                frac = k / n_steps
                px = x0 + (x1_f - x0) * frac
                py = y0 + (y1_f - y0) * frac

                ik = solve_ik(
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
                seg_feed = self._segment_feed_deg_per_min(k, n_steps, dist)
                self.emit_g1_move(lines, gL, gR, feed_deg_per_min=seg_feed)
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

            if should_probe:
                # Safe probing sequence (motors continuously locked via $1=255):
                #   G1 (retracted) -> G4 settle -> DEPLOY -> G4 dwell -> RETRACT -> G4 post-dwell hold
                lines.append(
                    f"G4 P{self.settle_time_s:.2f} ; Pre-probe settle (holding torque LOCKED)"
                )
                cmd_count += 1
                deploy_cmd_idx = cmd_count
                self.emit_probe_deploy(lines)
                cmd_count += 1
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
                    (probed_idx, start_cmd_idx, deploy_cmd_idx, retract_cmd_idx, end_cmd_idx)
                )
            lines.append("")
            prev_xy = (x1_f, y1_f)

        # Optional single end-of-job coil release (zero mid-run EEPROM writes)
        if release_at_end:
            lines.append(
                f"$1={cfg.GRBL_POST_HOLD_IDLE_MS} ; Release coils ONCE at end of job (after final return/hold)"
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
            probed_waypoint_count=probed_idx,
            has_return_to_home=bool(return_to_home) or (bool(leg_probe_flags) and not leg_probe_flags[-1]),
            singularity_warnings=singularity_warnings,
            min_wall_clearance_mm=min_clearance,
            min_gamma_deg=min_gamma,
            max_gamma_deg=max_gamma,
            waypoint_cmd_ranges=waypoint_cmd_ranges,
        )

    @staticmethod
    def export_gcode(program: GcodeProgram, output_path: str | Path) -> Path:
        """Write a planned ``GcodeProgram`` to disk."""
        path = Path(output_path)
        path.write_text(program.to_text(), encoding="utf-8")
        return path


@dataclass
class GrblNonBlockingStreamer:
    """Event-driven non-blocking GRBL line streamer (no ``time.sleep`` calls)."""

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
        """Signal that GRBL acknowledged the last transmitted command with ``ok``."""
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
            wait_s = 0.0
            if cmd.startswith("G4 P"):
                try:
                    wait_s = float(cmd[4:].strip())
                except ValueError:
                    wait_s = 0.0
            self.next_ready_s = now_s + wait_s
        return cmd


def build_default_waypoints(
    wafer_center_y_mm: float | None = None,
) -> tuple[tuple[float, float], ...]:
    """Return ``(home_anchor, *representative_pads)`` centered on ``wafer_center_y_mm``.

    Pass ``return_to_home=True`` to ``plan_trajectory()`` to append a retracted
    travel-only return-to-home leg without probing at home.
    """
    wy = cfg.WAFER_CENTER_Y_MM if wafer_center_y_mm is None else float(wafer_center_y_mm)
    return (
        cfg.HOME_END_EFFECTOR_IK_XY_MM,
        (10.0, cfg.HOME_END_EFFECTOR_IK_XY_MM[1]),  # Exact 10 mm step test
        (0.0, wy),                                  # Wafer center
        (-140.0, wy),                               # Left edge
        (140.0, wy),                                # Right edge
        (0.0, wy + 140.0),                          # Top edge
        (0.0, wy - 140.0),                          # Bottom edge
    )


DEFAULT_WAYPOINTS: tuple[tuple[float, float], ...] = build_default_waypoints()


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="ChillMotion Prober — Python GRBL G-Code Controller"
    )
    mode_group = parser.add_mutually_exclusive_group()
    mode_group.add_argument("--demo", action="store_true", help="Use DEMO dwell (2.0 s)")
    mode_group.add_argument("--official", action="store_true", help="Use OFFICIAL dwell (30.0 s)")
    parser.add_argument(
        "--wafer-center-y",
        type=float,
        default=None,
        help=f"Override wafer center Y in mm (default: {cfg.WAFER_CENTER_Y_MM:.1f} mm)",
    )
    parser.add_argument("-o", "--output", default=None, help="Output path to save .gcode file")
    parser.add_argument(
        "--release-at-end",
        action="store_true",
        help="Emit $1=25 ONCE at the very end of the job",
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
        return_to_home=True,
    )

    if args.output:
        saved = controller.export_gcode(program, args.output)
        print(f"Exported {len(program.lines)} G-code lines to '{saved}'.")

    print(
        f"Planned {len(program.frames)} trajectory points ({len(program.lines)} lines, "
        f"{program.probed_waypoint_count} probed pads) | "
        f"WaferY={wy:.1f} mm (ChamberY={compute_chamber_center_y(wy):.1f} mm) | "
        f"Mode={'DEMO' if program.demo_mode else 'OFFICIAL'} (dwell={program.dwell_s:.2f} s) | "
        f"1/{cfg.MICROSTEPPING} x {cfg.GEAR_RATIO:g}:1 ({cfg.STEPS_PER_DEG:.3f} steps/deg), "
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
