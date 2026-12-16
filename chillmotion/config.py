"""Canonical hardware, workspace, motion, dwell, and spec configuration for ChillMotion Prober.

Single Source of Truth derived directly from ``chillmotion.cad_parameters``:
  - 5-bar linkage geometry, wafer/chamber bounds, and stacked base-bar home datum
  - Arduino Uno + CNC Shield v3 + A4988 (1/16 microstepping) & 1:1 benchtop direct drive
  - Joint-space speed/accel limits, Z-probe safety commands, and dwell/holding-torque timers
  - Positioning accuracy, speed, drift, and step-rate specification thresholds
"""

from __future__ import annotations

from dataclasses import dataclass

from chillmotion.cad_parameters import (
    BASE_TO_COLD_PLATE_GAP_MM,
    BASE_TO_WAFER_GAP_MM,
    COLD_PLATE_DIAMETER_MM,
    D_MM,
    ELBOW_L,
    ELBOW_R,
    HOME_END_EFFECTOR_IK_XY_MM,
    HOME_TRANSMISSION_ANGLE_DEG,
    IK_HOME_ANGLE_LEFT_DEG,
    IK_HOME_ANGLE_RIGHT_DEG,
    L1_MM,
    L2_MM,
    MASS_TOTAL_MOVING_G,
    MAX_ARM_REACH_MM,
    MIN_ARM_REACH_MM,
    WAFER_CENTER_IK_XY_MM,
    WAFER_DIAMETER_MM,
    WAFER_PAD_HEIGHT_MM,
    WAFER_PAD_WIDTH_MM,
)

# =============================================================================
# 1. WORKSPACE & CHAMBER GEOMETRY (mm)
# =============================================================================
WAFER_RADIUS_MM: float = WAFER_DIAMETER_MM / 2.0               # 150.0 mm
COLD_PLATE_RADIUS_MM: float = COLD_PLATE_DIAMETER_MM / 2.0     # 160.0 mm
WAFER_CENTER_X_MM: float = WAFER_CENTER_IK_XY_MM[0]            # 0.0 mm
WAFER_CENTER_Y_MM: float = WAFER_CENTER_IK_XY_MM[1]            # 204.3 mm
PAD_WIDTH_MM: float = WAFER_PAD_WIDTH_MM                       # 10.0 mm
PAD_HEIGHT_MM: float = WAFER_PAD_HEIGHT_MM                     # 10.0 mm

CHAMBER_DIAMETER_MM: float = 500.0
CHAMBER_RADIUS_MM: float = CHAMBER_DIAMETER_MM / 2.0           # 250.0 mm
CHAMBER_CENTER_X_MM: float = 0.0
CHAMBER_CENTER_Y_MM: float = round(
    WAFER_CENTER_Y_MM + WAFER_RADIUS_MM - CHAMBER_RADIUS_MM, 4
)  # 104.3 mm (wafer flush at top of 500 mm chamber)
ARM_CLEARANCE_MM: float = 0.0

HOME_END_EFFECTOR_X_MM: float = HOME_END_EFFECTOR_IK_XY_MM[0]  # 0.0 mm
HOME_END_EFFECTOR_Y_MM: float = HOME_END_EFFECTOR_IK_XY_MM[1]  # 137.3745 mm

# =============================================================================
# 2. SINGULARITY & NUMERICAL TOLERANCE THRESHOLDS
# =============================================================================
# Top wafer rim (0, 354.3 mm) reaches gamma = 17.56 deg; hard-rejecting < 10 or > 170 deg
# permits full 300 mm wafer coverage while rejecting true kinematic singularities.
GAMMA_HARD_MIN_DEG: float = 10.0
GAMMA_HARD_MAX_DEG: float = 170.0
GAMMA_WARN_MIN_DEG: float = 30.0
GAMMA_WARN_MAX_DEG: float = 150.0
EPSILON: float = 1e-9

# =============================================================================
# 3. CALIBRATION HOOKS (default 0.0 for ideal rigid CAD assembly)
# =============================================================================
HOME_OFFSET_L_DEG: float = 0.0
HOME_OFFSET_R_DEG: float = 0.0
PROBE_OFFSET_X_MM: float = 0.0
PROBE_OFFSET_Y_MM: float = 0.0


@dataclass(frozen=True)
class Calibration:
    """Runtime calibration offsets for physical assembly tuning.

    Convention (consistent across IK, FK, step conversion, and GRBL G-code):
      - ``probe_offset_*_mm``: Cartesian vector from coaxial forearm joint P to physical probe tip.
      - ``home_offset_*_deg``: Shift added to nominal home angle (``IK_HOME_ANGLE_*_DEG + home_offset``),
        so motor displacement from home is ``theta_geom - (IK_HOME_ANGLE + home_offset)`` and
        GRBL work-coordinate angle is ``theta_geom - home_offset``.
    """

    home_offset_l_deg: float = HOME_OFFSET_L_DEG
    home_offset_r_deg: float = HOME_OFFSET_R_DEG
    probe_offset_x_mm: float = PROBE_OFFSET_X_MM
    probe_offset_y_mm: float = PROBE_OFFSET_Y_MM


# =============================================================================
# 4. STEPPER MOTOR, MICROSTEPPING & DRIVE TRAIN (Arduino Uno + A4988)
# =============================================================================
# Benchtop rig: Arduino Uno + CNC Shield v3 + A4988 (1/16 microstepping)
# + NEMA 17 17HS15-1504S (200 full steps/rev, 0.45 N*m holding torque) + 1:1 direct drive
# -> 3,200 steps/rev, 8.889 steps/deg, 266.7 Hz peak step rate @ 30 deg/s.
# Target accuracy upgrade: 6:1 gear @ 204.3 mm (or 4:1/5:1 @ 194.3 mm, 3:1/4:1 @ 167.5 mm)
# meets <= 0.25 mm worst-case error across 100% of the 300 mm wafer (1,600 Hz @ 6:1,
# well within Arduino Uno GRBL's 30 kHz step-rate ceiling).
FULL_STEPS_PER_REV: int = 200
MICROSTEPPING: int = 16
GEAR_RATIO: float = 1.0
GEARBOX_EFFICIENCY: float = 1.0
STEPS_PER_REV: int = int(round(FULL_STEPS_PER_REV * MICROSTEPPING * GEAR_RATIO))  # 3,200
STEPS_PER_DEG: float = (FULL_STEPS_PER_REV * MICROSTEPPING * GEAR_RATIO) / 360.0  # 8.888889...
DEG_PER_STEP: float = 1.0 / STEPS_PER_DEG                                         # 0.1125 deg
MOTOR_HOLDING_TORQUE_NM: float = 0.45
ARDUINO_UNO_GRBL_MAX_STEP_HZ: float = 30_000.0

# =============================================================================
# 5. GRBL MOTION PROFILE & FEEDRATE SETTINGS
# =============================================================================
MAX_JOINT_SPEED_DEG_S: float = 5.0
MAX_JOINT_ACCEL_DEG_S2: float = 10.0
FEED_DEG_PER_MIN: float = MAX_JOINT_SPEED_DEG_S * 60.0  # 300.0 deg/min ($110/$111 & F300)
STEP_MM: float = 2.0                                    # Straight-line Cartesian subdivision (mm)
GRBL_JUNCTION_DEVIATION: float = 0.025                  # $11=0.025: smooth blending across 2 mm segments
SCURVE_ENABLED: bool = True                             # Raised-cosine soft-start / soft-stop feedrate ramp
SCURVE_RAMP_DIST_MM: float = 10.0                       # Ramp-in / ramp-out distance per leg (mm)
SCURVE_MIN_FEED_FRAC: float = 0.25                      # Minimum edge feedrate fraction of cruise speed
SCURVE_MIN_FEED_DEG_MIN: float = 60.0                   # Absolute minimum edge feedrate (1.0 deg/s)

# =============================================================================
# 6. Z-PROBE RETRACTION / DEPLOYMENT SAFETY HOOKS (SG90 Servo / Spindle PWM)
# =============================================================================
# Joint-space G1 moves sweep a curved XY arc; probe MUST be retracted before any G1.
PROBE_RETRACT_CMD: str = "M3 S0"    # Z-probe UP / retracted (safe for XY travel)
PROBE_DEPLOY_CMD: str = "M3 S90"    # Z-probe DOWN / deployed onto chip pad

# =============================================================================
# 7. DWELL & MOTOR DRIFT PREVENTION (GRBL $1 HOLDING TORQUE LOCK)
# =============================================================================
DEMO_MODE: bool = True
DWELL_OFFICIAL_S: float = 30.0
DWELL_DEMO_S: float = 2.0
SETTLE_TIME_S: float = 0.15
POST_DWELL_HOLD_S: float = 0.50
STARTUP_ENERGIZE_DWELL_S: float = 2.0  # Pre-start motor energize & stabilization dwell (s)

DWELL_OFFICIAL_MS: int = int(round(DWELL_OFFICIAL_S * 1000))
DWELL_DEMO_MS: int = int(round(DWELL_DEMO_S * 1000))
SETTLE_TIME_MS: int = int(round(SETTLE_TIME_S * 1000))
POST_DWELL_HOLD_MS: int = int(round(POST_DWELL_HOLD_S * 1000))

GRBL_STEP_IDLE_LOCK: int = 255      # $1=255: keep NEMA 17 coils continuously energized (zero drift)
GRBL_POST_HOLD_IDLE_MS: int = 25    # Optional $1=25 coil release emitted ONCE at end of job
STEPPER_ENABLE_ACTIVE_LOW: bool = True

# =============================================================================
# 8. SPECIFICATION PASS/FAIL THRESHOLDS
# =============================================================================
SPEC_MAX_POS_ERROR_MM: float = 0.25
SPEC_MIN_TRAVEL_SPEED_MM_S: float = 10.0
SPEC_MAX_10MM_MOVE_TIME_S: float = 1.0
SPEC_MAX_DRIFT_ENERGIZED_MM: float = 0.0
SPEC_MIN_DRIFT_DISABLED_MM: float = 0.05
SPEC_DWELL_TOLERANCE_MS: float = 1.0
SPEC_MIN_TORQUE_MARGIN: float = 2.0


def get_active_dwell_s(demo_mode: bool | None = None) -> float:
    """Return active dwell duration in seconds for the selected mode."""
    use_demo = DEMO_MODE if demo_mode is None else demo_mode
    return DWELL_DEMO_S if use_demo else DWELL_OFFICIAL_S


def get_grbl_settings_dict(
    *,
    steps_per_deg: float = STEPS_PER_DEG,
    feed_deg_per_min: float = FEED_DEG_PER_MIN,
    accel_deg_s2: float = MAX_JOINT_ACCEL_DEG_S2,
    junction_deviation: float = GRBL_JUNCTION_DEVIATION,
) -> dict[str, float | int]:
    """Return canonical GRBL EEPROM settings dict."""
    return {
        "$1": GRBL_STEP_IDLE_LOCK,
        "$11": round(junction_deviation, 3),
        "$100": round(steps_per_deg, 3),
        "$101": round(steps_per_deg, 3),
        "$110": round(feed_deg_per_min, 1),
        "$111": round(feed_deg_per_min, 1),
        "$120": round(accel_deg_s2, 1),
        "$121": round(accel_deg_s2, 1),
    }


__all__ = [
    "ARDUINO_UNO_GRBL_MAX_STEP_HZ",
    "ARM_CLEARANCE_MM",
    "BASE_TO_COLD_PLATE_GAP_MM",
    "BASE_TO_WAFER_GAP_MM",
    "CHAMBER_CENTER_X_MM",
    "CHAMBER_CENTER_Y_MM",
    "CHAMBER_DIAMETER_MM",
    "CHAMBER_RADIUS_MM",
    "COLD_PLATE_DIAMETER_MM",
    "COLD_PLATE_RADIUS_MM",
    "Calibration",
    "DEG_PER_STEP",
    "DEMO_MODE",
    "DWELL_DEMO_MS",
    "DWELL_DEMO_S",
    "DWELL_OFFICIAL_MS",
    "DWELL_OFFICIAL_S",
    "D_MM",
    "ELBOW_L",
    "ELBOW_R",
    "EPSILON",
    "FEED_DEG_PER_MIN",
    "FULL_STEPS_PER_REV",
    "GAMMA_HARD_MAX_DEG",
    "GAMMA_HARD_MIN_DEG",
    "GAMMA_WARN_MAX_DEG",
    "GAMMA_WARN_MIN_DEG",
    "GEARBOX_EFFICIENCY",
    "GEAR_RATIO",
    "GRBL_JUNCTION_DEVIATION",
    "GRBL_POST_HOLD_IDLE_MS",
    "GRBL_STEP_IDLE_LOCK",
    "HOME_END_EFFECTOR_IK_XY_MM",
    "HOME_END_EFFECTOR_X_MM",
    "HOME_END_EFFECTOR_Y_MM",
    "HOME_OFFSET_L_DEG",
    "HOME_OFFSET_R_DEG",
    "HOME_TRANSMISSION_ANGLE_DEG",
    "IK_HOME_ANGLE_LEFT_DEG",
    "IK_HOME_ANGLE_RIGHT_DEG",
    "L1_MM",
    "L2_MM",
    "MASS_TOTAL_MOVING_G",
    "MAX_ARM_REACH_MM",
    "MAX_JOINT_ACCEL_DEG_S2",
    "MAX_JOINT_SPEED_DEG_S",
    "MICROSTEPPING",
    "MIN_ARM_REACH_MM",
    "MOTOR_HOLDING_TORQUE_NM",
    "PAD_HEIGHT_MM",
    "PAD_WIDTH_MM",
    "POST_DWELL_HOLD_MS",
    "POST_DWELL_HOLD_S",
    "PROBE_DEPLOY_CMD",
    "PROBE_OFFSET_X_MM",
    "PROBE_OFFSET_Y_MM",
    "PROBE_RETRACT_CMD",
    "SCURVE_ENABLED",
    "SCURVE_MIN_FEED_DEG_MIN",
    "SCURVE_MIN_FEED_FRAC",
    "SCURVE_RAMP_DIST_MM",
    "SETTLE_TIME_MS",
    "SETTLE_TIME_S",
    "SPEC_DWELL_TOLERANCE_MS",
    "SPEC_MAX_10MM_MOVE_TIME_S",
    "SPEC_MAX_DRIFT_ENERGIZED_MM",
    "SPEC_MAX_POS_ERROR_MM",
    "SPEC_MIN_DRIFT_DISABLED_MM",
    "SPEC_MIN_TORQUE_MARGIN",
    "SPEC_MIN_TRAVEL_SPEED_MM_S",
    "STARTUP_ENERGIZE_DWELL_S",
    "STEPPER_ENABLE_ACTIVE_LOW",
    "STEPS_PER_DEG",
    "STEPS_PER_REV",
    "STEP_MM",
    "WAFER_CENTER_IK_XY_MM",
    "WAFER_CENTER_X_MM",
    "WAFER_CENTER_Y_MM",
    "WAFER_DIAMETER_MM",
    "WAFER_PAD_HEIGHT_MM",
    "WAFER_PAD_WIDTH_MM",
    "WAFER_RADIUS_MM",
    "get_active_dwell_s",
    "get_grbl_settings_dict",
]
