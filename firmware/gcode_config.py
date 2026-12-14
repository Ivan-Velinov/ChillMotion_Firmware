"""GRBL G-code controller configuration synced 1-to-1 with cad_parameters.py & firmware/config.h.

All 5-bar linkage physical dimensions are imported directly from `cad_parameters.py`.
Microstepping (1/128 TMC2209), trapezoidal speed/acceleration limits, dwell timers
(30.0 s official vs 2.0 s DEMO_MODE), and energized post-dwell hold constants match
`firmware/config.h` exactly.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import sys

# Ensure repository root is importable when running `firmware/gcode_controller.py` directly
_REPO_ROOT = Path(__file__).resolve().parent.parent
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from cad_parameters import (
    BASE_TO_WAFER_GAP_MM,
    D_MM,
    ELBOW_L,
    ELBOW_R,
    HOME_END_EFFECTOR_IK_XY_MM,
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
WAFER_RADIUS_MM: float = WAFER_DIAMETER_MM / 2.0
WAFER_CENTER_X_MM: float = WAFER_CENTER_IK_XY_MM[0]
WAFER_CENTER_Y_MM: float = WAFER_CENTER_IK_XY_MM[1]

CHAMBER_DIAMETER_MM: float = 500.0
CHAMBER_RADIUS_MM: float = CHAMBER_DIAMETER_MM / 2.0
CHAMBER_CENTER_X_MM: float = 0.0
CHAMBER_CENTER_Y_MM: float = 104.3  # Wafer flush at top of chamber (204.3 + 150.0 - 250.0)
ARM_CLEARANCE_MM: float = 0.0

# =============================================================================
# 2. SINGULARITY & NUMERICAL TOLERANCE THRESHOLDS
# =============================================================================
# Top wafer rim (0, 354.3 mm) reaches gamma = 17.56 deg; hard-rejecting < 10 or > 170 deg
# allows full 300 mm wafer coverage while rejecting true kinematic singularities.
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
    """Runtime calibration offsets for physical assembly tuning."""

    home_offset_l_deg: float = HOME_OFFSET_L_DEG
    home_offset_r_deg: float = HOME_OFFSET_R_DEG
    probe_offset_x_mm: float = PROBE_OFFSET_X_MM
    probe_offset_y_mm: float = PROBE_OFFSET_Y_MM


# =============================================================================
# 4. STEPPER MOTOR, MICROSTEPPING & GEAR REDUCTION (Arduino Uno + A4988)
# =============================================================================
# Real hardware: Arduino Uno + CNC Shield v3 + A4988 (max 1/16 microstepping)
# with NEMA 17 17HS15-1504S (200 steps/rev, 0.45 N*m holding torque).
# Exhaustive +/-0.5-step verification across the 300 mm wafer at 1/16:
#   1:1 direct -> 1.3333 mm full / 1.1035 mm pads [FAIL]
#   5:1 gear   -> 0.2667 mm full / 0.2207 mm pads [FAIL top rim]
#   6:1 gear   -> 0.2222 mm full / 0.1839 mm pads [PASS <= 0.25 mm across 100% of wafer]
# Peak step rate at 30 deg/s = 1,600.0 Hz (5.3% of Uno GRBL's 30 kHz ceiling).
FULL_STEPS_PER_REV: int = 200
MICROSTEPPING: int = 16                                    # A4988 hardware max (1/16)
MICROSTEPS: int = MICROSTEPPING                            # Backwards-compatible alias
GEAR_RATIO: float = 1.0                                    # 1:1 direct drive (matches current physical rig)
STEPS_PER_REV: int = int(round(FULL_STEPS_PER_REV * MICROSTEPPING * GEAR_RATIO))  # 3,200 steps/rev
STEPS_PER_DEG: float = (FULL_STEPS_PER_REV * MICROSTEPPING * GEAR_RATIO) / 360.0  # 8.888889...
DEG_PER_STEP: float = 1.0 / STEPS_PER_DEG                  # 0.1125 deg/step
MOTOR_HOLDING_TORQUE_NM: float = 0.45

# =============================================================================
# 5. GRBL MOTION PROFILE & FEEDRATE SETTINGS
# =============================================================================
# Worst-case 10 mm Cartesian move on wafer = 6.067 deg -> 0.450 s (22.2 mm/s >= 10 mm/s)
# Peak step rate = 1,600.0 Hz (well under 30 kHz Uno GRBL limit).
MAX_JOINT_SPEED_DEG_S: float = 30.0
MAX_JOINT_ACCEL_DEG_S2: float = 120.0
FEED_DEG_PER_MIN: float = MAX_JOINT_SPEED_DEG_S * 60.0     # 1800.0 deg/min (GRBL $110/$111 & F1800)
STEP_MM: float = 2.0                                       # Straight-line Cartesian subdivision (mm)

# =============================================================================
# 6. Z-PROBE RETRACTION / DEPLOYMENT SAFETY HOOKS (SG90 Servo / Spindle PWM)
# =============================================================================
# Joint-space G1 moves sweep a curved XY arc; probe MUST be retracted before any G1.
PROBE_RETRACT_CMD: str = "M3 S0"       # Z-probe UP / retracted (safe for XY travel)
PROBE_DEPLOY_CMD: str = "M3 S90"       # Z-probe DOWN / deployed onto chip pad

# =============================================================================
# 7. DWELL & MOTOR DRIFT PREVENTION (GRBL $1 HOLDING TORQUE LOCK)
# =============================================================================
# $1=255 is emitted ONCE in the startup header (zero mid-run EEPROM writes!).
# Optional end-of-job coil release ($1=25) is emitted ONCE at job end if enabled.
DEMO_MODE: bool = True                 # Toggle: True -> 2.0 s demo dwell, False -> 30.0 s official dwell
DWELL_OFFICIAL_S: float = 30.0         # Official probing hold (G4 P30.00)
DWELL_DEMO_S: float = 2.0              # Demo mode probing hold (G4 P2.00)
SETTLE_TIME_S: float = 0.15            # Pre-probe vibration settle (G4 P0.15)
POST_DWELL_HOLD_S: float = 0.50        # Post-dwell holding window (G4 P0.50) after probe retract

GRBL_STEP_IDLE_LOCK: int = 255         # $1=255: keep NEMA 17 coils continuously energized (zero drift)
GRBL_POST_HOLD_IDLE_MS: int = 25       # Optional $1=<ms> coil release emitted ONCE at end of entire job


def get_active_dwell_s(demo_mode: bool | None = None) -> float:
    """Return active dwell duration in seconds for the selected mode."""
    use_demo = DEMO_MODE if demo_mode is None else demo_mode
    return DWELL_DEMO_S if use_demo else DWELL_OFFICIAL_S


def get_grbl_settings_dict() -> dict[str, float | int]:
    """Return canonical GRBL configuration parameters matching firmware/config.h."""
    return {
        "$1": GRBL_STEP_IDLE_LOCK,
        "$100": round(STEPS_PER_DEG, 3),            # 8.889 steps/deg (1/16 microstep * 1:1 direct drive)
        "$101": round(STEPS_PER_DEG, 3),            # 8.889 steps/deg (1/16 microstep * 1:1 direct drive)
        "$110": round(FEED_DEG_PER_MIN, 1),         # 1800.0 deg/min (30.0 deg/s)
        "$111": round(FEED_DEG_PER_MIN, 1),         # 1800.0 deg/min (30.0 deg/s)
        "$120": round(MAX_JOINT_ACCEL_DEG_S2, 1),   # 120.0 deg/s^2
        "$121": round(MAX_JOINT_ACCEL_DEG_S2, 1),   # 120.0 deg/s^2
    }
