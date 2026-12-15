"""Configuration and physical constants for the ChillMotion Prober simulation.

Imports exact CAD geometry and masses from the root ``cad_parameters.py`` and
mirrors the firmware motion, microstepping, dwell, and holding-torque constants
from ``firmware/config.h``.
"""

from __future__ import annotations

import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path

# Ensure repository root is importable whether invoked from repo root or simulation/
REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import cad_parameters as cad  # noqa: E402

# =============================================================================
# 1. CAD GEOMETRY & WORKSPACE CONSTANTS (exact from cad_parameters.py)
# =============================================================================
D_MM: float = cad.D_MM                                        # 310.0 mm
L1_MM: float = cad.L1_MM                                      # 258.5 mm
L2_MM: float = cad.L2_MM                                      # 172.0 mm
ELBOW_L: int = cad.ELBOW_L                                    # -1
ELBOW_R: int = cad.ELBOW_R                                    # +1
MIN_ARM_REACH_MM: float = cad.MIN_ARM_REACH_MM                # 86.5 mm
MAX_ARM_REACH_MM: float = cad.MAX_ARM_REACH_MM                # 430.5 mm

WAFER_DIAMETER_MM: float = cad.WAFER_DIAMETER_MM              # 300.0 mm
WAFER_RADIUS_MM: float = WAFER_DIAMETER_MM / 2.0              # 150.0 mm
WAFER_CENTER_X_MM: float = cad.WAFER_CENTER_IK_XY_MM[0]       # 0.0 mm
WAFER_CENTER_Y_MM: float = cad.WAFER_CENTER_IK_XY_MM[1]       # 204.3 mm
BASE_TO_WAFER_GAP_MM: float = cad.BASE_TO_WAFER_GAP_MM        # 54.3 mm
PAD_WIDTH_MM: float = cad.WAFER_PAD_WIDTH_MM                  # 10.0 mm
PAD_HEIGHT_MM: float = cad.WAFER_PAD_HEIGHT_MM                # 10.0 mm

CHAMBER_DIAMETER_MM: float = 500.0
CHAMBER_RADIUS_MM: float = CHAMBER_DIAMETER_MM / 2.0          # 250.0 mm
CHAMBER_CENTER_X_MM: float = 0.0
CHAMBER_CENTER_Y_MM: float = WAFER_CENTER_Y_MM + WAFER_RADIUS_MM - CHAMBER_RADIUS_MM  # 104.3 mm

IK_HOME_ANGLE_LEFT_DEG: float = cad.IK_HOME_ANGLE_LEFT_DEG    # 0.0 deg
IK_HOME_ANGLE_RIGHT_DEG: float = cad.IK_HOME_ANGLE_RIGHT_DEG  # 180.0 deg
HOME_END_EFFECTOR_X_MM: float = cad.HOME_END_EFFECTOR_IK_XY_MM[0]  # 0.0 mm
HOME_END_EFFECTOR_Y_MM: float = cad.HOME_END_EFFECTOR_IK_XY_MM[1]  # 137.3745 mm

# Calibration hooks (default 0.0 for ideal rigid assembly; match firmware/config.h)
HOME_OFFSET_L_DEG: float = 0.0
HOME_OFFSET_R_DEG: float = 0.0
PROBE_OFFSET_X_MM: float = 0.0
PROBE_OFFSET_Y_MM: float = 0.0

# Transmission angle bounds (deg) — synced with firmware/config.h
GAMMA_MIN_WARNING_DEG: float = 30.0
GAMMA_MAX_WARNING_DEG: float = 150.0
GAMMA_HARD_MIN_DEG: float = 10.0
GAMMA_HARD_MAX_DEG: float = 170.0

# =============================================================================
# 2. STEPPER, MICROSTEPPING, MOTION & DWELL CONSTANTS (synced w/ firmware)
# =============================================================================
# Real hardware: Arduino Uno + CNC Shield v3 + A4988 (max 1/16 microstepping)
# + 1:1 direct drive -> 3,200 steps/output-rev, 8.8889 steps/deg, 266.67 Hz @ 30 deg/s.
FULL_STEPS_PER_REV: int = 200          # NEMA 17 17HS15-1504S (1.8 deg/full-step)
MICROSTEPPING: int = 16                # A4988 hardware max microstepping (1/16)
MICROSTEPS: int = MICROSTEPPING        # Backwards-compatible alias
GEAR_RATIO: float = 1.0                # 1:1 direct drive (matches current physical rig)
GEARBOX_EFFICIENCY: float = 1.0        # Direct drive (1.0; use ~0.85 when a gear stage is installed)
STEPS_PER_REV: int = int(round(FULL_STEPS_PER_REV * MICROSTEPPING * GEAR_RATIO))  # 3,200 steps/rev
STEPS_PER_DEG: float = (FULL_STEPS_PER_REV * MICROSTEPPING * GEAR_RATIO) / 360.0  # 8.888889...
DEG_PER_MICROSTEP: float = 360.0 / (FULL_STEPS_PER_REV * MICROSTEPPING * GEAR_RATIO)  # 0.1125 deg
ARDUINO_UNO_GRBL_MAX_STEP_HZ: float = 30_000.0  # Uno GRBL 30 kHz step-rate ceiling

# Joint-space motion profile limits (synced with firmware/config.h & firmware/gcode_config.py)
MAX_JOINT_SPEED_DEG_S: float = 30.0    # Max output-joint speed (deg/s) -> 1,600.0 Hz (5.3% of 30 kHz)
MAX_JOINT_ACCEL_DEG_S2: float = 120.0  # Max output-joint acceleration (deg/s^2)
CARTESIAN_SEG_LEN_MM: float = 2.0      # Linear path subdivision length (mm)

# Dwell & motor holding-torque timing (ms)
DWELL_OFFICIAL_MS: int = 30_000        # 30.0 s official probing dwell
DWELL_DEMO_MS: int = 2_000             # 2.0 s DEMO_MODE probing dwell
SETTLE_TIME_MS: int = 150              # Post-move vibration settle window (ms)
POST_DWELL_HOLD_MS: int = 500          # Keep holding torque energized 500 ms after dwell
STEPPER_ENABLE_ACTIVE_LOW: bool = True # CNC Shield v3 A4988/TMC2209 EN pin is active-LOW

# =============================================================================
# 3. PHYSICAL MOTOR & LINKAGE DYNAMICS PARAMETERS (NEMA 17 17HS15-1504S + CAD)
# =============================================================================
# NEMA 17 17HS15-1504S datasheet specs (1.5 A/phase, 1.8 deg/step):
MOTOR_HOLDING_TORQUE_NM: float = 0.45       # 45 N*cm = 0.45 N*m energized holding torque (matches firmware/config.h)
MOTOR_DYNAMIC_TORQUE_NM: float = 0.30       # Conservative pull-out torque at <= 25 deg/s
MOTOR_DETENT_TORQUE_NM: float = 0.022       # 2.2 N*cm = 0.022 N*m unpowered detent torque
MOTOR_ROTOR_INERTIA_KGM2: float = 5.4e-5    # 54 g*cm^2 = 5.4e-5 kg*m^2
MOTOR_ROTOR_TEETH: int = 50                 # 50 teeth -> 200 full-step detent cycles/rev

# CAD moving masses (kg)
MASS_LOWER_ARM_LEFT_KG: float = cad.MASS_LOWER_ARM_LEFT_G / 1000.0
MASS_LOWER_ARM_RIGHT_KG: float = cad.MASS_LOWER_ARM_RIGHT_G / 1000.0
MASS_UPPER_FOREARM_KG: float = cad.MASS_UPPER_FOREARM_LEFT_G / 1000.0
MASS_END_EFFECTOR_KG: float = cad.MASS_END_EFFECTOR_TOTAL_G / 1000.0
MASS_TOTAL_MOVING_KG: float = cad.MASS_TOTAL_MOVING_G / 1000.0

# Effective rotational inertia reflected to each motor shaft (conservative upper bound):
#   I_arm = (1/3) * m_lower * L1^2 + m_forearm * L1^2 + 0.5 * m_ee * L1^2 + I_rotor
_L1_M: float = L1_MM / 1000.0
EFFECTIVE_INERTIA_LEFT_KGM2: float = (
    (1.0 / 3.0) * MASS_LOWER_ARM_LEFT_KG * (_L1_M ** 2)
    + MASS_UPPER_FOREARM_KG * (_L1_M ** 2)
    + 0.5 * MASS_END_EFFECTOR_KG * (_L1_M ** 2)
    + MOTOR_ROTOR_INERTIA_KGM2
)
EFFECTIVE_INERTIA_RIGHT_KGM2: float = (
    (1.0 / 3.0) * MASS_LOWER_ARM_RIGHT_KG * (_L1_M ** 2)
    + MASS_UPPER_FOREARM_KG * (_L1_M ** 2)
    + 0.5 * MASS_END_EFFECTOR_KG * (_L1_M ** 2)
    + MOTOR_ROTOR_INERTIA_KGM2
)
EFFECTIVE_INERTIA_MAX_KGM2: float = max(
    EFFECTIVE_INERTIA_LEFT_KGM2, EFFECTIVE_INERTIA_RIGHT_KGM2
)

# Bearing viscous damping and Coulomb friction per motor axis
JOINT_VISCOUS_DAMPING_NMS_RAD: float = 0.008  # N*m*s/rad
JOINT_COULOMB_FRICTION_NM: float = 0.004      # N*m (5972K91 bearings + shaft seal)

# =============================================================================
# 4. SPECIFICATION PASS/FAIL THRESHOLDS
# =============================================================================
SPEC_MAX_POS_ERROR_MM: float = 0.25           # <= 0.25 mm max positioning error
SPEC_MIN_TRAVEL_SPEED_MM_S: float = 10.0      # >= 10.0 mm/s sustained travel speed
SPEC_MAX_10MM_MOVE_TIME_S: float = 1.0        # 10 mm move in <= 1.0 s
SPEC_MAX_DRIFT_ENERGIZED_MM: float = 0.0      # 0.000 mm drift when holding torque active
SPEC_MIN_DRIFT_DISABLED_MM: float = 0.05      # Demonstrable non-zero drift when disabled
SPEC_DWELL_TOLERANCE_MS: float = 1.0          # <= 1 ms dwell timer error
SPEC_MIN_TORQUE_MARGIN: float = 2.0           # >= 2.0x dynamic torque margin (no step skip)


@dataclass(frozen=True)
class FirmwareConfigCheck:
    """Result of cross-checking simulation constants against firmware/config.h."""

    found: bool
    matched: bool
    mismatches: tuple[str, ...]


def check_firmware_config_sync(
    config_h_path: Path | None = None,
) -> FirmwareConfigCheck:
    """Parse ``firmware/config.h`` if present and verify key constants match."""
    path = config_h_path or (REPO_ROOT / "firmware" / "config.h")
    if not path.exists():
        return FirmwareConfigCheck(found=False, matched=True, mismatches=())

    text = path.read_text(encoding="utf-8")
    # Match constexpr or #define numeric constants (handles optional u/ul/f/ULL suffixes and digit separators)
    def extract_num(name: str) -> float | None:
        pat = rf"(?:#define\s+{name}\s+|constexpr\s+[^;]*?\b{name}\s*=\s*)([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)"
        m = re.search(pat, text)
        return float(m.group(1)) if m else None

    checks = {
        "D_MM": D_MM,
        "L1_MM": L1_MM,
        "L2_MM": L2_MM,
        "IK_HOME_ANGLE_LEFT_DEG": IK_HOME_ANGLE_LEFT_DEG,
        "IK_HOME_ANGLE_RIGHT_DEG": IK_HOME_ANGLE_RIGHT_DEG,
        "HOME_END_EFFECTOR_Y_MM": HOME_END_EFFECTOR_Y_MM,
        "MICROSTEPPING": float(MICROSTEPPING),
        "GEAR_RATIO": GEAR_RATIO,
        "FULL_STEPS_PER_REV": float(FULL_STEPS_PER_REV),
        "MAX_JOINT_SPEED_DEG_S": MAX_JOINT_SPEED_DEG_S,
        "MAX_JOINT_ACCEL_DEG_S2": MAX_JOINT_ACCEL_DEG_S2,
        "DWELL_OFFICIAL_MS": float(DWELL_OFFICIAL_MS),
        "DWELL_DEMO_MS": float(DWELL_DEMO_MS),
        "SETTLE_TIME_MS": float(SETTLE_TIME_MS),
        "POST_DWELL_HOLD_MS": float(POST_DWELL_HOLD_MS),
    }
    mismatches: list[str] = []
    for name, expected in checks.items():
        val = extract_num(name)
        if val is not None and not math.isclose(val, expected, rel_tol=1e-6, abs_tol=1e-6):
            mismatches.append(f"{name}: firmware={val} vs simulation={expected}")

    return FirmwareConfigCheck(
        found=True,
        matched=len(mismatches) == 0,
        mismatches=tuple(mismatches),
    )
