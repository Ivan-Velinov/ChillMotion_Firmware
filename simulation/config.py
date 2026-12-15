"""Simulation-specific motor dynamics and inertia parameters.

Re-exports all canonical geometry, hardware, motion, dwell, and spec constants
from ``chillmotion.config`` (Single Source of Truth) so simulation modules never
duplicate hardware parameters.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import re

from chillmotion import cad_parameters as cad
from chillmotion.config import *  # noqa: F401, F403
from chillmotion.config import DEG_PER_STEP as DEG_PER_MICROSTEP
from chillmotion.config import MICROSTEPPING as MICROSTEPS
from chillmotion.config import STEP_MM as CARTESIAN_SEG_LEN_MM

# =============================================================================
# SIMULATION-ONLY MOTOR & LINKAGE DYNAMICS PARAMETERS (NEMA 17 17HS15-1504S)
# =============================================================================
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

# Effective rotational inertia reflected to each motor shaft (conservative upper bound)
_L1_M: float = cad.L1_MM / 1000.0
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

# Legacy alias retained for convenience
GAMMA_MIN_WARNING_DEG: float = GAMMA_WARN_MIN_DEG  # noqa: F405
GAMMA_MAX_WARNING_DEG: float = GAMMA_WARN_MAX_DEG  # noqa: F405


@dataclass(frozen=True)
class FirmwareConfigCheck:
    """Optional cross-check against archived C++17 MCU ``config.h`` if present."""

    found: bool
    matched: bool
    mismatches: tuple[str, ...]


def check_firmware_config_sync(
    config_h_path: Path | None = None,
) -> FirmwareConfigCheck:
    """Parse archived ``config.h`` if explicitly supplied or present under ``archive/mcu_firmware``."""
    repo_root = Path(__file__).resolve().parent.parent
    path = config_h_path or (repo_root / "archive" / "mcu_firmware" / "config.h")
    if not path.exists():
        return FirmwareConfigCheck(found=False, matched=True, mismatches=())

    text = path.read_text(encoding="utf-8")

    def extract_num(name: str) -> float | None:
        pat = rf"(?:#define\s+{name}\s+|constexpr\s+[^;]*?\b{name}\s*=\s*)([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)"
        m = re.search(pat, text)
        return float(m.group(1)) if m else None

    checks = {
        "D_MM": D_MM,  # noqa: F405
        "L1_MM": L1_MM,  # noqa: F405
        "L2_MM": L2_MM,  # noqa: F405
        "IK_HOME_ANGLE_LEFT_DEG": IK_HOME_ANGLE_LEFT_DEG,  # noqa: F405
        "IK_HOME_ANGLE_RIGHT_DEG": IK_HOME_ANGLE_RIGHT_DEG,  # noqa: F405
        "HOME_END_EFFECTOR_Y_MM": HOME_END_EFFECTOR_Y_MM,  # noqa: F405
        "MICROSTEPPING": float(MICROSTEPPING),  # noqa: F405
        "GEAR_RATIO": GEAR_RATIO,  # noqa: F405
        "FULL_STEPS_PER_REV": float(FULL_STEPS_PER_REV),  # noqa: F405
        "MAX_JOINT_SPEED_DEG_S": MAX_JOINT_SPEED_DEG_S,  # noqa: F405
        "MAX_JOINT_ACCEL_DEG_S2": MAX_JOINT_ACCEL_DEG_S2,  # noqa: F405
        "DWELL_OFFICIAL_MS": float(DWELL_OFFICIAL_MS),  # noqa: F405
        "DWELL_DEMO_MS": float(DWELL_DEMO_MS),  # noqa: F405
        "SETTLE_TIME_MS": float(SETTLE_TIME_MS),  # noqa: F405
        "POST_DWELL_HOLD_MS": float(POST_DWELL_HOLD_MS),  # noqa: F405
    }
    mismatches: list[str] = []
    for name, expected in checks.items():
        val = extract_num(name)
        if val is not None and not math.isclose(val, expected, rel_tol=1e-6, abs_tol=1e-6):
            mismatches.append(f"{name}: firmware={val} vs config={expected}")

    return FirmwareConfigCheck(
        found=True,
        matched=len(mismatches) == 0,
        mismatches=tuple(mismatches),
    )
