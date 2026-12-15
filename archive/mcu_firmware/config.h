#pragma once
/**
 * @file config.h
 * @brief Hardware, CAD geometry, microstepping, motion profile, and timing
 *        configuration for the ChillMotion Prober 5-bar linkage firmware.
 *
 * All physical dimensions match `cad_parameters.py` (Autodesk Fusion assembly:
 * "Demo Assembly - Homing Switches") 1-to-1.
 *
 * Coordinate convention (2D IK plane):
 *   - Origin (0, 0) is halfway between the two NEMA 17 base motor shafts.
 *   - Left motor  M_L = (-D / 2, 0) = (-155.0, 0.0) mm.
 *   - Right motor M_R = (+D / 2, 0) = (+155.0, 0.0) mm.
 *   - +Y points forward toward the 300 mm silicon wafer.
 *   - Motor angles theta_L, theta_R are measured CCW from the +X axis (degrees).
 */

#include <cstdint>

namespace chillmotion {
namespace config {

// =============================================================================
// 1. 5-BAR LINKAGE CAD GEOMETRY (mm) — matches cad_parameters.py
// =============================================================================
constexpr double D_MM  = 310.0;  ///< Center-to-center spacing between NEMA 17 shafts
constexpr double L1_MM = 258.5;  ///< Lower (motor-driven) arm length
constexpr double L2_MM = 172.0;  ///< Upper forearm length (elbow to probe joint P)

/// Crossed-arm elbow assembly signs (-1 = Left motor -> Right elbow, +1 = Right motor -> Left elbow)
constexpr int ELBOW_L = -1;
constexpr int ELBOW_R = +1;

/// Derived single-arm radial reach limits from each motor shaft center (mm)
constexpr double MIN_ARM_REACH_MM = (L1_MM > L2_MM) ? (L1_MM - L2_MM) : (L2_MM - L1_MM);  // 86.5 mm
constexpr double MAX_ARM_REACH_MM = L1_MM + L2_MM;                                        // 430.5 mm

// =============================================================================
// 2. WAFER & CHAMBER WORKSPACE GEOMETRY (mm)
// =============================================================================
constexpr double WAFER_DIAMETER_MM    = 300.0;
constexpr double WAFER_RADIUS_MM      = WAFER_DIAMETER_MM * 0.5;  // 150.0 mm
constexpr double WAFER_CENTER_X_MM    = 0.0;
constexpr double WAFER_CENTER_Y_MM    = 204.3;
constexpr double BASE_TO_WAFER_GAP_MM = 54.3;
constexpr double WAFER_PAD_WIDTH_MM   = 10.0;
constexpr double WAFER_PAD_HEIGHT_MM  = 10.0;

constexpr double CHAMBER_DIAMETER_MM  = 500.0;
constexpr double CHAMBER_RADIUS_MM    = CHAMBER_DIAMETER_MM * 0.5;  // 250.0 mm
constexpr double CHAMBER_CENTER_X_MM  = 0.0;
constexpr double CHAMBER_CENTER_Y_MM  = 104.3;  // Wafer flush at top of chamber (204.3 + 150.0 - 250.0)
constexpr double ARM_CLEARANCE_MM     = 0.0;    // Extra radial safety margin inside chamber wall

// =============================================================================
// 3. STACKED BASE-BAR HOME DATUM & CALIBRATION HOOKS (deg, mm)
// =============================================================================
/// Motor IK angles when both lower arms (Pipe C) are stacked directly over base bar (Pipe E)
constexpr double IK_HOME_ANGLE_LEFT_DEG  = 0.0;
constexpr double IK_HOME_ANGLE_RIGHT_DEG = 180.0;

/// End-effector IK coordinates at the stacked base-bar home datum: sqrt(L2^2 - (L1 - D/2)^2)
constexpr double HOME_END_EFFECTOR_X_MM = 0.0;
constexpr double HOME_END_EFFECTOR_Y_MM = 137.3745;

/// Calibration offsets (default 0.0 for ideal rigid assembly; tune on physical build)
constexpr double HOME_OFFSET_L_DEG  = 0.0;  ///< Added to left motor home angle after switch contact
constexpr double HOME_OFFSET_R_DEG  = 0.0;  ///< Added to right motor home angle after switch contact
constexpr double PROBE_OFFSET_X_MM  = 0.0;  ///< Probe tip X offset from coaxial joint P (CAD flexure: -0.8309)
constexpr double PROBE_OFFSET_Y_MM  = 0.0;  ///< Probe tip Y offset from coaxial joint P (CAD flexure: +8.5396)

// =============================================================================
// 4. SINGULARITY & TRANSMISSION ANGLE THRESHOLDS (deg)
// =============================================================================
/// Hard singularity rejection bounds (top wafer rim reaches gamma = 17.56 deg,
/// so rejecting < 10 deg or > 170 deg allows full 300 mm wafer coverage while
/// blocking true kinematic lockup / singular configurations).
constexpr double GAMMA_HARD_MIN_DEG = 10.0;
constexpr double GAMMA_HARD_MAX_DEG = 170.0;

/// Soft warning thresholds matching five_bar_prober.py
constexpr double GAMMA_WARN_MIN_DEG = 30.0;
constexpr double GAMMA_WARN_MAX_DEG = 150.0;

/// Numerical tolerance for division-by-zero and reach-bound checks
constexpr double EPSILON = 1e-9;

// =============================================================================
// 5. STEPPER MOTOR, MICROSTEPPING & GEAR REDUCTION (Arduino Uno + A4988)
// =============================================================================
/**
 * Motor: NEMA 17 17HS15-1504S (200 full steps/rev, 1.8 deg/step, 0.45 N*m holding
 *        torque, total moving linkage + payload mass = 719.622 g).
 * Driver: A4988 on Arduino Uno + CNC Shield v3 (hardware max 1/16 microstepping).
 *
 * Gear Reduction Justification (<= 0.25 mm accuracy across 100% of 300 mm wafer):
 *   Near the top edge of the 300 mm wafer at (0.0, 354.3) mm, the forearm
 *   transmission angle narrows to gamma = 17.56 deg and the inverse-kinematics
 *   Jacobian amplifies angular quantization up to ~16.67 mm/deg (0.060 deg/mm).
 *   Exhaustive +/-0.5-step corner verification at A4988 1/16 microstepping:
 *     - 1:1 direct drive ( 3,200 steps/rev, 0.11250 deg/step): 1.3333 mm full / 1.1035 mm pads [FAIL]
 *     - 5:1 reduction    (16,000 steps/rev, 0.02250 deg/step): 0.2667 mm full / 0.2207 mm pads [FAIL rim]
 *     - 6:1 reduction    (19,200 steps/rev, 0.01875 deg/step): 0.2222 mm full / 0.1839 mm pads [PASS <= 0.25 mm]
 *
 *   At MAX_JOINT_SPEED_DEG_S = 30.0 deg/s and 1/16 + 6:1 reduction:
 *     - Peak step frequency = 1,600.0 Hz (only 5.3% of Arduino Uno GRBL's 30 kHz ceiling!)
 *     - Motor shaft speed = 180 deg/s (30 RPM), well inside NEMA 17 peak-torque band.
 */
constexpr std::uint32_t FULL_STEPS_PER_REV = 200U;
constexpr std::uint32_t MICROSTEPPING      = 16U;   ///< A4988 hardware max 1/16 microstepping
constexpr std::uint32_t MICROSTEPS         = MICROSTEPPING;  ///< Backwards-compatible alias
constexpr double        GEAR_RATIO         = 1.0;   ///< 1:1 direct drive (matches current physical rig)
constexpr std::uint32_t STEPS_PER_REV =
    static_cast<std::uint32_t>(FULL_STEPS_PER_REV * MICROSTEPPING * GEAR_RATIO);  // 3,200 steps/rev
constexpr double        STEPS_PER_DEG =
    (static_cast<double>(FULL_STEPS_PER_REV) * static_cast<double>(MICROSTEPPING) * GEAR_RATIO) / 360.0;  // 8.888889...
constexpr double        DEG_PER_STEP  = 1.0 / STEPS_PER_DEG;                      // 0.1125 deg/step

/// Moving mass & torque reference from cad_parameters.py (for dynamics verification)
constexpr double MASS_TOTAL_MOVING_G       = 719.622;
constexpr double MOTOR_HOLDING_TORQUE_NM   = 0.45;

// =============================================================================
// 6. MOTION PROFILE PARAMETERS (Coordinated Trapezoidal Accel/Decel)
// =============================================================================
/**
 * Worst-case joint displacement for any 10 mm Cartesian step on the 300 mm wafer
 * is 6.067 deg. With V_max = 30.0 deg/s and A_max = 120.0 deg/s^2:
 *   - 10 mm worst-case travel time = 0.450 s -> 22.2 mm/s (>= 10 mm/s spec!)
 *   - Peak step frequency = 1,600.0 Hz at 1/16 + 6:1 (well under 30 kHz Uno GRBL limit)
 *   - Peak inertial torque at arm <= 0.0325 N*m (motor shaft <= 0.0054 N*m with 6:1 gear)
 */
constexpr double MAX_JOINT_SPEED_DEG_S   = 30.0;   ///< Cruise angular velocity (deg/s)
constexpr double MAX_JOINT_ACCEL_DEG_S2  = 120.0;  ///< Angular acceleration / deceleration (deg/s^2)
constexpr double MIN_STEP_RATE_HZ        = 20.0;   ///< Start/stop step-rate floor (Hz) to bound initial interval
constexpr double HOMING_SPEED_DEG_S      = 8.0;    ///< Slow approach speed during switch homing (deg/s)
constexpr std::uint32_t MAX_HOMING_STEPS = STEPS_PER_REV + (STEPS_PER_REV / 4U);  ///< 1.25 rev runaway safety limit

constexpr double MAX_STEP_RATE_HZ        = MAX_JOINT_SPEED_DEG_S * STEPS_PER_DEG;    // 266.67 Hz
constexpr double MAX_STEP_ACCEL_HZ_S     = MAX_JOINT_ACCEL_DEG_S2 * STEPS_PER_DEG;   // 1,066.67 steps/s^2
constexpr std::uint32_t STEP_PULSE_US    = 3U;     ///< STEP HIGH pulse width (>= 1 us for A4988)
constexpr std::uint32_t DIR_SETUP_US     = 2U;     ///< DIR-to-STEP setup time (>= 0.2 us for A4988)

// =============================================================================
// 7. DWELL & MOTOR DRIFT PREVENTION TIMING (ms)
// =============================================================================
/// Compile-time demo toggle: set -DDEMO_MODE=0 (or false) for official 30 s dwell.
#ifndef DEMO_MODE
#define DEMO_MODE 1
#endif

constexpr bool          IS_DEMO_MODE       = (DEMO_MODE != 0);
constexpr std::uint32_t DWELL_OFFICIAL_MS  = 30000UL;  ///< Official probing hold duration (30 s)
constexpr std::uint32_t DWELL_DEMO_MS      = 2000UL;   ///< Demo mode hold duration (2 s)
constexpr std::uint32_t ACTIVE_DWELL_MS    = IS_DEMO_MODE ? DWELL_DEMO_MS : DWELL_OFFICIAL_MS;

constexpr std::uint32_t SETTLE_TIME_MS     = 150UL;    ///< Pre-probe vibration settling delay (0.15 s)
constexpr std::uint32_t POST_DWELL_HOLD_MS = 500UL;    ///< Post-dwell coil hold before releasing ENABLE

/// If true, keep stepper coils permanently energized even in IDLE state (GRBL $1=255 style).
/// If false, coils stay energized through MOVING -> SETTLING -> DWELLING -> POST_DWELL_HOLD,
/// and release only after POST_DWELL_HOLD_MS has elapsed after dwell completion.
constexpr bool KEEP_MOTORS_ENERGIZED_IDLE = false;

/// Standard CNC Shield v3 (A4988 / DRV8825 / TMC2209): ENABLE is active-LOW (LOW = holding torque ON)
constexpr bool STEPPER_ENABLE_ACTIVE_LOW  = true;

// =============================================================================
// 8. HARDWARE PINOUT (Arduino Uno + CNC Shield v3 standard)
// =============================================================================
constexpr std::uint8_t PIN_STEP_L  = 2U;   ///< CNC Shield X-STEP -> Left motor
constexpr std::uint8_t PIN_DIR_L   = 5U;   ///< CNC Shield X-DIR  -> Left motor
constexpr std::uint8_t PIN_STEP_R  = 3U;   ///< CNC Shield Y-STEP -> Right motor
constexpr std::uint8_t PIN_DIR_R   = 6U;   ///< CNC Shield Y-DIR  -> Right motor
constexpr std::uint8_t PIN_ENABLE  = 8U;   ///< Shared stepper ENABLE (active-LOW)
constexpr std::uint8_t PIN_LIMIT_L = 9U;   ///< X-LIMIT -> Left Xurui XV-156 homing switch (active-LOW)
constexpr std::uint8_t PIN_LIMIT_R = 10U;  ///< Y-LIMIT -> Right Xurui XV-156 homing switch (active-LOW)
constexpr std::uint8_t PIN_Z_SERVO = 11U;  ///< Z-actuator SG90 micro servo PWM pin

/// Invert motor direction flags if physical wiring spins clockwise for positive angle
constexpr bool INVERT_DIR_L = false;
constexpr bool INVERT_DIR_R = false;

}  // namespace config
}  // namespace chillmotion
