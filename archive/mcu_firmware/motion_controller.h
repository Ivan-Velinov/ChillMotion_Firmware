#pragma once
/**
 * @file motion_controller.h
 * @brief Non-blocking 5-bar motion controller with coordinated trapezoidal
 *        acceleration/deceleration, configurable dwell timer (30 s official /
 *        2 s DEMO_MODE), and motor drift prevention via energized coil hold.
 *
 * Portable C++17: hardware GPIO and clock access are abstracted behind
 * `HardwareInterface`, enabling identical execution on Arduino/MCU targets and
 * deterministic host-side unit tests.
 */

#include "config.h"
#include "kinematics.h"

#include <cstdint>

namespace chillmotion {

/**
 * @brief Hardware Abstraction Layer (HAL) for GPIO and monotonic timers.
 *
 * Notice on `set_motors_enabled(bool enabled)`:
 *   Implementations MUST respect `config::STEPPER_ENABLE_ACTIVE_LOW` (i.e.,
 *   drive PIN_ENABLE LOW when `enabled == true` on CNC Shield v3 / TMC2209 /
 *   A4988 boards so holding torque stays ON).
 */
class HardwareInterface {
public:
    virtual ~HardwareInterface() = default;

    virtual void init_pins() = 0;
    virtual void set_motors_enabled(bool enabled) = 0;
    virtual void set_dir_left(bool positive) = 0;
    virtual void set_dir_right(bool positive) = 0;
    virtual void pulse_step_left() = 0;
    virtual void pulse_step_right() = 0;
    virtual bool read_limit_left() const = 0;
    virtual bool read_limit_right() const = 0;

    virtual std::uint32_t micros() const = 0;
    virtual std::uint32_t millis() const = 0;
};

enum class MotionState : std::uint8_t {
    Idle = 0,
    Homing,
    Moving,
    Settling,
    Dwelling,
    PostDwellHold,
    Fault
};

/**
 * @brief Non-blocking 5-bar motion, dwell, and holding-torque controller.
 *
 * State transition sequence for a Cartesian move command:
 *   Idle -> [enable coils] -> Moving (trapezoidal profile)
 *        -> Settling (SETTLE_TIME_MS, coils ON)
 *        -> Dwelling (2,000 ms DEMO / 30,000 ms official, coils ON)
 *        -> PostDwellHold (POST_DWELL_HOLD_MS = 500 ms, coils ON)
 *        -> [release coils unless KEEP_MOTORS_ENERGIZED_IDLE] -> Idle
 *
 * All timers use unsigned 32-bit subtraction (`now - start >= duration`),
 * making them immune to `micros()` (71.5 min) and `millis()` (49.7 day)
 * counter rollover. No blocking `delay()` is ever called.
 */
class MotionController {
public:
    explicit MotionController(HardwareInterface& hw,
                              const Calibration& cal = Calibration{});

    /// Initialize GPIO pins, set home pose as current step origin (0, 0).
    void begin();

    /// Non-blocking tick; call as frequently as possible from `loop()` or timer ISR.
    void update();

    /// Command a coordinated Cartesian move to probe tip `(x_mm, y_mm)`.
    /// Validates IK, reach, chamber bounds, and singularity limits before starting.
    /// Returns the IK result (check `.ok()`). If invalid, state is unchanged.
    IKResult move_to(double x_mm, double y_mm);

    /// Start non-blocking homing toward the Xurui XV-156 limit switches.
    void start_homing();

    /// Immediately mark current position as the calibrated home pose (steps = 0, 0).
    void set_homed_here();

    /// Emergency stop: halts stepping immediately (keeps coils energized by default
    /// to prevent gravity/inertial drift, or releases if `release_coils == true`).
    void emergency_stop(bool release_coils = false);

    /// Clear Fault state back to Idle.
    void clear_fault();

    // Runtime configuration toggles
    void set_demo_mode(bool demo);
    bool is_demo_mode() const { return demo_mode_; }
    std::uint32_t active_dwell_ms() const;

    void set_post_dwell_hold_ms(std::uint32_t hold_ms) { post_dwell_hold_ms_ = hold_ms; }
    std::uint32_t post_dwell_hold_ms() const { return post_dwell_hold_ms_; }

    void set_settle_time_ms(std::uint32_t settle_ms) { settle_time_ms_ = settle_ms; }
    std::uint32_t settle_time_ms() const { return settle_time_ms_; }

    void set_keep_energized_idle(bool keep);
    bool keep_energized_idle() const { return keep_energized_idle_; }

    void set_calibration(const Calibration& cal) { cal_ = cal; }
    const Calibration& calibration() const { return cal_; }

    // Live telemetry
    MotionState state() const { return state_; }
    bool is_busy() const { return state_ != MotionState::Idle && state_ != MotionState::Fault; }
    bool is_holding_torque_active() const { return motors_enabled_; }

    std::int32_t current_steps_l() const { return current_steps_l_; }
    std::int32_t current_steps_r() const { return current_steps_r_; }
    double current_angle_l_deg() const { return steps_to_angle_l(current_steps_l_, cal_); }
    double current_angle_r_deg() const { return steps_to_angle_r(current_steps_r_, cal_); }
    FKResult current_pose() const { return solve_fk(current_angle_l_deg(), current_angle_r_deg(), cal_); }

    /// Analytical trapezoidal move duration (seconds) for a given step delta.
    static double estimate_move_duration_s(std::int32_t delta_l_steps,
                                           std::int32_t delta_r_steps);

private:
    void set_coils_enabled(bool enabled);
    void update_homing();
    void update_moving();
    void update_timed_phase(std::uint32_t duration_ms, MotionState next_state);
    std::uint32_t compute_step_interval_us(std::uint32_t step_index) const;

    HardwareInterface& hw_;
    Calibration cal_;

    MotionState state_ = MotionState::Idle;
    bool motors_enabled_ = false;
    bool demo_mode_ = config::IS_DEMO_MODE;
    bool keep_energized_idle_ = config::KEEP_MOTORS_ENERGIZED_IDLE;

    std::uint32_t settle_time_ms_ = config::SETTLE_TIME_MS;
    std::uint32_t post_dwell_hold_ms_ = config::POST_DWELL_HOLD_MS;

    // Current and target motor positions (in microsteps relative to calibrated home)
    std::int32_t current_steps_l_ = 0;
    std::int32_t current_steps_r_ = 0;
    std::int32_t target_steps_l_  = 0;
    std::int32_t target_steps_r_  = 0;

    // Unwrapped continuous target angles (deg)
    double last_angle_l_deg_ = config::IK_HOME_ANGLE_LEFT_DEG;
    double last_angle_r_deg_ = config::IK_HOME_ANGLE_RIGHT_DEG;

    // Active move trapezoidal + Bresenham state
    std::uint32_t dominant_steps_   = 0;
    std::uint32_t minor_steps_      = 0;
    std::uint32_t steps_completed_  = 0;
    std::uint32_t accel_steps_      = 0;
    std::uint32_t decel_start_step_ = 0;
    std::uint32_t bresenham_accum_  = 0;
    bool left_is_dominant_          = true;
    std::int8_t dir_l_              = 1;
    std::int8_t dir_r_              = 1;

    // Non-blocking timing anchors (unsigned wrap-safe)
    std::uint32_t last_step_us_          = 0;
    std::uint32_t next_step_interval_us_ = 0;
    std::uint32_t phase_start_ms_        = 0;

    // Homing completion flags & runaway step-limit guard
    bool homed_l_ = false;
    bool homed_r_ = false;
    std::uint32_t homing_steps_taken_ = 0U;
};

}  // namespace chillmotion
