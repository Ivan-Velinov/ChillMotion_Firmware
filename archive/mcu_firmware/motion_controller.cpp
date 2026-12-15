/**
 * @file motion_controller.cpp
 * @brief Implementation of the non-blocking 5-bar MotionController.
 */

#include "motion_controller.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace chillmotion {

MotionController::MotionController(HardwareInterface& hw, const Calibration& cal)
    : hw_(hw),
      cal_(cal),
      last_angle_l_deg_(config::IK_HOME_ANGLE_LEFT_DEG + cal.home_offset_l_deg),
      last_angle_r_deg_(config::IK_HOME_ANGLE_RIGHT_DEG + cal.home_offset_r_deg) {}

void MotionController::begin() {
    hw_.init_pins();
    set_homed_here();
    set_coils_enabled(keep_energized_idle_);
    state_ = MotionState::Idle;
}

void MotionController::set_coils_enabled(bool enabled) {
    motors_enabled_ = enabled;
    hw_.set_motors_enabled(enabled);
}

void MotionController::set_demo_mode(bool demo) {
    demo_mode_ = demo;
}

std::uint32_t MotionController::active_dwell_ms() const {
    return demo_mode_ ? config::DWELL_DEMO_MS : config::DWELL_OFFICIAL_MS;
}

void MotionController::set_keep_energized_idle(bool keep) {
    keep_energized_idle_ = keep;
    if (state_ == MotionState::Idle) {
        set_coils_enabled(keep_energized_idle_);
    }
}

void MotionController::set_homed_here() {
    current_steps_l_ = 0;
    current_steps_r_ = 0;
    target_steps_l_  = 0;
    target_steps_r_  = 0;
    last_angle_l_deg_ = config::IK_HOME_ANGLE_LEFT_DEG + cal_.home_offset_l_deg;
    last_angle_r_deg_ = config::IK_HOME_ANGLE_RIGHT_DEG + cal_.home_offset_r_deg;
}

void MotionController::emergency_stop(bool release_coils) {
    dominant_steps_ = 0;
    steps_completed_ = 0;
    state_ = MotionState::Fault;
    if (release_coils) {
        set_coils_enabled(false);
    }
}

void MotionController::clear_fault() {
    if (state_ == MotionState::Fault) {
        state_ = MotionState::Idle;
        set_coils_enabled(keep_energized_idle_);
    }
}

void MotionController::start_homing() {
    if (state_ == MotionState::Fault) {
        return;
    }
    set_coils_enabled(true);
    homed_l_ = hw_.read_limit_left();
    homed_r_ = hw_.read_limit_right();
    homing_steps_taken_ = 0U;

    // Stacked base-bar home datum sits at theta_L = 0.0 deg (low angle) and theta_R = 180.0 deg (high angle).
    // Approach switch directions: Left -> negative (-), Right -> positive (+).
    hw_.set_dir_left(false);
    hw_.set_dir_right(true);

    const double homing_rate_hz = config::HOMING_SPEED_DEG_S * config::STEPS_PER_DEG;
    next_step_interval_us_ =
        static_cast<std::uint32_t>(std::llround(1e6 / std::max(homing_rate_hz, 1.0)));
    last_step_us_ = hw_.micros();
    state_ = MotionState::Homing;
}

IKResult MotionController::move_to(double x_mm, double y_mm) {
    if (state_ == MotionState::Fault) {
        IKResult rejected{};
        rejected.error = KinematicsError::ControllerFault;
        return rejected;
    }
    if (is_busy()) {
        IKResult rejected{};
        rejected.error = KinematicsError::ControllerBusy;
        return rejected;
    }

    IKResult ik = solve_ik(x_mm, y_mm, cal_);
    if (!ik.ok()) {
        return ik;
    }

    // Keep angles continuous across the +/-180 deg branch cut
    const double unwrapped_l = unwrap_deg(last_angle_l_deg_, ik.theta_l_deg);
    const double unwrapped_r = unwrap_deg(last_angle_r_deg_, ik.theta_r_deg);
    ik.theta_l_deg = unwrapped_l;
    ik.theta_r_deg = unwrapped_r;

    const std::int32_t dest_l = angle_to_steps_l(unwrapped_l, cal_);
    const std::int32_t dest_r = angle_to_steps_r(unwrapped_r, cal_);

    const std::int32_t delta_l = dest_l - current_steps_l_;
    const std::int32_t delta_r = dest_r - current_steps_r_;
    const std::uint32_t abs_dl = static_cast<std::uint32_t>(std::abs(delta_l));
    const std::uint32_t abs_dr = static_cast<std::uint32_t>(std::abs(delta_r));

    last_angle_l_deg_ = unwrapped_l;
    last_angle_r_deg_ = unwrapped_r;
    target_steps_l_ = dest_l;
    target_steps_r_ = dest_r;

    // Energize stepper coils BEFORE motion begins and keep ON through dwell + post-hold
    set_coils_enabled(true);

    if (abs_dl == 0U && abs_dr == 0U) {
        // Already at target: still run settle -> dwell -> post-dwell hold with coils ON
        phase_start_ms_ = hw_.millis();
        state_ = (settle_time_ms_ > 0U) ? MotionState::Settling : MotionState::Dwelling;
        return ik;
    }

    dir_l_ = (delta_l >= 0) ? 1 : -1;
    dir_r_ = (delta_r >= 0) ? 1 : -1;
    hw_.set_dir_left(dir_l_ > 0);
    hw_.set_dir_right(dir_r_ > 0);

    left_is_dominant_ = (abs_dl >= abs_dr);
    dominant_steps_   = left_is_dominant_ ? abs_dl : abs_dr;
    minor_steps_      = left_is_dominant_ ? abs_dr : abs_dl;
    steps_completed_  = 0U;
    bresenham_accum_  = 0U;

    // Trapezoidal acceleration/deceleration ramp geometry in step space:
    //   v^2 = v_min^2 + 2 * a * s  =>  s_accel = (v_max^2 - v_min^2) / (2 * a)
    const double v_max = config::MAX_STEP_RATE_HZ;
    const double v_min = config::MIN_STEP_RATE_HZ;
    const double a_max = config::MAX_STEP_ACCEL_HZ_S;
    const double ramp_steps_f =
        (v_max > v_min && a_max > 0.0)
            ? ((v_max * v_max - v_min * v_min) / (2.0 * a_max))
            : 0.0;

    const std::uint32_t half_steps = dominant_steps_ / 2U;
    const std::uint32_t full_ramp  = static_cast<std::uint32_t>(std::floor(ramp_steps_f));
    accel_steps_      = std::min(full_ramp, half_steps);
    decel_start_step_ = dominant_steps_ - accel_steps_;

    last_step_us_          = hw_.micros();
    next_step_interval_us_ = compute_step_interval_us(0U);
    state_                 = MotionState::Moving;

    return ik;
}

std::uint32_t MotionController::compute_step_interval_us(std::uint32_t step_index) const {
    const double v_max = config::MAX_STEP_RATE_HZ;
    const double v_min = config::MIN_STEP_RATE_HZ;
    const double a_max = config::MAX_STEP_ACCEL_HZ_S;

    double v_hz = v_max;
    if (step_index < accel_steps_) {
        // Accelerating ramp: evaluate velocity at midpoint of this step (k + 0.5)
        const double s = static_cast<double>(step_index) + 0.5;
        v_hz = std::sqrt(v_min * v_min + 2.0 * a_max * s);
    } else if (step_index >= decel_start_step_) {
        // Decelerating ramp: symmetric mirror of acceleration ramp
        const std::uint32_t rem = dominant_steps_ - step_index;
        const double s = (rem > 0U) ? (static_cast<double>(rem) - 0.5) : 0.5;
        v_hz = std::sqrt(v_min * v_min + 2.0 * a_max * std::max(s, 0.0));
    }

    if (v_hz < v_min) v_hz = v_min;
    if (v_hz > v_max) v_hz = v_max;

    const std::uint32_t interval_us =
        static_cast<std::uint32_t>(std::llround(1e6 / v_hz));
    return std::max(interval_us, config::STEP_PULSE_US + 1U);
}

void MotionController::update() {
    switch (state_) {
        case MotionState::Idle:
        case MotionState::Fault:
            break;

        case MotionState::Homing:
            update_homing();
            break;

        case MotionState::Moving:
            update_moving();
            break;

        case MotionState::Settling:
            update_timed_phase(settle_time_ms_, MotionState::Dwelling);
            break;

        case MotionState::Dwelling:
            update_timed_phase(active_dwell_ms(), MotionState::PostDwellHold);
            break;

        case MotionState::PostDwellHold: {
            const std::uint32_t now_ms = hw_.millis();
            if (static_cast<std::uint32_t>(now_ms - phase_start_ms_) >= post_dwell_hold_ms_) {
                if (!keep_energized_idle_) {
                    set_coils_enabled(false);
                }
                state_ = MotionState::Idle;
            }
            break;
        }
    }
}

void MotionController::update_homing() {
    if (!homed_l_ && hw_.read_limit_left()) {
        homed_l_ = true;
    }
    if (!homed_r_ && hw_.read_limit_right()) {
        homed_r_ = true;
    }

    if (homed_l_ && homed_r_) {
        set_homed_here();
        if (!keep_energized_idle_) {
            set_coils_enabled(false);
        }
        state_ = MotionState::Idle;
        return;
    }

    const std::uint32_t now_us = hw_.micros();
    if (static_cast<std::uint32_t>(now_us - last_step_us_) < next_step_interval_us_) {
        return;
    }
    last_step_us_ = now_us;

    if (homing_steps_taken_ >= config::MAX_HOMING_STEPS) {
        emergency_stop(false);
        return;
    }

    if (!homed_l_) {
        hw_.pulse_step_left();
    }
    if (!homed_r_) {
        hw_.pulse_step_right();
    }
    ++homing_steps_taken_;
}

void MotionController::update_moving() {
    const std::uint32_t now_us = hw_.micros();
    if (static_cast<std::uint32_t>(now_us - last_step_us_) < next_step_interval_us_) {
        return;
    }

    // Advance by one coordinated step (preserves exact timing without drift)
    last_step_us_ = now_us;

    bool step_minor = false;
    bresenham_accum_ += minor_steps_;
    if (bresenham_accum_ >= dominant_steps_) {
        bresenham_accum_ -= dominant_steps_;
        step_minor = true;
    }

    if (left_is_dominant_) {
        hw_.pulse_step_left();
        current_steps_l_ += dir_l_;
        if (step_minor) {
            hw_.pulse_step_right();
            current_steps_r_ += dir_r_;
        }
    } else {
        hw_.pulse_step_right();
        current_steps_r_ += dir_r_;
        if (step_minor) {
            hw_.pulse_step_left();
            current_steps_l_ += dir_l_;
        }
    }

    ++steps_completed_;

    if (steps_completed_ >= dominant_steps_) {
        // Motion complete! Coils STAY ENERGIZED into Settling -> Dwelling -> PostDwellHold.
        phase_start_ms_ = hw_.millis();
        state_ = (settle_time_ms_ > 0U) ? MotionState::Settling : MotionState::Dwelling;
    } else {
        next_step_interval_us_ = compute_step_interval_us(steps_completed_);
    }
}

void MotionController::update_timed_phase(std::uint32_t duration_ms, MotionState next_state) {
    const std::uint32_t now_ms = hw_.millis();
    if (static_cast<std::uint32_t>(now_ms - phase_start_ms_) >= duration_ms) {
        phase_start_ms_ = now_ms;
        state_ = next_state;
    }
}

double MotionController::estimate_move_duration_s(std::int32_t delta_l_steps,
                                                  std::int32_t delta_r_steps) {
    const double d = static_cast<double>(std::max(std::abs(delta_l_steps), std::abs(delta_r_steps)));
    if (d <= 0.0) {
        return 0.0;
    }
    const double v_max = config::MAX_STEP_RATE_HZ;
    const double v_min = config::MIN_STEP_RATE_HZ;
    const double a_max = config::MAX_STEP_ACCEL_HZ_S;

    const double t_ramp = (v_max - v_min) / a_max;
    const double d_ramp = (v_max * v_max - v_min * v_min) / (2.0 * a_max);

    if (2.0 * d_ramp >= d) {
        // Triangular profile
        const double v_peak = std::sqrt(v_min * v_min + a_max * d);
        return 2.0 * (v_peak - v_min) / a_max;
    }
    // Full trapezoidal profile
    const double d_cruise = d - 2.0 * d_ramp;
    return 2.0 * t_ramp + (d_cruise / v_max);
}

}  // namespace chillmotion
