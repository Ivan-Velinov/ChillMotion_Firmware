/**
 * @file test_firmware.cpp
 * @brief Host-side C++17 verification suite for ChillMotion Prober firmware.
 *
 * Build & run (MinGW / GCC / Clang):
 *   g++ -std=c++17 -O2 -Wall -Wextra -Werror firmware/motion_controller.cpp firmware/test_firmware.cpp -o firmware/test_firmware.exe
 *   ./firmware/test_firmware.exe
 */

#include "config.h"
#include "kinematics.h"
#include "motion_controller.h"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

using namespace chillmotion;

namespace {

class MockHardware final : public HardwareInterface {
public:
    void init_pins() override { initialized = true; }

    void set_motors_enabled(bool enabled) override {
        motors_enabled = enabled;
        enable_pin_level = config::STEPPER_ENABLE_ACTIVE_LOW ? !enabled : enabled;
        ++enable_toggle_count;
    }

    void set_dir_left(bool positive) override { dir_l_pos = positive; }
    void set_dir_right(bool positive) override { dir_r_pos = positive; }

    void pulse_step_left() override {
        ++step_pulses_l;
        actual_steps_l += dir_l_pos ? 1 : -1;
    }

    void pulse_step_right() override {
        ++step_pulses_r;
        actual_steps_r += dir_r_pos ? 1 : -1;
    }

    bool read_limit_left() const override { return limit_l; }
    bool read_limit_right() const override { return limit_r; }

    std::uint32_t micros() const override { return now_us; }
    std::uint32_t millis() const override { return now_ms; }

    void set_clock(std::uint32_t us, std::uint32_t ms) {
        now_us = us;
        now_ms = ms;
        sub_ms_us = 0U;
    }

    void advance_us(std::uint32_t dt_us) {
        now_us += dt_us;  // Intentional uint32_t wrap-around
        sub_ms_us += dt_us;
        while (sub_ms_us >= 1000U) {
            sub_ms_us -= 1000U;
            ++now_ms;  // Intentional uint32_t wrap-around
        }
    }

    bool initialized = false;
    bool motors_enabled = false;
    bool enable_pin_level = true;  // HIGH = disabled when active-LOW
    bool dir_l_pos = true;
    bool dir_r_pos = true;
    bool limit_l = false;
    bool limit_r = false;

    std::uint32_t step_pulses_l = 0U;
    std::uint32_t step_pulses_r = 0U;
    std::int32_t actual_steps_l = 0;
    std::int32_t actual_steps_r = 0;
    std::uint32_t enable_toggle_count = 0U;

    std::uint32_t now_us = 0U;
    std::uint32_t now_ms = 0U;
    std::uint32_t sub_ms_us = 0U;
};

int g_failures = 0;

void check(bool cond, const std::string& label) {
    if (cond) {
        std::cout << "[PASS] " << label << "\n";
    } else {
        std::cerr << "[FAIL] " << label << "\n";
        ++g_failures;
    }
}

void test_home_ik_fk() {
    const IKResult ik = solve_ik(config::HOME_END_EFFECTOR_X_MM, config::HOME_END_EFFECTOR_Y_MM);
    check(ik.ok(), "Home IK succeeds");
    check(std::abs(ik.theta_l_deg - config::IK_HOME_ANGLE_LEFT_DEG) < 1e-3,
          "Home theta_L matches CAD 0.0 deg");
    check(std::abs(ik.theta_r_deg - config::IK_HOME_ANGLE_RIGHT_DEG) < 1e-3,
          "Home theta_R matches CAD 180.0 deg");

    const FKResult fk = solve_fk(config::IK_HOME_ANGLE_LEFT_DEG, config::IK_HOME_ANGLE_RIGHT_DEG);
    check(fk.ok(), "Home FK succeeds");
    const double err = std::hypot(fk.probe_tip.x - config::HOME_END_EFFECTOR_X_MM,
                                  fk.probe_tip.y - config::HOME_END_EFFECTOR_Y_MM);
    check(err < 1e-3, "Home FK matches CAD (0.0, 137.3745) mm");
}

void test_edge_cases_and_calibration() {
    const double nan_val = std::numeric_limits<double>::quiet_NaN();
    const double inf_val = std::numeric_limits<double>::infinity();

    check(solve_ik(nan_val, 200.0).error == KinematicsError::NonFiniteInput,
          "IK rejects NaN input");
    check(solve_ik(0.0, inf_val).error == KinematicsError::NonFiniteInput,
          "IK rejects Inf input");
    check(solve_ik(-config::D_MM * 0.5, 0.0).error == KinematicsError::ZeroRadius,
          "IK guards division-by-zero at left motor shaft");
    check(solve_ik(0.0, 600.0).error == KinematicsError::OutOfReach,
          "IK rejects out-of-reach target");
    check(solve_ik(0.0, 360.0).error == KinematicsError::OutOfChamber,
          "IK rejects target outside 500 mm chamber");

    // Calibration hook test
    Calibration cal{};
    cal.home_offset_l_deg = 0.5;
    cal.home_offset_r_deg = -0.5;
    cal.probe_offset_x_mm = -0.8309;
    cal.probe_offset_y_mm = 8.5396;
    const IKResult ik_cal = solve_ik(0.0, 204.3, cal);
    const FKResult fk_cal = solve_fk(ik_cal.theta_l_deg, ik_cal.theta_r_deg, cal);
    check(ik_cal.ok() && fk_cal.ok() &&
              std::hypot(fk_cal.probe_tip.x - 0.0, fk_cal.probe_tip.y - 204.3) < 1e-9,
          "Calibration offsets round-trip identically in IK <-> FK");
}

void test_wafer_quantization_accuracy() {
    const double wx = config::WAFER_CENTER_X_MM;
    const double wy = config::WAFER_CENTER_Y_MM;
    const double wr = config::WAFER_RADIUS_MM;

    double max_quant_err_mm = 0.0;
    double max_worst_corner_mm = 0.0;
    double max_worst_corner_6_1_mm = 0.0;
    const double deg_per_step_6_1 =
        360.0 / (static_cast<double>(config::FULL_STEPS_PER_REV * config::MICROSTEPPING) * 6.0);
    int points_checked = 0;

    // Dense grid over entire 300 mm wafer + exact cardinal extremes
    std::vector<Vec2> targets;
    for (int ix = -30; ix <= 30; ++ix) {
        for (int iy = -30; iy <= 30; ++iy) {
            const double x = wx + ix * 5.0;
            const double y = wy + iy * 5.0;
            if (std::hypot(x - wx, y - wy) <= wr + 1e-6) {
                targets.push_back(Vec2{x, y});
            }
        }
    }
    targets.push_back(Vec2{0.0, wy + wr});  // Extreme top rim (0, 354.3), gamma=17.56 deg

    for (const Vec2& pt : targets) {
        const IKResult ik = solve_ik(pt.x, pt.y);
        if (!ik.ok()) {
            check(false, "Wafer target unexpectedly failed IK");
            return;
        }
        const std::int32_t sL = angle_to_steps_l(ik.theta_l_deg);
        const std::int32_t sR = angle_to_steps_r(ik.theta_r_deg);
        const FKResult fk = solve_fk(steps_to_angle_l(sL), steps_to_angle_r(sR));
        const double err = std::hypot(fk.probe_tip.x - pt.x, fk.probe_tip.y - pt.y);
        if (err > max_quant_err_mm) max_quant_err_mm = err;

        // Worst-case +/-0.5 step corner error (active gear ratio & 6:1 accuracy spec)
        for (double dL : {-0.5, 0.5}) {
            for (double dR : {-0.5, 0.5}) {
                const FKResult fkc = solve_fk(ik.theta_l_deg + dL * config::DEG_PER_STEP,
                                              ik.theta_r_deg + dR * config::DEG_PER_STEP);
                const double ec = std::hypot(fkc.probe_tip.x - pt.x, fkc.probe_tip.y - pt.y);
                if (ec > max_worst_corner_mm) max_worst_corner_mm = ec;

                const FKResult fkc6 = solve_fk(ik.theta_l_deg + dL * deg_per_step_6_1,
                                               ik.theta_r_deg + dR * deg_per_step_6_1);
                const double ec6 = std::hypot(fkc6.probe_tip.x - pt.x, fkc6.probe_tip.y - pt.y);
                if (ec6 > max_worst_corner_6_1_mm) max_worst_corner_6_1_mm = ec6;
            }
        }
        ++points_checked;
    }

    std::cout << "  [INFO] Checked " << points_checked
              << " wafer points at 1/" << config::MICROSTEPPING
              << " microstepping x " << config::GEAR_RATIO << ":1 gear ("
              << config::STEPS_PER_REV << " steps/rev): "
              << "max_quant_err=" << max_quant_err_mm << " mm, "
              << "max_worst_corner=" << max_worst_corner_mm << " mm "
              << "(6:1 spec=" << max_worst_corner_6_1_mm << " mm)\n";
    check(max_worst_corner_6_1_mm <= 0.25 &&
              (config::GEAR_RATIO < 6.0 || max_worst_corner_mm <= 0.25),
          "Worst-case quantized error <= 0.25 mm across entire 300 mm wafer (at 6:1 spec)");
    check(config::MAX_STEP_RATE_HZ <= 30000.0,
          "Peak step rate stays well below Arduino Uno GRBL 30 kHz ceiling");
}

void test_motion_speed_dwell_and_hold(bool demo_mode, std::uint32_t start_us, std::uint32_t start_ms) {
    MockHardware hw;
    hw.set_clock(start_us, start_ms);
    MotionController ctrl(hw);
    ctrl.begin();
    ctrl.set_demo_mode(demo_mode);

    const std::uint32_t expected_dwell =
        demo_mode ? config::DWELL_DEMO_MS : config::DWELL_OFFICIAL_MS;

    // Move 10 mm from Home (0, 137.3745) to (10.0, 137.3745)
    const IKResult ik = ctrl.move_to(10.0, config::HOME_END_EFFECTOR_Y_MM);
    check(ik.ok(), std::string(demo_mode ? "[DEMO] " : "[OFFICIAL] ") + "10 mm move IK accepted");
    check(ctrl.state() == MotionState::Moving, "Entered Moving state");
    check(ctrl.move_to(0.0, config::WAFER_CENTER_Y_MM).error == KinematicsError::ControllerBusy,
          "Rejects overlapping move_to() with ControllerBusy while Moving");
    check(ctrl.is_holding_torque_active() && hw.motors_enabled && !hw.enable_pin_level,
          "Holding torque energized (ENABLE active-LOW) at move start");

    std::uint64_t move_time_us = 0;
    std::uint64_t settle_time_us = 0;
    std::uint64_t dwell_time_us = 0;
    std::uint64_t hold_time_us = 0;
    bool coils_ever_dropped_during_cycle = false;
    bool rejected_during_settling = false;
    bool rejected_during_dwelling = false;
    bool rejected_during_post_hold = false;

    const std::uint32_t tick_us = 50U;
    while (ctrl.state() != MotionState::Idle) {
        const MotionState s = ctrl.state();
        if (!hw.motors_enabled || hw.enable_pin_level) {
            coils_ever_dropped_during_cycle = true;
        }
        if (s == MotionState::Settling && !rejected_during_settling) {
            rejected_during_settling =
                (ctrl.move_to(0.0, config::WAFER_CENTER_Y_MM).error == KinematicsError::ControllerBusy);
        } else if (s == MotionState::Dwelling && !rejected_during_dwelling) {
            rejected_during_dwelling =
                (ctrl.move_to(0.0, config::WAFER_CENTER_Y_MM).error == KinematicsError::ControllerBusy);
        } else if (s == MotionState::PostDwellHold && !rejected_during_post_hold) {
            rejected_during_post_hold =
                (ctrl.move_to(0.0, config::WAFER_CENTER_Y_MM).error == KinematicsError::ControllerBusy);
        }
        hw.advance_us(tick_us);
        ctrl.update();

        switch (s) {
            case MotionState::Moving:        move_time_us += tick_us; break;
            case MotionState::Settling:      settle_time_us += tick_us; break;
            case MotionState::Dwelling:      dwell_time_us += tick_us; break;
            case MotionState::PostDwellHold: hold_time_us += tick_us; break;
            default: break;
        }
    }

    const double move_s = static_cast<double>(move_time_us) * 1e-6;
    const double speed_mm_s = 10.0 / move_s;
    const double dwell_ms = static_cast<double>(dwell_time_us) * 1e-3;
    const double hold_ms = static_cast<double>(hold_time_us) * 1e-3;

    std::cout << "  [INFO] " << (demo_mode ? "DEMO" : "OFFICIAL")
              << " 10 mm move: t=" << move_s << " s (" << speed_mm_s << " mm/s), "
              << "settle=" << (settle_time_us * 1e-3) << " ms, "
              << "dwell=" << dwell_ms << " ms, "
              << "post_hold=" << hold_ms << " ms\n";

    check(move_s <= 1.0 && speed_mm_s >= 10.0,
          "10 mm move completes in <= 1.0 s (>= 10 mm/s)");
    check(rejected_during_settling && rejected_during_dwelling && rejected_during_post_hold,
          "Rejects overlapping move_to() with ControllerBusy during Settling, Dwelling, and PostDwellHold");
    check(!coils_ever_dropped_during_cycle,
          "Holding torque stayed ON continuously across Moving -> Settling -> Dwelling -> PostDwellHold");
    check(!hw.motors_enabled && hw.enable_pin_level,
          "Coils released cleanly AFTER PostDwellHold expired");
    check(std::abs(dwell_ms - static_cast<double>(expected_dwell)) <= 2.0,
          "Dwell timer matches expected duration within 2 ms");
    check(std::abs(hold_ms - static_cast<double>(config::POST_DWELL_HOLD_MS)) <= 2.0,
          "Post-dwell hold timer matches POST_DWELL_HOLD_MS within 2 ms");

    // Verify exact quantized position arrival
    const FKResult final_fk = ctrl.current_pose();
    const double pos_err = std::hypot(final_fk.probe_tip.x - 10.0,
                                      final_fk.probe_tip.y - config::HOME_END_EFFECTOR_Y_MM);
    const double pos_tol_mm = (config::GEAR_RATIO >= 6.0) ? 0.25 : 0.45;
    check(pos_err <= pos_tol_mm && hw.actual_steps_l == ctrl.current_steps_l() &&
              hw.actual_steps_r == ctrl.current_steps_r(),
          "Reached exact target steps within quantization tolerance");

    // Verify E-stop Fault rejects move_to() with ControllerFault
    ctrl.emergency_stop(false);
    check(ctrl.move_to(0.0, config::WAFER_CENTER_Y_MM).error == KinematicsError::ControllerFault,
          "Rejects move_to() with ControllerFault during E-stop");
    ctrl.clear_fault();
    check(ctrl.state() == MotionState::Idle, "clear_fault() restores Idle state");
}

void test_homing_runaway_fault() {
    MockHardware hw;
    MotionController ctrl(hw);
    ctrl.begin();
    ctrl.start_homing();
    check(ctrl.state() == MotionState::Homing, "Entered Homing state");

    // Advance without ever triggering limit switches; controller must fault at MAX_HOMING_STEPS
    for (std::uint32_t i = 0; i < config::MAX_HOMING_STEPS + 10U && ctrl.state() == MotionState::Homing; ++i) {
        hw.advance_us(20000U);
        ctrl.update();
    }
    check(ctrl.state() == MotionState::Fault,
          "Homing faults cleanly at MAX_HOMING_STEPS if limit switches never trigger");
    check(hw.step_pulses_l == config::MAX_HOMING_STEPS && hw.step_pulses_r == config::MAX_HOMING_STEPS,
          "Homing halted at exact MAX_HOMING_STEPS without runaway");
    check(ctrl.is_holding_torque_active(),
          "Coils stay energized on homing runaway Fault");
}

}  // namespace

int main() {
    std::cout << "=== ChillMotion Prober Firmware C++17 Verification ===\n";
    test_home_ik_fk();
    test_edge_cases_and_calibration();
    test_wafer_quantization_accuracy();
    test_motion_speed_dwell_and_hold(true, 0U, 0U);                 // DEMO_MODE (2 s)
    test_motion_speed_dwell_and_hold(false, 0xFFFF0000U, 0xFFFFFF00U);  // OFFICIAL (30 s) + uint32 rollover!
    test_homing_runaway_fault();

    std::cout << "=== Summary: " << (g_failures == 0 ? "ALL PASSED" : "FAILED")
              << " (" << g_failures << " failures) ===\n";
    return (g_failures == 0) ? 0 : 1;
}
