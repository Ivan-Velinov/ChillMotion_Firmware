#pragma once
/**
 * @file kinematics.h
 * @brief Exact 5-bar parallel linkage Inverse Kinematics (IK), Forward Kinematics (FK),
 *        chamber boundary verification, singularity detection, and step conversion.
 *
 * Portable C++17 header-only implementation matching `cad_parameters.py` and
 * `five_bar_prober.py` 1-to-1.
 */

#include "config.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace chillmotion {

constexpr double PI = 3.14159265358979323846;

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};

/**
 * @brief Runtime calibration offsets (default 0.0 for ideal rigid CAD assembly).
 *
 * - `home_offset_*_deg`: shifts the physical motor angle at homing-switch contact
 *   from the nominal CAD value (`IK_HOME_ANGLE_*_DEG`).
 * - `probe_offset_*_mm`: Cartesian offset from coaxial forearm joint P to the
 *   physical probe flexure tip.
 */
struct Calibration {
    double home_offset_l_deg = config::HOME_OFFSET_L_DEG;
    double home_offset_r_deg = config::HOME_OFFSET_R_DEG;
    double probe_offset_x_mm = config::PROBE_OFFSET_X_MM;
    double probe_offset_y_mm = config::PROBE_OFFSET_Y_MM;
};

enum class KinematicsError : std::uint8_t {
    Ok = 0,
    NonFiniteInput,
    ZeroRadius,
    OutOfReach,
    OutOfChamber,
    Singularity,
    DisconnectedElbows,
    ControllerBusy,
    ControllerFault
};

struct IKResult {
    KinematicsError error = KinematicsError::Ok;
    double theta_l_deg = 0.0;
    double theta_r_deg = 0.0;
    Vec2 elbow_l{};
    Vec2 elbow_r{};
    double transmission_deg = 0.0;
    double wall_clearance_mm = 0.0;
    bool near_singularity_warning = false;

    constexpr bool ok() const { return error == KinematicsError::Ok; }
};

struct FKResult {
    KinematicsError error = KinematicsError::Ok;
    Vec2 probe_tip{};
    Vec2 joint_p{};
    Vec2 elbow_l{};
    Vec2 elbow_r{};
    double transmission_deg = 0.0;
    double wall_clearance_mm = 0.0;

    constexpr bool ok() const { return error == KinematicsError::Ok; }
};

inline double deg_to_rad(double deg) { return deg * (PI / 180.0); }
inline double rad_to_deg(double rad) { return rad * (180.0 / PI); }

inline double clamp_unit(double v) {
    if (v < -1.0) return -1.0;
    if (v > 1.0) return 1.0;
    return v;
}

/**
 * @brief Keep motor angles continuous across the +/-180 deg branch cut.
 *        Matches `unwrap_deg` in `five_bar_prober.py`.
 */
inline double unwrap_deg(double prev_deg, double new_deg) {
    double delta = std::fmod(new_deg - prev_deg + 180.0, 360.0);
    if (delta < 0.0) {
        delta += 360.0;
    }
    return prev_deg + (delta - 180.0);
}

/**
 * @brief Verify all 5 linkage vertices stay inside the 500 mm circular chamber.
 *
 * Because the circular chamber is convex, keeping both base motors, both elbows,
 * and the probe joint P inside guarantees every point along all four straight
 * links remains inside the chamber wall.
 */
inline bool check_chamber_bounds(Vec2 joint_p, Vec2 elbow_l, Vec2 elbow_r,
                                 double& min_clearance_mm) {
    const double max_r = config::CHAMBER_RADIUS_MM - config::ARM_CLEARANCE_MM;
    const Vec2 points[5] = {
        {-config::D_MM * 0.5, 0.0},
        { config::D_MM * 0.5, 0.0},
        elbow_l,
        elbow_r,
        joint_p
    };

    min_clearance_mm = 1e9;
    bool all_inside = true;
    for (const Vec2& pt : points) {
        const double dist = std::hypot(pt.x - config::CHAMBER_CENTER_X_MM,
                                       pt.y - config::CHAMBER_CENTER_Y_MM);
        const double clearance = config::CHAMBER_RADIUS_MM - dist;
        if (clearance < min_clearance_mm) {
            min_clearance_mm = clearance;
        }
        if (dist > max_r + config::EPSILON) {
            all_inside = false;
        }
    }
    return all_inside;
}

/**
 * @brief Compute interior transmission angle gamma (deg) between the two upper
 *        forearms meeting at joint P. Returns false on degenerate zero-length vector.
 */
inline bool compute_transmission_angle(Vec2 joint_p, Vec2 elbow_l, Vec2 elbow_r,
                                       double& gamma_deg) {
    const double vLx = elbow_l.x - joint_p.x;
    const double vLy = elbow_l.y - joint_p.y;
    const double vRx = elbow_r.x - joint_p.x;
    const double vRy = elbow_r.y - joint_p.y;

    const double normL = std::hypot(vLx, vLy);
    const double normR = std::hypot(vRx, vRy);
    const double denom = normL * normR;
    if (denom <= config::EPSILON) {
        gamma_deg = 0.0;
        return false;
    }

    const double dot = vLx * vRx + vLy * vRy;
    gamma_deg = rad_to_deg(std::acos(clamp_unit(dot / denom)));
    return true;
}

/**
 * @brief Solve 5-bar Inverse Kinematics for target probe tip (target_x_mm, target_y_mm).
 */
inline IKResult solve_ik(double target_x_mm, double target_y_mm,
                         const Calibration& cal = Calibration{}) {
    IKResult res{};

    if (!std::isfinite(target_x_mm) || !std::isfinite(target_y_mm)) {
        res.error = KinematicsError::NonFiniteInput;
        return res;
    }

    // Transform target probe tip coordinate to coaxial joint P coordinate
    const Vec2 joint_p{
        target_x_mm - cal.probe_offset_x_mm,
        target_y_mm - cal.probe_offset_y_mm
    };

    const double L1 = config::L1_MM;
    const double L2 = config::L2_MM;
    const double half_d = config::D_MM * 0.5;

    struct MotorSpec {
        double xm;
        double ym;
        int elbow_sign;
    };
    const MotorSpec motors[2] = {
        {-half_d, 0.0, config::ELBOW_L},
        { half_d, 0.0, config::ELBOW_R}
    };

    double angles_deg[2] = {0.0, 0.0};
    Vec2 elbows[2] = {};

    for (int i = 0; i < 2; ++i) {
        const double dx = joint_p.x - motors[i].xm;
        const double dy = joint_p.y - motors[i].ym;
        const double r = std::hypot(dx, dy);

        if (r <= config::EPSILON) {
            res.error = KinematicsError::ZeroRadius;
            return res;
        }
        if (r < config::MIN_ARM_REACH_MM - config::EPSILON ||
            r > config::MAX_ARM_REACH_MM + config::EPSILON) {
            res.error = KinematicsError::OutOfReach;
            return res;
        }

        const double phi = std::atan2(dy, dx);
        const double denom = 2.0 * L1 * r;
        if (denom <= config::EPSILON) {
            res.error = KinematicsError::ZeroRadius;
            return res;
        }
        const double cos_beta = clamp_unit((L1 * L1 + r * r - L2 * L2) / denom);
        const double theta = phi + static_cast<double>(motors[i].elbow_sign) * std::acos(cos_beta);

        angles_deg[i] = rad_to_deg(theta);
        elbows[i] = Vec2{
            motors[i].xm + L1 * std::cos(theta),
            motors[i].ym + L1 * std::sin(theta)
        };
    }

    res.theta_l_deg = angles_deg[0];
    res.theta_r_deg = angles_deg[1];
    res.elbow_l = elbows[0];
    res.elbow_r = elbows[1];

    if (!check_chamber_bounds(joint_p, res.elbow_l, res.elbow_r, res.wall_clearance_mm)) {
        res.error = KinematicsError::OutOfChamber;
        return res;
    }

    if (!compute_transmission_angle(joint_p, res.elbow_l, res.elbow_r, res.transmission_deg)) {
        res.error = KinematicsError::Singularity;
        return res;
    }

    if (res.transmission_deg < config::GAMMA_HARD_MIN_DEG ||
        res.transmission_deg > config::GAMMA_HARD_MAX_DEG) {
        res.error = KinematicsError::Singularity;
        return res;
    }

    res.near_singularity_warning =
        (res.transmission_deg < config::GAMMA_WARN_MIN_DEG ||
         res.transmission_deg > config::GAMMA_WARN_MAX_DEG);

    res.error = KinematicsError::Ok;
    return res;
}

/**
 * @brief Solve 5-bar Forward Kinematics from motor IK angles (theta_l_deg, theta_r_deg).
 *
 * Uses exact circle-circle intersection of the two upper forearms (radius L2)
 * anchored at elbow_l (right side, crossed lower arm) and elbow_r (left side),
 * selecting the upper inverted-V branch (+Y toward wafer).
 */
inline FKResult solve_fk(double theta_l_deg, double theta_r_deg,
                         const Calibration& cal = Calibration{}) {
    FKResult res{};

    if (!std::isfinite(theta_l_deg) || !std::isfinite(theta_r_deg)) {
        res.error = KinematicsError::NonFiniteInput;
        return res;
    }

    const double L1 = config::L1_MM;
    const double L2 = config::L2_MM;
    const double half_d = config::D_MM * 0.5;

    const double thL = deg_to_rad(theta_l_deg);
    const double thR = deg_to_rad(theta_r_deg);

    res.elbow_l = Vec2{-half_d + L1 * std::cos(thL), L1 * std::sin(thL)};
    res.elbow_r = Vec2{ half_d + L1 * std::cos(thR), L1 * std::sin(thR)};

    const double dx = res.elbow_r.x - res.elbow_l.x;
    const double dy = res.elbow_r.y - res.elbow_l.y;
    const double d = std::hypot(dx, dy);

    if (d <= config::EPSILON || d > 2.0 * L2 + config::EPSILON) {
        res.error = KinematicsError::DisconnectedElbows;
        return res;
    }

    const double a = 0.5 * d;
    const double h_sq = L2 * L2 - a * a;
    const double h = (h_sq > 0.0) ? std::sqrt(h_sq) : 0.0;

    const double mx = 0.5 * (res.elbow_l.x + res.elbow_r.x);
    const double my = 0.5 * (res.elbow_l.y + res.elbow_r.y);

    // Crossed-arm convention (ELBOW_L=-1, ELBOW_R=+1): elbow_l is to the right of
    // elbow_r (dx < 0), so (mx + h*dy/d, my - h*dx/d) selects the +Y upper branch.
    res.joint_p = Vec2{
        mx + h * (dy / d),
        my - h * (dx / d)
    };
    res.probe_tip = Vec2{
        res.joint_p.x + cal.probe_offset_x_mm,
        res.joint_p.y + cal.probe_offset_y_mm
    };

    check_chamber_bounds(res.joint_p, res.elbow_l, res.elbow_r, res.wall_clearance_mm);
    compute_transmission_angle(res.joint_p, res.elbow_l, res.elbow_r, res.transmission_deg);

    res.error = KinematicsError::Ok;
    return res;
}

// =============================================================================
// STEP <-> ANGLE CONVERSION HELPERS (relative to calibrated home switch pose)
// =============================================================================

inline std::int32_t angle_to_steps_l(double theta_l_deg, const Calibration& cal = Calibration{}) {
    const double home_l = config::IK_HOME_ANGLE_LEFT_DEG + cal.home_offset_l_deg;
    return static_cast<std::int32_t>(std::llround((theta_l_deg - home_l) * config::STEPS_PER_DEG));
}

inline std::int32_t angle_to_steps_r(double theta_r_deg, const Calibration& cal = Calibration{}) {
    const double home_r = config::IK_HOME_ANGLE_RIGHT_DEG + cal.home_offset_r_deg;
    return static_cast<std::int32_t>(std::llround((theta_r_deg - home_r) * config::STEPS_PER_DEG));
}

inline double steps_to_angle_l(std::int32_t steps_l, const Calibration& cal = Calibration{}) {
    const double home_l = config::IK_HOME_ANGLE_LEFT_DEG + cal.home_offset_l_deg;
    return home_l + static_cast<double>(steps_l) * config::DEG_PER_STEP;
}

inline double steps_to_angle_r(std::int32_t steps_r, const Calibration& cal = Calibration{}) {
    const double home_r = config::IK_HOME_ANGLE_RIGHT_DEG + cal.home_offset_r_deg;
    return home_r + static_cast<double>(steps_r) * config::DEG_PER_STEP;
}

}  // namespace chillmotion
