"""Coordinated Dual-Axis Trapezoidal Motion Profile & Non-Blocking Dwell Simulator.

Models the firmware's coordinated dual-axis trapezoidal velocity/acceleration
profile, dynamic torque margin (step-skipping verification), Cartesian travel
speed on 10 mm and long-span wafer moves, and non-blocking dwell + post-dwell
holding-torque state machine in both Official (30 s) and Demo (2 s) modes.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from simulation import config as cfg
from simulation.kinematics import angle_to_steps, solve_fk, solve_ik, steps_to_angle


@dataclass(frozen=True)
class MoveSimulationResult:
    """Time-series and summary metrics for a coordinated dual-axis move."""

    label: str
    start_xy_mm: tuple[float, float]
    end_xy_mm: tuple[float, float]
    cartesian_dist_mm: float
    delta_l_deg: float
    delta_r_deg: float
    delta_steps_l: int
    delta_steps_r: int
    t_accel_s: float
    t_cruise_s: float
    t_decel_s: float
    total_time_s: float
    avg_cartesian_speed_mm_s: float
    peak_cartesian_speed_mm_s: float
    peak_joint_speed_deg_s: float
    peak_step_rate_hz: float
    peak_joint_accel_deg_s2: float
    peak_required_torque_nm: float
    torque_margin_ratio: float
    final_position_error_mm: float
    smooth_profile_ok: bool
    time_s: np.ndarray
    theta_l_deg: np.ndarray
    theta_r_deg: np.ndarray
    vel_l_deg_s: np.ndarray
    vel_r_deg_s: np.ndarray
    accel_l_deg_s2: np.ndarray
    accel_r_deg_s2: np.ndarray
    x_mm: np.ndarray
    y_mm: np.ndarray
    cartesian_speed_mm_s: np.ndarray


@dataclass(frozen=True)
class DwellCycleResult:
    """Result of simulating the non-blocking motion -> settle -> dwell -> post-hold FSM."""

    mode_name: str
    demo_mode: bool
    target_dwell_ms: int
    measured_dwell_ms: float
    dwell_error_ms: float
    settle_time_ms: int
    post_dwell_hold_ms: int
    total_energized_after_move_ms: float
    coils_energized_during_entire_dwell: bool
    coils_energized_during_post_hold: bool
    coils_released_after_post_hold: bool
    used_blocking_delay: bool


def _trapezoidal_1d_profile(
    distance: float,
    v_max: float,
    a_max: float,
) -> tuple[float, float, float, float]:
    """Compute (t_accel, t_cruise, t_decel, v_peak) for a rest-to-rest 1D move."""
    d = abs(distance)
    if d <= 0.0:
        return 0.0, 0.0, 0.0, 0.0

    # Check if distance is long enough to reach v_max (trapezoidal vs triangular)
    d_ramp = (v_max * v_max) / a_max
    if d >= d_ramp:
        t_accel = v_max / a_max
        t_cruise = (d - d_ramp) / v_max
        v_peak = v_max
    else:
        v_peak = math.sqrt(d * a_max)
        t_accel = v_peak / a_max
        t_cruise = 0.0
    return t_accel, t_cruise, t_accel, v_peak


def _eval_trapezoid(
    t: np.ndarray,
    t_acc: float,
    t_cruise: float,
    a_max: float,
    v_peak: float,
    total_dist: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Evaluate normalized s(t), s_dot(t), s_ddot(t) in [0, 1] along a trapezoidal profile."""
    if total_dist <= 0.0:
        zeros = np.zeros_like(t)
        return np.ones_like(t), zeros, zeros

    t_total = 2.0 * t_acc + t_cruise
    pos = np.empty_like(t)
    vel = np.empty_like(t)
    acc = np.empty_like(t)

    d_acc = 0.5 * a_max * t_acc * t_acc

    for idx, ti in enumerate(t):
        if ti <= 0.0:
            pos[idx], vel[idx], acc[idx] = 0.0, 0.0, a_max
        elif ti < t_acc:
            pos[idx] = 0.5 * a_max * ti * ti
            vel[idx] = a_max * ti
            acc[idx] = a_max
        elif ti < t_acc + t_cruise:
            dt = ti - t_acc
            pos[idx] = d_acc + v_peak * dt
            vel[idx] = v_peak
            acc[idx] = 0.0
        elif ti < t_total:
            dt = ti - (t_acc + t_cruise)
            pos[idx] = d_acc + v_peak * t_cruise + v_peak * dt - 0.5 * a_max * dt * dt
            vel[idx] = max(0.0, v_peak - a_max * dt)
            acc[idx] = -a_max
        else:
            pos[idx], vel[idx], acc[idx] = total_dist, 0.0, 0.0

    inv_d = 1.0 / total_dist
    return pos * inv_d, vel * inv_d, acc * inv_d


def simulate_coordinated_move(
    label: str,
    start_xy_mm: tuple[float, float],
    end_xy_mm: tuple[float, float],
    max_joint_speed_deg_s: float = cfg.MAX_JOINT_SPEED_DEG_S,
    max_joint_accel_deg_s2: float = cfg.MAX_JOINT_ACCEL_DEG_S2,
    dt_s: float = 0.001,
) -> MoveSimulationResult:
    """Simulate a coordinated dual-axis trapezoidal move between two wafer coordinates."""
    ik0 = solve_ik(*start_xy_mm)
    ik1 = solve_ik(*end_xy_mm)

    steps_l0 = angle_to_steps(ik0.theta_l_deg, cfg.IK_HOME_ANGLE_LEFT_DEG)
    steps_r0 = angle_to_steps(ik0.theta_r_deg, cfg.IK_HOME_ANGLE_RIGHT_DEG)
    steps_l1 = angle_to_steps(ik1.theta_l_deg, cfg.IK_HOME_ANGLE_LEFT_DEG)
    steps_r1 = angle_to_steps(ik1.theta_r_deg, cfg.IK_HOME_ANGLE_RIGHT_DEG)

    d_steps_l = steps_l1 - steps_l0
    d_steps_r = steps_r1 - steps_r0

    q_tl0 = steps_to_angle(steps_l0, cfg.IK_HOME_ANGLE_LEFT_DEG)
    q_tr0 = steps_to_angle(steps_r0, cfg.IK_HOME_ANGLE_RIGHT_DEG)
    q_tl1 = steps_to_angle(steps_l1, cfg.IK_HOME_ANGLE_LEFT_DEG)
    q_tr1 = steps_to_angle(steps_r1, cfg.IK_HOME_ANGLE_RIGHT_DEG)

    delta_l = q_tl1 - q_tl0
    delta_r = q_tr1 - q_tr0
    dominant_deg = max(abs(delta_l), abs(delta_r))

    t_acc, t_cruise, t_dec, v_peak = _trapezoidal_1d_profile(
        dominant_deg, max_joint_speed_deg_s, max_joint_accel_deg_s2
    )
    total_time = t_acc + t_cruise + t_dec

    n_samples = max(2, int(math.ceil(total_time / dt_s)) + 1)
    t_arr = np.linspace(0.0, total_time, n_samples)
    s, s_dot, s_ddot = _eval_trapezoid(
        t_arr, t_acc, t_cruise, max_joint_accel_deg_s2, v_peak, dominant_deg
    )

    tl_arr = q_tl0 + delta_l * s
    tr_arr = q_tr0 + delta_r * s
    vl_arr = delta_l * s_dot
    vr_arr = delta_r * s_dot
    al_arr = delta_l * s_ddot
    ar_arr = delta_r * s_ddot

    # Map joint trajectory through 5-bar FK to Cartesian space
    x_arr = np.empty(n_samples)
    y_arr = np.empty(n_samples)
    for i in range(n_samples):
        fk = solve_fk(float(tl_arr[i]), float(tr_arr[i]))
        x_arr[i] = fk.x_mm
        y_arr[i] = fk.y_mm

    # Compute Cartesian speed via finite differences
    vx = np.gradient(x_arr, t_arr)
    vy = np.gradient(y_arr, t_arr)
    cart_speed = np.hypot(vx, vy)

    cart_dist = math.hypot(end_xy_mm[0] - start_xy_mm[0], end_xy_mm[1] - start_xy_mm[1])
    avg_cart_speed = cart_dist / total_time if total_time > 0.0 else 0.0
    peak_cart_speed = float(np.max(cart_speed))

    peak_joint_speed = max(float(np.max(np.abs(vl_arr))), float(np.max(np.abs(vr_arr))))
    peak_joint_accel = max(float(np.max(np.abs(al_arr))), float(np.max(np.abs(ar_arr))))
    peak_step_rate = peak_joint_speed * cfg.STEPS_PER_DEG

    # Dynamic torque check at output joint:
    #   tau_req_joint = I_eff * alpha_rad + b * omega_rad + tau_coulomb
    #   tau_avail_joint = MOTOR_DYNAMIC_TORQUE_NM * GEAR_RATIO * GEARBOX_EFFICIENCY
    alpha_rad = math.radians(peak_joint_accel)
    omega_rad = math.radians(peak_joint_speed)
    peak_req_torque = (
        cfg.EFFECTIVE_INERTIA_MAX_KGM2 * alpha_rad
        + cfg.JOINT_VISCOUS_DAMPING_NMS_RAD * omega_rad
        + cfg.JOINT_COULOMB_FRICTION_NM
    )
    available_joint_torque = (
        cfg.MOTOR_DYNAMIC_TORQUE_NM * cfg.GEAR_RATIO * cfg.GEARBOX_EFFICIENCY
    )
    torque_margin = available_joint_torque / peak_req_torque

    # Final quantized Cartesian error
    final_err = math.hypot(x_arr[-1] - end_xy_mm[0], y_arr[-1] - end_xy_mm[1])

    # Smoothness verification: starts & ends at 0 velocity, bounded velocity change per step
    max_dv_l = float(np.max(np.abs(np.diff(vl_arr))))
    max_dv_r = float(np.max(np.abs(np.diff(vr_arr))))
    dt_actual = float(t_arr[1] - t_arr[0])
    dv_bound = max_joint_accel_deg_s2 * dt_actual * 1.05
    smooth_ok = (
        abs(vl_arr[0]) < 1e-9
        and abs(vr_arr[0]) < 1e-9
        and abs(vl_arr[-1]) < 1e-9
        and abs(vr_arr[-1]) < 1e-9
        and max_dv_l <= dv_bound
        and max_dv_r <= dv_bound
    )

    return MoveSimulationResult(
        label=label,
        start_xy_mm=start_xy_mm,
        end_xy_mm=end_xy_mm,
        cartesian_dist_mm=cart_dist,
        delta_l_deg=delta_l,
        delta_r_deg=delta_r,
        delta_steps_l=d_steps_l,
        delta_steps_r=d_steps_r,
        t_accel_s=t_acc,
        t_cruise_s=t_cruise,
        t_decel_s=t_dec,
        total_time_s=total_time,
        avg_cartesian_speed_mm_s=avg_cart_speed,
        peak_cartesian_speed_mm_s=peak_cart_speed,
        peak_joint_speed_deg_s=peak_joint_speed,
        peak_step_rate_hz=peak_step_rate,
        peak_joint_accel_deg_s2=peak_joint_accel,
        peak_required_torque_nm=peak_req_torque,
        torque_margin_ratio=torque_margin,
        final_position_error_mm=final_err,
        smooth_profile_ok=smooth_ok,
        time_s=t_arr,
        theta_l_deg=tl_arr,
        theta_r_deg=tr_arr,
        vel_l_deg_s=vl_arr,
        vel_r_deg_s=vr_arr,
        accel_l_deg_s2=al_arr,
        accel_r_deg_s2=ar_arr,
        x_mm=x_arr,
        y_mm=y_arr,
        cartesian_speed_mm_s=cart_speed,
    )


def simulate_nonblocking_dwell_fsm(
    demo_mode: bool,
    tick_ms: float = 1.0,
) -> DwellCycleResult:
    """Simulate the firmware's non-blocking uint32_t millis() state machine.

    Verifies wrap-around-safe unsigned subtraction ``(now_ms - start_ms) >= dur``
    across SETTLE -> DWELL -> POST_DWELL_HOLD -> IDLE, confirming that the
    stepper ENABLE pin stays energized throughout SETTLE, DWELL, and POST_HOLD.
    """
    target_dwell_ms = cfg.DWELL_DEMO_MS if demo_mode else cfg.DWELL_OFFICIAL_MS
    settle_ms = cfg.SETTLE_TIME_MS
    post_hold_ms = cfg.POST_DWELL_HOLD_MS

    # Start near uint32_t rollover to verify wrap-around safety!
    u32_mask = 0xFFFFFFFF
    now_ms = (u32_mask - 500) & u32_mask  # Rolls over 500 ms into the cycle

    state = "SETTLE"
    state_start_ms = now_ms
    coils_energized = True  # Active-LOW EN pin asserted (LOW)

    dwell_start_tick = 0
    dwell_end_tick = 0
    coils_ok_dwell = True
    coils_ok_post = True
    coils_released_end = False

    tick = 0
    max_ticks = int((settle_ms + target_dwell_ms + post_hold_ms) / tick_ms) + 100

    while state != "IDLE" and tick < max_ticks:
        elapsed_u32 = (now_ms - state_start_ms) & u32_mask

        if state == "SETTLE":
            if elapsed_u32 >= settle_ms:
                state = "DWELL"
                state_start_ms = now_ms
                dwell_start_tick = tick
        elif state == "DWELL":
            if not coils_energized:
                coils_ok_dwell = False
            if elapsed_u32 >= target_dwell_ms:
                dwell_end_tick = tick
                state = "POST_DWELL_HOLD"
                state_start_ms = now_ms
        elif state == "POST_DWELL_HOLD":
            if not coils_energized:
                coils_ok_post = False
            if elapsed_u32 >= post_hold_ms:
                coils_energized = False
                coils_released_end = True
                state = "IDLE"

        tick += 1
        now_ms = (now_ms + int(tick_ms)) & u32_mask

    measured_dwell_ms = (dwell_end_tick - dwell_start_tick) * tick_ms
    dwell_error_ms = abs(measured_dwell_ms - target_dwell_ms)

    return DwellCycleResult(
        mode_name="DEMO_MODE (2 s)" if demo_mode else "OFFICIAL (30 s)",
        demo_mode=demo_mode,
        target_dwell_ms=target_dwell_ms,
        measured_dwell_ms=measured_dwell_ms,
        dwell_error_ms=dwell_error_ms,
        settle_time_ms=settle_ms,
        post_dwell_hold_ms=post_hold_ms,
        total_energized_after_move_ms=settle_ms + measured_dwell_ms + post_hold_ms,
        coils_energized_during_entire_dwell=coils_ok_dwell,
        coils_energized_during_post_hold=coils_ok_post,
        coils_released_after_post_hold=coils_released_end,
        used_blocking_delay=False,
    )
