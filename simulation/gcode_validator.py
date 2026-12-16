"""Direct Validator for ``chillmotion.gcode`` GRBL G-Code Output.

Imports ``chillmotion.config``, ``chillmotion.gcode``, and ``chillmotion.kinematics``
directly and enforces GRBL settings sync, zero mid-run ``$1=`` EEPROM writes,
probe-retraction safety (including explicit zero-deploy return-to-home), kinematics
quantization accuracy, travel speed, step rate, and non-blocking streaming.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from typing import Sequence

from chillmotion import config as cfg
from chillmotion.gcode import (
    GcodeProgram,
    GrblGcodeController,
    GrblNonBlockingStreamer,
    ProbeSafetyError,
    build_default_waypoints,
)
from chillmotion.kinematics import (
    angle_to_steps,
    solve_fk,
    solve_ik,
    steps_to_angle,
)
from simulation.motion_profile import simulate_coordinated_move

_RE_SETTING = re.compile(r"^(\$\d+)=([+-]?\d+(?:\.\d+)?)$")
_RE_G92 = re.compile(r"^G92\s+X([+-]?\d+(?:\.\d+)?)\s+Y([+-]?\d+(?:\.\d+)?)$")
_RE_G1 = re.compile(
    r"^G1\s+X([+-]?\d+(?:\.\d+)?)\s+Y([+-]?\d+(?:\.\d+)?)\s+F([+-]?\d+(?:\.\d+)?)$"
)
_RE_G4 = re.compile(r"^G4\s+P([+-]?\d+(?:\.\d+)?)$")


@dataclass(frozen=True)
class GcodeModeAudit:
    """Parsed audit metrics for a single generated GRBL G-code program."""

    mode_name: str
    wafer_center_y_mm: float
    demo_mode: bool
    release_at_end: bool
    grbl_settings_ok: bool
    settings_mismatches: tuple[str, ...]
    zero_midrun_eeprom_writes_ok: bool
    midrun_dollar1_count: int
    end_release_ok: bool
    probe_retract_before_first_g1: bool
    all_g1_moves_retracted: bool
    waypoint_probe_sequences_ok: bool
    probe_guard_raises_on_deployed_g1: bool
    g92_error_deg: float
    g1_count: int
    g1_feedrate_ok: bool
    max_g1_fk_error_mm: float
    max_g1_quantized_error_mm: float
    step_10mm_time_s: float
    step_10mm_speed_mm_s: float
    peak_step_rate_hz: float
    dwell_sequences_checked: int
    dwell_durations_ok: bool
    holding_torque_locked_all_moves_and_dwells: bool
    streamer_commands_sent: int
    streamer_virtual_time_s: float
    all_passed: bool


def _verify_probe_guard_raises() -> bool:
    """Directly verify GrblGcodeController raises ProbeSafetyError if G1 is emitted while deployed."""
    ctrl = GrblGcodeController(demo_mode=True)
    buf: list[str] = []
    ctrl.emit_probe_deploy(buf)
    try:
        ctrl.emit_g1_move(buf, 14.0, 166.0)
    except ProbeSafetyError:
        return True
    return False


def audit_gcode_program(
    program: GcodeProgram,
    *,
    waypoints: Sequence[tuple[float, float]],
    demo_mode: bool,
    release_at_end: bool = False,
    wafer_center_y_mm: float = cfg.WAFER_CENTER_Y_MM,
    chamber_center_y_mm: float | None = None,
    expected_steps_per_deg: float | None = None,
    expected_max_feed_deg_min: float | None = None,
    expected_g1_feed_deg_min: float | None = None,
    expected_accel_deg_s2: float | None = None,
    expected_dwell_s: float | None = None,
    expected_settle_s: float | None = None,
    expected_post_hold_s: float | None = None,
    enforce_accuracy_spec: bool = True,
    mode_label: str | None = None,
) -> GcodeModeAudit:
    """Audit a generated ``GcodeProgram`` against GRBL safety, kinematics, and timing invariants."""
    retract_cmd = cfg.PROBE_RETRACT_CMD.strip()
    deploy_cmd = cfg.PROBE_DEPLOY_CMD.strip()

    exp_steps_per_deg = cfg.STEPS_PER_DEG if expected_steps_per_deg is None else float(expected_steps_per_deg)
    exp_max_feed = (
        cfg.MAX_JOINT_SPEED_DEG_S * 60.0
        if expected_max_feed_deg_min is None
        else float(expected_max_feed_deg_min)
    )
    exp_g1_feed = exp_max_feed if expected_g1_feed_deg_min is None else float(expected_g1_feed_deg_min)
    exp_accel = cfg.MAX_JOINT_ACCEL_DEG_S2 if expected_accel_deg_s2 is None else float(expected_accel_deg_s2)
    exp_settle = cfg.SETTLE_TIME_MS / 1000.0 if expected_settle_s is None else float(expected_settle_s)
    exp_dwell = (
        (cfg.DWELL_DEMO_MS if demo_mode else cfg.DWELL_OFFICIAL_MS) / 1000.0
        if expected_dwell_s is None
        else float(expected_dwell_s)
    )
    exp_post = cfg.POST_DWELL_HOLD_MS / 1000.0 if expected_post_hold_s is None else float(expected_post_hold_s)

    expected_settings = {
        "$1": float(cfg.GRBL_STEP_IDLE_LOCK),
        "$100": round(exp_steps_per_deg, 3),
        "$101": round(exp_steps_per_deg, 3),
        "$110": round(exp_max_feed, 1),
        "$111": round(exp_max_feed, 1),
        "$120": round(exp_accel, 1),
        "$121": round(exp_accel, 1),
    }

    # Strip comments/blanks into clean executable GRBL lines for exact positional checks
    exec_lines: list[str] = []
    for raw in program.lines:
        code = raw.split(";", 1)[0].strip()
        if code:
            exec_lines.append(code)

    # Locate first G1 and final motion/dwell line to define the active move/dwell loop
    g1_indices = [idx for idx, line in enumerate(exec_lines) if _RE_G1.match(line)]
    g4_indices = [idx for idx, line in enumerate(exec_lines) if _RE_G4.match(line)]
    first_g1_idx = g1_indices[0] if g1_indices else -1
    last_g1_idx = g1_indices[-1] if g1_indices else -1
    last_g4_idx = g4_indices[-1] if g4_indices else -1
    last_active_idx = max(last_g1_idx, last_g4_idx)

    parsed_initial_settings: dict[str, float] = {}
    current_lock_val: float | None = None
    g92_angles: tuple[float, float] | None = None

    g1_points: list[tuple[float, float, float]] = []
    dollar1_events: list[tuple[int, float]] = []

    probe_deployed: bool | None = None  # Unknown until explicit startup retract
    probe_retract_before_first_g1 = False
    all_g1_retracted = True
    locked_ok = True

    # Track per-waypoint action sequences after each G1 block:
    # Expected tokens: [("G4", settle), ("DEPLOY", 0), ("G4", dwell), ("RETRACT", 0), ("G4", post_hold)]
    waypoint_sequences: list[list[tuple[str, float]]] = []
    current_seq: list[tuple[str, float]] = []
    in_move_block = False

    for idx, code in enumerate(exec_lines):
        m_set = _RE_SETTING.match(code)
        if m_set:
            key = m_set.group(1)
            val = float(m_set.group(2))
            if key not in parsed_initial_settings:
                parsed_initial_settings[key] = val
            if key == "$1":
                dollar1_events.append((idx, val))
                current_lock_val = val
            continue

        m_g92 = _RE_G92.match(code)
        if m_g92:
            g92_angles = (float(m_g92.group(1)), float(m_g92.group(2)))
            continue

        if code == retract_cmd:
            probe_deployed = False
            if first_g1_idx >= 0 and idx < first_g1_idx:
                probe_retract_before_first_g1 = True
            elif in_move_block or current_seq:
                current_seq.append(("RETRACT", 0.0))
            continue

        if code == deploy_cmd:
            if in_move_block:
                in_move_block = False
            probe_deployed = True
            current_seq.append(("DEPLOY", 0.0))
            continue

        m_g1 = _RE_G1.match(code)
        if m_g1:
            if current_seq:
                waypoint_sequences.append(current_seq)
                current_seq = []
            in_move_block = True
            if current_lock_val != 255.0:
                locked_ok = False
            if probe_deployed is not False:
                all_g1_retracted = False
            g1_points.append((float(m_g1.group(1)), float(m_g1.group(2)), float(m_g1.group(3))))
            continue

        m_g4 = _RE_G4.match(code)
        if m_g4:
            in_move_block = False
            if current_lock_val != 255.0:
                locked_ok = False
            if first_g1_idx >= 0 and idx < first_g1_idx:
                continue  # Pre-start motor energize & stabilization dwell
            current_seq.append(("G4", float(m_g4.group(1))))
            continue

    trailing_seq_after_final_g1 = bool(current_seq)
    if current_seq:
        waypoint_sequences.append(current_seq)

    # 1. Check initial GRBL settings
    mismatches: list[str] = []
    for key, exp_val in expected_settings.items():
        got = parsed_initial_settings.get(key)
        if got is None or not math.isclose(got, exp_val, rel_tol=1e-6, abs_tol=1e-3):
            mismatches.append(f"{key}: got={got} expected={exp_val}")
    settings_ok = len(mismatches) == 0

    # 2. Strict zero mid-run $1= EEPROM writes check
    midrun_dollar1 = [
        (idx, val)
        for idx, val in dollar1_events
        if first_g1_idx >= 0 and last_active_idx >= 0 and first_g1_idx <= idx <= last_active_idx
    ]
    zero_midrun_ok = len(midrun_dollar1) == 0

    if release_at_end:
        end_release_ok = (
            len(dollar1_events) == 2
            and dollar1_events[0][0] < first_g1_idx
            and dollar1_events[0][1] == float(cfg.GRBL_STEP_IDLE_LOCK)
            and dollar1_events[1][0] > last_active_idx
            and dollar1_events[1][1] == float(cfg.GRBL_POST_HOLD_IDLE_MS)
        )
    else:
        end_release_ok = (
            len(dollar1_events) == 1
            and dollar1_events[0][0] < first_g1_idx
            and dollar1_events[0][1] == float(cfg.GRBL_STEP_IDLE_LOCK)
        )

    # 3. Verify G92 home pose matches solve_ik(*waypoints[0])
    ik0 = solve_ik(*waypoints[0], check_chamber=(chamber_center_y_mm is None))
    if g92_angles is None:
        g92_err = float("inf")
    else:
        g92_err = max(
            abs(g92_angles[0] - ik0.theta_l_deg),
            abs(g92_angles[1] - ik0.theta_r_deg),
        )

    # 4. Verify every G1 coordinate via simulation FK & quantization
    #    With S-curve ramping enabled, segment feedrates smoothly ramp within [f_min, exp_g1_feed].
    min_allowed_feed = min(
        exp_g1_feed,
        max(cfg.SCURVE_MIN_FEED_DEG_MIN, cfg.SCURVE_MIN_FEED_FRAC * exp_g1_feed),
    )
    feed_ok = len(g1_points) > 0 and all(
        (min_allowed_feed - 0.15) <= f <= (exp_g1_feed + 0.15) for _, _, f in g1_points
    )

    max_fk_err = 0.0
    max_q_err = 0.0
    for (gx, gy, _), frame in zip(g1_points, program.frames[1:]):
        fk_emitted = solve_fk(gx, gy)
        fk_err = math.hypot(fk_emitted.x_mm - frame.x_mm, fk_emitted.y_mm - frame.y_mm)
        max_fk_err = max(max_fk_err, fk_err)

        sl = angle_to_steps(gx, cfg.IK_HOME_ANGLE_LEFT_DEG, exp_steps_per_deg)
        sr = angle_to_steps(gy, cfg.IK_HOME_ANGLE_RIGHT_DEG, exp_steps_per_deg)
        fk_q = solve_fk(
            steps_to_angle(sl, cfg.IK_HOME_ANGLE_LEFT_DEG, exp_steps_per_deg),
            steps_to_angle(sr, cfg.IK_HOME_ANGLE_RIGHT_DEG, exp_steps_per_deg),
        )
        q_err = math.hypot(fk_q.x_mm - frame.x_mm, fk_q.y_mm - frame.y_mm)
        max_q_err = max(max_q_err, q_err)

    # 5. Simulate 10 mm step move using emitted GRBL G1 feedrate and $120/$121 accel
    v_emitted_deg_s = exp_g1_feed / 60.0
    a_emitted_deg_s2 = parsed_initial_settings.get("$120", exp_accel)
    peak_step_rate_hz = (parsed_initial_settings.get("$110", exp_max_feed) / 60.0) * exp_steps_per_deg
    move_10mm = simulate_coordinated_move(
        "GRBL 10 mm Step",
        waypoints[0],
        (waypoints[0][0] + 10.0, waypoints[0][1]),
        max_joint_speed_deg_s=v_emitted_deg_s,
        max_joint_accel_deg_s2=a_emitted_deg_s2,
    )

    # 6. Verify exact per-waypoint sequence using explicit program metadata:
    #    G4 P<settle> -> PROBE_DEPLOY_CMD -> G4 P<dwell> -> PROBE_RETRACT_CMD -> G4 P<post_hold>
    #    AND enforce that an explicit return-to-home final leg performs NO probe deploy or dwell.
    returns_home = program.has_return_to_home
    expected_wp_count = program.probed_waypoint_count
    no_return_home_probe_ok = (not returns_home) or (
        not trailing_seq_after_final_g1 and probe_deployed is False
    )

    seq_ok = (
        no_return_home_probe_ok
        and len(waypoint_sequences) == expected_wp_count
        and all(
            len(seq) == 5
            and seq[0][0] == "G4"
            and math.isclose(seq[0][1], exp_settle, abs_tol=1e-2)
            and seq[1][0] == "DEPLOY"
            and seq[2][0] == "G4"
            and math.isclose(seq[2][1], exp_dwell, abs_tol=1e-2)
            and seq[3][0] == "RETRACT"
            and seq[4][0] == "G4"
            and math.isclose(seq[4][1], exp_post, abs_tol=1e-2)
            for seq in waypoint_sequences
        )
    )
    dwell_ok = seq_ok

    # 7. Verify probe-state guard raises ProbeSafetyError on deployed G1
    guard_ok = _verify_probe_guard_raises()

    # 8. Run non-blocking GrblNonBlockingStreamer dry-run
    streamer = GrblNonBlockingStreamer.from_program(program, auto_ack=True)
    virtual_t = 0.0
    while not streamer.is_done:
        streamer.poll(virtual_t)
        virtual_t = max(virtual_t + 0.001, streamer.next_ready_s)

    accuracy_ok = (not enforce_accuracy_spec) or (max_q_err <= cfg.SPEC_MAX_POS_ERROR_MM)
    passed = (
        settings_ok
        and zero_midrun_ok
        and end_release_ok
        and probe_retract_before_first_g1
        and all_g1_retracted
        and seq_ok
        and guard_ok
        and g92_err < 1e-3
        and len(g1_points) == len(program.frames) - 1
        and feed_ok
        and max_fk_err < 0.01
        and accuracy_ok
        and move_10mm.avg_cartesian_speed_mm_s >= cfg.SPEC_MIN_TRAVEL_SPEED_MM_S
        and move_10mm.total_time_s <= cfg.SPEC_MAX_10MM_MOVE_TIME_S
        and peak_step_rate_hz <= cfg.ARDUINO_UNO_GRBL_MAX_STEP_HZ
        and dwell_ok
        and locked_ok
        and streamer.is_done
        and streamer.sent_count > 0
    )

    label = mode_label or (
        f"Y={wafer_center_y_mm:.1f} "
        + ("DEMO (2 s)" if demo_mode else "OFFICIAL (30 s)")
        + (" + release-at-end" if release_at_end else "")
    )
    return GcodeModeAudit(
        mode_name=label,
        wafer_center_y_mm=wafer_center_y_mm,
        demo_mode=demo_mode,
        release_at_end=release_at_end,
        grbl_settings_ok=settings_ok,
        settings_mismatches=tuple(mismatches),
        zero_midrun_eeprom_writes_ok=zero_midrun_ok,
        midrun_dollar1_count=len(midrun_dollar1),
        end_release_ok=end_release_ok,
        probe_retract_before_first_g1=probe_retract_before_first_g1,
        all_g1_moves_retracted=all_g1_retracted,
        waypoint_probe_sequences_ok=seq_ok,
        probe_guard_raises_on_deployed_g1=guard_ok,
        g92_error_deg=g92_err,
        g1_count=len(g1_points),
        g1_feedrate_ok=feed_ok,
        max_g1_fk_error_mm=max_fk_err,
        max_g1_quantized_error_mm=max_q_err,
        step_10mm_time_s=move_10mm.total_time_s,
        step_10mm_speed_mm_s=move_10mm.avg_cartesian_speed_mm_s,
        peak_step_rate_hz=peak_step_rate_hz,
        dwell_sequences_checked=len(waypoint_sequences),
        dwell_durations_ok=dwell_ok,
        holding_torque_locked_all_moves_and_dwells=locked_ok,
        streamer_commands_sent=streamer.sent_count,
        streamer_virtual_time_s=virtual_t,
        all_passed=passed,
    )


def _audit_gcode_program(
    demo_mode: bool,
    release_at_end: bool = False,
    wafer_center_y_mm: float = cfg.WAFER_CENTER_Y_MM,
) -> GcodeModeAudit:
    waypoints = build_default_waypoints(wafer_center_y_mm=wafer_center_y_mm)
    controller = GrblGcodeController(
        demo_mode=demo_mode,
        wafer_center_y_mm=wafer_center_y_mm,
    )
    program = controller.plan_trajectory(
        waypoints,
        demo_mode=demo_mode,
        include_grbl_settings=True,
        release_at_end=release_at_end,
        wafer_center_y_mm=wafer_center_y_mm,
        return_to_home=True,
    )
    return audit_gcode_program(
        program,
        waypoints=waypoints,
        demo_mode=demo_mode,
        release_at_end=release_at_end,
        wafer_center_y_mm=wafer_center_y_mm,
        enforce_accuracy_spec=(cfg.GEAR_RATIO >= 6.0),
    )


def validate_geared_accuracy_gcode(
    gear_ratio: float = 6.0,
    wafer_center_y_mm: float = cfg.WAFER_CENTER_Y_MM,
) -> GcodeModeAudit:
    """Validate GRBL G-code with explicit gear reduction against the <= 0.25 mm spec."""
    waypoints = build_default_waypoints(wafer_center_y_mm=wafer_center_y_mm)
    controller = GrblGcodeController(
        demo_mode=False,
        wafer_center_y_mm=wafer_center_y_mm,
        gear_ratio=gear_ratio,
    )
    program = controller.plan_trajectory(
        waypoints,
        demo_mode=False,
        include_grbl_settings=True,
        release_at_end=False,
        wafer_center_y_mm=wafer_center_y_mm,
        return_to_home=True,
    )
    expected_steps_per_deg = (cfg.FULL_STEPS_PER_REV * cfg.MICROSTEPPING * gear_ratio) / 360.0
    return audit_gcode_program(
        program,
        waypoints=waypoints,
        demo_mode=False,
        release_at_end=False,
        wafer_center_y_mm=wafer_center_y_mm,
        expected_steps_per_deg=expected_steps_per_deg,
        enforce_accuracy_spec=True,
        mode_label=(
            f"Y={wafer_center_y_mm:.1f} OFFICIAL (30 s) "
            f"@ 1/{cfg.MICROSTEPPING}+{gear_ratio:g}:1"
        ),
    )


def validate_firmware_gcode_controller() -> tuple[GcodeModeAudit, ...]:
    """Validate firmware/gcode_controller.py for both Version A (204.3) & Version B (194.3)."""
    return (
        _audit_gcode_program(demo_mode=False, release_at_end=False, wafer_center_y_mm=204.3),
        _audit_gcode_program(demo_mode=True, release_at_end=False, wafer_center_y_mm=204.3),
        _audit_gcode_program(demo_mode=False, release_at_end=True, wafer_center_y_mm=204.3),
        _audit_gcode_program(demo_mode=False, release_at_end=False, wafer_center_y_mm=194.3),
        _audit_gcode_program(demo_mode=True, release_at_end=False, wafer_center_y_mm=194.3),
        _audit_gcode_program(demo_mode=False, release_at_end=True, wafer_center_y_mm=194.3),
    )
