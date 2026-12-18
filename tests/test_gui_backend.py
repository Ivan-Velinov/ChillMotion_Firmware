"""Automated headless backend, safety, validator, and offscreen Qt tests for the GUI."""

from __future__ import annotations

import math
import os
from pathlib import Path
import tempfile
import time
import unittest

from chillmotion import config as fw_cfg
from chillmotion.patterns import (
    ALL_PATTERN_NAMES,
    PatternType,
    generate_pattern,
    load_waypoints_csv,
    prepend_home,
    save_waypoints_csv,
)
from chillmotion.presets import (
    PresetStore,
    ProberConfig,
    build_controller,
    compute_config_metrics,
)
from gui.transport.serial_transport import (
    GrblTransport,
    MockGrblTransport,
    filter_and_sort_serial_ports,
    parse_grbl_status,
)
from gui.transport.stream_worker import MachineState, StreamSession
from simulation.gcode_validator import audit_gcode_program


def _wait_until(predicate, timeout_s: float = 10.0, poll_s: float = 0.01) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(poll_s)
    return bool(predicate())


class TestPatternsAndPresets(unittest.TestCase):
    def test_all_seven_patterns_and_serpentine_efficiency(self) -> None:
        custom_pts = [(0.0, 204.3), (20.0, 204.3), (-20.0, 224.3)]
        counts: dict[str, int] = {}
        for name in ALL_PATTERN_NAMES:
            pts = custom_pts if name == PatternType.CUSTOM.value else None
            res = generate_pattern(
                name,
                wafer_center_y_mm=204.3,
                chamber_center_y_mm=104.3,
                custom_points=pts,
            )
            self.assertGreater(len(res.waypoints), 0, f"{name} produced no waypoints")
            self.assertEqual(len(res.skipped_points), 0, f"{name} unexpectedly skipped pads")
            counts[name] = len(res.waypoints)

        self.assertEqual(counts[PatternType.FULL_SERPENTINE.value], 657)
        self.assertEqual(counts[PatternType.FIVE_POINT_CAL.value], 5)
        self.assertEqual(counts[PatternType.NINE_POINT_CHECK.value], 9)
        self.assertEqual(counts[PatternType.CUSTOM.value], 3)

        # Verify serpentine total travel is significantly shorter than naive row-by-row raster
        serp = generate_pattern(PatternType.FULL_SERPENTINE.value).waypoints
        raster = sorted(serp, key=lambda p: (p[1], p[0]))
        serp_len = sum(math.hypot(serp[i][0] - serp[i - 1][0], serp[i][1] - serp[i - 1][1]) for i in range(1, len(serp)))
        raster_len = sum(math.hypot(raster[i][0] - raster[i - 1][0], raster[i][1] - raster[i - 1][1]) for i in range(1, len(raster)))
        self.assertLess(serp_len, raster_len * 0.7)

    def test_csv_round_trip(self) -> None:
        pts = [(0.0, 204.3), (30.0, 214.3), (-40.0, 184.3)]
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "custom.csv"
            save_waypoints_csv(p, pts)
            loaded = load_waypoints_csv(p)
        self.assertEqual(len(loaded), len(pts))
        for (ax, ay), (bx, by) in zip(pts, loaded):
            self.assertAlmostEqual(ax, bx, places=4)
            self.assertAlmostEqual(ay, by, places=4)

    def test_config_metrics_and_preset_persistence(self) -> None:
        cfg_1_1 = ProberConfig(gear_ratio=1.0, microstepping=16)
        m1 = compute_config_metrics(cfg_1_1)
        self.assertAlmostEqual(m1.steps_per_deg, 8.888889, places=4)
        self.assertTrue(m1.uno_step_limit_ok)
        self.assertFalse(m1.accuracy_spec_ok)

        cfg_6_1 = ProberConfig(gear_ratio=6.0, microstepping=16, dwell_mode="official")
        m6 = compute_config_metrics(cfg_6_1)
        self.assertAlmostEqual(m6.steps_per_deg, 53.333333, places=4)
        self.assertLessEqual(m6.worst_case_pad_error_mm, 0.25)
        self.assertTrue(m6.accuracy_spec_ok)
        self.assertEqual(m6.active_dwell_s, 30.0)

        with tempfile.TemporaryDirectory() as tmp:
            store = PresetStore(Path(tmp) / "presets.json")
            defaults = store.load_all()
            self.assertIn("Bench 1:1 Direct Drive (Demo)", defaults)
            store.save_preset("My Custom Test", cfg_6_1)
            reloaded = store.load_all()
            self.assertIn("My Custom Test", reloaded)
            self.assertEqual(reloaded["My Custom Test"], cfg_6_1)


class TestGcodeValidatorCompliance(unittest.TestCase):
    def test_gui_generated_gcode_passes_auditor_across_modes_and_layouts(self) -> None:
        cases = [
            ("demo_1_1_baseline", ProberConfig(dwell_mode="demo", gear_ratio=1.0, wafer_center_y_mm=204.3, chamber_center_y_mm=104.3), False, False),
            ("official_6_1_baseline_rel", ProberConfig(dwell_mode="official", gear_ratio=6.0, wafer_center_y_mm=204.3, chamber_center_y_mm=104.3, release_at_end=True), True, True),
            ("custom_dwell_4_1_fixed194", ProberConfig(dwell_mode="custom", custom_dwell_s=7.5, gear_ratio=4.0, wafer_center_y_mm=194.3, chamber_center_y_mm=104.3, speed_scale_pct=50), False, True),
            ("official_4_1_movable167", ProberConfig(dwell_mode="official", gear_ratio=4.0, wafer_center_y_mm=167.5, chamber_center_y_mm=79.76), False, True),
        ]
        for label, pcfg, rel_end, enforce_acc in cases:
            pat = generate_pattern(
                PatternType.FIVE_POINT_CAL.value,
                wafer_center_y_mm=pcfg.wafer_center_y_mm,
                chamber_center_y_mm=pcfg.chamber_center_y_mm,
            )
            wps = prepend_home(pat.waypoints, pcfg.chamber_center_y_mm)
            ctrl = build_controller(pcfg)
            prog = ctrl.plan_trajectory(
                wps,
                demo_mode=(pcfg.dwell_mode == "demo"),
                include_grbl_settings=True,
                release_at_end=rel_end,
                wafer_center_y_mm=pcfg.wafer_center_y_mm,
                chamber_center_y_mm=pcfg.chamber_center_y_mm,
                return_to_home=True,
            )
            audit = audit_gcode_program(
                prog,
                waypoints=wps,
                demo_mode=(pcfg.dwell_mode == "demo"),
                release_at_end=rel_end,
                wafer_center_y_mm=pcfg.wafer_center_y_mm,
                chamber_center_y_mm=pcfg.chamber_center_y_mm,
                expected_steps_per_deg=pcfg.steps_per_deg,
                expected_max_feed_deg_min=pcfg.max_speed_deg_min,
                expected_g1_feed_deg_min=pcfg.effective_feed_deg_min,
                expected_accel_deg_s2=pcfg.accel_deg_s2,
                expected_dwell_s=pcfg.active_dwell_s,
                expected_settle_s=pcfg.settle_time_s,
                expected_post_hold_s=pcfg.post_dwell_hold_s,
                enforce_accuracy_spec=enforce_acc,
                mode_label=label,
            )
            self.assertTrue(audit.all_passed, f"{label} failed audit: {audit}")
            self.assertTrue(audit.zero_midrun_eeprom_writes_ok)
            self.assertTrue(audit.all_g1_moves_retracted)
            self.assertTrue(audit.probe_retract_before_first_g1)
            self.assertTrue(audit.waypoint_probe_sequences_ok)

    def test_return_home_emits_zero_probe_deploy_or_dwell(self) -> None:
        pcfg = ProberConfig(dwell_mode="official", gear_ratio=1.0)
        pat = generate_pattern(PatternType.FIVE_POINT_CAL.value)
        wps = prepend_home(pat.waypoints, pcfg.chamber_center_y_mm)
        prog = build_controller(pcfg).plan_trajectory(wps, demo_mode=False, return_to_home=True)

        exec_lines = [raw.split(";", 1)[0].strip() for raw in prog.lines if raw.split(";", 1)[0].strip()]
        deploy_indices = [i for i, c in enumerate(exec_lines) if c == fw_cfg.PROBE_DEPLOY_CMD]
        g1_indices = [i for i, c in enumerate(exec_lines) if c.startswith("G1 ")]
        g4_indices = [i for i, c in enumerate(exec_lines) if c.startswith("G4 ")]

        # Exactly 5 probed pads (NOT 6); final return-to-home G1 moves happen AFTER last deploy & dwell
        self.assertEqual(len(deploy_indices), 5)
        self.assertEqual(len(prog.waypoint_cmd_ranges), 5)
        self.assertGreater(g1_indices[-1], deploy_indices[-1])
        self.assertGreater(g1_indices[-1], g4_indices[-1])


class TestDryRunStreamingAndSafety(unittest.TestCase):
    def test_status_parser_mpos_and_wco(self) -> None:
        s1, wco1 = parse_grbl_status("<Run|MPos:1.2000,178.8000,0.000|WCO:1.2000,-1.2000,0.000>")
        self.assertIsNotNone(s1)
        assert s1 is not None
        self.assertEqual(s1.state, "Run")
        self.assertAlmostEqual(s1.wpos_x, 0.0, places=4)
        self.assertAlmostEqual(s1.wpos_y, 180.0, places=4)
        s2, _ = parse_grbl_status("<Idle|MPos:1.2000,178.8000,0.000>", wco1)
        assert s2 is not None
        self.assertAlmostEqual(s2.wpos_x, 0.0, places=4)

        # Corrupted / non-finite status reports must never raise ValueError
        bad1, wco_bad1 = parse_grbl_status("<Idle|MPos:garbled,180.0,0.0>", wco1)
        self.assertIsNone(bad1)
        self.assertEqual(wco_bad1, wco1)
        bad2, wco_bad2 = parse_grbl_status("<Idle|MPos:nan,inf,0.0>", wco1)
        self.assertIsNone(bad2)
        self.assertEqual(wco_bad2, wco1)

    def test_serial_port_sort_keeps_all_ports_and_prioritizes_arduino(self) -> None:
        raw = [
            ("/dev/cu.Bluetooth-Incoming-Port", "n/a"),
            ("/dev/cu.debug-console", "n/a"),
            ("/dev/cu.SolixNexusANC", "n/a"),
            ("/dev/cu.usbserial-1410", "USB Serial"),
            ("/dev/cu.usbmodem1101", "Arduino Uno"),
        ]
        ordered = filter_and_sort_serial_ports(raw)
        devices = [d for d, _ in ordered]
        labels = dict(ordered)
        # All OS ports remain visible in the dropdown, with USB/Arduino adapters at the top
        self.assertEqual(len(devices), 5)
        self.assertEqual(devices[0], "/dev/cu.usbmodem1101")
        self.assertEqual(devices[1], "/dev/cu.usbserial-1410")
        self.assertEqual(devices[2], "/dev/cu.SolixNexusANC")
        self.assertIn("(system)", labels["/dev/cu.Bluetooth-Incoming-Port"])
        self.assertIn("(system)", labels["/dev/cu.debug-console"])

    def test_query_settings_on_connect_and_write_only_mismatched_eeprom(self) -> None:
        cfg_bench = ProberConfig(dwell_mode="custom", custom_dwell_s=0.5, settle_time_s=0.05, post_dwell_hold_s=0.05)

        # Case 1: Controller already matches config -> ZERO $k=v EEPROM writes across home, jog, and job!
        t_match = MockGrblTransport(time_scale=40.0)
        s_match = StreamSession(config=cfg_bench)
        s_match.connect(t_match)
        try:
            self.assertIn("$$", t_match.snapshot_internal()["tx_lines"])
            self.assertAlmostEqual(s_match.get_cached_grbl_settings()["$100"], 8.889, places=3)
            s_match.set_home_g92()
            s_match.manual_jog_xy(10.0, 204.3)
            self.assertTrue(_wait_until(lambda: s_match.snapshot().state == MachineState.IDLE, timeout_s=4.0))
            pat = generate_pattern(PatternType.FIVE_POINT_CAL.value)
            wps = prepend_home([pat.waypoints[0]], cfg_bench.chamber_center_y_mm)
            prog = build_controller(cfg_bench).plan_trajectory(wps, demo_mode=False, return_to_home=True)
            s_match.start_program(prog, total_pads=1)
            self.assertTrue(_wait_until(lambda: s_match.snapshot().state == MachineState.IDLE, timeout_s=4.0))

            eeprom_writes = [
                c for c in t_match.snapshot_internal()["tx_lines"] if c.startswith("$") and "=" in c
            ]
            self.assertEqual(eeprom_writes, [], f"Unexpected redundant EEPROM writes: {eeprom_writes}")
        finally:
            s_match.disconnect()

        # Case 2: Fresh Arduino Uno with default GRBL ($100=$101=250.0, $1=25) -> writes ONLY mismatched settings!
        t_fresh = MockGrblTransport(
            time_scale=40.0,
            initial_settings={"$1": 25.0, "$100": 250.0, "$101": 250.0},
        )
        s_fresh = StreamSession(config=cfg_bench)
        s_fresh.connect(t_fresh)
        try:
            s_fresh.set_home_g92()
            s_fresh.manual_jog_xy(10.0, 204.3)
            self.assertTrue(_wait_until(lambda: s_fresh.snapshot().state == MachineState.IDLE, timeout_s=4.0))
            tx = t_fresh.snapshot_internal()["tx_lines"]
            writes = [c for c in tx if c.startswith("$") and "=" in c]
            self.assertIn("$1=255", writes)
            self.assertIn("$100=8.889", writes)
            self.assertIn("$101=8.889", writes)
            # $110/$111/$120/$121 already matched -> must NOT be rewritten
            self.assertFalse(any(c.startswith("$110=") or c.startswith("$120=") for c in writes))
            # Verify settings were synced BEFORE first G1 jog move
            first_g1 = next(i for i, c in enumerate(tx) if c.startswith("G1 "))
            self.assertLess(tx.index("$100=8.889"), first_g1)
        finally:
            s_fresh.disconnect()

    def test_stop_safely_during_30s_dwell_surfaces_message_and_allows_estop_override(self) -> None:
        cfg_off = ProberConfig(dwell_mode="official", settle_time_s=0.05, post_dwell_hold_s=0.05)
        pat = generate_pattern(PatternType.FIVE_POINT_CAL.value)
        wps = prepend_home(pat.waypoints[:2], cfg_off.chamber_center_y_mm)
        prog = build_controller(cfg_off).plan_trajectory(wps, demo_mode=False, return_to_home=True)

        # Real-time 1.0x scale: 30 s G4 dwell cannot be interrupted by GRBL without E-STOP
        transport = MockGrblTransport(time_scale=1.0)
        session = StreamSession(config=cfg_off)
        session.connect(transport)
        try:
            session.set_home_g92()
            session.start_program(prog, total_pads=2)
            self.assertTrue(
                _wait_until(lambda: session.snapshot().state == MachineState.PROBING, timeout_s=8.0)
            )
            session.stop_safely()
            snap = session.snapshot()
            self.assertEqual(snap.state, MachineState.STOPPING)
            self.assertEqual(snap.status_message, StreamSession.STOPPING_DWELL_MSG)

            # E-STOP must still override STOPPING immediately (< 0.25 s) during the 30 s dwell
            t0 = time.monotonic()
            session.emergency_stop()
            self.assertLess(time.monotonic() - t0, 0.25)
            self.assertEqual(session.snapshot().state, MachineState.FAULT)
            self.assertTrue(session.snapshot().requires_rehome)
        finally:
            session.disconnect()

        # Verify Stop Safely during dwell completes cleanly once dwell expires (fast-forwarded)
        t_fast = MockGrblTransport(time_scale=15.0)
        s_fast = StreamSession(config=cfg_off)
        s_fast.connect(t_fast)
        try:
            s_fast.set_home_g92()
            s_fast.start_program(prog, total_pads=2)
            self.assertTrue(
                _wait_until(lambda: s_fast.snapshot().state == MachineState.PROBING, timeout_s=4.0)
            )
            s_fast.stop_safely()
            self.assertEqual(s_fast.snapshot().state, MachineState.STOPPING)
            self.assertTrue(
                _wait_until(lambda: s_fast.snapshot().state == MachineState.IDLE, timeout_s=6.0)
            )
            self.assertFalse(s_fast.snapshot().probe_deployed)
            # Only pad 1 was probed before safe return home (pad 2 aborted)
            self.assertLess(len(s_fast.snapshot().completed_pads), 2)
        finally:
            s_fast.disconnect()

    def test_unhomed_deploy_blocked_and_raw_console_deploy_synced_before_jog(self) -> None:
        transport = MockGrblTransport(time_scale=40.0)
        session = StreamSession()
        session.connect(transport)
        try:
            # Unhomed deploy must be rejected
            with self.assertRaises(RuntimeError):
                session.manual_probe_deploy()

            session.set_home_g92()
            # Deploy via raw console -> session state must mirror it AND manual jog must retract before G1
            session.send_raw_command(fw_cfg.PROBE_DEPLOY_CMD)
            self.assertTrue(session.snapshot().probe_deployed)
            session.manual_jog_xy(15.0, 204.3)
            self.assertTrue(_wait_until(lambda: session.snapshot().state == MachineState.IDLE, timeout_s=4.0))
            tx = transport.snapshot_internal()["tx_lines"]
            deploy_idx = tx.index(fw_cfg.PROBE_DEPLOY_CMD)
            retract_idx = tx.index(fw_cfg.PROBE_RETRACT_CMD, deploy_idx + 1)
            first_g1 = next(i for i, c in enumerate(tx) if c.startswith("G1 "))
            self.assertLess(retract_idx, first_g1)
        finally:
            session.disconnect()

    def test_serial_disconnect_transitions_cleanly_to_fault(self) -> None:
        class _DroppingTransport(GrblTransport):
            def __init__(self) -> None:
                super().__init__()
                self._open = False
                self._dropped = False

            @property
            def is_open(self) -> bool:
                return self._open

            def open(self) -> None:
                self._open = True

            def close(self) -> None:
                self._open = False

            def write_line(self, cmd: str) -> None:
                if self._dropped:
                    raise OSError("USB serial cable unplugged")

            def write_realtime(self, rt_byte: bytes) -> None:
                if self._dropped:
                    raise OSError("USB serial cable unplugged")

            def read_line(self, timeout_s: float = 0.02) -> str | None:
                if self._dropped:
                    raise OSError("USB serial cable unplugged")
                time.sleep(timeout_s)
                return None

        drop_t = _DroppingTransport()
        errors: list[str] = []
        session = StreamSession(on_error=errors.append)
        session.connect(drop_t)
        try:
            drop_t._dropped = True
            self.assertTrue(
                _wait_until(lambda: session.snapshot().state == MachineState.FAULT, timeout_s=2.0)
            )
            self.assertTrue(session.snapshot().requires_rehome)
            self.assertEqual(len(errors), 1)
        finally:
            session.disconnect()

    def test_lifecycle_pause_resume_and_raw_console_lock(self) -> None:
        cfg_fast = ProberConfig(dwell_mode="custom", custom_dwell_s=1.0, settle_time_s=0.1, post_dwell_hold_s=0.1)
        pat = generate_pattern(PatternType.FIVE_POINT_CAL.value)
        wps = prepend_home(pat.waypoints[:2], cfg_fast.chamber_center_y_mm)
        ctrl = build_controller(cfg_fast)
        prog = ctrl.plan_trajectory(wps, demo_mode=False, return_to_home=True)

        transport = MockGrblTransport(time_scale=25.0)
        session = StreamSession(config=cfg_fast)
        session.connect(transport)
        try:
            # Fresh connect must enforce Set Home (G92) before Start or Jog
            with self.assertRaises(RuntimeError):
                session.start_program(prog, total_pads=2)
            with self.assertRaises(RuntimeError):
                session.manual_jog_xy(10.0, 204.3)

            session.set_home_g92()
            # Out-of-bounds manual jog must raise ValueError cleanly without leaving IDLE
            with self.assertRaises(ValueError):
                session.manual_jog_xy(400.0, 400.0)
            self.assertEqual(session.snapshot().state, MachineState.IDLE)

            session.start_program(prog, total_pads=2)

            # Wait until inside probing dwell
            self.assertTrue(
                _wait_until(lambda: session.snapshot().state in (MachineState.MOVING, MachineState.PROBING), timeout_s=3.0)
            )
            # Raw console must be strictly locked while streaming
            with self.assertRaises(RuntimeError):
                session.send_raw_command("?")

            # Immediate Pause (!) without waiting for ok
            session.pause()
            self.assertEqual(session.snapshot().state, MachineState.PAUSED)
            self.assertIn(b"!", transport.snapshot_internal()["tx_realtime"])

            # Resume (~) and verify full completion via Idle planner sync
            session.resume()
            self.assertTrue(_wait_until(lambda: session.snapshot().state == MachineState.IDLE, timeout_s=8.0))
            snap = session.snapshot()
            self.assertEqual(len(snap.completed_pads), 2)
        finally:
            session.disconnect()

    def test_immediate_estop_mid_30s_dwell_and_rehome_guard(self) -> None:
        cfg_off = ProberConfig(dwell_mode="official", settle_time_s=0.05, post_dwell_hold_s=0.05)
        pat = generate_pattern(PatternType.FIVE_POINT_CAL.value)
        wps = prepend_home([pat.waypoints[0]], cfg_off.chamber_center_y_mm)
        ctrl = build_controller(cfg_off)
        prog = ctrl.plan_trajectory(wps, demo_mode=False, return_to_home=True)

        # Real-time 1.0x scale so G4 P30.00 takes 30 real seconds if not interrupted!
        transport = MockGrblTransport(time_scale=1.0)
        session = StreamSession(config=cfg_off)
        session.connect(transport)
        try:
            session.set_home_g92()
            session.start_program(prog, total_pads=1)

            # Wait until probe dwell starts (G4 P30.00 is running in MockGrblTransport)
            self.assertTrue(
                _wait_until(lambda: session.snapshot().state == MachineState.PROBING, timeout_s=8.0)
            )

            t0 = time.monotonic()
            session.emergency_stop()
            dt = time.monotonic() - t0
            self.assertLess(dt, 0.25, "E-Stop must return immediately without waiting for G4 ok!")
            self.assertEqual(session.snapshot().state, MachineState.FAULT)
            self.assertTrue(session.snapshot().requires_rehome)
            self.assertIn(b"\x18", transport.snapshot_internal()["tx_realtime"])

            # Clear fault -> IDLE, but re-home guard MUST still block Start and Manual Jog!
            session.clear_fault()
            self.assertEqual(session.snapshot().state, MachineState.IDLE)
            self.assertTrue(session.snapshot().requires_rehome)
            with self.assertRaises(RuntimeError):
                session.start_program(prog, total_pads=1)
            with self.assertRaises(RuntimeError):
                session.manual_jog_xy(10.0, 204.3)

            # Re-homing with Set Home (G92) clears the guard
            session.set_home_g92()
            self.assertFalse(session.snapshot().requires_rehome)
        finally:
            session.disconnect()

    def test_manual_jog_auto_retracts_and_stop_safely(self) -> None:
        cfg_fast = ProberConfig(dwell_mode="custom", custom_dwell_s=2.0, settle_time_s=0.1, post_dwell_hold_s=0.1)
        transport = MockGrblTransport(time_scale=40.0)
        session = StreamSession(config=cfg_fast)
        session.connect(transport)
        try:
            session.set_home_g92()
            # Deploy probe manually, then command XY jog -> M3 S0 MUST precede G1!
            session.manual_probe_deploy()
            self.assertTrue(session.snapshot().probe_deployed)
            session.manual_jog_xy(20.0, 204.3)
            self.assertTrue(_wait_until(lambda: session.snapshot().state == MachineState.IDLE, timeout_s=4.0))

            tx = transport.snapshot_internal()["tx_lines"]
            deploy_idx = tx.index(fw_cfg.PROBE_DEPLOY_CMD)
            retract_after_deploy = tx.index(fw_cfg.PROBE_RETRACT_CMD, deploy_idx + 1)
            first_g1 = next(i for i, cmd in enumerate(tx) if cmd.startswith("G1 "))
            self.assertLess(retract_after_deploy, first_g1)

            # Now test Stop Safely mid-job
            pat = generate_pattern(PatternType.DEMO_SHOWCASE.value)
            wps = prepend_home(pat.waypoints, cfg_fast.chamber_center_y_mm)
            prog = build_controller(cfg_fast).plan_trajectory(wps, demo_mode=False, return_to_home=True)
            session.start_program(prog, total_pads=len(pat.waypoints))
            self.assertTrue(_wait_until(lambda: session.snapshot().state in (MachineState.MOVING, MachineState.PROBING), timeout_s=3.0))
            session.stop_safely()
            self.assertTrue(_wait_until(lambda: session.snapshot().state == MachineState.IDLE, timeout_s=5.0))
            self.assertFalse(session.snapshot().probe_deployed)
        finally:
            session.disconnect()

    def test_stop_and_release_clears_gcode_and_deenergizes_coils(self) -> None:
        transport = MockGrblTransport(time_scale=1.0)
        cfg_official = ProberConfig(dwell_mode="official", settle_time_s=0.05, post_dwell_hold_s=0.05)
        session = StreamSession(config=cfg_official)
        session.connect(transport)
        try:
            session.set_home_g92()
            self.assertTrue(session.snapshot().coils_locked)
            pat = generate_pattern(PatternType.FIVE_POINT_CAL.value)
            wps = prepend_home(pat.waypoints, cfg_official.chamber_center_y_mm)
            prog = build_controller(cfg_official).plan_trajectory(wps, demo_mode=False, return_to_home=True)
            session.start_program(prog, total_pads=len(pat.waypoints))
            self.assertTrue(
                _wait_until(
                    lambda: session.snapshot().state in (MachineState.MOVING, MachineState.PROBING),
                    timeout_s=3.0,
                )
            )

            session.stop_and_release()
            snap = session.snapshot()
            internal = transport.snapshot_internal()
            self.assertEqual(snap.state, MachineState.IDLE)
            self.assertFalse(snap.coils_locked)
            self.assertFalse(snap.is_homed)
            self.assertTrue(snap.requires_rehome)
            self.assertEqual(internal["planner_depth"], 0)
            self.assertFalse(internal["coils_locked"])
            self.assertIn(b"\x18", internal["tx_realtime"])
            self.assertIn(f"$1={fw_cfg.GRBL_POST_HOLD_IDLE_MS}", internal["tx_lines"])

            # Next Zero Home re-enables holding torque ($1=255)
            session.set_home_g92()
            self.assertTrue(session.snapshot().coils_locked)
            self.assertTrue(transport.snapshot_internal()["coils_locked"])
        finally:
            session.disconnect()

    def test_wafer_center_start_pose_homes_and_returns_to_center(self) -> None:
        transport = MockGrblTransport(time_scale=40.0)
        cfg_wc = ProberConfig(
            start_pose="wafer_center",
            dwell_mode="custom",
            custom_dwell_s=0.2,
            settle_time_s=0.05,
            post_dwell_hold_s=0.05,
        )
        session = StreamSession(config=cfg_wc)
        session.connect(transport)
        try:
            session.set_home_g92()
            snap = session.snapshot()
            self.assertAlmostEqual(snap.x_mm, 0.0, places=2)
            self.assertAlmostEqual(snap.y_mm, cfg_wc.wafer_center_y_mm, places=2)
            # IK angles at wafer center (0, 204.3) are ~13.79 deg / ~166.21 deg
            self.assertAlmostEqual(snap.theta_l_deg, 13.7899, places=2)
            self.assertAlmostEqual(snap.theta_r_deg, 166.2101, places=2)

            wps = prepend_home(
                [(100.0, cfg_wc.wafer_center_y_mm)],
                cfg_wc.chamber_center_y_mm,
                home_xy=cfg_wc.start_pose_xy_mm,
            )
            prog = build_controller(cfg_wc).plan_trajectory(wps, demo_mode=False, return_to_home=True)
            session.start_program(prog, total_pads=1)
            self.assertTrue(_wait_until(lambda: session.snapshot().state == MachineState.IDLE, timeout_s=5.0))
            end_snap = session.snapshot()
            self.assertAlmostEqual(end_snap.x_mm, 0.0, places=1)
            self.assertAlmostEqual(end_snap.y_mm, cfg_wc.wafer_center_y_mm, places=1)
        finally:
            session.disconnect()

    def test_real_grbl_mpos_zero_without_wco_keeps_valid_arm_pose(self) -> None:
        # Simulate real Arduino Uno GRBL 1.1 ($10=1) booting at MPos=(0,0) and sending
        # status reports without |WCO:... immediately after Zero Home (G92).
        transport = MockGrblTransport(time_scale=10.0)
        session = StreamSession(config=ProberConfig(start_pose="base_bar"))
        session.connect(transport)
        try:
            # Force mock MPos to (0, 0) like a freshly booted real Arduino Uno
            with transport._lock:
                transport._mpos_x = 0.0
                transport._mpos_y = 0.0
            st_boot, _ = parse_grbl_status("<Idle|MPos:0.000,0.000,0.000|FS:0,0>", (0.0, 0.0))
            assert st_boot is not None
            with session._lock:
                session._apply_status_report_locked(st_boot)

            session.set_home_g92()

            # Now feed a status packet WITHOUT |WCO:... (just MPos:0,0)
            with session._lock:
                wco_cached = session._wco
            st_no_wco, _ = parse_grbl_status("<Idle|MPos:0.000,0.000,0.000|FS:0,0>", wco_cached)
            assert st_no_wco is not None
            with session._lock:
                session._apply_status_report_locked(st_no_wco)

            snap = session.snapshot()
            self.assertAlmostEqual(snap.theta_l_deg, 0.0, places=2)
            self.assertAlmostEqual(snap.theta_r_deg, 180.0, places=2)
            self.assertGreater(snap.y_mm, 100.0)
            self.assertAlmostEqual(snap.y_mm, fw_cfg.HOME_END_EFFECTOR_Y_MM, places=1)
        finally:
            session.disconnect()

    def test_pyserial_transport_reassembles_fragmented_ok_and_status_lines(self) -> None:
        from gui.transport.serial_transport import PySerialGrblTransport

        class _ChunkedFakeSerial:
            def __init__(self, chunks: list[bytes]) -> None:
                self._chunks = list(chunks)
                self.is_open = True
                self.timeout = 0.02

            @property
            def in_waiting(self) -> int:
                return len(self._chunks[0]) if self._chunks else 0

            def read(self, n: int = 1) -> bytes:
                if not self._chunks:
                    return b""
                head = self._chunks.pop(0)
                if len(head) <= n:
                    return head
                self._chunks.insert(0, head[n:])
                return head[:n]

        t = PySerialGrblTransport(port="/dev/null")
        t._ser = _ChunkedFakeSerial(
            [
                b"o",
                b"k\r\n<Idle|MPos:29.250,",
                b"-41.624,0.000|FS:0,0>\r\n$131",
                b"=200.000\r\n",
            ]
        )
        self.assertEqual(t.read_line(timeout_s=0.05), "ok")
        self.assertEqual(t.read_line(timeout_s=0.05), "<Idle|MPos:29.250,-41.624,0.000|FS:0,0>")
        self.assertEqual(t.read_line(timeout_s=0.05), "$131=200.000")
        self.assertIsNone(t.read_line(timeout_s=0.01))


class TestOffscreenQtWindow(unittest.TestCase):
    def test_offscreen_mainwindow_defaults_polish_zero_clipping_and_workflow(self) -> None:
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        import re
        from PySide6.QtCore import QLocale
        from PySide6.QtWidgets import QApplication, QGroupBox, QPushButton
        from gui.main_window import ProberMainWindow
        from gui.theme import apply_app_theme

        QLocale.setDefault(QLocale.c())
        app = QApplication.instance() or QApplication([])
        apply_app_theme(app)
        win = ProberMainWindow()
        try:
            # 1. Zero unescaped single '&' mnemonic bugs in tabs, group boxes, or buttons
            single_amp = re.compile(r"(?<!&)&(?!&)")
            for idx in range(win.left_tabs.count()):
                tab_txt = win.left_tabs.tabText(idx)
                self.assertIsNone(single_amp.search(tab_txt), f"Unescaped '&' in tab: {tab_txt!r}")
            for gb in win.findChildren(QGroupBox):
                self.assertIsNone(single_amp.search(gb.title()), f"Unescaped '&' in QGroupBox: {gb.title()!r}")
            for btn in win.findChildren(QPushButton):
                self.assertIsNone(single_amp.search(btn.text()), f"Unescaped '&' in QPushButton: {btn.text()!r}")

            # 2. Zero raw GRBL protocol jargon on primary Operate buttons
            raw_jargon = ("G92", "M3 S0", "M3 S90", "$110", "$120", "$1=255", "(!)", "(~)", "$X")
            for btn in win.operator_panel.findChildren(QPushButton):
                for token in raw_jargon:
                    self.assertNotIn(token, btn.text(), f"Raw GRBL jargon {token!r} in Operate button {btn.text()!r}")
            for btn in win.top_bar.findChildren(QPushButton):
                for token in raw_jargon:
                    self.assertNotIn(token, btn.text(), f"Raw GRBL jargon {token!r} in TopBar button {btn.text()!r}")

            # 3. Honest initial Disconnected state, C-locale decimals, and hidden console input
            self.assertTrue(win.top_bar.is_dry_run)
            self.assertAlmostEqual(win.config.gear_ratio, 1.0, places=6)
            self.assertEqual(win.telemetry_strip.xy_lbl.text(), "—")
            self.assertEqual(win.telemetry_strip.angles_lbl.text(), "—")
            self.assertEqual(win.telemetry_strip.gamma_lbl.text(), "—")
            self.assertEqual(win.telemetry_strip.hw_state_lbl.text(), "Offline")
            self.assertFalse(win.operator_panel.start_btn.isEnabled())
            self.assertFalse(win.operator_panel.custom_tools_widget.isVisible())
            self.assertFalse(win.console_drawer.is_expanded)
            self.assertFalse(win.console_drawer.raw_cmd_edit.isVisible())
            self.assertIn(".", win.operator_panel.jog_y_spin.text())
            self.assertNotIn(",", win.operator_panel.jog_y_spin.text())

            # 4. Zero horizontal or vertical clipping at BOTH 1366x768 and 1440x860 across both tabs
            win.show()
            for w_px, h_px in ((1366, 768), (1440, 860)):
                win.resize(w_px, h_px)
                app.processEvents()
                # Top bar fits cleanly without horizontal overflow
                self.assertLessEqual(
                    win.top_bar.minimumSizeHint().width(),
                    win.top_bar.width(),
                    f"Top bar overflows horizontally at {w_px}x{h_px}",
                )
                # Operate tab fits inside viewport with zero horizontal/vertical clipping
                win.left_tabs.setCurrentIndex(0)
                app.processEvents()
                op_vp = win.operate_scroll.viewport().size()
                op_hint = win.operator_panel.sizeHint()
                self.assertLessEqual(
                    op_hint.width(),
                    op_vp.width(),
                    f"Operate tab clips horizontally at {w_px}x{h_px}: {op_hint.width()} > {op_vp.width()}",
                )
                self.assertLessEqual(
                    op_hint.height(),
                    op_vp.height(),
                    f"Operate tab overflows vertically at {w_px}x{h_px}: {op_hint.height()} > {op_vp.height()}",
                )
                # Setup tab fits inside viewport with zero horizontal/vertical clipping
                win.left_tabs.setCurrentIndex(1)
                app.processEvents()
                su_vp = win.setup_scroll.viewport().size()
                su_hint = win.tuning_panel.sizeHint()
                self.assertLessEqual(
                    su_hint.width(),
                    su_vp.width(),
                    f"Setup tab clips horizontally at {w_px}x{h_px}: {su_hint.width()} > {su_vp.width()}",
                )
                self.assertLessEqual(
                    su_hint.height(),
                    su_vp.height(),
                    f"Setup tab overflows vertically at {w_px}x{h_px}: {su_hint.height()} > {su_vp.height()}",
                )

            win.left_tabs.setCurrentIndex(0)
            app.processEvents()

            # 5. Top bar vertical height stays fixed across Dry-Run <-> Live Hardware toggle
            h_dry = win.top_bar.height()
            win.top_bar.live_hw_btn.setChecked(True)
            app.processEvents()
            self.assertEqual(win.top_bar.mode_stack.currentIndex(), 1)
            self.assertEqual(win.top_bar.height(), h_dry)

            # Port dropdown emits about_to_show on popup and auto-selects newly plugged-in Arduino
            rescan_hits: list[int] = []
            win.top_bar.port_combo.about_to_show.connect(lambda: rescan_hits.append(1))
            win.top_bar.set_ports([("/dev/cu.Bluetooth-Incoming-Port", "/dev/cu.Bluetooth-Incoming-Port (system)")])
            self.assertEqual(win.top_bar.selected_port(), "/dev/cu.Bluetooth-Incoming-Port")
            win.top_bar.set_ports(
                [
                    ("/dev/cu.usbmodem1101", "/dev/cu.usbmodem1101 — Arduino Uno"),
                    ("/dev/cu.Bluetooth-Incoming-Port", "/dev/cu.Bluetooth-Incoming-Port (system)"),
                ]
            )
            self.assertEqual(win.top_bar.selected_port(), "/dev/cu.usbmodem1101")
            win.top_bar.port_combo.showPopup()
            app.processEvents()
            win.top_bar.port_combo.hidePopup()
            self.assertEqual(len(rescan_hits), 1)

            win.top_bar.dry_run_btn.setChecked(True)
            app.processEvents()
            self.assertEqual(win.top_bar.height(), h_dry)

            # 6. Console drawer expands & collapses cleanly (hiding raw input when collapsed)
            h_collapsed = win.console_drawer.height()
            win.toggle_console()
            app.processEvents()
            self.assertTrue(win.console_drawer.is_expanded)
            self.assertTrue(win.console_drawer.raw_cmd_edit.isVisible())
            self.assertGreater(win.console_drawer.maximumHeight(), h_collapsed)
            win.toggle_console()
            app.processEvents()
            self.assertFalse(win.console_drawer.is_expanded)
            self.assertFalse(win.console_drawer.raw_cmd_edit.isVisible())
            self.assertEqual(win.console_drawer.maximumHeight(), win.console_drawer.COLLAPSED_HEIGHT)

            # 7. Slider <-> spinbox sync without feedback loop + live health summary update
            win.tuning_panel.speed_slider.setValue(1200)
            app.processEvents()
            self.assertAlmostEqual(win.tuning_panel.speed_spin.value(), 1200.0, places=3)
            self.assertAlmostEqual(win.config.max_speed_deg_min, 1200.0, places=3)

            # 8. Incremental canvas updates reuse artists + streamlined 5-item legend below axes
            arm_id = win.canvas.arm_artist_id
            snap = win.session.snapshot()
            self.assertTrue(win.canvas.update_pose(snap, force=True))
            self.assertEqual(win.canvas.arm_artist_id, arm_id)
            self.assertEqual(win.canvas.legend_item_count, 5)
            self.assertTrue(win.canvas.legend_is_below_axes(), "Legend must sit below plot axes!")

            # 9. Custom pattern click-to-toggle pad & Connect -> Zero Home -> Start workflow
            win.operator_panel.set_pattern_name(PatternType.CUSTOM.value)
            app.processEvents()
            self.assertTrue(win.operator_panel.custom_tools_widget.isVisible())
            win.toggle_custom_pad(0.0, 204.3)
            self.assertEqual(win.planned_pad_count, 1)
            win.toggle_custom_pad(0.0, 204.3)
            self.assertEqual(win.planned_pad_count, 0)

            win.operator_panel.set_pattern_name(PatternType.FIVE_POINT_CAL.value)
            win.connect_or_disconnect()
            app.processEvents()
            self.assertTrue(win.operator_panel.zero_home_btn.isEnabled())
            self.assertFalse(win.operator_panel.start_btn.isEnabled())   # Must Zero Home first!
            self.assertFalse(win.operator_panel.deploy_btn.isEnabled())  # Must Zero Home before deploy!
            self.assertEqual(win.telemetry_strip.xy_lbl.text(), "Unhomed")

            win.zero_home()
            app.processEvents()
            self.assertTrue(win.operator_panel.start_btn.isEnabled())
            self.assertTrue(win.operator_panel.deploy_btn.isEnabled())
            self.assertEqual(win.telemetry_strip.xy_lbl.text().strip(), "0.00, 137.37 mm")
            self.assertEqual(win.telemetry_strip.angles_lbl.text().strip(), "0.00° / 180.00°")
            self.assertEqual(win.telemetry_strip.hw_state_lbl.text(), "Homed · Coils Locked")
            self.assertIn("remove alignment clip", win.operator_panel.readiness_lbl.text().lower())
            self.assertIn("remove alignment straightedge/clip", win.console_drawer.log_text().lower())
        finally:
            win.close()



    def test_jog_and_macros_in_dry_run(self) -> None:
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from PySide6.QtWidgets import QApplication
        from gui.main_window import ProberMainWindow
        from gui.theme import apply_app_theme

        app = QApplication.instance() or QApplication([])
        apply_app_theme(app)
        win = ProberMainWindow()
        panel = win.jog_panel
        cartesian_buttons = (
            panel.x_minus_btn, panel.x_plus_btn, panel.y_minus_btn, panel.y_plus_btn,
        )
        motor_moves = (
            (panel.left_ccw_btn, "X-Left", 1.5, 0.0),
            (panel.left_cw_btn, "X-Right", -1.5, 0.0),
            (panel.right_ccw_btn, "Y-Left", 0.0, 1.5),
            (panel.right_cw_btn, "Y-Right", 0.0, -1.5),
        )
        motion_buttons = (*cartesian_buttons, *(button for button, *_ in motor_moves))

        def finish_move():
            self.assertTrue(_wait_until(lambda: win.session.snapshot().state == MachineState.IDLE))
            app.processEvents()
            return win.session.snapshot()

        try:
            win.resize(1366, 768)
            win.left_tabs.setCurrentWidget(win.jog_scroll)
            win.show()
            app.processEvents()
            viewport = win.jog_scroll.viewport().size()
            self.assertLessEqual(panel.sizeHint().width(), viewport.width())
            self.assertLessEqual(panel.sizeHint().height(), viewport.height())
            self.assertTrue(win.top_bar.is_dry_run)
            self.assertFalse(panel.read_settings_btn.isEnabled())
            self.assertFalse(panel.wafer_center_btn.isEnabled())
            self.assertTrue(all(not button.isEnabled() for button in motion_buttons))

            win.top_bar.fast_fwd_chk.setChecked(True)
            win.connect_or_disconnect()
            app.processEvents()
            transport = win.mock_transport
            self.assertIsInstance(transport, MockGrblTransport)
            self.assertEqual(win.telemetry_strip.xy_lbl.text(), "Unhomed")
            self.assertTrue(panel.read_settings_btn.isEnabled())
            self.assertTrue(all(not button.isEnabled() for button in cartesian_buttons))
            self.assertFalse(panel.wafer_center_btn.isEnabled())
            panel.motor_step_spin.setValue(1.5)
            for button, label, dx, dy in motor_moves:
                self.assertEqual(button.text(), label)
                self.assertTrue(button.isEnabled())
                before = transport.snapshot_internal()
                before_pose = win.session.snapshot()
                button.click()
                app.processEvents()
                self.assertTrue(all(not control.isEnabled() for control in motion_buttons))
                self.assertFalse(win.operator_panel.stop_safely_btn.isEnabled())
                self.assertFalse(win.operator_panel.pause_resume_btn.isEnabled())
                win.session.stop_safely()
                self.assertEqual(win.session.snapshot().state, MachineState.MOVING)
                pose = finish_move()
                self.assertFalse(pose.is_homed)
                after = transport.snapshot_internal()
                self.assertAlmostEqual(after["mpos"][0] - before["mpos"][0], dx)
                self.assertAlmostEqual(after["mpos"][1] - before["mpos"][1], dy)
                self.assertAlmostEqual(pose.theta_l_deg, after["mpos"][0], places=2)
                self.assertAlmostEqual(pose.theta_r_deg, after["mpos"][1], places=2)
                angles = f"{pose.theta_l_deg:.2f}° / {pose.theta_r_deg:.2f}°"
                self.assertEqual(win.telemetry_strip.angles_lbl.text(), angles)
                marker_x, marker_y = win.canvas._probe_marker.get_data()
                self.assertAlmostEqual(marker_x[0], pose.x_mm)
                self.assertAlmostEqual(marker_y[0], pose.y_mm)
                self.assertNotEqual((pose.x_mm, pose.y_mm), (before_pose.x_mm, before_pose.y_mm))
                axis, delta = ("X", dx) if dx else ("Y", dy)
                commands = after["tx_lines"][len(before["tx_lines"]):]
                self.assertEqual(commands[-2:], [
                    fw_cfg.PROBE_RETRACT_CMD, f"$J=G21 G91 {axis}{delta:.4f} F60.0",
                ])
                self.assertFalse(panel.wafer_center_btn.isEnabled())

            before_read = len(transport.snapshot_internal()["tx_lines"])
            panel.read_settings_btn.click()
            app.processEvents()
            self.assertTrue(win.console_drawer.is_expanded)
            self.assertEqual(transport.snapshot_internal()["tx_lines"][before_read:], ["$$"])
            self.assertIn("$100=", win.console_drawer.log_text())

            win.zero_home()
            app.processEvents()
            self.assertTrue(all(button.isEnabled() for button in motion_buttons))
            self.assertTrue(panel.wafer_center_btn.isEnabled())
            panel.wafer_center_btn.click()
            app.processEvents()
            self.assertFalse(panel.read_settings_btn.isEnabled())
            self.assertFalse(panel.wafer_center_btn.isEnabled())
            self.assertTrue(all(not button.isEnabled() for button in motion_buttons))
            pose = finish_move()
            self.assertAlmostEqual(pose.x_mm, fw_cfg.WAFER_CENTER_X_MM, delta=0.1)
            self.assertAlmostEqual(pose.y_mm, win.config.wafer_center_y_mm, delta=0.1)

            panel.step_spin.setValue(2.0)
            win.session.manual_probe_deploy()
            tx_start = len(transport.snapshot_internal()["tx_lines"])
            for button, dx, dy in (
                (panel.x_plus_btn, 2.0, 0.0),
                (panel.x_plus_btn, 2.0, 0.0),
                (panel.y_plus_btn, 0.0, 2.0),
                (panel.x_minus_btn, -2.0, 0.0),
                (panel.y_minus_btn, 0.0, -2.0),
            ):
                old_pose = pose
                button.click()
                pose = finish_move()
                self.assertAlmostEqual(pose.x_mm - old_pose.x_mm, dx, delta=0.1)
                self.assertAlmostEqual(pose.y_mm - old_pose.y_mm, dy, delta=0.1)

            commands = transport.snapshot_internal()["tx_lines"][tx_start:]
            first_move = next(i for i, command in enumerate(commands) if command.startswith("G1 "))
            self.assertLess(commands.index(fw_cfg.PROBE_RETRACT_CMD), first_move)
            self.assertFalse(pose.probe_deployed)

            panel.wafer_center_btn.click()
            pose = finish_move()
            self.assertAlmostEqual(pose.x_mm, fw_cfg.WAFER_CENTER_X_MM, delta=0.1)
            self.assertAlmostEqual(pose.y_mm, win.config.wafer_center_y_mm, delta=0.1)

            panel.motor_step_spin.setValue(1.5)
            win.session.manual_probe_deploy()
            for button, label, dl, dr in motor_moves:
                axis_letter = label[0]
                old_pose = pose
                tx_start = len(transport.snapshot_internal()["tx_lines"])
                button.click()
                app.processEvents()
                self.assertTrue(all(not button.isEnabled() for button in motion_buttons))
                pose = finish_move()
                self.assertAlmostEqual(pose.theta_l_deg - old_pose.theta_l_deg, dl, delta=0.01)
                self.assertAlmostEqual(pose.theta_r_deg - old_pose.theta_r_deg, dr, delta=0.01)
                commands = transport.snapshot_internal()["tx_lines"][tx_start:]
                move = next(command for command in commands if command.startswith("G1 "))
                self.assertEqual([word[0] for word in move.split()[1:]], [axis_letter, "F"])
                self.assertLess(commands.index(fw_cfg.PROBE_RETRACT_CMD), commands.index(move))
                self.assertFalse(pose.probe_deployed)

            win.session.emergency_stop()
            app.processEvents()
            self.assertTrue(all(not button.isEnabled() for button in motion_buttons))
            win.session.clear_fault()
            app.processEvents()
            self.assertTrue(all(button.isEnabled() for button, *_ in motor_moves))
            self.assertTrue(all(not button.isEnabled() for button in cartesian_buttons))
            self.assertTrue(win.session.snapshot().requires_rehome)
        finally:
            win.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
