"""Automated headless backend, safety, validator, and offscreen Qt tests for the GUI."""

from __future__ import annotations

import math
import os
from pathlib import Path
import tempfile
import time
import unittest

from firmware import gcode_config as fw_cfg
from gui.patterns import (
    ALL_PATTERN_NAMES,
    PatternType,
    generate_pattern,
    load_waypoints_csv,
    save_waypoints_csv,
    wrap_with_home,
)
from gui.presets import (
    PresetStore,
    ProberConfig,
    build_controller,
    compute_config_metrics,
)
from gui.serial_transport import MockGrblTransport, parse_grbl_status
from gui.stream_worker import MachineState, StreamSession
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
            wps = wrap_with_home(pat.waypoints, pcfg.chamber_center_y_mm)
            ctrl = build_controller(pcfg)
            prog = ctrl.plan_trajectory(
                wps,
                demo_mode=(pcfg.dwell_mode == "demo"),
                include_grbl_settings=True,
                release_at_end=rel_end,
                wafer_center_y_mm=pcfg.wafer_center_y_mm,
                chamber_center_y_mm=pcfg.chamber_center_y_mm,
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

    def test_lifecycle_pause_resume_and_raw_console_lock(self) -> None:
        cfg_fast = ProberConfig(dwell_mode="custom", custom_dwell_s=1.0, settle_time_s=0.1, post_dwell_hold_s=0.1)
        pat = generate_pattern(PatternType.FIVE_POINT_CAL.value)
        wps = wrap_with_home(pat.waypoints[:2], cfg_fast.chamber_center_y_mm)
        ctrl = build_controller(cfg_fast)
        prog = ctrl.plan_trajectory(wps, demo_mode=False)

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
        wps = wrap_with_home([pat.waypoints[0]], cfg_off.chamber_center_y_mm)
        ctrl = build_controller(cfg_off)
        prog = ctrl.plan_trajectory(wps, demo_mode=False)

        # Real-time 1.0x scale so G4 P30.00 takes 30 real seconds if not interrupted!
        transport = MockGrblTransport(time_scale=1.0)
        session = StreamSession(config=cfg_off)
        session.connect(transport)
        try:
            session.set_home_g92()
            session.start_program(prog, total_pads=1)

            # Wait until probe dwell starts (G4 P30.00 is running in MockGrblTransport)
            self.assertTrue(
                _wait_until(lambda: session.snapshot().state == MachineState.PROBING, timeout_s=5.0)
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
            wps = wrap_with_home(pat.waypoints, cfg_fast.chamber_center_y_mm)
            prog = build_controller(cfg_fast).plan_trajectory(wps, demo_mode=False)
            session.start_program(prog, total_pads=len(pat.waypoints))
            self.assertTrue(_wait_until(lambda: session.snapshot().state in (MachineState.MOVING, MachineState.PROBING), timeout_s=3.0))
            session.stop_safely()
            self.assertTrue(_wait_until(lambda: session.snapshot().state == MachineState.IDLE, timeout_s=5.0))
            self.assertFalse(session.snapshot().probe_deployed)
        finally:
            session.disconnect()


class TestOffscreenQtWindow(unittest.TestCase):
    def test_offscreen_mainwindow_defaults_polish_and_workflow(self) -> None:
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        import re
        from PySide6.QtWidgets import QApplication, QGroupBox
        from gui.prober_gui import ProberMainWindow

        app = QApplication.instance() or QApplication([])
        win = ProberMainWindow()
        try:
            # 1. Zero unescaped single '&' mnemonic bugs in tabs or group boxes
            single_amp = re.compile(r"(?<!&)&(?!&)")
            for idx in range(win.left_tabs.count()):
                tab_txt = win.left_tabs.tabText(idx)
                self.assertIsNone(single_amp.search(tab_txt), f"Unescaped '&' in tab: {tab_txt!r}")
            for gb in win.findChildren(QGroupBox):
                gb_txt = gb.title()
                self.assertIsNone(single_amp.search(gb_txt), f"Unescaped '&' in QGroupBox: {gb_txt!r}")

            # 2. Honest initial Disconnected state & safe defaults
            self.assertTrue(win.dry_run_chk.isChecked())
            self.assertAlmostEqual(win.config.gear_ratio, 1.0, places=6)
            self.assertEqual(win.telem_xy_lbl.text().strip(), "0.00, 137.37 mm")
            self.assertEqual(win.telem_angles_lbl.text().strip(), "0.00° / 180.00°")
            self.assertEqual(win.telem_coils_lbl.text(), "N/A")
            self.assertEqual(win.telem_home_lbl.text(), "N/A")
            self.assertFalse(win.start_btn.isEnabled())
            self.assertIn("Connect", win.start_btn.toolTip())
            self.assertFalse(win.custom_tools_widget.isVisible())
            self.assertFalse(win.console_log.isVisible())
            self.assertEqual(win.mode_stack.currentIndex(), 0)

            # 3. Top bar vertical height stays fixed across Dry-Run <-> Live Hardware toggle
            win.show()
            app.processEvents()
            h_dry = win.connection_bar.height()
            win.live_hw_btn.setChecked(True)
            app.processEvents()
            self.assertEqual(win.mode_stack.currentIndex(), 1)
            self.assertEqual(win.connection_bar.height(), h_dry)
            win.dry_run_chk.setChecked(True)
            app.processEvents()
            self.assertEqual(win.connection_bar.height(), h_dry)

            # 4. Console drawer expands & collapses cleanly
            h_collapsed = win.console_group.height()
            win._on_toggle_console()
            app.processEvents()
            self.assertTrue(win.console_log.isVisible())
            self.assertGreater(win.console_group.maximumHeight(), h_collapsed)
            win._on_toggle_console()
            app.processEvents()
            self.assertFalse(win.console_log.isVisible())
            self.assertEqual(win.console_group.maximumHeight(), win._CONSOLE_COLLAPSED_H)

            # 5. Slider <-> spinbox sync without feedback loop + live summary update
            win.speed_slider.setValue(1200)
            app.processEvents()
            self.assertAlmostEqual(win.speed_spin.value(), 1200.0, places=3)
            self.assertIn("1200.0", win.sum_feed_val.text())

            # 6. Incremental canvas updates reuse exact Line2D artists & legend sits below axes
            arm_l_id = id(win.canvas._arm_l_line)
            snap = win.session.snapshot()
            self.assertTrue(win.canvas.update_pose(snap, force=True))
            self.assertEqual(id(win.canvas._arm_l_line), arm_l_id)
            win.canvas.draw()
            renderer = win.canvas.fig.canvas.get_renderer()
            leg_bbox = win.canvas._legend.get_window_extent(renderer)
            ax_bbox = win.canvas.ax.get_window_extent(renderer)
            self.assertLessEqual(leg_bbox.y1, ax_bbox.y0 + 1.0, "Legend must sit below plot axes!")

            # 7. Custom pattern click-to-toggle pad & Connect -> Set Home (G92) -> Start workflow
            win.pattern_combo.setCurrentText(PatternType.CUSTOM.value)
            app.processEvents()
            self.assertTrue(win.custom_tools_widget.isVisible())
            win._on_canvas_pad_clicked(0.0, 204.3)
            self.assertEqual(len(win._current_pattern.waypoints), 1)
            win._on_canvas_pad_clicked(0.0, 204.3)
            self.assertEqual(len(win._current_pattern.waypoints), 0)

            win.pattern_combo.setCurrentText(PatternType.FIVE_POINT_CAL.value)
            win._on_connect_clicked()
            app.processEvents()
            self.assertTrue(win.set_home_btn.isEnabled())
            self.assertFalse(win.start_btn.isEnabled())  # Must Set Home (G92) first!
            win._on_set_home_clicked()
            app.processEvents()
            self.assertTrue(win.start_btn.isEnabled())
            self.assertEqual(win.telem_home_lbl.text(), "HOMED (G92)")
            self.assertEqual(win.telem_coils_lbl.text(), "LOCKED ($1=255)")
            self.assertIn("remove alignment jig", win.progress_lbl.text().lower())
            self.assertIn("remove alignment straightedge/clip", win.console_log.toPlainText().lower())
        finally:
            win.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
