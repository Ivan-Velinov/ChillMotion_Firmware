"""Thin MainWindow coordinator wiring ChillMotion widgets to StreamSession."""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QFileDialog,
    QFrame,
    QInputDialog,
    QMainWindow,
    QMessageBox,
    QScrollArea,
    QSplitter,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from chillmotion.config import WAFER_CENTER_X_MM
from chillmotion.patterns import (
    PatternResult,
    PatternType,
    generate_pattern,
    load_waypoints_csv,
    prepend_home,
    save_waypoints_csv,
    wrap_with_home,
)
from chillmotion.presets import (
    PresetStore,
    ProberConfig,
    build_controller,
    compute_config_metrics,
    default_presets,
)
from gui.transport.serial_transport import (
    MockGrblTransport,
    PySerialGrblTransport,
    list_serial_ports,
)
from gui.transport.stream_worker import MachineState, QtStreamWorker, TelemetrySnapshot
from gui.widgets import (
    ConsoleDrawer,
    OperatorPanel,
    TelemetryStrip,
    TopCommandBar,
    TuningPanel,
    WaferCanvas,
)
from gui.widgets.jog_panel import JogPanel

_REPO_ROOT = Path(__file__).resolve().parent.parent


class ProberMainWindow(QMainWindow):
    """Operator-first desktop window for the ChillMotion 5-bar wafer prober."""

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("ChillMotion Prober — Wafer Control")
        self.resize(1440, 860)

        self.preset_store = PresetStore()
        self._preset_warning: str | None = None
        try:
            self._presets = self.preset_store.load_all()
        except Exception as exc:
            self._presets = default_presets()
            self._preset_warning = (
                f"[WARN] Could not load presets from {self.preset_store.path} ({exc}); using defaults."
            )

        self.config: ProberConfig = ProberConfig()
        self.worker = QtStreamWorker(config=self.config, parent=self)
        self.session = self.worker.session
        self.mock_transport: MockGrblTransport | None = None

        self._custom_points: list[tuple[float, float]] = []
        self._current_pattern: PatternResult | None = None
        self._hardware_confirmed: bool = False
        self._latest_telemetry: TelemetrySnapshot = self.session.snapshot()

        self._build_layout()
        self._wire_signals()

        self.tuning_panel.set_preset_names(list(self._presets.keys()))
        self.tuning_panel.apply_config(self.config)
        self.operator_panel.set_default_jog_y(self.config.wafer_center_y_mm)
        self.refresh_ports()
        self._on_pattern_changed(self.operator_panel.current_pattern_name())
        self.console_drawer.set_expanded(False)
        if self._preset_warning:
            self.console_drawer.append_line(self._preset_warning)
        self._update_telemetry_ui(self._latest_telemetry, force_canvas=True)

    # -------------------------------------------------------------------------
    # LAYOUT COMPOSITION
    # -------------------------------------------------------------------------
    def _build_layout(self) -> None:
        root = QWidget(self)
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(8, 8, 8, 8)
        outer.setSpacing(8)

        # Zone A: Top Command Bar
        self.top_bar = TopCommandBar(self)
        outer.addWidget(self.top_bar)

        # Main vertical splitter: Workspace (top) + Collapsible Console Drawer (bottom)
        self.main_v_splitter = QSplitter(Qt.Orientation.Vertical)
        self.main_v_splitter.setChildrenCollapsible(False)

        self.workspace_splitter = QSplitter(Qt.Orientation.Horizontal)
        self.workspace_splitter.setChildrenCollapsible(False)

        # Zone B: Slim Left Control Rail
        self.left_tabs = QTabWidget()
        self.left_tabs.setMinimumWidth(388)
        self.left_tabs.setMaximumWidth(440)
        self.operator_panel = OperatorPanel(self)
        self.tuning_panel = TuningPanel(self)
        self.operate_scroll = self._wrap_scroll(self.operator_panel)
        self.setup_scroll = self._wrap_scroll(self.tuning_panel)
        self.left_tabs.addTab(self.operate_scroll, "Operate")
        self.left_tabs.addTab(self.setup_scroll, "Setup")
        self.jog_panel = JogPanel(self)
        self.jog_scroll = self._wrap_scroll(self.jog_panel)
        self.left_tabs.addTab(self.jog_scroll, "Jog && Macros")

        # Zone C: Primary Wafer Workspace (Telemetry Strip + Canvas)
        center = QWidget(self)
        c_lay = QVBoxLayout(center)
        c_lay.setContentsMargins(0, 0, 0, 0)
        c_lay.setSpacing(8)
        self.telemetry_strip = TelemetryStrip(self)
        self.canvas = WaferCanvas(self)
        c_lay.addWidget(self.telemetry_strip)
        c_lay.addWidget(self.canvas, stretch=1)

        self.workspace_splitter.addWidget(self.left_tabs)
        self.workspace_splitter.addWidget(center)
        self.workspace_splitter.setStretchFactor(0, 0)
        self.workspace_splitter.setStretchFactor(1, 1)
        self.workspace_splitter.setSizes([400, 1020])

        # Zone D: Collapsible Developer Console Drawer
        self.console_drawer = ConsoleDrawer(self)

        self.main_v_splitter.addWidget(self.workspace_splitter)
        self.main_v_splitter.addWidget(self.console_drawer)
        self.main_v_splitter.setStretchFactor(0, 1)
        self.main_v_splitter.setStretchFactor(1, 0)

        outer.addWidget(self.main_v_splitter, stretch=1)

    @staticmethod
    def _wrap_scroll(widget: QWidget) -> QScrollArea:
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setWidget(widget)
        return scroll

    # -------------------------------------------------------------------------
    # SIGNAL WIRING
    # -------------------------------------------------------------------------
    def _wire_signals(self) -> None:
        # Top Command Bar
        self.top_bar.dry_run_toggled.connect(self._on_dry_run_toggled)
        self.top_bar.fast_forward_toggled.connect(self._on_fast_fwd_toggled)
        self.top_bar.refresh_ports_requested.connect(lambda: self.refresh_ports(announce=True))
        self.top_bar.port_combo.about_to_show.connect(lambda: self.refresh_ports(announce=False))
        self.top_bar.connect_clicked.connect(self.connect_or_disconnect)
        self.top_bar.clear_fault_clicked.connect(self.clear_fault)
        self.top_bar.estop_clicked.connect(self.emergency_stop)

        # Operator Panel
        self.operator_panel.zero_home_clicked.connect(self.zero_home)
        self.operator_panel.go_home_clicked.connect(self.go_home)
        self.operator_panel.pattern_changed.connect(self._on_pattern_changed)
        self.operator_panel.export_gcode_clicked.connect(self._on_export_gcode)
        self.operator_panel.clear_custom_clicked.connect(self._on_clear_custom)
        self.operator_panel.load_csv_clicked.connect(self._on_load_csv)
        self.operator_panel.save_csv_clicked.connect(self._on_save_csv)
        self.operator_panel.start_clicked.connect(self.start_job)
        self.operator_panel.pause_resume_clicked.connect(self.pause_or_resume)
        self.operator_panel.stop_safely_clicked.connect(self.stop_safely)
        self.operator_panel.stop_release_clicked.connect(self.stop_and_release)
        self.operator_panel.retract_clicked.connect(self._on_retract_clicked)
        self.operator_panel.deploy_clicked.connect(self._on_deploy_clicked)
        self.operator_panel.jog_requested.connect(self._on_jog_requested)
        self.jog_panel.step_requested.connect(
            lambda dx, dy: self._on_jog_requested(dx, dy, relative=True)
        )
        self.jog_panel.wafer_center_requested.connect(self._go_to_wafer_center)
        self.jog_panel.read_settings_requested.connect(self._read_grbl_settings)
        self.jog_panel.motor_rotation_requested.connect(self._rotate_motor)

        # Tuning Panel
        self.tuning_panel.config_changed.connect(self._on_config_changed)
        self.tuning_panel.drive_train_changed.connect(self._on_drive_train_changed)
        self.tuning_panel.load_preset_requested.connect(self._on_load_preset)
        self.tuning_panel.save_preset_requested.connect(self._on_save_preset)
        self.tuning_panel.delete_preset_requested.connect(self._on_delete_preset)

        # Canvas & Console Drawer
        self.canvas.pad_clicked.connect(self.toggle_custom_pad)
        self.console_drawer.toggled.connect(self._on_console_toggled)
        self.console_drawer.raw_command_submitted.connect(self._on_raw_command)

        # Background Worker Signals
        self.worker.telemetry_updated.connect(self._on_telemetry_signal)
        self.worker.log_received.connect(self.console_drawer.append_line)
        self.worker.error_occurred.connect(lambda msg: self.console_drawer.append_line(f"[ERROR] {msg}"))
        self.worker.job_finished.connect(lambda _ok, msg: self.console_drawer.append_line(f"[STATUS] {msg}"))

    # -------------------------------------------------------------------------
    # PUBLIC OPERATOR ACTIONS (also used cleanly by tests)
    # -------------------------------------------------------------------------
    def refresh_ports(self, *, announce: bool = False) -> None:
        ports = list_serial_ports()
        self.top_bar.set_ports(ports)
        if announce:
            if ports:
                names = ", ".join(dev for dev, _ in ports)
                self.console_drawer.append_line(f"[PORTS] Found {len(ports)} port(s): {names}")
            else:
                self.console_drawer.append_line(
                    "[PORTS] No serial ports found (plug in Arduino Uno via USB and click Refresh)."
                )

    def connect_or_disconnect(self) -> None:
        if self._latest_telemetry.state not in (MachineState.DISCONNECTED, MachineState.CONNECTING):
            self.session.disconnect()
            self.mock_transport = None
            return

        if self.top_bar.is_dry_run:
            scale = 10.0 if self.top_bar.is_fast_forward else 1.0
            transport = MockGrblTransport(time_scale=scale)
            self.mock_transport = transport
            self.session.connect(transport)
            self.console_drawer.append_line(
                "[INFO] Dry-Run connected. Click Zero Home to establish origin, then Start Probing."
            )
            return

        port = self.top_bar.selected_port()
        if not port:
            QMessageBox.warning(
                self,
                "No Serial Port",
                "No serial port selected. Plug in the controller or switch to Dry-Run mode.",
            )
            return
        baud = self.top_bar.selected_baud()
        try:
            self.mock_transport = None
            self.session.connect_async(PySerialGrblTransport(port=port, baud=baud))
            self.console_drawer.append_line(f"[INFO] Connecting to {port} ({baud} baud)…")
        except Exception as exc:
            QMessageBox.critical(self, "Connection Failed", str(exc))

    def zero_home(self) -> None:
        try:
            self.operator_panel.set_just_homed_hint(True)
            self.session.set_home_g92()
        except Exception as exc:
            self.operator_panel.set_just_homed_hint(False)
            QMessageBox.warning(self, "Zero Home Failed", str(exc))

    def go_home(self) -> None:
        if not self._confirm_live_hardware():
            return
        try:
            self._sync_live_config_and_pattern()
            self.operator_panel.set_just_homed_hint(False)
            hx, hy = self.config.start_pose_xy_mm
            self.session.manual_jog_xy(hx, hy)
        except Exception as exc:
            QMessageBox.warning(self, "Go to Home Failed", str(exc))

    def start_job(self) -> None:
        if not self._confirm_live_hardware():
            return
        try:
            self.session.update_config(self.config)
            program, n_pads = self._build_current_program()
            self.session.start_program(program, total_pads=n_pads)
        except Exception as exc:
            QMessageBox.warning(self, "Cannot Start Probing", str(exc))

    def pause_or_resume(self) -> None:
        try:
            if self._latest_telemetry.state == MachineState.PAUSED:
                self.session.resume()
            else:
                self.session.pause()
        except Exception as exc:
            self.console_drawer.append_line(f"[ERR] {exc}")

    def stop_safely(self) -> None:
        self.session.stop_safely()

    def stop_and_release(self) -> None:
        try:
            self.operator_panel.set_just_homed_hint(False)
            self.session.stop_and_release()
        except Exception as exc:
            QMessageBox.warning(self, "Stop & Release Failed", str(exc))

    def emergency_stop(self) -> None:
        self.session.emergency_stop()

    def clear_fault(self) -> None:
        try:
            self.session.clear_fault()
        except Exception as exc:
            QMessageBox.warning(self, "Clear Fault Failed", str(exc))

    def toggle_custom_pad(self, x_mm: float, y_mm: float) -> None:
        pt = (round(x_mm, 4), round(y_mm, 4))
        if pt in self._custom_points:
            self._custom_points.remove(pt)
        else:
            self._custom_points.append(pt)
        self._refresh_pattern_preview()

    def toggle_console(self) -> None:
        self.console_drawer.toggle()

    @property
    def planned_pad_count(self) -> int:
        return len(self._current_pattern.waypoints) if self._current_pattern is not None else 0

    # -------------------------------------------------------------------------
    # INTERNAL HANDLERS
    # -------------------------------------------------------------------------
    def _on_dry_run_toggled(self, dry_run: bool) -> None:
        if not dry_run:
            self._hardware_confirmed = False
            self.refresh_ports()

    def _on_fast_fwd_toggled(self, enabled: bool) -> None:
        if self.mock_transport is not None:
            self.mock_transport.set_time_scale(10.0 if enabled else 1.0)

    def _on_drive_train_changed(self) -> None:
        self._hardware_confirmed = False

    def _on_config_changed(self, new_cfg: ProberConfig) -> None:
        self.config = new_cfg
        self.operator_panel.set_default_jog_y(new_cfg.wafer_center_y_mm)
        self.operator_panel.set_start_pose_mode(new_cfg.start_pose, new_cfg.wafer_center_y_mm)
        if not self.session.is_streaming:
            self.session.update_config(self.config)
        self._refresh_pattern_preview()

    def _confirm_live_hardware(self) -> bool:
        if self.top_bar.is_dry_run or self._hardware_confirmed:
            return True
        m = compute_config_metrics(self.config)
        reply = QMessageBox.warning(
            self,
            "Confirm Live Hardware Parameters",
            (
                "You are about to move LIVE hardware:\n\n"
                f"  • Drive Train  : 1/{self.config.microstepping} × {self.config.gear_ratio:g}:1 "
                f"({m.steps_per_deg:.3f} steps/deg)\n"
                f"  • Speed Scale  : {self.config.speed_scale_pct}% ({m.effective_feed_deg_min:.1f} deg/min)\n"
                f"  • Wafer / Chmb : Y = {self.config.wafer_center_y_mm:.1f} / {self.config.chamber_center_y_mm:.2f} mm\n\n"
                "Mismatching gear ratio on a 1:1 direct-drive rig causes scaled travel!\n"
                "Proceed with these settings?"
            ),
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        if reply == QMessageBox.StandardButton.Yes:
            self._hardware_confirmed = True
            return True
        return False

    def _on_pattern_changed(self, pattern_name: str) -> None:
        self.canvas.set_custom_click_enabled(pattern_name == PatternType.CUSTOM.value)
        self._refresh_pattern_preview()

    def _on_clear_custom(self) -> None:
        self._custom_points.clear()
        self._refresh_pattern_preview()
        self.console_drawer.append_line("[PATTERN] Reset custom probe path.")

    def _on_load_csv(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, "Import Custom Waypoints CSV", str(_REPO_ROOT), "CSV Files (*.csv)"
        )
        if not path:
            return
        try:
            self._custom_points = load_waypoints_csv(path)
            self._refresh_pattern_preview()
        except Exception as exc:
            QMessageBox.warning(self, "CSV Import Failed", str(exc))

    def _on_save_csv(self) -> None:
        if not self._custom_points:
            QMessageBox.information(
                self, "No Custom Pads", "Click pads on the wafer map first before exporting CSV."
            )
            return
        path, _ = QFileDialog.getSaveFileName(
            self,
            "Export Custom Waypoints CSV",
            str(_REPO_ROOT / "custom_pads.csv"),
            "CSV Files (*.csv)",
        )
        if path:
            try:
                save_waypoints_csv(path, self._custom_points)
            except OSError as exc:
                QMessageBox.warning(self, "CSV Export Failed", str(exc))

    def _refresh_pattern_preview(self) -> None:
        pat = generate_pattern(
            self.operator_panel.current_pattern_name(),
            wafer_center_y_mm=self.config.wafer_center_y_mm,
            chamber_center_y_mm=self.config.chamber_center_y_mm,
            custom_points=self._custom_points,
        )
        self._current_pattern = pat
        per_pad_s = (
            self.config.settle_time_s
            + self.config.active_dwell_s
            + self.config.post_dwell_hold_s
            + 0.45
        )
        est_s = len(pat.waypoints) * per_pad_s
        self.operator_panel.update_pattern_summary(
            pat, is_streaming=self.session.is_streaming, est_s=est_s
        )
        travel = (
            wrap_with_home(
                pat.waypoints,
                self.config.chamber_center_y_mm,
                home_xy=self.config.start_pose_xy_mm,
            )
            if pat.waypoints
            else ()
        )
        self.canvas.set_scene(
            wafer_center_y_mm=self.config.wafer_center_y_mm,
            chamber_center_y_mm=self.config.chamber_center_y_mm,
            all_grid_pads=pat.all_grid_pads,
            planned_pads=pat.waypoints,
            skipped_pads=pat.skipped_points,
            travel_path=travel,
            home_xy=self.config.start_pose_xy_mm,
        )
        self.canvas.update_pose(self._latest_telemetry, force=True)
        self.operator_panel.update_telemetry(self._latest_telemetry)

    def _sync_live_config_and_pattern(self) -> None:
        """Read current UI controls directly so Start and Export never use stale config/pattern."""
        live_cfg = self.tuning_panel.read_config()
        live_cfg.validate()
        self.config = live_cfg
        self.operator_panel.set_default_jog_y(live_cfg.wafer_center_y_mm)
        self.operator_panel.set_start_pose_mode(live_cfg.start_pose, live_cfg.wafer_center_y_mm)
        if not self.session.is_streaming:
            self.session.update_config(self.config)
        self._refresh_pattern_preview()

    def _build_current_program(self):
        self._sync_live_config_and_pattern()
        if self._current_pattern is None or not self._current_pattern.waypoints:
            raise ValueError("Selected pattern has no reachable pads.")
        ctrl = build_controller(self.config)
        run_wps = prepend_home(
            self._current_pattern.waypoints,
            ctrl.chamber_center_y_mm,
            home_xy=self.config.start_pose_xy_mm,
        )
        program = ctrl.plan_trajectory(
            run_wps,
            demo_mode=(self.config.dwell_mode == "demo"),
            include_grbl_settings=True,
            release_at_end=self.config.release_at_end,
            wafer_center_y_mm=self.config.wafer_center_y_mm,
            chamber_center_y_mm=self.config.chamber_center_y_mm,
            return_to_home=True,
        )
        return program, program.probed_waypoint_count

    def _on_export_gcode(self) -> None:
        try:
            program, _ = self._build_current_program()
        except Exception as exc:
            QMessageBox.warning(self, "G-Code Planning Failed", str(exc))
            return
        path, _ = QFileDialog.getSaveFileName(
            self,
            "Export GRBL G-Code",
            str(_REPO_ROOT / "prober_job.gcode"),
            "G-Code (*.gcode *.nc)",
        )
        if path:
            try:
                build_controller(self.config).export_gcode(program, path)
                self.console_drawer.append_line(
                    f"[EXPORT] Saved {len(program.lines)} lines to {path} "
                    f"(1/{self.config.microstepping}, {self.config.gear_ratio:g}:1, "
                    f"F={program.feed_deg_per_min:.1f}, A={self.config.accel_deg_s2:.1f}, "
                    f"start={self.config.start_pose})"
                )
            except OSError as exc:
                QMessageBox.warning(self, "G-Code Export Failed", str(exc))

    def _on_retract_clicked(self) -> None:
        try:
            self.session.manual_probe_retract()
        except Exception as exc:
            QMessageBox.warning(self, "Retract Failed", str(exc))

    def _on_deploy_clicked(self) -> None:
        try:
            self.session.manual_probe_deploy()
        except Exception as exc:
            QMessageBox.warning(self, "Deploy Failed", str(exc))

    def _on_jog_requested(self, x_mm: float, y_mm: float, *, relative: bool = False) -> None:
        if not self._confirm_live_hardware():
            return
        try:
            self.operator_panel.set_just_homed_hint(False)
            self.session.update_config(self.config)
            self.session.manual_jog_xy(x_mm, y_mm, relative=relative)
        except Exception as exc:
            QMessageBox.warning(self, "Manual Move Rejected", str(exc))

    def _rotate_motor(self, motor: str, delta_deg: float) -> None:
        if not self._confirm_live_hardware():
            return
        try:
            self.operator_panel.set_just_homed_hint(False)
            self.session.update_config(self.config)
            self.session.manual_rotate_motor(motor, delta_deg)
        except Exception as exc:
            QMessageBox.warning(self, "Motor Jog Rejected", str(exc))

    def _go_to_wafer_center(self) -> None:
        self._on_jog_requested(WAFER_CENTER_X_MM, self.config.wafer_center_y_mm)

    def _read_grbl_settings(self) -> None:
        self.console_drawer.set_expanded(True)
        self._on_raw_command("$$")

    def _on_load_preset(self, name: str) -> None:
        if name not in self._presets:
            return
        self._hardware_confirmed = False
        self.config = self._presets[name]
        self.tuning_panel.apply_config(self.config)
        self.operator_panel.set_default_jog_y(self.config.wafer_center_y_mm)
        self.operator_panel.set_start_pose_mode(self.config.start_pose, self.config.wafer_center_y_mm)
        if not self.session.is_streaming:
            self.session.update_config(self.config)
        self._refresh_pattern_preview()
        self.console_drawer.append_line(f"[PRESET] Loaded '{name}'.")

    def _on_save_preset(self) -> None:
        name, ok = QInputDialog.getText(self, "Save Profile", "Profile name:")
        if not ok or not name.strip():
            return
        try:
            clean = name.strip()
            self._presets = self.preset_store.save_preset(clean, self.config)
            self.tuning_panel.set_preset_names(list(self._presets.keys()), selected=clean)
            self.console_drawer.append_line(f"[PRESET] Saved '{clean}'.")
        except Exception as exc:
            QMessageBox.warning(self, "Save Profile Failed", str(exc))

    def _on_delete_preset(self, name: str) -> None:
        if not name:
            return
        self._presets = self.preset_store.delete_preset(name)
        self.tuning_panel.set_preset_names(list(self._presets.keys()))

    def _on_console_toggled(self, expanded: bool) -> None:
        total_h = max(400, self.main_v_splitter.height() or (self.height() - 72))
        drawer_h = ConsoleDrawer.EXPANDED_HEIGHT if expanded else ConsoleDrawer.COLLAPSED_HEIGHT
        self.main_v_splitter.setSizes([max(260, total_h - drawer_h), drawer_h])

    def _on_raw_command(self, cmd: str) -> None:
        try:
            self.session.send_raw_command(cmd)
        except Exception as exc:
            QMessageBox.warning(self, "Console Locked / Error", str(exc))

    def _on_telemetry_signal(self, _snap: TelemetrySnapshot) -> None:
        latest = self.session.snapshot()
        self._latest_telemetry = latest
        self._update_telemetry_ui(latest, force_canvas=False)

    def _update_telemetry_ui(self, snap: TelemetrySnapshot, *, force_canvas: bool) -> None:
        st = snap.state
        connected = st not in (MachineState.DISCONNECTED, MachineState.CONNECTING)
        streaming = st in (
            MachineState.MOVING,
            MachineState.SETTLING,
            MachineState.PROBING,
            MachineState.PAUSED,
            MachineState.STOPPING,
        )
        self.top_bar.update_state(snap)
        self.operator_panel.update_telemetry(snap)
        self.jog_panel.update_telemetry(snap)
        self.telemetry_strip.update_telemetry(snap, simulated=self.mock_transport is not None)
        self.console_drawer.set_input_state(connected=connected, streaming=streaming)
        self.canvas.update_pose(
            snap, force=(force_canvas or st in (MachineState.IDLE, MachineState.FAULT))
        )

    def closeEvent(self, event) -> None:  # noqa: N802
        self.session.disconnect()
        super().closeEvent(event)
