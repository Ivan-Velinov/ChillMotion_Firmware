"""Primary operator workflow panel: Readiness/Home -> Pattern -> Run Controls -> Manual."""

from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QProgressBar,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from chillmotion import config as cfg
from chillmotion.patterns import ALL_PATTERN_NAMES, PatternResult, PatternType
from gui.theme import repolish, set_badge
from gui.transport.stream_worker import MachineState, TelemetrySnapshot


class OperatorPanel(QWidget):
    """Guided top-to-bottom operator control rail (zero GRBL jargon on primary controls)."""

    zero_home_clicked = Signal()
    go_home_clicked = Signal()
    pattern_changed = Signal(str)
    export_gcode_clicked = Signal()
    clear_custom_clicked = Signal()
    load_csv_clicked = Signal()
    save_csv_clicked = Signal()
    start_clicked = Signal()
    pause_resume_clicked = Signal()
    stop_safely_clicked = Signal()
    stop_release_clicked = Signal()
    retract_clicked = Signal()
    deploy_clicked = Signal()
    jog_requested = Signal(float, float)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._is_paused: bool = False
        self._planned_pad_count: int = 0
        self._just_homed_hint: bool = False
        self._start_pose: str = "base_bar"
        self._wafer_y_mm: float = cfg.WAFER_CENTER_Y_MM

        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(8)

        # ------------------------------------------------------------------
        # STEP 1: READINESS & ALIGNMENT CARD
        # ------------------------------------------------------------------
        self.readiness_card = QFrame()
        self.readiness_card.setObjectName("readinessCard")
        r_lay = QVBoxLayout(self.readiness_card)
        r_lay.setContentsMargins(10, 8, 10, 8)
        r_lay.setSpacing(6)

        r_hdr_row = QHBoxLayout()
        r_title = QLabel("1 · Readiness & Home")
        r_title.setObjectName("sectionTitle")
        self.home_badge = QLabel("OFFLINE")
        r_hdr_row.addWidget(r_title)
        r_hdr_row.addStretch(1)
        r_hdr_row.addWidget(self.home_badge)
        r_lay.addLayout(r_hdr_row)

        self.readiness_lbl = QLabel("Connect the controller in the top bar to begin.")
        self.readiness_lbl.setWordWrap(True)
        self.readiness_lbl.setStyleSheet("color: #cbd5e1; font-size: 8.6pt;")
        r_lay.addWidget(self.readiness_lbl)

        home_row = QHBoxLayout()
        home_row.setSpacing(6)
        self.zero_home_btn = QPushButton("Zero Home")
        self.zero_home_btn.setToolTip(
            f"Syncs GRBL home origin (G92) to stacked base-bar datum "
            f"({cfg.IK_HOME_ANGLE_LEFT_DEG:.1f}°, {cfg.IK_HOME_ANGLE_RIGHT_DEG:.1f}°). "
            "Remove alignment clip before moving."
        )
        self.go_home_btn = QPushButton("Go to Home")
        self.go_home_btn.setToolTip(
            "Retract Z-probe and move smoothly back to the configured home/start pose."
        )
        self.go_home_btn.setEnabled(False)
        home_row.addWidget(self.zero_home_btn, stretch=1)
        home_row.addWidget(self.go_home_btn, stretch=1)
        r_lay.addLayout(home_row)
        layout.addWidget(self.readiness_card)

        # ------------------------------------------------------------------
        # STEP 2: PROBING PATTERN CARD
        # ------------------------------------------------------------------
        pat_card = QFrame()
        pat_card.setObjectName("card")
        p_lay = QVBoxLayout(pat_card)
        p_lay.setContentsMargins(10, 8, 10, 8)
        p_lay.setSpacing(6)

        p_hdr = QLabel("2 · Probing Pattern")
        p_hdr.setObjectName("sectionTitle")
        p_lay.addWidget(p_hdr)

        p_row = QHBoxLayout()
        p_row.setSpacing(6)
        self.pattern_combo = QComboBox()
        self.pattern_combo.addItems(ALL_PATTERN_NAMES)
        self.pattern_combo.setCurrentText(PatternType.DEMO_SHOWCASE.value)
        self.export_gcode_btn = QPushButton("Export")
        self.export_gcode_btn.setFixedWidth(70)
        self.export_gcode_btn.setToolTip("Export planned trajectory as a standalone GRBL .gcode file.")
        p_row.addWidget(self.pattern_combo, stretch=1)
        p_row.addWidget(self.export_gcode_btn)
        p_lay.addLayout(p_row)

        self.pattern_info_lbl = QLabel("0 pads planned")
        self.pattern_info_lbl.setObjectName("mutedText")
        p_lay.addWidget(self.pattern_info_lbl)

        self.custom_tools_widget = QWidget()
        self.custom_tools_widget.setStyleSheet("background: transparent;")
        c_lay = QVBoxLayout(self.custom_tools_widget)
        c_lay.setContentsMargins(0, 2, 0, 0)
        c_lay.setSpacing(4)
        hint = QLabel("Click pads on the wafer map to toggle, or import/export CSV:")
        hint.setWordWrap(True)
        hint.setStyleSheet("color: #7dd3fc; font-size: 8.2pt;")
        c_lay.addWidget(hint)
        c_btns = QHBoxLayout()
        c_btns.setSpacing(6)
        self.clear_custom_btn = QPushButton("Reset Path")
        self.clear_custom_btn.setToolTip(
            "Clear all selected/imported pads and reset the custom probe path."
        )
        self.load_csv_btn = QPushButton("Import CSV")
        self.save_csv_btn = QPushButton("Export CSV")
        c_btns.addWidget(self.clear_custom_btn)
        c_btns.addWidget(self.load_csv_btn)
        c_btns.addWidget(self.save_csv_btn)
        c_lay.addLayout(c_btns)
        self.custom_tools_widget.setVisible(False)
        p_lay.addWidget(self.custom_tools_widget)
        layout.addWidget(pat_card)

        # ------------------------------------------------------------------
        # STEP 3: RUN JOB CARD
        # ------------------------------------------------------------------
        run_card = QFrame()
        run_card.setObjectName("card")
        j_lay = QVBoxLayout(run_card)
        j_lay.setContentsMargins(10, 8, 10, 8)
        j_lay.setSpacing(6)

        j_hdr = QLabel("3 · Run Probing")
        j_hdr.setObjectName("sectionTitle")
        j_lay.addWidget(j_hdr)

        self.start_btn = QPushButton("Start Probing")
        self.start_btn.setObjectName("startBtn")
        j_lay.addWidget(self.start_btn)

        sec_row = QHBoxLayout()
        sec_row.setSpacing(6)
        self.pause_resume_btn = QPushButton("Pause")
        self.pause_resume_btn.setToolTip("Pause motion immediately (GRBL feed hold '!').")
        self.stop_safely_btn = QPushButton("Stop && Return Home")
        self.stop_safely_btn.setToolTip(
            "Abort remaining pads, retract probe, and return safely to home datum."
        )
        sec_row.addWidget(self.pause_resume_btn, stretch=1)
        sec_row.addWidget(self.stop_safely_btn, stretch=1)
        j_lay.addLayout(sec_row)

        self.stop_release_btn = QPushButton("Stop && Release Motors")
        self.stop_release_btn.setObjectName("clearFaultBtn")
        self.stop_release_btn.setToolTip(
            f"Immediately stop motion, clear all queued G-code (0x18), and de-energize stepper coils ($1={cfg.GRBL_POST_HOLD_IDLE_MS})."
        )
        j_lay.addWidget(self.stop_release_btn)

        self.progress_bar = QProgressBar()
        self.progress_bar.setRange(0, 100)
        self.progress_bar.setValue(0)
        j_lay.addWidget(self.progress_bar)

        self.progress_lbl = QLabel("Ready: 0 pads planned")
        self.progress_lbl.setWordWrap(True)
        self.progress_lbl.setStyleSheet("color: #cbd5e1; font-size: 8.4pt;")
        j_lay.addWidget(self.progress_lbl)
        layout.addWidget(run_card)

        # ------------------------------------------------------------------
        # MANUAL CONTROL CARD (Compact)
        # ------------------------------------------------------------------
        man_card = QFrame()
        man_card.setObjectName("card")
        m_lay = QVBoxLayout(man_card)
        m_lay.setContentsMargins(10, 8, 10, 8)
        m_lay.setSpacing(6)

        m_hdr_row = QHBoxLayout()
        m_hdr = QLabel("Manual Move & Probe")
        m_hdr.setObjectName("sectionTitle")
        self.probe_badge = QLabel("OFFLINE")
        m_hdr_row.addWidget(m_hdr)
        m_hdr_row.addStretch(1)
        m_hdr_row.addWidget(self.probe_badge)
        m_lay.addLayout(m_hdr_row)

        probe_row = QHBoxLayout()
        probe_row.setSpacing(6)
        self.retract_btn = QPushButton("Retract Probe")
        self.retract_btn.setToolTip(f"Lift Z-probe clear of wafer ({cfg.PROBE_RETRACT_CMD}).")
        self.deploy_btn = QPushButton("Deploy Probe")
        self.deploy_btn.setToolTip(
            f"Lower Z-probe onto current XY location ({cfg.PROBE_DEPLOY_CMD}). Requires Zero Home."
        )
        probe_row.addWidget(self.retract_btn, stretch=1)
        probe_row.addWidget(self.deploy_btn, stretch=1)
        m_lay.addLayout(probe_row)

        jog_row = QHBoxLayout()
        jog_row.setSpacing(5)
        self.jog_x_spin = QDoubleSpinBox()
        self.jog_x_spin.setRange(-200.0, 200.0)
        self.jog_x_spin.setDecimals(2)
        self.jog_x_spin.setSuffix(" mm")
        self.jog_x_spin.setValue(0.0)

        self.jog_y_spin = QDoubleSpinBox()
        self.jog_y_spin.setRange(20.0, 420.0)
        self.jog_y_spin.setDecimals(2)
        self.jog_y_spin.setSuffix(" mm")
        self.jog_y_spin.setValue(cfg.WAFER_CENTER_Y_MM)

        self.jog_btn = QPushButton("Move")
        self.jog_btn.setFixedWidth(64)
        self.jog_btn.setToolTip("Automatically retracts probe before moving to target XY.")

        jog_row.addWidget(QLabel("X:"))
        jog_row.addWidget(self.jog_x_spin, stretch=1)
        jog_row.addWidget(QLabel("Y:"))
        jog_row.addWidget(self.jog_y_spin, stretch=1)
        jog_row.addWidget(self.jog_btn)
        m_lay.addLayout(jog_row)

        layout.addWidget(man_card)
        layout.addStretch(1)

        # Forward signals
        self.zero_home_btn.clicked.connect(self.zero_home_clicked.emit)
        self.go_home_btn.clicked.connect(self.go_home_clicked.emit)
        self.pattern_combo.currentTextChanged.connect(self._on_pattern_selected)
        self.export_gcode_btn.clicked.connect(self.export_gcode_clicked.emit)
        self.clear_custom_btn.clicked.connect(self.clear_custom_clicked.emit)
        self.load_csv_btn.clicked.connect(self.load_csv_clicked.emit)
        self.save_csv_btn.clicked.connect(self.save_csv_clicked.emit)
        self.start_btn.clicked.connect(self.start_clicked.emit)
        self.pause_resume_btn.clicked.connect(self.pause_resume_clicked.emit)
        self.stop_safely_btn.clicked.connect(self.stop_safely_clicked.emit)
        self.stop_release_btn.clicked.connect(self.stop_release_clicked.emit)
        self.retract_btn.clicked.connect(self.retract_clicked.emit)
        self.deploy_btn.clicked.connect(self.deploy_clicked.emit)
        self.jog_btn.clicked.connect(
            lambda: self.jog_requested.emit(self.jog_x_spin.value(), self.jog_y_spin.value())
        )

    def _on_pattern_selected(self, name: str) -> None:
        is_custom = name == PatternType.CUSTOM.value
        self.custom_tools_widget.setVisible(is_custom)
        self.clear_custom_btn.setEnabled(is_custom)
        self.load_csv_btn.setEnabled(is_custom)
        self.save_csv_btn.setEnabled(is_custom)
        self.pattern_changed.emit(name)

    def current_pattern_name(self) -> str:
        return self.pattern_combo.currentText()

    def set_pattern_name(self, name: str) -> None:
        self.pattern_combo.setCurrentText(name)

    def set_default_jog_y(self, wafer_y_mm: float) -> None:
        self.jog_y_spin.setValue(wafer_y_mm)

    def set_just_homed_hint(self, active: bool) -> None:
        self._just_homed_hint = active

    def set_start_pose_mode(self, start_pose: str, wafer_y_mm: float) -> None:
        self._start_pose = start_pose
        self._wafer_y_mm = float(wafer_y_mm)
        if start_pose == "wafer_center":
            self.zero_home_btn.setToolTip(
                f"Syncs GRBL home origin (G92) to wafer center (0.0, {self._wafer_y_mm:.1f} mm) "
                "in crossed-arm pose."
            )
            self.go_home_btn.setToolTip(
                f"Retract Z-probe and move smoothly to wafer center (0.0, {self._wafer_y_mm:.1f} mm)."
            )
        else:
            self.zero_home_btn.setToolTip(
                f"Syncs GRBL home origin (G92) to stacked base-bar datum "
                f"({cfg.IK_HOME_ANGLE_LEFT_DEG:.1f}°, {cfg.IK_HOME_ANGLE_RIGHT_DEG:.1f}°). "
                "Remove alignment clip before moving."
            )
            self.go_home_btn.setToolTip(
                "Retract Z-probe and move smoothly to stacked base-bar home (0.0, 137.37 mm)."
            )

    def update_pattern_summary(self, pattern: PatternResult, *, is_streaming: bool, est_s: float) -> None:
        self._planned_pad_count = len(pattern.waypoints)
        skipped_txt = f" · {len(pattern.skipped_points)} skipped" if pattern.skipped_points else ""
        est_txt = f" · ~{est_s:.0f} s est." if self._planned_pad_count > 0 else ""
        self.pattern_info_lbl.setText(f"{self._planned_pad_count} reachable pads{skipped_txt}{est_txt}")
        if not is_streaming:
            self.progress_bar.setMaximum(max(1, self._planned_pad_count))
            self.progress_bar.setValue(0)
            if not self._just_homed_hint:
                self.progress_lbl.setText(f"Ready: {self._planned_pad_count} pads planned")

    def update_telemetry(self, snap: TelemetrySnapshot) -> None:
        st = snap.state
        connecting = st == MachineState.CONNECTING
        connected = st not in (MachineState.DISCONNECTED, MachineState.CONNECTING)
        idle = st == MachineState.IDLE
        streaming = st in (
            MachineState.MOVING,
            MachineState.SETTLING,
            MachineState.PROBING,
            MachineState.PAUSED,
            MachineState.STOPPING,
        )
        ready_to_move = idle and snap.is_homed and not snap.requires_rehome

        # 1. Readiness card & Zero Home CTA
        if not connected:
            repolish(self.readiness_card, "readinessCard")
            set_badge(self.home_badge, "OFFLINE", "#1e293b", "#94a3b8", "#334155")
            self.readiness_lbl.setText(
                "Connecting to controller…" if connecting else "Step 1: Connect controller in the top bar."
            )
            self.zero_home_btn.setEnabled(False)
            repolish(self.zero_home_btn, "")
        elif st == MachineState.FAULT:
            repolish(self.readiness_card, "readinessCardFault")
            set_badge(self.home_badge, "FAULT", "#451215", "#f87171", "#b91c1c")
            self.readiness_lbl.setText(
                snap.status_message or "Fault active — click Clear Fault in the top bar, then Zero Home."
            )
            self.zero_home_btn.setEnabled(False)
            repolish(self.zero_home_btn, "")
        elif snap.requires_rehome or not snap.is_homed:
            repolish(self.readiness_card, "readinessCardWarn")
            tag = "RE-HOME REQ" if snap.requires_rehome else "UNHOMED"
            set_badge(self.home_badge, tag, "#3b240b", "#fbbf24", "#b45309")
            self.readiness_lbl.setText(
                f"Position probe at wafer center (0.0, {self._wafer_y_mm:.1f} mm), then click Zero Home."
                if self._start_pose == "wafer_center"
                else "Align both lower arms over the base bar, then click Zero Home."
            )
            self.zero_home_btn.setEnabled(idle)
            repolish(self.zero_home_btn, "warnBtn" if idle else "")
        elif ready_to_move:
            repolish(self.readiness_card, "readinessCardReady")
            set_badge(self.home_badge, "READY", "#102a1f", "#4ade80", "#166534")
            self.readiness_lbl.setText(
                "Homed — remove alignment clip before starting."
                if self._just_homed_hint
                else "Controller homed and ready to probe."
            )
            self.zero_home_btn.setEnabled(True)
            repolish(self.zero_home_btn, "")
        else:
            repolish(self.readiness_card, "readinessCard")
            set_badge(self.home_badge, st.value.upper(), "#13264d", "#93c5fd", "#1d4ed8")
            self.readiness_lbl.setText(
                snap.status_message or f"Job active ({st.value}) — monitor progress on wafer map."
            )
            self.zero_home_btn.setEnabled(False)
            repolish(self.zero_home_btn, "")

        # 2. Job controls
        self.go_home_btn.setEnabled(ready_to_move)
        self.start_btn.setEnabled(ready_to_move and self._planned_pad_count > 0)
        if not connected:
            self.start_btn.setToolTip("Connect the controller first.")
        elif st == MachineState.FAULT:
            self.start_btn.setToolTip("Clear Fault and Zero Home first.")
        elif not snap.is_homed or snap.requires_rehome:
            self.start_btn.setToolTip("Click Zero Home first to establish origin.")
        elif self._planned_pad_count == 0:
            self.start_btn.setToolTip("Select at least one reachable pad.")
        else:
            self.start_btn.setToolTip("Begin probing the selected wafer pattern.")

        self._is_paused = st == MachineState.PAUSED
        can_pause = st in (MachineState.MOVING, MachineState.SETTLING, MachineState.PROBING)
        self.pause_resume_btn.setEnabled(snap.is_homed and (can_pause or self._is_paused))
        self.pause_resume_btn.setText("Resume" if self._is_paused else "Pause")
        self.pause_resume_btn.setToolTip(
            "Resume probing cycle (GRBL cycle start '~')."
            if self._is_paused
            else "Pause motion immediately (GRBL feed hold '!')."
        )
        repolish(self.pause_resume_btn, "primaryBtn" if self._is_paused else "")

        self.stop_safely_btn.setEnabled(snap.is_homed and streaming and st != MachineState.STOPPING)
        self.stop_release_btn.setEnabled(connected)

        # 3. Progress readout
        if streaming or not connected or snap.requires_rehome:
            self._just_homed_hint = False
        if st in (MachineState.STOPPING, MachineState.CONNECTING) and snap.status_message:
            self.progress_lbl.setText(snap.status_message)
        elif snap.total_pads > 0 and (streaming or len(snap.completed_pads) > 0):
            done = len(snap.completed_pads)
            self.progress_bar.setMaximum(snap.total_pads)
            self.progress_bar.setValue(done)
            eta_txt = f"~{snap.eta_s:.0f} s left" if streaming else "complete"
            self.progress_lbl.setText(
                f"Pad {done} / {snap.total_pads} · {snap.elapsed_s:.1f} s elapsed · {eta_txt}"
            )
        elif self._just_homed_hint and ready_to_move:
            self.progress_lbl.setText("Homed — remove alignment clip before moving.")
        else:
            self.progress_bar.setMaximum(max(1, self._planned_pad_count))
            self.progress_bar.setValue(0)
            self.progress_lbl.setText(f"Ready: {self._planned_pad_count} pads planned")

        # 4. Manual probe & XY move controls
        self.retract_btn.setEnabled(idle)
        self.deploy_btn.setEnabled(ready_to_move)
        self.jog_btn.setEnabled(ready_to_move)
        if not connected:
            set_badge(self.probe_badge, "OFFLINE", "#1e293b", "#94a3b8", "#334155")
        elif snap.probe_deployed:
            set_badge(self.probe_badge, "DEPLOYED", "#3b240b", "#fbbf24", "#b45309")
        else:
            set_badge(self.probe_badge, "RETRACTED", "#113033", "#2dd4bf", "#0f766e")
