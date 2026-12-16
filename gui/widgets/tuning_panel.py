"""Compact Setup & Hardware tuning panel engineered for zero clipping at 1366x768."""

from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QRadioButton,
    QSizePolicy,
    QSlider,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from chillmotion.presets import (
    GEAR_RATIO_OPTIONS,
    LAYOUT_PRESETS,
    MICROSTEPPING_OPTIONS,
    START_POSE_OPTIONS,
    ProberConfig,
    compute_config_metrics,
)
from gui.theme import set_badge


class TuningPanel(QWidget):
    """Hardware, motion, dwell, preset management, and live spec health panel."""

    config_changed = Signal(object)       # Emits validated ProberConfig
    drive_train_changed = Signal()
    load_preset_requested = Signal(str)
    save_preset_requested = Signal()
    delete_preset_requested = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._syncing: bool = False
        self._step_mm: float = ProberConfig().step_mm

        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(7)

        # ------------------------------------------------------------------
        # 1. PROFILE BAR (Pinned at top — always visible without scrolling)
        # ------------------------------------------------------------------
        prof_card = QFrame()
        prof_card.setObjectName("card")
        prof_lay = QHBoxLayout(prof_card)
        prof_lay.setContentsMargins(8, 6, 8, 6)
        prof_lay.setSpacing(6)

        prof_lbl = QLabel("Profile:")
        prof_lbl.setObjectName("sectionTitle")
        self.preset_combo = QComboBox()
        self.preset_combo.setSizeAdjustPolicy(
            QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
        )
        self.preset_combo.setMinimumContentsLength(10)
        self.load_preset_btn = QPushButton("Load")
        self.load_preset_btn.setFixedWidth(48)
        self.save_preset_btn = QPushButton("Save")
        self.save_preset_btn.setFixedWidth(48)
        self.del_preset_btn = QPushButton("Del")
        self.del_preset_btn.setFixedWidth(40)
        self.del_preset_btn.setToolTip("Delete selected saved profile.")

        prof_lay.addWidget(prof_lbl)
        prof_lay.addWidget(self.preset_combo, stretch=1)
        prof_lay.addWidget(self.load_preset_btn)
        prof_lay.addWidget(self.save_preset_btn)
        prof_lay.addWidget(self.del_preset_btn)
        layout.addWidget(prof_card)

        # ------------------------------------------------------------------
        # 2. HARDWARE & LAYOUT CARD
        # ------------------------------------------------------------------
        hw_card = QFrame()
        hw_card.setObjectName("card")
        hw_lay = QVBoxLayout(hw_card)
        hw_lay.setContentsMargins(10, 7, 10, 7)
        hw_lay.setSpacing(5)

        hw_hdr = QLabel("Hardware & Chamber Layout")
        hw_hdr.setObjectName("sectionTitle")
        hw_lay.addWidget(hw_hdr)

        hw_form = QFormLayout()
        hw_form.setContentsMargins(0, 0, 0, 0)
        hw_form.setSpacing(5)
        hw_form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.ExpandingFieldsGrow)

        self.layout_combo = QComboBox()
        self.layout_combo.setSizeAdjustPolicy(
            QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
        )
        self.layout_combo.setMinimumContentsLength(12)
        self.layout_combo.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        for key, (label, _, _) in LAYOUT_PRESETS.items():
            self.layout_combo.addItem(label, userData=key)
        hw_form.addRow("Layout:", self.layout_combo)

        # Custom Y coordinates row — shown ONLY when Custom Layout is selected
        self.custom_y_widget = QWidget()
        self.custom_y_widget.setStyleSheet("background: transparent;")
        cy_lay = QHBoxLayout(self.custom_y_widget)
        cy_lay.setContentsMargins(0, 0, 0, 0)
        cy_lay.setSpacing(5)
        self.wafer_y_spin = QDoubleSpinBox()
        self.wafer_y_spin.setRange(140.0, 230.0)
        self.wafer_y_spin.setDecimals(2)
        self.wafer_y_spin.setSuffix(" mm")
        self.chamber_y_spin = QDoubleSpinBox()
        self.chamber_y_spin.setRange(50.0, 180.0)
        self.chamber_y_spin.setDecimals(2)
        self.chamber_y_spin.setSuffix(" mm")
        cy_lay.addWidget(QLabel("Wafer Y:"))
        cy_lay.addWidget(self.wafer_y_spin, stretch=1)
        cy_lay.addWidget(QLabel("Chamber Y:"))
        cy_lay.addWidget(self.chamber_y_spin, stretch=1)
        self.custom_y_widget.setVisible(False)
        hw_form.addRow(self.custom_y_widget)

        drive_row = QHBoxLayout()
        drive_row.setSpacing(6)
        self.gear_combo = QComboBox()
        for gr in GEAR_RATIO_OPTIONS:
            self.gear_combo.addItem(f"{gr:.0f}:1", userData=gr)
        self.gear_combo.setToolTip("Mechanical reduction ratio (updates GRBL $100/$101 steps/deg).")
        self.microstep_combo = QComboBox()
        for ms in MICROSTEPPING_OPTIONS:
            label = "1 (Full)" if ms == 1 else f"1/{ms}"
            self.microstep_combo.addItem(label, userData=ms)
        self.microstep_combo.setToolTip("Stepper driver microstepping divisor (A4988 supports 1 to 1/16).")
        drive_row.addWidget(QLabel("Gear:"))
        drive_row.addWidget(self.gear_combo, stretch=1)
        drive_row.addWidget(QLabel("Microstep:"))
        drive_row.addWidget(self.microstep_combo, stretch=1)
        hw_form.addRow("Drive Train:", drive_row)

        self.start_pose_combo = QComboBox()
        self.start_pose_combo.setSizeAdjustPolicy(
            QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
        )
        self.start_pose_combo.setMinimumContentsLength(12)
        self.start_pose_combo.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        for key, label in START_POSE_OPTIONS.items():
            self.start_pose_combo.addItem(label, userData=key)
        self.start_pose_combo.setToolTip(
            "Physical starting/home datum synced by Zero Home (G92) and used for Return Home."
        )
        hw_form.addRow("Start Pose:", self.start_pose_combo)

        hw_lay.addLayout(hw_form)

        opt_row = QHBoxLayout()
        opt_row.setSpacing(10)
        self.release_end_chk = QCheckBox("Release coils at end")
        self.release_end_chk.setToolTip(
            "When enabled, emits $1=25 once after the job completes and returns home."
        )
        self.scurve_chk = QCheckBox("S-Curve Soft Ramp")
        self.scurve_chk.setToolTip(
            "Raised-cosine soft-start / soft-stop feedrate ramping on every travel leg to limit jerk and arm vibration."
        )
        opt_row.addWidget(self.scurve_chk)
        opt_row.addWidget(self.release_end_chk)
        opt_row.addStretch(1)
        hw_lay.addLayout(opt_row)
        layout.addWidget(hw_card)

        # ------------------------------------------------------------------
        # 3. MOTION & PROBING TIMING CARD
        # ------------------------------------------------------------------
        mot_card = QFrame()
        mot_card.setObjectName("card")
        mot_lay = QVBoxLayout(mot_card)
        mot_lay.setContentsMargins(10, 7, 10, 7)
        mot_lay.setSpacing(5)

        mot_hdr = QLabel("Motion & Probing Timing")
        mot_hdr.setObjectName("sectionTitle")
        mot_lay.addWidget(mot_hdr)

        mot_form = QFormLayout()
        mot_form.setContentsMargins(0, 0, 0, 0)
        mot_form.setSpacing(4)
        mot_form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.ExpandingFieldsGrow)

        speed_row = QHBoxLayout()
        speed_row.setSpacing(6)
        self.speed_slider = QSlider(Qt.Orientation.Horizontal)
        self.speed_slider.setRange(60, 3600)
        self.speed_spin = QDoubleSpinBox()
        self.speed_spin.setRange(60.0, 3600.0)
        self.speed_spin.setSingleStep(60.0)
        self.speed_spin.setDecimals(1)
        self.speed_spin.setSuffix(" °/m")
        self.speed_spin.setFixedWidth(96)
        self.speed_spin.setToolTip("Maximum joint angular feedrate (GRBL $110/$111).")
        speed_row.addWidget(self.speed_slider, stretch=1)
        speed_row.addWidget(self.speed_spin)
        mot_form.addRow("Max Speed:", speed_row)

        accel_row = QHBoxLayout()
        accel_row.setSpacing(6)
        self.accel_slider = QSlider(Qt.Orientation.Horizontal)
        self.accel_slider.setRange(5, 600)
        self.accel_spin = QDoubleSpinBox()
        self.accel_spin.setRange(5.0, 600.0)
        self.accel_spin.setSingleStep(10.0)
        self.accel_spin.setDecimals(1)
        self.accel_spin.setSuffix(" °/s²")
        self.accel_spin.setFixedWidth(96)
        self.accel_spin.setToolTip("Joint angular acceleration (GRBL $120/$121).")
        accel_row.addWidget(self.accel_slider, stretch=1)
        accel_row.addWidget(self.accel_spin)
        mot_form.addRow("Acceleration:", accel_row)

        scale_row = QHBoxLayout()
        scale_row.setSpacing(6)
        self.scale_slider = QSlider(Qt.Orientation.Horizontal)
        self.scale_slider.setRange(25, 100)
        self.scale_spin = QSpinBox()
        self.scale_spin.setRange(25, 100)
        self.scale_spin.setSuffix(" %")
        self.scale_spin.setFixedWidth(96)
        self.scale_spin.setToolTip("Benchtop bring-up speed multiplier (scales emitted G1 F feedrate).")
        scale_row.addWidget(self.scale_slider, stretch=1)
        scale_row.addWidget(self.scale_spin)
        mot_form.addRow("Speed Scale:", scale_row)
        mot_lay.addLayout(mot_form)

        # Dwell Mode row (compact 2-row grid so width stays <= 370 px)
        dwell_grid = QGridLayout()
        dwell_grid.setContentsMargins(0, 2, 0, 0)
        dwell_grid.setHorizontalSpacing(8)
        dwell_grid.setVerticalSpacing(4)
        self.dwell_demo_rb = QRadioButton("Demo (2 s)")
        self.dwell_official_rb = QRadioButton("Official (30 s)")
        self.dwell_custom_rb = QRadioButton("Custom Dwell:")
        self.custom_dwell_spin = QDoubleSpinBox()
        self.custom_dwell_spin.setRange(0.1, 600.0)
        self.custom_dwell_spin.setDecimals(1)
        self.custom_dwell_spin.setSuffix(" s")
        self.custom_dwell_spin.setFixedWidth(84)
        dwell_grid.addWidget(self.dwell_demo_rb, 0, 0)
        dwell_grid.addWidget(self.dwell_official_rb, 0, 1)
        dwell_grid.addWidget(self.dwell_custom_rb, 1, 0)
        dwell_grid.addWidget(self.custom_dwell_spin, 1, 1, alignment=Qt.AlignmentFlag.AlignLeft)
        mot_lay.addLayout(dwell_grid)

        # Settle & Post-Hold row
        timing_row = QHBoxLayout()
        timing_row.setSpacing(6)
        self.settle_spin = QDoubleSpinBox()
        self.settle_spin.setRange(0.0, 10.0)
        self.settle_spin.setSingleStep(0.05)
        self.settle_spin.setDecimals(2)
        self.settle_spin.setSuffix(" s")
        self.settle_spin.setToolTip("Pre-probe vibration settle delay (G4).")
        self.post_hold_spin = QDoubleSpinBox()
        self.post_hold_spin.setRange(0.0, 10.0)
        self.post_hold_spin.setSingleStep(0.05)
        self.post_hold_spin.setDecimals(2)
        self.post_hold_spin.setSuffix(" s")
        self.post_hold_spin.setToolTip("Holding-torque delay after probe retract (G4).")
        timing_row.addWidget(QLabel("Settle:"))
        timing_row.addWidget(self.settle_spin, stretch=1)
        timing_row.addWidget(QLabel("Post-Hold:"))
        timing_row.addWidget(self.post_hold_spin, stretch=1)
        mot_lay.addLayout(timing_row)
        layout.addWidget(mot_card)

        # ------------------------------------------------------------------
        # 4. COMPACT HARDWARE HEALTH STRIP (3 crisp rows)
        # ------------------------------------------------------------------
        health_card = QFrame()
        health_card.setObjectName("healthCard")
        h_grid = QGridLayout(health_card)
        h_grid.setContentsMargins(10, 7, 10, 7)
        h_grid.setHorizontalSpacing(6)
        h_grid.setVerticalSpacing(4)

        def _make_metric_row(row_idx: int, label_txt: str) -> tuple[QLabel, QLabel]:
            k_lbl = QLabel(label_txt)
            k_lbl.setObjectName("mutedText")
            v_lbl = QLabel("—")
            v_lbl.setObjectName("monoValue")
            b_lbl = QLabel("")
            b_lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
            h_grid.addWidget(k_lbl, row_idx, 0)
            h_grid.addWidget(v_lbl, row_idx, 1)
            h_grid.addWidget(b_lbl, row_idx, 2, alignment=Qt.AlignmentFlag.AlignRight)
            return v_lbl, b_lbl

        self.sum_drive_val, self.sum_drive_badge = _make_metric_row(0, "Step Rate")
        self.sum_err_val, self.sum_err_badge = _make_metric_row(1, "Max Pad Error")
        self.sum_cov_val, self.sum_cov_badge = _make_metric_row(2, "Wafer / Min γ")
        h_grid.setColumnStretch(1, 1)

        self.error_banner = QLabel("")
        self.error_banner.setWordWrap(True)
        self.error_banner.setVisible(False)
        self.error_banner.setStyleSheet("color: #f87171; font-size: 8.2pt;")
        h_grid.addWidget(self.error_banner, 3, 0, 1, 3)

        layout.addWidget(health_card)
        layout.addStretch(1)

        # Wire internal controls
        self.speed_slider.valueChanged.connect(lambda v: self.speed_spin.setValue(float(v)))
        self.speed_spin.valueChanged.connect(lambda v: self._set_slider_silent(self.speed_slider, int(round(v))))
        self.accel_slider.valueChanged.connect(lambda v: self.accel_spin.setValue(float(v)))
        self.accel_spin.valueChanged.connect(lambda v: self._set_slider_silent(self.accel_slider, int(round(v))))
        self.scale_slider.valueChanged.connect(self.scale_spin.setValue)
        self.scale_spin.valueChanged.connect(lambda v: self._set_slider_silent(self.scale_slider, v))

        for sig in (
            self.speed_spin.valueChanged,
            self.accel_spin.valueChanged,
            self.scale_spin.valueChanged,
            self.custom_dwell_spin.valueChanged,
            self.settle_spin.valueChanged,
            self.post_hold_spin.valueChanged,
            self.wafer_y_spin.valueChanged,
            self.chamber_y_spin.valueChanged,
        ):
            sig.connect(self._emit_if_valid)

        for rb in (self.dwell_demo_rb, self.dwell_official_rb, self.dwell_custom_rb):
            rb.toggled.connect(self._emit_if_valid)

        self.layout_combo.currentIndexChanged.connect(self._on_layout_changed)
        self.gear_combo.currentIndexChanged.connect(self._on_drive_changed)
        self.microstep_combo.currentIndexChanged.connect(self._on_drive_changed)
        self.start_pose_combo.currentIndexChanged.connect(self._emit_if_valid)
        self.scurve_chk.toggled.connect(self._emit_if_valid)
        self.release_end_chk.toggled.connect(self._emit_if_valid)

        self.load_preset_btn.clicked.connect(
            lambda: self.load_preset_requested.emit(self.preset_combo.currentText())
        )
        self.save_preset_btn.clicked.connect(self.save_preset_requested.emit)
        self.del_preset_btn.clicked.connect(
            lambda: self.delete_preset_requested.emit(self.preset_combo.currentText())
        )

    @staticmethod
    def _set_slider_silent(slider: QSlider, val: int) -> None:
        blocked = slider.blockSignals(True)
        slider.setValue(val)
        slider.blockSignals(blocked)

    def set_preset_names(self, names: list[str], selected: str | None = None) -> None:
        self.preset_combo.clear()
        self.preset_combo.addItems(names)
        if selected and selected in names:
            self.preset_combo.setCurrentText(selected)

    def apply_config(self, cfg_obj: ProberConfig) -> None:
        self._syncing = True
        try:
            self._step_mm = cfg_obj.step_mm
            self.speed_spin.setValue(cfg_obj.max_speed_deg_min)
            self.speed_slider.setValue(int(round(cfg_obj.max_speed_deg_min)))
            self.accel_spin.setValue(cfg_obj.accel_deg_s2)
            self.accel_slider.setValue(int(round(cfg_obj.accel_deg_s2)))
            self.scale_spin.setValue(cfg_obj.speed_scale_pct)
            self.scale_slider.setValue(cfg_obj.speed_scale_pct)

            if cfg_obj.dwell_mode == "demo":
                self.dwell_demo_rb.setChecked(True)
            elif cfg_obj.dwell_mode == "official":
                self.dwell_official_rb.setChecked(True)
            else:
                self.dwell_custom_rb.setChecked(True)
            self.custom_dwell_spin.setValue(cfg_obj.custom_dwell_s)
            self.custom_dwell_spin.setEnabled(cfg_obj.dwell_mode == "custom")
            self.settle_spin.setValue(cfg_obj.settle_time_s)
            self.post_hold_spin.setValue(cfg_obj.post_dwell_hold_s)

            idx_layout = self.layout_combo.findData(cfg_obj.layout_preset)
            if idx_layout >= 0:
                self.layout_combo.setCurrentIndex(idx_layout)
            is_custom = cfg_obj.layout_preset == "custom"
            self.custom_y_widget.setVisible(is_custom)
            self.wafer_y_spin.setValue(cfg_obj.wafer_center_y_mm)
            self.chamber_y_spin.setValue(cfg_obj.chamber_center_y_mm)

            idx_gear = self.gear_combo.findData(cfg_obj.gear_ratio)
            if idx_gear >= 0:
                self.gear_combo.setCurrentIndex(idx_gear)
            idx_ms = self.microstep_combo.findData(cfg_obj.microstepping)
            if idx_ms >= 0:
                self.microstep_combo.setCurrentIndex(idx_ms)
            idx_pose = self.start_pose_combo.findData(cfg_obj.start_pose)
            if idx_pose >= 0:
                self.start_pose_combo.setCurrentIndex(idx_pose)
            self.scurve_chk.setChecked(cfg_obj.scurve_ramp)
            self.release_end_chk.setChecked(cfg_obj.release_at_end)
        finally:
            self._syncing = False
        self.update_health_summary(cfg_obj)

    def read_config(self) -> ProberConfig:
        if self.dwell_demo_rb.isChecked():
            dmode = "demo"
        elif self.dwell_official_rb.isChecked():
            dmode = "official"
        else:
            dmode = "custom"
        return ProberConfig(
            max_speed_deg_min=float(self.speed_spin.value()),
            accel_deg_s2=float(self.accel_spin.value()),
            speed_scale_pct=int(self.scale_spin.value()),
            step_mm=float(self._step_mm),
            dwell_mode=dmode,
            custom_dwell_s=float(self.custom_dwell_spin.value()),
            settle_time_s=float(self.settle_spin.value()),
            post_dwell_hold_s=float(self.post_hold_spin.value()),
            layout_preset=str(self.layout_combo.currentData()),
            wafer_center_y_mm=float(self.wafer_y_spin.value()),
            chamber_center_y_mm=float(self.chamber_y_spin.value()),
            gear_ratio=float(self.gear_combo.currentData()),
            microstepping=int(self.microstep_combo.currentData()),
            start_pose=str(self.start_pose_combo.currentData() or "base_bar"),
            scurve_ramp=bool(self.scurve_chk.isChecked()),
            release_at_end=bool(self.release_end_chk.isChecked()),
        )

    def update_health_summary(self, cfg_obj: ProberConfig) -> None:
        m = compute_config_metrics(cfg_obj)
        self.sum_drive_val.setText(f"{m.peak_step_rate_hz:,.0f} Hz · {m.steps_per_deg:.2f} st/°")
        self.sum_drive_val.setToolTip(
            f"GRBL $100/$101 = {m.steps_per_deg:.3f} steps/deg ({m.steps_per_rev:,} steps/rev), "
            f"effective feed = {m.effective_feed_deg_min:.1f} deg/min."
        )
        if m.uno_step_limit_ok:
            set_badge(self.sum_drive_badge, "UNO OK", "#102a1f", "#4ade80", "#166534")
        else:
            set_badge(self.sum_drive_badge, "> 30 kHz", "#451215", "#f87171", "#b91c1c")

        self.sum_err_val.setText(f"{m.worst_case_pad_error_mm:.3f} mm")
        if m.accuracy_spec_ok:
            set_badge(self.sum_err_badge, "≤ 0.25 PASS", "#102a1f", "#4ade80", "#166534")
        else:
            set_badge(self.sum_err_badge, "BENCH 1:1", "#3b240b", "#fbbf24", "#b45309")

        self.sum_cov_val.setText(f"{m.reachable_pads}/{m.total_pads} · γ {m.min_gamma_deg:.1f}°")
        if m.min_gamma_deg >= 25.0:
            set_badge(self.sum_cov_badge, "γ SAFE", "#102a1f", "#4ade80", "#166534")
        else:
            set_badge(self.sum_cov_badge, "γ < 25°", "#3b240b", "#fbbf24", "#b45309")

    def _on_layout_changed(self) -> None:
        if self._syncing:
            return
        key = str(self.layout_combo.currentData())
        _, wy, cy = LAYOUT_PRESETS[key]
        self._syncing = True
        try:
            is_custom = key == "custom"
            self.custom_y_widget.setVisible(is_custom)
            if not is_custom:
                self.wafer_y_spin.setValue(wy)
                self.chamber_y_spin.setValue(cy)
        finally:
            self._syncing = False
        self._emit_if_valid()

    def _on_drive_changed(self) -> None:
        if self._syncing:
            return
        self.drive_train_changed.emit()
        self._emit_if_valid()

    def _emit_if_valid(self) -> None:
        if self._syncing:
            return
        self.custom_dwell_spin.setEnabled(self.dwell_custom_rb.isChecked())
        try:
            cfg_obj = self.read_config()
            cfg_obj.validate()
            self.error_banner.setVisible(False)
            self.update_health_summary(cfg_obj)
            self.config_changed.emit(cfg_obj)
        except Exception as exc:
            self.error_banner.setText(f"Invalid setting: {exc}")
            self.error_banner.setVisible(True)
