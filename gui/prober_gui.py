"""PySide6 Desktop GUI for the ChillMotion 5-Bar Wafer Prober."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
from typing import Sequence

from PySide6.QtCore import Qt
from PySide6.QtGui import QColor, QPalette
from PySide6.QtWidgets import (
    QApplication,
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QInputDialog,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QRadioButton,
    QScrollArea,
    QSlider,
    QSpinBox,
    QSplitter,
    QStackedWidget,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

_REPO_ROOT = Path(__file__).resolve().parent.parent

from chillmotion import config as fw_cfg
from chillmotion.cad_parameters import HOME_TRANSMISSION_ANGLE_DEG
from chillmotion.patterns import (
    ALL_PATTERN_NAMES,
    PatternResult,
    PatternType,
    generate_pattern,
    load_waypoints_csv,
    prepend_home,
    save_waypoints_csv,
    wrap_with_home,
)
from chillmotion.presets import (
    GEAR_RATIO_OPTIONS,
    LAYOUT_PRESETS,
    MICROSTEPPING_OPTIONS,
    PresetStore,
    ProberConfig,
    build_controller,
    compute_config_metrics,
    default_presets,
)
from gui.serial_transport import MockGrblTransport, PySerialGrblTransport, list_serial_ports
from gui.stream_worker import MachineState, QtStreamWorker, TelemetrySnapshot
from gui.wafer_canvas import WaferCanvas

# (pill_bg, pill_border, dot_color, text_color)
_STATE_PILL_STYLES: dict[MachineState, tuple[str, str, str, str]] = {
    MachineState.DISCONNECTED: ("#1e2533", "#334155", "#64748b", "#cbd5e1"),
    MachineState.CONNECTING: ("#13264d", "#1d4ed8", "#38bdf8", "#dbeafe"),
    MachineState.IDLE: ("#102a1f", "#166534", "#22c55e", "#bbf7d0"),
    MachineState.MOVING: ("#13264d", "#1d4ed8", "#38bdf8", "#dbeafe"),
    MachineState.SETTLING: ("#113033", "#0f766e", "#2dd4bf", "#ccfbf1"),
    MachineState.PROBING: ("#3b240b", "#b45309", "#f59e0b", "#fef3c7"),
    MachineState.PAUSED: ("#2e1647", "#7e22ce", "#c084fc", "#f3e8ff"),
    MachineState.STOPPING: ("#3b240b", "#d97706", "#fbbf24", "#fef3c7"),
    MachineState.FAULT: ("#451215", "#b91c1c", "#ef4444", "#fee2e2"),
}

_DARK_STYLESHEET = """
QMainWindow, QWidget {
    background-color: #12161f;
    color: #e2e8f0;
    font-family: "Segoe UI", sans-serif;
    font-size: 9.5pt;
}
QGroupBox {
    background-color: #151a24;
    border: 1px solid #283347;
    border-radius: 7px;
    margin-top: 9px;
    padding: 9px 10px 8px 10px;
    font-weight: 600;
    color: #93c5fd;
}
QGroupBox::title {
    subcontrol-origin: margin;
    subcontrol-position: top left;
    left: 10px;
    padding: 0 5px;
    background-color: #12161f;
}
QPushButton {
    background-color: #1e293b;
    border: 1px solid #38465e;
    border-radius: 5px;
    padding: 5px 11px;
    color: #f1f5f9;
    font-weight: 500;
    min-height: 22px;
}
QPushButton:hover {
    background-color: #29364c;
    border-color: #5b7192;
}
QPushButton:pressed {
    background-color: #172030;
}
QPushButton:focus {
    border-color: #38bdf8;
}
QPushButton:disabled {
    background-color: #161d29;
    color: #64748b;
    border-color: #232c3d;
}
QPushButton#modeSegLeft {
    border-top-right-radius: 0px;
    border-bottom-right-radius: 0px;
    padding: 5px 12px;
    background-color: #181f2c;
    color: #94a3b8;
}
QPushButton#modeSegRight {
    border-top-left-radius: 0px;
    border-bottom-left-radius: 0px;
    border-left: none;
    padding: 5px 12px;
    background-color: #181f2c;
    color: #94a3b8;
}
QPushButton#modeSegLeft:checked, QPushButton#modeSegRight:checked {
    background-color: #0284c7;
    border-color: #38bdf8;
    color: #ffffff;
    font-weight: 700;
}
QPushButton#connectBtnPrimary {
    background-color: #0284c7;
    border: 1px solid #38bdf8;
    color: #ffffff;
    font-weight: 700;
}
QPushButton#connectBtnPrimary:hover {
    background-color: #0ea5e9;
}
QPushButton#estopBtn {
    background-color: #dc2626;
    border: 2px solid #fca5a5;
    color: #ffffff;
    font-weight: 800;
    font-size: 10pt;
    padding: 6px 14px;
}
QPushButton#estopBtn:hover {
    background-color: #ef4444;
}
QPushButton#estopBtn:disabled {
    background-color: #3b1c20;
    border: 1px solid #5c282e;
    color: #9ca3af;
}
QPushButton#startBtn {
    background-color: #16a34a;
    border: 1px solid #4ade80;
    color: #ffffff;
    font-weight: 700;
}
QPushButton#startBtn:hover {
    background-color: #22c55e;
}
QPushButton#startBtn:disabled {
    background-color: #172720;
    border-color: #243b30;
    color: #64748b;
}
QPushButton#rehomeBtnHighlight {
    background-color: #d97706;
    border: 1px solid #fde68a;
    color: #ffffff;
    font-weight: 700;
}
QPushButton#rehomeBtnHighlight:hover {
    background-color: #f59e0b;
}
QPushButton#clearFaultBtn {
    background-color: #9a3412;
    border: 1px solid #fdba74;
    color: #fff7ed;
    font-weight: 700;
}
QPushButton#clearFaultBtn:hover {
    background-color: #c2410c;
}
QCheckBox, QRadioButton {
    spacing: 7px;
    color: #e2e8f0;
    background: transparent;
}
QCheckBox:disabled, QRadioButton:disabled {
    color: #64748b;
}
QCheckBox::indicator {
    width: 16px;
    height: 16px;
    border-radius: 3px;
    border: 1.5px solid #64748b;
    background-color: #181e2a;
}
QCheckBox::indicator:hover {
    border-color: #38bdf8;
}
QCheckBox::indicator:checked {
    background-color: #0ea5e9;
    border: 1.5px solid #7dd3fc;
}
QCheckBox::indicator:disabled {
    background-color: #141923;
    border-color: #334155;
}
QRadioButton::indicator {
    width: 15px;
    height: 15px;
    border-radius: 8px;
    border: 1.5px solid #64748b;
    background-color: #181e2a;
}
QRadioButton::indicator:hover {
    border-color: #38bdf8;
}
QRadioButton::indicator:checked {
    background-color: #0ea5e9;
    border: 3px solid #e0f2fe;
}
QRadioButton::indicator:disabled {
    background-color: #141923;
    border-color: #334155;
}
QComboBox, QLineEdit {
    background-color: #181e2a;
    border: 1px solid #38465e;
    border-radius: 4px;
    padding: 4px 8px;
    color: #f8fafc;
    min-height: 22px;
}
QComboBox:hover, QLineEdit:hover, QSpinBox:hover, QDoubleSpinBox:hover {
    border-color: #5b7192;
}
QComboBox:focus, QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus {
    border-color: #38bdf8;
}
QComboBox:disabled, QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled {
    background-color: #141923;
    border-color: #232c3d;
    color: #64748b;
}
QComboBox QAbstractItemView {
    background-color: #181e2a;
    border: 1px solid #38465e;
    selection-background-color: #0284c7;
    selection-color: #ffffff;
    color: #f1f5f9;
}
QSpinBox, QDoubleSpinBox {
    background-color: #181e2a;
    border: 1px solid #38465e;
    border-radius: 4px;
    padding: 3px 6px;
    color: #f8fafc;
    min-height: 22px;
}
QSlider::groove:horizontal {
    height: 6px;
    background: #243044;
    border-radius: 3px;
}
QSlider::sub-page:horizontal {
    background: #0284c7;
    border-radius: 3px;
}
QSlider::handle:horizontal {
    width: 14px;
    height: 14px;
    margin: -4px 0;
    border-radius: 7px;
    background: #38bdf8;
    border: 1px solid #e0f2fe;
}
QScrollBar:vertical {
    background: #12161f;
    width: 8px;
    margin: 2px 0;
}
QScrollBar::handle:vertical {
    background: #334155;
    border-radius: 4px;
    min-height: 24px;
}
QScrollBar::handle:vertical:hover {
    background: #475569;
}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
    height: 0px;
}
QPlainTextEdit {
    background-color: #0b0f17;
    border: 1px solid #263042;
    border-radius: 4px;
    color: #cbd5e1;
    font-family: "Consolas", "Cascadia Mono", monospace;
    font-size: 9pt;
}
QTabWidget::pane {
    border: 1px solid #283347;
    border-radius: 6px;
    background-color: #12161f;
}
QTabBar::tab {
    background: #181e2a;
    border: 1px solid #283347;
    border-bottom: none;
    border-top-left-radius: 5px;
    border-top-right-radius: 5px;
    padding: 7px 16px;
    margin-right: 3px;
    color: #94a3b8;
}
QTabBar::tab:selected {
    background: #232e42;
    color: #f8fafc;
    font-weight: 600;
}
QProgressBar {
    background-color: #181e2a;
    border: 1px solid #334155;
    border-radius: 4px;
    text-align: center;
    color: #f8fafc;
    min-height: 20px;
}
QProgressBar::chunk {
    background-color: #0ea5e9;
    border-radius: 3px;
}
QFrame#kpiCard {
    background-color: #161b26;
    border: 1px solid #283347;
    border-radius: 6px;
}
QFrame#summaryCard {
    background-color: #111622;
    border: 1px solid #2a364c;
    border-radius: 6px;
}
QFrame#consoleBar {
    background-color: #161b26;
    border: 1px solid #283347;
    border-radius: 6px;
}
"""


class ProberMainWindow(QMainWindow):
    """Main desktop window for the ChillMotion 5-bar wafer prober."""

    _CONSOLE_COLLAPSED_H: int = 48
    _CONSOLE_EXPANDED_H: int = 172

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("ChillMotion Prober — GRBL 5-Bar Wafer Control")
        self.resize(1440, 860)

        self.preset_store = PresetStore()
        self._preset_load_warning: str | None = None
        try:
            self._presets = self.preset_store.load_all()
        except Exception as exc:
            self._presets = default_presets()
            self._preset_load_warning = (
                f"[WARN] Could not load presets from {self.preset_store.path} ({exc}); using defaults."
            )
        self.config = ProberConfig()  # Defaults: Dry-Run ON, 1/16 x 1:1 (8.889 steps/deg), Demo 2.0 s

        self.worker = QtStreamWorker(config=self.config, parent=self)
        self.session = self.worker.session
        self.mock_transport: MockGrblTransport | None = None

        self._custom_points: list[tuple[float, float]] = []
        self._current_pattern: PatternResult | None = None
        self._hardware_confirmed: bool = False
        self._syncing_widgets: bool = False
        self._console_expanded: bool = False
        self._just_homed_hint: bool = False
        self._log_line_count: int = 0
        self._latest_telemetry: TelemetrySnapshot = self.session.snapshot()

        self._build_ui()
        self._wire_signals()
        self._apply_config_to_widgets(self.config)
        self._refresh_ports()
        self._on_pattern_changed(self.pattern_combo.currentText())
        self._set_console_expanded(False)
        if self._preset_load_warning:
            self._append_log(self._preset_load_warning)
        self._update_telemetry_ui(self._latest_telemetry, force_canvas=True)

    # -------------------------------------------------------------------------
    # UI CONSTRUCTION
    # -------------------------------------------------------------------------
    def _build_ui(self) -> None:
        root = QWidget(self)
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(10, 8, 10, 8)
        outer.setSpacing(8)

        self.connection_bar = self._build_connection_bar()
        outer.addWidget(self.connection_bar)

        self.main_v_splitter = QSplitter(Qt.Orientation.Vertical)
        self.top_h_splitter = QSplitter(Qt.Orientation.Horizontal)

        self.left_tabs = QTabWidget()
        self.left_tabs.setMinimumWidth(500)
        self.left_tabs.setMaximumWidth(590)
        self.left_tabs.addTab(self._wrap_scroll(self._build_run_tab()), "Run && Manual")
        self.left_tabs.addTab(self._wrap_scroll(self._build_tuning_tab()), "Tuning && Hardware")

        center_panel = self._build_center_panel()
        self.top_h_splitter.addWidget(self.left_tabs)
        self.top_h_splitter.addWidget(center_panel)
        self.top_h_splitter.setStretchFactor(0, 0)
        self.top_h_splitter.setStretchFactor(1, 1)
        self.top_h_splitter.setSizes([520, 900])

        self.console_group = self._build_console_panel()
        self.main_v_splitter.addWidget(self.top_h_splitter)
        self.main_v_splitter.addWidget(self.console_group)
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

    def _build_connection_bar(self) -> QFrame:
        bar = QFrame()
        bar.setFixedHeight(52)
        bar.setStyleSheet("QFrame { background-color: #161b26; border: 1px solid #283347; border-radius: 7px; }")
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(10, 6, 10, 6)
        layout.setSpacing(10)

        # Segmented Mode Selector (Dry-Run ON by default)
        seg_row = QHBoxLayout()
        seg_row.setSpacing(0)
        self.dry_run_chk = QPushButton("Dry-Run (Sim)")
        self.dry_run_chk.setObjectName("modeSegLeft")
        self.dry_run_chk.setMinimumWidth(122)
        self.dry_run_chk.setCheckable(True)
        self.dry_run_chk.setChecked(True)
        self.live_hw_btn = QPushButton("Live Hardware")
        self.live_hw_btn.setObjectName("modeSegRight")
        self.live_hw_btn.setMinimumWidth(116)
        self.live_hw_btn.setCheckable(True)
        self.mode_btn_group = QButtonGroup(self)
        self.mode_btn_group.setExclusive(True)
        self.mode_btn_group.addButton(self.dry_run_chk)
        self.mode_btn_group.addButton(self.live_hw_btn)
        seg_row.addWidget(self.dry_run_chk)
        seg_row.addWidget(self.live_hw_btn)
        layout.addLayout(seg_row)

        # Fixed-height stacked mode controls (zero vertical jump on mode switch!)
        self.mode_stack = QStackedWidget()
        self.mode_stack.setFixedHeight(34)

        dry_page = QWidget()
        dry_lay = QHBoxLayout(dry_page)
        dry_lay.setContentsMargins(2, 0, 2, 0)
        dry_lay.setSpacing(10)
        self.fast_fwd_chk = QCheckBox("Fast-Forward Dwells (10x)")
        self.fast_fwd_chk.setChecked(False)
        self.fast_fwd_chk.setToolTip("Accelerates simulated G4 dwells 10x in Dry-Run Mode only.")
        dry_tag = QLabel("Simulated GRBL 1.1")
        dry_tag.setStyleSheet("color: #64748b; font-size: 8.5pt; border: none;")
        dry_lay.addWidget(self.fast_fwd_chk)
        dry_lay.addWidget(dry_tag)
        dry_lay.addStretch(1)

        live_page = QWidget()
        live_lay = QHBoxLayout(live_page)
        live_lay.setContentsMargins(2, 0, 2, 0)
        live_lay.setSpacing(6)
        port_lbl = QLabel("Port:")
        port_lbl.setStyleSheet("border: none; color: #94a3b8;")
        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(215)
        self.refresh_ports_btn = QPushButton("Refresh")
        baud_lbl = QLabel("Baud:")
        baud_lbl.setStyleSheet("border: none; color: #94a3b8;")
        self.baud_combo = QComboBox()
        self.baud_combo.addItems(["115200", "250000", "57600"])
        self.baud_combo.setCurrentText("115200")
        self.baud_combo.setFixedWidth(88)
        live_lay.addWidget(port_lbl)
        live_lay.addWidget(self.port_combo)
        live_lay.addWidget(self.refresh_ports_btn)
        live_lay.addWidget(baud_lbl)
        live_lay.addWidget(self.baud_combo)
        live_lay.addStretch(1)

        self.mode_stack.addWidget(dry_page)   # index 0 = Dry-Run
        self.mode_stack.addWidget(live_page)  # index 1 = Live Hardware
        self.mode_stack.setCurrentIndex(0)
        layout.addWidget(self.mode_stack)

        self.connect_btn = QPushButton("Connect")
        self.connect_btn.setObjectName("connectBtnPrimary")
        self.connect_btn.setMinimumWidth(100)
        layout.addWidget(self.connect_btn)

        layout.addStretch(1)

        # Non-clickable Status Pill with colored indicator dot
        self.status_pill = QFrame()
        self.status_pill.setFixedHeight(30)
        pill_lay = QHBoxLayout(self.status_pill)
        pill_lay.setContentsMargins(10, 0, 12, 0)
        pill_lay.setSpacing(6)
        self.status_dot = QLabel("●")
        self.status_dot.setStyleSheet("border: none; background: transparent; font-size: 10pt;")
        self.status_text = QLabel("Disconnected")
        self.status_text.setStyleSheet("border: none; background: transparent; font-weight: 700; font-size: 9pt;")
        pill_lay.addWidget(self.status_dot)
        pill_lay.addWidget(self.status_text)
        layout.addWidget(self.status_pill)

        self.clear_fault_btn = QPushButton("Clear Fault ($X)")
        self.clear_fault_btn.setObjectName("clearFaultBtn")
        self.clear_fault_btn.setVisible(False)
        layout.addWidget(self.clear_fault_btn)

        divider = QFrame()
        divider.setFrameShape(QFrame.Shape.VLine)
        divider.setStyleSheet("color: #2a3446;")
        layout.addWidget(divider)

        self.estop_btn = QPushButton("EMERGENCY STOP")
        self.estop_btn.setObjectName("estopBtn")
        self.estop_btn.setEnabled(False)
        self.estop_btn.setToolTip("Immediately transmits GRBL Soft-Reset (0x18) without waiting for ok.")
        layout.addWidget(self.estop_btn)

        return bar

    def _build_run_tab(self) -> QWidget:
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(10, 10, 14, 10)
        layout.setSpacing(10)

        # 1. Probing Pattern Group
        pat_box = QGroupBox("Probing Pattern")
        pat_lay = QVBoxLayout(pat_box)
        pat_lay.setSpacing(7)

        pat_top = QHBoxLayout()
        self.pattern_combo = QComboBox()
        self.pattern_combo.addItems(ALL_PATTERN_NAMES)
        self.pattern_combo.setCurrentText(PatternType.DEMO_SHOWCASE.value)
        self.export_gcode_btn = QPushButton("Export .gcode")
        self.export_gcode_btn.setFixedWidth(118)
        pat_top.addWidget(self.pattern_combo, stretch=1)
        pat_top.addWidget(self.export_gcode_btn)
        pat_lay.addLayout(pat_top)

        self.pattern_info_lbl = QLabel("0 reachable pads | 0 skipped")
        self.pattern_info_lbl.setStyleSheet("color: #94a3b8; font-size: 8.8pt; background: transparent;")
        pat_lay.addWidget(self.pattern_info_lbl)

        # Custom pattern tools (only visible when Custom / Interactive Selection is active)
        self.custom_tools_widget = QWidget()
        self.custom_tools_widget.setStyleSheet("background: transparent;")
        cust_lay = QVBoxLayout(self.custom_tools_widget)
        cust_lay.setContentsMargins(0, 2, 0, 0)
        cust_lay.setSpacing(5)
        hint = QLabel("Click pads directly on the wafer map to add/remove them, or load a CSV:")
        hint.setWordWrap(True)
        hint.setStyleSheet("color: #7dd3fc; font-size: 8.5pt;")
        cust_lay.addWidget(hint)
        custom_row = QHBoxLayout()
        self.clear_custom_btn = QPushButton("Clear Custom")
        self.load_csv_btn = QPushButton("Load CSV")
        self.save_csv_btn = QPushButton("Save CSV")
        custom_row.addWidget(self.clear_custom_btn)
        custom_row.addWidget(self.load_csv_btn)
        custom_row.addWidget(self.save_csv_btn)
        cust_lay.addLayout(custom_row)
        pat_lay.addWidget(self.custom_tools_widget)
        layout.addWidget(pat_box)

        # 2. Live Stream Controls
        stream_box = QGroupBox("Live Stream Controls")
        stream_lay = QVBoxLayout(stream_box)
        stream_lay.setSpacing(8)

        btn_grid = QGridLayout()
        btn_grid.setSpacing(7)
        self.start_btn = QPushButton("Start Job")
        self.start_btn.setObjectName("startBtn")
        self.pause_btn = QPushButton("Pause (!)")
        self.resume_btn = QPushButton("Resume (~)")
        self.stop_safely_btn = QPushButton("Stop Safely")
        btn_grid.addWidget(self.start_btn, 0, 0)
        btn_grid.addWidget(self.pause_btn, 0, 1)
        btn_grid.addWidget(self.resume_btn, 1, 0)
        btn_grid.addWidget(self.stop_safely_btn, 1, 1)
        stream_lay.addLayout(btn_grid)

        self.progress_bar = QProgressBar()
        self.progress_bar.setRange(0, 100)
        self.progress_bar.setValue(0)
        stream_lay.addWidget(self.progress_bar)

        self.progress_lbl = QLabel("Ready: 0 pads planned")
        self.progress_lbl.setStyleSheet("color: #cbd5e1; font-size: 8.8pt; background: transparent;")
        stream_lay.addWidget(self.progress_lbl)
        layout.addWidget(stream_box)

        # 3. Manual Control & Homing (escaped &&)
        manual_box = QGroupBox("Manual Control && Homing")
        man_lay = QVBoxLayout(manual_box)
        man_lay.setSpacing(8)

        self.rehome_banner = QLabel("Re-home required: Click 'Set Home (G92)' before moving.")
        self.rehome_banner.setWordWrap(True)
        self.rehome_banner.setStyleSheet(
            "background-color: #78350f; color: #fef3c7; padding: 5px 8px; border-radius: 4px; font-weight: 600;"
        )
        self.rehome_banner.setVisible(False)
        man_lay.addWidget(self.rehome_banner)

        home_probe_grid = QGridLayout()
        home_probe_grid.setSpacing(7)
        self.set_home_btn = QPushButton("Set Home (G92)")
        self.retract_btn = QPushButton("Probe Retract (M3 S0)")
        self.deploy_btn = QPushButton("Probe Deploy (M3 S90)")
        home_probe_grid.addWidget(self.set_home_btn, 0, 0, 1, 2)
        home_probe_grid.addWidget(self.retract_btn, 1, 0)
        home_probe_grid.addWidget(self.deploy_btn, 1, 1)
        man_lay.addLayout(home_probe_grid)

        self.probe_state_lbl = QLabel("Probe State: Disconnected (N/A)")
        self.probe_state_lbl.setStyleSheet("color: #94a3b8; font-weight: 600; background: transparent;")
        man_lay.addWidget(self.probe_state_lbl)

        jog_grid = QGridLayout()
        jog_grid.setSpacing(6)
        self.jog_x_spin = QDoubleSpinBox()
        self.jog_x_spin.setRange(-200.0, 200.0)
        self.jog_x_spin.setDecimals(2)
        self.jog_x_spin.setSuffix(" mm")
        self.jog_x_spin.setValue(0.0)

        self.jog_y_spin = QDoubleSpinBox()
        self.jog_y_spin.setRange(20.0, 420.0)
        self.jog_y_spin.setDecimals(2)
        self.jog_y_spin.setSuffix(" mm")
        self.jog_y_spin.setValue(204.3)

        self.jog_btn = QPushButton("Jog to XY")
        self.jog_btn.setFixedWidth(100)
        jog_grid.addWidget(QLabel("X:"), 0, 0)
        jog_grid.addWidget(self.jog_x_spin, 0, 1)
        jog_grid.addWidget(QLabel("Y:"), 0, 2)
        jog_grid.addWidget(self.jog_y_spin, 0, 3)
        jog_grid.addWidget(self.jog_btn, 0, 4)
        jog_grid.setColumnStretch(1, 1)
        jog_grid.setColumnStretch(3, 1)
        man_lay.addLayout(jog_grid)

        layout.addWidget(manual_box)
        layout.addStretch(1)
        return panel

    def _build_tuning_tab(self) -> QWidget:
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(10, 8, 14, 8)
        layout.setSpacing(6)

        # 1. Motion Speed & Acceleration (escaped &&)
        mot_box = QGroupBox("Motion Speed && Acceleration")
        mot_form = QFormLayout(mot_box)
        mot_form.setSpacing(5)
        mot_form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.ExpandingFieldsGrow)

        speed_row = QHBoxLayout()
        self.speed_slider = QSlider(Qt.Orientation.Horizontal)
        self.speed_slider.setRange(60, 3600)
        self.speed_spin = QDoubleSpinBox()
        self.speed_spin.setRange(60.0, 3600.0)
        self.speed_spin.setSingleStep(60.0)
        self.speed_spin.setDecimals(1)
        self.speed_spin.setSuffix(" deg/m")
        self.speed_spin.setFixedWidth(124)
        speed_row.addWidget(self.speed_slider, stretch=1)
        speed_row.addWidget(self.speed_spin)
        mot_form.addRow("Max Speed ($110/$111):", speed_row)

        accel_row = QHBoxLayout()
        self.accel_slider = QSlider(Qt.Orientation.Horizontal)
        self.accel_slider.setRange(5, 600)
        self.accel_spin = QDoubleSpinBox()
        self.accel_spin.setRange(5.0, 600.0)
        self.accel_spin.setSingleStep(10.0)
        self.accel_spin.setDecimals(1)
        self.accel_spin.setSuffix(" deg/s²")
        self.accel_spin.setFixedWidth(124)
        accel_row.addWidget(self.accel_slider, stretch=1)
        accel_row.addWidget(self.accel_spin)
        mot_form.addRow("Accel ($120/$121):", accel_row)

        scale_row = QHBoxLayout()
        self.scale_slider = QSlider(Qt.Orientation.Horizontal)
        self.scale_slider.setRange(25, 100)
        self.scale_spin = QSpinBox()
        self.scale_spin.setRange(25, 100)
        self.scale_spin.setSuffix(" %")
        self.scale_spin.setFixedWidth(124)
        scale_row.addWidget(self.scale_slider, stretch=1)
        scale_row.addWidget(self.scale_spin)
        mot_form.addRow("Bench Speed Scale:", scale_row)
        layout.addWidget(mot_box)

        # 2. Dwell & Timing (escaped &&, compact 2-col layout -> zero clipping!)
        dwell_box = QGroupBox("Dwell && Timing")
        dwell_lay = QVBoxLayout(dwell_box)
        dwell_lay.setSpacing(6)

        mode_grid = QGridLayout()
        mode_grid.setSpacing(5)
        self.dwell_demo_rb = QRadioButton("Demo (2.0 s)")
        self.dwell_official_rb = QRadioButton("Official (30.0 s)")
        self.dwell_custom_rb = QRadioButton("Custom Dwell:")
        self.custom_dwell_spin = QDoubleSpinBox()
        self.custom_dwell_spin.setRange(0.1, 600.0)
        self.custom_dwell_spin.setDecimals(2)
        self.custom_dwell_spin.setSuffix(" s")
        self.custom_dwell_spin.setFixedWidth(104)
        mode_grid.addWidget(self.dwell_demo_rb, 0, 0)
        mode_grid.addWidget(self.dwell_official_rb, 0, 1)
        mode_grid.addWidget(self.dwell_custom_rb, 1, 0)
        mode_grid.addWidget(self.custom_dwell_spin, 1, 1, alignment=Qt.AlignmentFlag.AlignLeft)
        dwell_lay.addLayout(mode_grid)

        timing_row = QHBoxLayout()
        timing_row.setSpacing(8)
        self.settle_spin = QDoubleSpinBox()
        self.settle_spin.setRange(0.0, 10.0)
        self.settle_spin.setSingleStep(0.05)
        self.settle_spin.setSuffix(" s")
        self.settle_spin.setFixedWidth(92)
        self.post_hold_spin = QDoubleSpinBox()
        self.post_hold_spin.setRange(0.0, 10.0)
        self.post_hold_spin.setSingleStep(0.05)
        self.post_hold_spin.setSuffix(" s")
        self.post_hold_spin.setFixedWidth(92)
        timing_row.addWidget(QLabel("Settle (G4):"))
        timing_row.addWidget(self.settle_spin)
        timing_row.addSpacing(8)
        timing_row.addWidget(QLabel("Post-Hold (G4):"))
        timing_row.addWidget(self.post_hold_spin)
        timing_row.addStretch(1)
        dwell_lay.addLayout(timing_row)
        layout.addWidget(dwell_box)

        # 3. Hardware & Chamber Layout (escaped &&, compact zero-clipping grid)
        hw_box = QGroupBox("Hardware && Chamber Layout")
        hw_form = QFormLayout(hw_box)
        hw_form.setSpacing(5)
        hw_form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.ExpandingFieldsGrow)

        self.layout_combo = QComboBox()
        for key, (label, _, _) in LAYOUT_PRESETS.items():
            self.layout_combo.addItem(label, userData=key)
        hw_form.addRow("Wafer Layout:", self.layout_combo)

        centers_row = QHBoxLayout()
        centers_row.setSpacing(6)
        self.wafer_y_spin = QDoubleSpinBox()
        self.wafer_y_spin.setRange(140.0, 230.0)
        self.wafer_y_spin.setDecimals(2)
        self.wafer_y_spin.setSuffix(" mm")
        self.wafer_y_spin.setFixedWidth(108)
        self.chamber_y_spin = QDoubleSpinBox()
        self.chamber_y_spin.setRange(50.0, 180.0)
        self.chamber_y_spin.setDecimals(2)
        self.chamber_y_spin.setSuffix(" mm")
        self.chamber_y_spin.setFixedWidth(108)
        centers_row.addWidget(QLabel("Wafer:"))
        centers_row.addWidget(self.wafer_y_spin)
        centers_row.addSpacing(6)
        centers_row.addWidget(QLabel("Chamber:"))
        centers_row.addWidget(self.chamber_y_spin)
        centers_row.addStretch(1)
        hw_form.addRow("Center Y:", centers_row)

        drive_row = QHBoxLayout()
        drive_row.setSpacing(8)
        self.gear_combo = QComboBox()
        for gr in GEAR_RATIO_OPTIONS:
            self.gear_combo.addItem(f"{gr:.0f}:1", userData=gr)
        self.microstep_combo = QComboBox()
        for ms in MICROSTEPPING_OPTIONS:
            self.microstep_combo.addItem(f"1/{ms}", userData=ms)
        drive_row.addWidget(QLabel("Gear:"))
        drive_row.addWidget(self.gear_combo, stretch=1)
        drive_row.addWidget(QLabel("Microstep:"))
        drive_row.addWidget(self.microstep_combo, stretch=1)
        hw_form.addRow("Drive Train:", drive_row)

        self.release_end_chk = QCheckBox("Release motors at job end ($1=25 once)")
        hw_form.addRow(self.release_end_chk)
        layout.addWidget(hw_box)

        # 4. Structured Live Computed Hardware Summary Card (fully visible without scrolling!)
        sum_box = QGroupBox("Live Computed Hardware Summary")
        sum_outer = QVBoxLayout(sum_box)
        sum_outer.setContentsMargins(4, 4, 4, 4)
        sum_card = QFrame()
        sum_card.setObjectName("summaryCard")
        s_grid = QGridLayout(sum_card)
        s_grid.setContentsMargins(8, 6, 8, 6)
        s_grid.setHorizontalSpacing(8)
        s_grid.setVerticalSpacing(4)

        def _make_row(row_i: int, key_text: str) -> tuple[QLabel, QLabel]:
            k_lbl = QLabel(key_text)
            k_lbl.setStyleSheet("color: #94a3b8; font-size: 8.5pt; border: none; background: transparent;")
            v_lbl = QLabel("--")
            v_lbl.setStyleSheet("color: #f8fafc; font-family: 'Consolas', monospace; font-size: 9pt; font-weight: 600; border: none; background: transparent;")
            b_lbl = QLabel("")
            b_lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
            b_lbl.setStyleSheet("border: none; background: transparent;")
            s_grid.addWidget(k_lbl, row_i, 0)
            s_grid.addWidget(v_lbl, row_i, 1)
            s_grid.addWidget(b_lbl, row_i, 2, alignment=Qt.AlignmentFlag.AlignRight)
            return v_lbl, b_lbl

        self.sum_steps_val, self.sum_steps_badge = _make_row(0, "GRBL $100 / $101")
        self.sum_rate_val, self.sum_rate_badge = _make_row(1, "Peak Step Rate")
        self.sum_feed_val, self.sum_feed_badge = _make_row(2, "Effective Feed / Dwell")
        self.sum_err_val, self.sum_err_badge = _make_row(3, "Worst-Case Pad Error")
        self.sum_cov_val, self.sum_cov_badge = _make_row(4, "Wafer Coverage / Min γ")
        s_grid.setColumnStretch(1, 1)

        self.sum_error_banner = QLabel("")
        self.sum_error_banner.setWordWrap(True)
        self.sum_error_banner.setVisible(False)
        self.sum_error_banner.setStyleSheet("color: #f87171; font-size: 8.5pt; border: none; background: transparent;")
        s_grid.addWidget(self.sum_error_banner, 5, 0, 1, 3)

        sum_outer.addWidget(sum_card)
        layout.addWidget(sum_box)

        # 5. Preset Save / Load
        pre_box = QGroupBox("Saved Tuning Presets")
        pre_lay = QVBoxLayout(pre_box)
        pre_lay.setSpacing(6)
        self.preset_combo = QComboBox()
        self._reload_preset_combo()
        pre_lay.addWidget(self.preset_combo)
        pre_btns = QHBoxLayout()
        self.load_preset_btn = QPushButton("Load")
        self.save_preset_btn = QPushButton("Save As...")
        self.del_preset_btn = QPushButton("Delete")
        pre_btns.addWidget(self.load_preset_btn)
        pre_btns.addWidget(self.save_preset_btn)
        pre_btns.addWidget(self.del_preset_btn)
        pre_lay.addLayout(pre_btns)
        layout.addWidget(pre_box)

        layout.addStretch(1)
        return panel

    @staticmethod
    def _make_kpi_card(title: str, initial_val: str) -> tuple[QFrame, QLabel]:
        card = QFrame()
        card.setObjectName("kpiCard")
        card.setFixedHeight(54)
        lay = QVBoxLayout(card)
        lay.setContentsMargins(10, 5, 10, 5)
        lay.setSpacing(2)
        hdr = QLabel(title)
        hdr.setStyleSheet("color: #94a3b8; font-size: 7.5pt; font-weight: 700; letter-spacing: 0.5px; border: none; background: transparent;")
        val = QLabel(initial_val)
        val.setStyleSheet("color: #f8fafc; font-family: 'Consolas', monospace; font-size: 10pt; font-weight: 700; border: none; background: transparent;")
        lay.addWidget(hdr)
        lay.addWidget(val)
        return card, val

    def _build_center_panel(self) -> QWidget:
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)

        # 5 Structured Telemetry KPI Cards
        kpi_row = QHBoxLayout()
        kpi_row.setSpacing(8)
        hx, hy = fw_cfg.HOME_END_EFFECTOR_IK_XY_MM
        c_xy, self.telem_xy_lbl = self._make_kpi_card("XY POSITION", f"{hx:.2f}, {hy:.2f} mm")
        c_ang, self.telem_angles_lbl = self._make_kpi_card(
            "JOINT ANGLES (L / R)",
            f"{fw_cfg.IK_HOME_ANGLE_LEFT_DEG:.2f}° / {fw_cfg.IK_HOME_ANGLE_RIGHT_DEG:.2f}°",
        )
        c_gam, self.telem_gamma_lbl = self._make_kpi_card(
            "TRANSMISSION γ", f"{HOME_TRANSMISSION_ANGLE_DEG:.1f}°"
        )
        c_coil, self.telem_coils_lbl = self._make_kpi_card("COIL STATE", "N/A")
        c_home, self.telem_home_lbl = self._make_kpi_card("HOMING", "N/A")
        for card in (c_xy, c_ang, c_gam, c_coil, c_home):
            kpi_row.addWidget(card, stretch=1)

        layout.addLayout(kpi_row)
        self.canvas = WaferCanvas(self)
        layout.addWidget(self.canvas, stretch=1)
        return panel

    def _build_console_panel(self) -> QFrame:
        frame = QFrame()
        frame.setObjectName("consoleBar")
        lay = QVBoxLayout(frame)
        lay.setContentsMargins(8, 6, 8, 6)
        lay.setSpacing(6)

        top_row = QHBoxLayout()
        top_row.setSpacing(8)
        self.toggle_console_btn = QPushButton("▶ Show Serial && G-Code Console (0)")
        self.toggle_console_btn.setMinimumWidth(245)
        self.clear_log_btn = QPushButton("Clear")
        self.clear_log_btn.setFixedWidth(68)
        self.raw_cmd_edit = QLineEdit()
        self.raw_cmd_edit.setPlaceholderText("Raw GRBL command (e.g. ? or $$) — disabled until connected")
        self.raw_send_btn = QPushButton("Send")
        self.raw_send_btn.setFixedWidth(72)
        top_row.addWidget(self.toggle_console_btn)
        top_row.addWidget(self.clear_log_btn)
        top_row.addWidget(self.raw_cmd_edit, stretch=1)
        top_row.addWidget(self.raw_send_btn)
        lay.addLayout(top_row)

        self.console_log = QPlainTextEdit()
        self.console_log.setReadOnly(True)
        self.console_log.setMaximumBlockCount(1500)
        lay.addWidget(self.console_log)
        return frame

    # -------------------------------------------------------------------------
    # SIGNALS & CONFIG SYNCHRONIZATION
    # -------------------------------------------------------------------------
    def _wire_signals(self) -> None:
        self.dry_run_chk.toggled.connect(self._on_dry_run_toggled)
        self.fast_fwd_chk.toggled.connect(self._on_fast_fwd_toggled)
        self.refresh_ports_btn.clicked.connect(self._refresh_ports)
        self.connect_btn.clicked.connect(self._on_connect_clicked)
        self.clear_fault_btn.clicked.connect(self._on_clear_fault_clicked)
        self.estop_btn.clicked.connect(self._on_estop_clicked)

        self.pattern_combo.currentTextChanged.connect(self._on_pattern_changed)
        self.export_gcode_btn.clicked.connect(self._on_export_gcode)
        self.clear_custom_btn.clicked.connect(self._on_clear_custom)
        self.load_csv_btn.clicked.connect(self._on_load_csv)
        self.save_csv_btn.clicked.connect(self._on_save_csv)
        self.canvas.pad_clicked.connect(self._on_canvas_pad_clicked)

        self.start_btn.clicked.connect(self._on_start_clicked)
        self.pause_btn.clicked.connect(self._on_pause_clicked)
        self.resume_btn.clicked.connect(self._on_resume_clicked)
        self.stop_safely_btn.clicked.connect(self._on_stop_safely_clicked)

        self.set_home_btn.clicked.connect(self._on_set_home_clicked)
        self.retract_btn.clicked.connect(self._on_retract_clicked)
        self.deploy_btn.clicked.connect(self._on_deploy_clicked)
        self.jog_btn.clicked.connect(self._on_jog_clicked)

        # Tuning controls (sliders <-> spinboxes strictly synced without feedback loops)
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
            sig.connect(self._on_tuning_changed)

        for rb in (self.dwell_demo_rb, self.dwell_official_rb, self.dwell_custom_rb):
            rb.toggled.connect(self._on_tuning_changed)
        self.layout_combo.currentIndexChanged.connect(self._on_layout_preset_changed)
        self.gear_combo.currentIndexChanged.connect(self._on_drive_train_changed)
        self.microstep_combo.currentIndexChanged.connect(self._on_drive_train_changed)
        self.release_end_chk.toggled.connect(self._on_tuning_changed)

        self.load_preset_btn.clicked.connect(self._on_load_preset)
        self.save_preset_btn.clicked.connect(self._on_save_preset)
        self.del_preset_btn.clicked.connect(self._on_delete_preset)

        # Console controls
        self.toggle_console_btn.clicked.connect(self._on_toggle_console)
        self.clear_log_btn.clicked.connect(self._on_clear_log)
        self.raw_send_btn.clicked.connect(self._on_send_raw)
        self.raw_cmd_edit.returnPressed.connect(self._on_send_raw)

        # Worker -> GUI signals (Qt QueuedConnection across threads)
        self.worker.telemetry_updated.connect(self._on_telemetry_signal)
        self.worker.log_received.connect(self._append_log)
        self.worker.error_occurred.connect(self._on_error_signal)
        self.worker.job_finished.connect(self._on_job_finished)

    @staticmethod
    def _set_slider_silent(slider: QSlider, val: int) -> None:
        blocked = slider.blockSignals(True)
        slider.setValue(val)
        slider.blockSignals(blocked)

    @staticmethod
    def _set_badge_pill(lbl: QLabel, text: str, bg: str, fg: str, border: str) -> None:
        lbl.setText(text)
        lbl.setStyleSheet(
            f"background-color: {bg}; color: {fg}; border: 1px solid {border}; "
            f"border-radius: 4px; padding: 1px 7px; font-size: 8pt; font-weight: 700;"
        )

    def _reload_preset_combo(self) -> None:
        self.preset_combo.clear()
        self.preset_combo.addItems(list(self._presets.keys()))

    def _apply_config_to_widgets(self, cfg_obj: ProberConfig) -> None:
        self._syncing_widgets = True
        try:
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
            is_custom_layout = cfg_obj.layout_preset == "custom"
            self.wafer_y_spin.setEnabled(is_custom_layout)
            self.chamber_y_spin.setEnabled(is_custom_layout)
            self.wafer_y_spin.setValue(cfg_obj.wafer_center_y_mm)
            self.chamber_y_spin.setValue(cfg_obj.chamber_center_y_mm)

            idx_gear = self.gear_combo.findData(cfg_obj.gear_ratio)
            if idx_gear >= 0:
                self.gear_combo.setCurrentIndex(idx_gear)
            idx_ms = self.microstep_combo.findData(cfg_obj.microstepping)
            if idx_ms >= 0:
                self.microstep_combo.setCurrentIndex(idx_ms)
            self.release_end_chk.setChecked(cfg_obj.release_at_end)
            self.jog_y_spin.setValue(cfg_obj.wafer_center_y_mm)
        finally:
            self._syncing_widgets = False
        self._update_summary_card()

    def _read_config_from_widgets(self) -> ProberConfig:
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
            step_mm=float(self.config.step_mm),
            dwell_mode=dmode,
            custom_dwell_s=float(self.custom_dwell_spin.value()),
            settle_time_s=float(self.settle_spin.value()),
            post_dwell_hold_s=float(self.post_hold_spin.value()),
            layout_preset=str(self.layout_combo.currentData()),
            wafer_center_y_mm=float(self.wafer_y_spin.value()),
            chamber_center_y_mm=float(self.chamber_y_spin.value()),
            gear_ratio=float(self.gear_combo.currentData()),
            microstepping=int(self.microstep_combo.currentData()),
            release_at_end=bool(self.release_end_chk.isChecked()),
        )

    def _on_layout_preset_changed(self) -> None:
        if self._syncing_widgets:
            return
        key = str(self.layout_combo.currentData())
        _, wy, cy = LAYOUT_PRESETS[key]
        self._syncing_widgets = True
        try:
            is_custom = key == "custom"
            self.wafer_y_spin.setEnabled(is_custom)
            self.chamber_y_spin.setEnabled(is_custom)
            if not is_custom:
                self.wafer_y_spin.setValue(wy)
                self.chamber_y_spin.setValue(cy)
                self.jog_y_spin.setValue(wy)
        finally:
            self._syncing_widgets = False
        self._on_tuning_changed()

    def _on_drive_train_changed(self) -> None:
        if self._syncing_widgets:
            return
        self._hardware_confirmed = False
        self._on_tuning_changed()

    def _on_tuning_changed(self) -> None:
        if self._syncing_widgets:
            return
        self.custom_dwell_spin.setEnabled(self.dwell_custom_rb.isChecked())
        try:
            new_cfg = self._read_config_from_widgets()
            new_cfg.validate()
            self.config = new_cfg
            if not self.session.is_streaming:
                self.session.update_config(self.config)
            self.sum_error_banner.setVisible(False)
            self._update_summary_card()
            self._refresh_pattern_preview()
        except Exception as exc:
            self.sum_error_banner.setText(f"Invalid config: {exc}")
            self.sum_error_banner.setVisible(True)

    def _update_summary_card(self) -> None:
        m = compute_config_metrics(self.config)
        self.sum_steps_val.setText(f"{m.steps_per_deg:.3f} steps/deg ({m.steps_per_rev:,}/rev)")
        self._set_badge_pill(
            self.sum_steps_badge,
            f"1/{self.config.microstepping} × {self.config.gear_ratio:g}:1",
            "#1e293b",
            "#cbd5e1",
            "#334155",
        )

        self.sum_rate_val.setText(f"{m.peak_step_rate_hz:,.1f} / 30,000 Hz")
        if m.uno_step_limit_ok:
            self._set_badge_pill(self.sum_rate_badge, "UNO OK", "#102a1f", "#4ade80", "#166534")
        else:
            self._set_badge_pill(self.sum_rate_badge, "OVER 30 kHz", "#451215", "#f87171", "#b91c1c")

        self.sum_feed_val.setText(f"{m.effective_feed_deg_min:.1f} deg/m  |  {m.active_dwell_s:.2f} s")
        self._set_badge_pill(
            self.sum_feed_badge,
            f"{self.config.speed_scale_pct}% SCALE",
            "#13264d",
            "#93c5fd",
            "#1d4ed8",
        )

        self.sum_err_val.setText(f"{m.worst_case_pad_error_mm:.4f} mm")
        if m.accuracy_spec_ok:
            self._set_badge_pill(self.sum_err_badge, "PASS ≤ 0.25", "#102a1f", "#4ade80", "#166534")
        else:
            self._set_badge_pill(self.sum_err_badge, "> 0.25 (GEAR REQ)", "#3b240b", "#fbbf24", "#b45309")

        self.sum_cov_val.setText(f"{m.reachable_pads}/{m.total_pads} pads  |  γ {m.min_gamma_deg:.1f}°")
        if m.min_gamma_deg >= 25.0:
            self._set_badge_pill(self.sum_cov_badge, "γ SAFE", "#102a1f", "#4ade80", "#166534")
        else:
            self._set_badge_pill(self.sum_cov_badge, "γ < 25° RIM", "#3b240b", "#fbbf24", "#b45309")

    # -------------------------------------------------------------------------
    # CONNECTION & SAFETY HANDLERS
    # -------------------------------------------------------------------------
    def _on_dry_run_toggled(self, dry_run: bool) -> None:
        self.mode_stack.setCurrentIndex(0 if dry_run else 1)
        if not dry_run:
            self._hardware_confirmed = False
            self._refresh_ports()

    def _on_fast_fwd_toggled(self, enabled: bool) -> None:
        if self.mock_transport is not None:
            self.mock_transport.set_time_scale(10.0 if enabled else 1.0)

    def _refresh_ports(self) -> None:
        self.port_combo.clear()
        ports = list_serial_ports()
        if not ports:
            self.port_combo.addItem("No COM ports detected", userData="")
        else:
            for dev, label in ports:
                self.port_combo.addItem(label, userData=dev)

    def _on_connect_clicked(self) -> None:
        if self._latest_telemetry.state != MachineState.DISCONNECTED:
            self.session.disconnect()
            self.mock_transport = None
            return

        if self.dry_run_chk.isChecked():
            scale = 10.0 if self.fast_fwd_chk.isChecked() else 1.0
            transport = MockGrblTransport(time_scale=scale)
            self.mock_transport = transport
            self.session.connect(transport)
            self._append_log(
                "[INFO] Dry-Run connected. Click 'Set Home (G92)' to sync origin, then 'Start Job'."
            )
            return

        port = str(self.port_combo.currentData() or "")
        if not port:
            QMessageBox.warning(
                self,
                "No Serial Port",
                "No COM port selected. Plug in Arduino Uno or switch to Dry-Run Mode.",
            )
            return
        baud = int(self.baud_combo.currentText())
        try:
            self.mock_transport = None
            self.session.connect_async(PySerialGrblTransport(port=port, baud=baud))
            self._append_log(
                f"[INFO] Connecting to live Arduino Uno on {port} ({baud} baud)..."
            )
        except Exception as exc:
            QMessageBox.critical(self, "Connection Failed", str(exc))

    def _confirm_live_hardware(self) -> bool:
        if self.dry_run_chk.isChecked():
            return True
        if self._hardware_confirmed:
            return True

        m = compute_config_metrics(self.config)
        reply = QMessageBox.warning(
            self,
            "Confirm Live Hardware Drive Parameters",
            (
                f"You are about to command a LIVE Arduino Uno:\n\n"
                f"  • Microstepping : 1/{self.config.microstepping}\n"
                f"  • Gear Ratio    : {self.config.gear_ratio:g}:1\n"
                f"  • GRBL $100/$101: {m.steps_per_deg:.3f} steps/deg\n"
                f"  • Speed Scale   : {self.config.speed_scale_pct}% ({m.effective_feed_deg_min:.1f} deg/min)\n"
                f"  • Wafer / Chmb Y: {self.config.wafer_center_y_mm:.1f} / {self.config.chamber_center_y_mm:.2f} mm\n\n"
                f"Mismatching GEAR_RATIO on a 1:1 direct-drive rig causes scaled travel!\n"
                f"Proceed with these live GRBL settings?"
            ),
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        if reply == QMessageBox.StandardButton.Yes:
            self._hardware_confirmed = True
            return True
        return False

    # -------------------------------------------------------------------------
    # PATTERN, EXPORT & JOB STREAMING
    # -------------------------------------------------------------------------
    def _on_pattern_changed(self, pattern_name: str) -> None:
        is_custom = pattern_name == PatternType.CUSTOM.value
        self.canvas.set_custom_click_enabled(is_custom)
        self.custom_tools_widget.setVisible(is_custom)
        self.clear_custom_btn.setEnabled(is_custom)
        self.load_csv_btn.setEnabled(is_custom)
        self.save_csv_btn.setEnabled(is_custom)
        self._refresh_pattern_preview()

    def _on_canvas_pad_clicked(self, x_mm: float, y_mm: float) -> None:
        pt = (round(x_mm, 4), round(y_mm, 4))
        if pt in self._custom_points:
            self._custom_points.remove(pt)
        else:
            self._custom_points.append(pt)
        self._refresh_pattern_preview()

    def _on_clear_custom(self) -> None:
        self._custom_points.clear()
        self._refresh_pattern_preview()

    def _on_load_csv(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, "Load Custom Waypoints CSV", str(_REPO_ROOT), "CSV Files (*.csv)"
        )
        if not path:
            return
        try:
            self._custom_points = load_waypoints_csv(path)
            self._refresh_pattern_preview()
        except Exception as exc:
            QMessageBox.warning(self, "CSV Load Failed", str(exc))

    def _on_save_csv(self) -> None:
        if not self._custom_points:
            QMessageBox.information(
                self, "No Custom Pads", "Click pads on the wafer map first before saving CSV."
            )
            return
        path, _ = QFileDialog.getSaveFileName(
            self,
            "Save Custom Waypoints CSV",
            str(_REPO_ROOT / "custom_pads.csv"),
            "CSV Files (*.csv)",
        )
        if path:
            try:
                save_waypoints_csv(path, self._custom_points)
            except OSError as exc:
                QMessageBox.warning(self, "CSV Save Failed", str(exc))

    def _refresh_pattern_preview(self) -> None:
        pat = generate_pattern(
            self.pattern_combo.currentText(),
            wafer_center_y_mm=self.config.wafer_center_y_mm,
            chamber_center_y_mm=self.config.chamber_center_y_mm,
            custom_points=self._custom_points,
        )
        self._current_pattern = pat
        self.pattern_info_lbl.setText(
            f"{len(pat.waypoints)} reachable pads  |  {len(pat.skipped_points)} skipped / out-of-bounds"
        )
        if not self.session.is_streaming:
            self.progress_bar.setMaximum(max(1, len(pat.waypoints)))
            self.progress_bar.setValue(0)
            self.progress_lbl.setText(f"Ready: {len(pat.waypoints)} pads planned")

        travel = wrap_with_home(pat.waypoints, self.config.chamber_center_y_mm) if pat.waypoints else ()
        self.canvas.set_scene(
            wafer_center_y_mm=self.config.wafer_center_y_mm,
            chamber_center_y_mm=self.config.chamber_center_y_mm,
            all_grid_pads=pat.all_grid_pads,
            planned_pads=pat.waypoints,
            skipped_pads=pat.skipped_points,
            travel_path=travel,
        )
        self.canvas.update_pose(self._latest_telemetry, force=True)

    def _build_current_program(self):
        if self._current_pattern is None or not self._current_pattern.waypoints:
            raise ValueError("Selected pattern has no reachable pads.")
        ctrl = build_controller(self.config)
        run_wps = prepend_home(self._current_pattern.waypoints, ctrl.chamber_center_y_mm)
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
                self._append_log(f"[EXPORT] Saved {len(program.lines)} lines to {path}")
            except OSError as exc:
                QMessageBox.warning(self, "G-Code Export Failed", str(exc))

    def _on_start_clicked(self) -> None:
        if not self._confirm_live_hardware():
            return
        try:
            self.session.update_config(self.config)
            program, n_pads = self._build_current_program()
            self.session.start_program(program, total_pads=n_pads)
        except Exception as exc:
            QMessageBox.warning(self, "Cannot Start Job", str(exc))

    def _on_pause_clicked(self) -> None:
        try:
            self.session.pause()
        except Exception as exc:
            self._append_log(f"[ERR] {exc}")

    def _on_resume_clicked(self) -> None:
        try:
            self.session.resume()
        except Exception as exc:
            self._append_log(f"[ERR] {exc}")

    def _on_stop_safely_clicked(self) -> None:
        self.session.stop_safely()

    def _on_estop_clicked(self) -> None:
        self.session.emergency_stop()

    def _on_clear_fault_clicked(self) -> None:
        try:
            self.session.clear_fault()
        except Exception as exc:
            QMessageBox.warning(self, "Clear Fault Failed", str(exc))

    def _on_set_home_clicked(self) -> None:
        try:
            self._just_homed_hint = True
            self.session.set_home_g92()
            self.progress_lbl.setText(
                f"Homed ({fw_cfg.IK_HOME_ANGLE_LEFT_DEG:.1f}°, {fw_cfg.IK_HOME_ANGLE_RIGHT_DEG:.1f}°) "
                "— remove alignment jig before moving"
            )
        except Exception as exc:
            self._just_homed_hint = False
            QMessageBox.warning(self, "Set Home Failed", str(exc))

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

    def _on_jog_clicked(self) -> None:
        if not self._confirm_live_hardware():
            return
        try:
            self._just_homed_hint = False
            self.session.update_config(self.config)
            self.session.manual_jog_xy(self.jog_x_spin.value(), self.jog_y_spin.value())
        except Exception as exc:
            QMessageBox.warning(self, "Manual Jog Rejected", str(exc))

    # -------------------------------------------------------------------------
    # PRESETS & COLLAPSIBLE CONSOLE
    # -------------------------------------------------------------------------
    def _on_load_preset(self) -> None:
        name = self.preset_combo.currentText()
        if name not in self._presets:
            return
        self._hardware_confirmed = False
        self.config = self._presets[name]
        self._apply_config_to_widgets(self.config)
        if not self.session.is_streaming:
            self.session.update_config(self.config)
        self._refresh_pattern_preview()
        self._append_log(f"[PRESET] Loaded '{name}'.")

    def _on_save_preset(self) -> None:
        name, ok = QInputDialog.getText(self, "Save Tuning Preset", "Preset name:")
        if not ok or not name.strip():
            return
        try:
            self._presets = self.preset_store.save_preset(name.strip(), self.config)
            self._reload_preset_combo()
            self.preset_combo.setCurrentText(name.strip())
            self._append_log(f"[PRESET] Saved '{name.strip()}' to {self.preset_store.path}.")
        except Exception as exc:
            QMessageBox.warning(self, "Save Preset Failed", str(exc))

    def _on_delete_preset(self) -> None:
        name = self.preset_combo.currentText()
        if not name:
            return
        self._presets = self.preset_store.delete_preset(name)
        self._reload_preset_combo()

    def _update_console_toggle_label(self) -> None:
        arrow = "▼ Hide" if self._console_expanded else "▶ Show"
        self.toggle_console_btn.setText(
            f"{arrow} Serial && G-Code Console ({self._log_line_count})"
        )

    def _set_console_expanded(self, expanded: bool) -> None:
        self._console_expanded = bool(expanded)
        self.console_log.setVisible(self._console_expanded)
        self._update_console_toggle_label()
        total_h = max(400, self.main_v_splitter.height() or (self.height() - 80))
        if self._console_expanded:
            self.console_group.setMinimumHeight(135)
            self.console_group.setMaximumHeight(340)
            self.main_v_splitter.setSizes([max(260, total_h - self._CONSOLE_EXPANDED_H), self._CONSOLE_EXPANDED_H])
        else:
            self.console_group.setMinimumHeight(self._CONSOLE_COLLAPSED_H)
            self.console_group.setMaximumHeight(self._CONSOLE_COLLAPSED_H)
            self.main_v_splitter.setSizes([max(300, total_h - self._CONSOLE_COLLAPSED_H), self._CONSOLE_COLLAPSED_H])

    def _on_toggle_console(self) -> None:
        self._set_console_expanded(not self._console_expanded)

    def _on_clear_log(self) -> None:
        self.console_log.clear()
        self._log_line_count = 0
        self._update_console_toggle_label()

    def _on_send_raw(self) -> None:
        cmd = self.raw_cmd_edit.text().strip()
        if not cmd:
            return
        try:
            self.session.send_raw_command(cmd)
            self.raw_cmd_edit.clear()
        except Exception as exc:
            QMessageBox.warning(self, "Console Locked / Error", str(exc))

    # -------------------------------------------------------------------------
    # TELEMETRY & LOG SLOTS
    # -------------------------------------------------------------------------
    def _on_telemetry_signal(self, _snap: TelemetrySnapshot) -> None:
        # Always pull the freshest thread-safe snapshot so queued background signals
        # can never overwrite a newer synchronous main-thread transition (e.g. Set Home).
        latest = self.session.snapshot()
        self._latest_telemetry = latest
        self._update_telemetry_ui(latest, force_canvas=False)

    @staticmethod
    def _repolish(widget: QWidget, obj_name: str) -> None:
        if widget.objectName() != obj_name:
            widget.setObjectName(obj_name)
            widget.style().unpolish(widget)
            widget.style().polish(widget)

    def _update_telemetry_ui(self, snap: TelemetrySnapshot, *, force_canvas: bool) -> None:
        st = snap.state
        bg, border, dot_c, fg = _STATE_PILL_STYLES[st]
        self.status_pill.setStyleSheet(
            f"QFrame {{ background-color: {bg}; border: 1px solid {border}; border-radius: 13px; }}"
        )
        self.status_dot.setStyleSheet(
            f"color: {dot_c}; border: none; background: transparent; font-size: 10pt;"
        )
        self.status_text.setText(st.value)
        self.status_text.setStyleSheet(
            f"color: {fg}; border: none; background: transparent; font-weight: 700; font-size: 9pt;"
        )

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

        self.connect_btn.setEnabled(not connecting)
        self.connect_btn.setText(
            "Connecting..." if connecting else ("Disconnect" if connected else "Connect")
        )
        self._repolish(self.connect_btn, "" if (connected or connecting) else "connectBtnPrimary")
        self.dry_run_chk.setEnabled(not connected and not connecting)
        self.live_hw_btn.setEnabled(not connected and not connecting)
        self.port_combo.setEnabled(not connected and not connecting)
        self.refresh_ports_btn.setEnabled(not connected and not connecting)
        self.baud_combo.setEnabled(not connected and not connecting)

        self.estop_btn.setEnabled(connected)
        self.clear_fault_btn.setVisible(st == MachineState.FAULT)
        self.clear_fault_btn.setEnabled(st == MachineState.FAULT)

        # Start / Stream controls + clear explanatory tooltips
        self.start_btn.setEnabled(ready_to_move)
        if not connected:
            self.start_btn.setToolTip("Connect first (Dry-Run or Live Hardware).")
        elif st == MachineState.FAULT:
            self.start_btn.setToolTip("Clear Fault ($X) and Set Home (G92) first.")
        elif snap.requires_rehome or not snap.is_homed:
            self.start_btn.setToolTip("Click 'Set Home (G92)' first to sync GRBL origin.")
        elif streaming:
            self.start_btn.setToolTip("A probing job is currently running.")
        else:
            self.start_btn.setToolTip("Start streaming the selected probing pattern.")

        self.pause_btn.setEnabled(st in (MachineState.MOVING, MachineState.SETTLING, MachineState.PROBING))
        self.pause_btn.setToolTip("Immediately send GRBL feed hold (!)" if self.pause_btn.isEnabled() else "Only available while moving or probing.")
        self.resume_btn.setEnabled(st == MachineState.PAUSED)
        self.resume_btn.setToolTip("Immediately send GRBL cycle start (~)" if self.resume_btn.isEnabled() else "Only available while paused.")
        self.stop_safely_btn.setEnabled(streaming and st != MachineState.STOPPING)
        self.stop_safely_btn.setToolTip(
            "Stopping safely after current dwell/move..."
            if st == MachineState.STOPPING
            else ("Retract probe and return safely to home." if streaming else "No active job to stop.")
        )

        # Homing & Manual controls
        needs_home_highlight = idle and (snap.requires_rehome or not snap.is_homed)
        self.set_home_btn.setEnabled(idle)
        self._repolish(self.set_home_btn, "rehomeBtnHighlight" if needs_home_highlight else "")
        if not connected:
            self.set_home_btn.setToolTip("Connect first before setting GRBL home origin.")
        elif snap.requires_rehome:
            self.set_home_btn.setToolTip("Required after Emergency Stop: syncs G92 to stacked base-bar home datum.")
        else:
            self.set_home_btn.setToolTip(
                f"Send G92 to sync GRBL origin to stacked base-bar datum ({fw_cfg.IK_HOME_ANGLE_LEFT_DEG:.1f}°, {fw_cfg.IK_HOME_ANGLE_RIGHT_DEG:.1f}°). Remove alignment jig before moving."
            )
        self.rehome_banner.setVisible(connected and snap.requires_rehome)

        self.retract_btn.setEnabled(idle)
        self.deploy_btn.setEnabled(ready_to_move)
        self.deploy_btn.setToolTip(
            "Deploy Z-probe onto current XY location."
            if ready_to_move
            else "Connect and Set Home (G92) first before deploying probe."
        )
        self.jog_btn.setEnabled(ready_to_move)
        if not connected:
            self.jog_btn.setToolTip("Connect and Set Home (G92) first.")
        elif not ready_to_move:
            self.jog_btn.setToolTip("Click 'Set Home (G92)' first (and wait until Idle).")
        else:
            self.jog_btn.setToolTip("Auto-retracts probe if deployed, then moves safely to target XY.")

        # Safeguard 2: lock manual raw console during active streaming
        console_unlocked = connected and not streaming
        self.raw_cmd_edit.setEnabled(console_unlocked)
        self.raw_send_btn.setEnabled(console_unlocked)
        if not connected:
            self.raw_cmd_edit.setPlaceholderText("Raw GRBL command — connect first")
            self.raw_cmd_edit.setToolTip("Connect first to send manual GRBL commands.")
        elif streaming:
            self.raw_cmd_edit.setPlaceholderText("Console locked while job is running (prevents 'ok' desync)")
            self.raw_cmd_edit.setToolTip("Disabled while job is running to prevent GRBL 'ok' desync.")
        else:
            self.raw_cmd_edit.setPlaceholderText("Enter raw GRBL command (e.g. ? or $$) and press Enter")
            self.raw_cmd_edit.setToolTip("Send a raw command while controller is Idle.")

        # Progress bar & readout
        if streaming or not connected or snap.requires_rehome:
            self._just_homed_hint = False
        if st in (MachineState.STOPPING, MachineState.CONNECTING) and snap.status_message:
            self.progress_lbl.setText(snap.status_message)
        elif snap.total_pads > 0 and (streaming or len(snap.completed_pads) > 0):
            done_cnt = len(snap.completed_pads)
            self.progress_bar.setMaximum(snap.total_pads)
            self.progress_bar.setValue(done_cnt)
            eta_txt = f"{snap.eta_s:.1f} s" if streaming else "0.0 s"
            self.progress_lbl.setText(
                f"Pad {done_cnt} / {snap.total_pads}  |  Elapsed: {snap.elapsed_s:.1f} s  |  ETA: {eta_txt}"
            )
        elif self._just_homed_hint and ready_to_move:
            self.progress_lbl.setText(
                f"Homed ({fw_cfg.IK_HOME_ANGLE_LEFT_DEG:.1f}°, {fw_cfg.IK_HOME_ANGLE_RIGHT_DEG:.1f}°) "
                "— remove alignment jig before moving"
            )
        elif self._current_pattern is not None:
            self.progress_bar.setMaximum(max(1, len(self._current_pattern.waypoints)))
            self.progress_bar.setValue(0)
            self.progress_lbl.setText(f"Ready: {len(self._current_pattern.waypoints)} pads planned")

        # 5 KPI Cards (honest N/A when Disconnected!)
        self.telem_xy_lbl.setText(f"{snap.x_mm:6.2f}, {snap.y_mm:6.2f} mm")
        self.telem_angles_lbl.setText(f"{snap.theta_l_deg:6.2f}° / {snap.theta_r_deg:6.2f}°")

        g_color = "#4ade80" if snap.gamma_deg >= 30.0 else ("#fbbf24" if snap.gamma_deg >= 20.0 else "#f87171")
        self.telem_gamma_lbl.setText(f"{snap.gamma_deg:5.1f}°")
        self.telem_gamma_lbl.setStyleSheet(
            f"color: {g_color}; font-family: 'Consolas', monospace; font-size: 10pt; font-weight: 700; border: none; background: transparent;"
        )

        if not connected:
            self.telem_coils_lbl.setText("N/A")
            self.telem_coils_lbl.setStyleSheet(
                "color: #64748b; font-family: 'Consolas', monospace; font-size: 10pt; font-weight: 700; border: none; background: transparent;"
            )
            self.telem_home_lbl.setText("N/A")
            self.telem_home_lbl.setStyleSheet(
                "color: #64748b; font-family: 'Consolas', monospace; font-size: 10pt; font-weight: 700; border: none; background: transparent;"
            )
            self.probe_state_lbl.setText("Probe State: Disconnected (N/A)")
            self.probe_state_lbl.setStyleSheet("color: #64748b; font-weight: 600; background: transparent;")
        else:
            if snap.coils_locked:
                self.telem_coils_lbl.setText("LOCKED ($1=255)")
                self.telem_coils_lbl.setStyleSheet(
                    "color: #4ade80; font-family: 'Consolas', monospace; font-size: 9.5pt; font-weight: 700; border: none; background: transparent;"
                )
            else:
                self.telem_coils_lbl.setText("RELEASED ($1=25)")
                self.telem_coils_lbl.setStyleSheet(
                    "color: #fbbf24; font-family: 'Consolas', monospace; font-size: 9.5pt; font-weight: 700; border: none; background: transparent;"
                )

            if snap.requires_rehome:
                self.telem_home_lbl.setText("RE-HOME REQ")
                self.telem_home_lbl.setStyleSheet(
                    "color: #f87171; font-family: 'Consolas', monospace; font-size: 9.5pt; font-weight: 700; border: none; background: transparent;"
                )
            elif snap.is_homed:
                self.telem_home_lbl.setText("HOMED (G92)")
                self.telem_home_lbl.setStyleSheet(
                    "color: #4ade80; font-family: 'Consolas', monospace; font-size: 9.5pt; font-weight: 700; border: none; background: transparent;"
                )
            else:
                self.telem_home_lbl.setText("UNHOMED")
                self.telem_home_lbl.setStyleSheet(
                    "color: #fbbf24; font-family: 'Consolas', monospace; font-size: 9.5pt; font-weight: 700; border: none; background: transparent;"
                )

            if snap.probe_deployed:
                self.probe_state_lbl.setText("Probe State: DEPLOYED (XY G1 Blocked)")
                self.probe_state_lbl.setStyleSheet("color: #f59e0b; font-weight: 700; background: transparent;")
            else:
                self.probe_state_lbl.setText("Probe State: RETRACTED (Safe)")
                self.probe_state_lbl.setStyleSheet("color: #22d3ee; font-weight: 600; background: transparent;")

        self.canvas.update_pose(snap, force=(force_canvas or idle or st == MachineState.FAULT))

    def _append_log(self, msg: str) -> None:
        self.console_log.appendPlainText(msg)
        self._log_line_count += 1
        self._update_console_toggle_label()

    def _on_error_signal(self, msg: str) -> None:
        self._append_log(f"[ERROR] {msg}")

    def _on_job_finished(self, ok: bool, msg: str) -> None:
        self._append_log(f"[STATUS] {msg}")

    def closeEvent(self, event) -> None:  # noqa: N802
        self.session.disconnect()
        super().closeEvent(event)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="ChillMotion Prober Desktop GUI")
    parser.add_argument(
        "--check-only",
        action="store_true",
        help="Instantiate GUI offscreen, verify defaults, and exit cleanly (for launcher verification).",
    )
    args = parser.parse_args(argv)

    if args.check_only:
        import os

        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

    app = QApplication(sys.argv if argv is None else [sys.argv[0], *argv])
    app.setStyle("Fusion")
    palette = QPalette()
    palette.setColor(QPalette.ColorRole.Window, QColor("#12161f"))
    palette.setColor(QPalette.ColorRole.WindowText, QColor("#e2e8f0"))
    app.setPalette(palette)
    app.setStyleSheet(_DARK_STYLESHEET)

    win = ProberMainWindow()
    if args.check_only:
        assert win.dry_run_chk.isChecked(), "Dry-Run Mode must default ON!"
        assert abs(win.config.gear_ratio - 1.0) < 1e-9, "GEAR_RATIO must default to 1.0!"
        assert win.telem_coils_lbl.text() == "N/A", "Disconnected must show Coils: N/A!"
        assert not win.console_log.isVisible(), "Console must start collapsed!"
        win.close()
        print("ChillMotion Prober GUI check-only PASS (Dry-Run=ON, GEAR_RATIO=1.0, Coils=N/A).")
        return 0

    win.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
