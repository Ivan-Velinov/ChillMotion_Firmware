"""Top command bar: mode toggle, serial port controls, status pill, and E-Stop."""

from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QStackedWidget,
    QWidget,
)

from gui.theme import STATE_PILL_STYLES, repolish
from gui.transport.serial_transport import _is_usb_serial_port
from gui.transport.stream_worker import MachineState, TelemetrySnapshot


class _PortComboBox(QComboBox):
    """ComboBox that triggers a live port rescan immediately before opening its popup."""

    about_to_show = Signal()

    def showPopup(self) -> None:
        self.about_to_show.emit()
        super().showPopup()


class TopCommandBar(QFrame):
    """Fixed-height command header with scoped styling and zero vertical jump."""

    dry_run_toggled = Signal(bool)
    fast_forward_toggled = Signal(bool)
    refresh_ports_requested = Signal()
    connect_clicked = Signal()
    clear_fault_clicked = Signal()
    estop_clicked = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("topBar")
        self.setFixedHeight(48)

        layout = QHBoxLayout(self)
        layout.setContentsMargins(10, 6, 10, 6)
        layout.setSpacing(10)

        # Segmented Mode Switch (Dry-Run ON by default)
        seg_row = QHBoxLayout()
        seg_row.setSpacing(0)
        self.dry_run_btn = QPushButton("Dry-Run")
        self.dry_run_btn.setObjectName("modeSegLeft")
        self.dry_run_btn.setMinimumWidth(84)
        self.dry_run_btn.setCheckable(True)
        self.dry_run_btn.setChecked(True)
        self.dry_run_btn.setToolTip("Run against the built-in GRBL 1.1 simulator (no hardware required).")

        self.live_hw_btn = QPushButton("Live Hardware")
        self.live_hw_btn.setObjectName("modeSegRight")
        self.live_hw_btn.setMinimumWidth(104)
        self.live_hw_btn.setCheckable(True)
        self.live_hw_btn.setToolTip("Connect directly to Arduino Uno + CNC Shield v3 running GRBL 1.1.")

        self.mode_group = QButtonGroup(self)
        self.mode_group.setExclusive(True)
        self.mode_group.addButton(self.dry_run_btn)
        self.mode_group.addButton(self.live_hw_btn)
        seg_row.addWidget(self.dry_run_btn)
        seg_row.addWidget(self.live_hw_btn)
        layout.addLayout(seg_row)

        # Contextual Mode Controls (scoped object names — zero QSS cascade onto child buttons/combos)
        self.mode_stack = QStackedWidget()
        self.mode_stack.setObjectName("modeStack")
        self.mode_stack.setFixedHeight(32)
        self.mode_stack.setFrameShape(QFrame.Shape.NoFrame)

        dry_page = QWidget()
        dry_page.setObjectName("modePage")
        dry_lay = QHBoxLayout(dry_page)
        dry_lay.setContentsMargins(2, 0, 2, 0)
        dry_lay.setSpacing(10)
        self.fast_fwd_chk = QCheckBox("Fast-Forward Dwells (10×)")
        self.fast_fwd_chk.setChecked(False)
        self.fast_fwd_chk.setToolTip("Accelerates simulated probing dwells 10× in Dry-Run mode only.")
        dry_note = QLabel("Built-in Simulator")
        dry_note.setObjectName("mutedText")
        dry_lay.addWidget(self.fast_fwd_chk)
        dry_lay.addWidget(dry_note)
        dry_lay.addStretch(1)

        live_page = QWidget()
        live_page.setObjectName("modePage")
        live_lay = QHBoxLayout(live_page)
        live_lay.setContentsMargins(2, 0, 2, 0)
        live_lay.setSpacing(6)
        port_lbl = QLabel("Port:")
        port_lbl.setObjectName("mutedText")
        self.port_combo = _PortComboBox()
        self.port_combo.setSizeAdjustPolicy(
            QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
        )
        self.port_combo.setMinimumContentsLength(26)
        self.port_combo.setMinimumWidth(270)
        self.port_combo.setToolTip(
            "Select the Arduino Uno USB serial port (automatically rescans when opened)."
        )
        self.refresh_ports_btn = QPushButton("Refresh")
        self.refresh_ports_btn.setToolTip("Rescan connected USB serial ports.")
        baud_lbl = QLabel("Baud:")
        baud_lbl.setObjectName("mutedText")
        self.baud_combo = QComboBox()
        self.baud_combo.addItems(["115200", "250000", "57600"])
        self.baud_combo.setCurrentText("115200")
        self.baud_combo.setFixedWidth(86)
        live_lay.addWidget(port_lbl)
        live_lay.addWidget(self.port_combo)
        live_lay.addWidget(self.refresh_ports_btn)
        live_lay.addWidget(baud_lbl)
        live_lay.addWidget(self.baud_combo)
        live_lay.addStretch(1)

        self.mode_stack.addWidget(dry_page)
        self.mode_stack.addWidget(live_page)
        self.mode_stack.setCurrentIndex(0)
        layout.addWidget(self.mode_stack)

        self.connect_btn = QPushButton("Connect")
        self.connect_btn.setObjectName("primaryBtn")
        self.connect_btn.setMinimumWidth(96)
        layout.addWidget(self.connect_btn)

        layout.addStretch(1)

        # Status Pill
        self.status_pill = QFrame()
        self.status_pill.setFixedHeight(28)
        pill_lay = QHBoxLayout(self.status_pill)
        pill_lay.setContentsMargins(10, 0, 12, 0)
        pill_lay.setSpacing(6)
        self.status_dot = QLabel("●")
        self.status_dot.setStyleSheet("font-size: 9.5pt;")
        self.status_text = QLabel("Disconnected")
        self.status_text.setStyleSheet("font-weight: 700; font-size: 8.8pt;")
        pill_lay.addWidget(self.status_dot)
        pill_lay.addWidget(self.status_text)
        layout.addWidget(self.status_pill)

        self.clear_fault_btn = QPushButton("Clear Fault")
        self.clear_fault_btn.setObjectName("clearFaultBtn")
        self.clear_fault_btn.setToolTip("Unlock controller fault ($X). Re-homing is still required before motion.")
        self.clear_fault_btn.setVisible(False)
        layout.addWidget(self.clear_fault_btn)

        divider = QFrame()
        divider.setObjectName("barDivider")
        divider.setFixedHeight(24)
        layout.addWidget(divider)

        self.estop_btn = QPushButton("E-STOP")
        self.estop_btn.setObjectName("estopBtn")
        self.estop_btn.setMinimumWidth(92)
        self.estop_btn.setEnabled(False)
        self.estop_btn.setToolTip("Immediately halts all motion and dwells (GRBL soft-reset 0x18).")
        layout.addWidget(self.estop_btn)

        # Internal signal forwarding
        self.dry_run_btn.toggled.connect(self._on_mode_changed)
        self.fast_fwd_chk.toggled.connect(self.fast_forward_toggled.emit)
        self.refresh_ports_btn.clicked.connect(self.refresh_ports_requested.emit)
        self.connect_btn.clicked.connect(self.connect_clicked.emit)
        self.clear_fault_btn.clicked.connect(self.clear_fault_clicked.emit)
        self.estop_btn.clicked.connect(self.estop_clicked.emit)

    def _on_mode_changed(self, is_dry_run: bool) -> None:
        self.mode_stack.setCurrentIndex(0 if is_dry_run else 1)
        self.dry_run_toggled.emit(is_dry_run)

    @property
    def is_dry_run(self) -> bool:
        return self.dry_run_btn.isChecked()

    @property
    def is_fast_forward(self) -> bool:
        return self.fast_fwd_chk.isChecked()

    def selected_port(self) -> str:
        return str(self.port_combo.currentData() or "")

    def selected_baud(self) -> int:
        return int(self.baud_combo.currentText())

    def set_ports(self, ports: list[tuple[str, str]]) -> None:
        prev_dev = self.selected_port()
        prev_label = self.port_combo.currentText()
        self.port_combo.clear()
        if not ports:
            self.port_combo.addItem("No serial ports found", userData="")
            return
        for dev, label in ports:
            self.port_combo.addItem(label, userData=dev)
        # Keep the user's previous selection unless a new USB/Arduino adapter appeared at index 0
        # while a non-USB port was previously selected.
        top_dev, top_label = ports[0]
        if prev_dev and _is_usb_serial_port(prev_dev, prev_label):
            idx = self.port_combo.findData(prev_dev)
            if idx >= 0:
                self.port_combo.setCurrentIndex(idx)
        elif prev_dev and not _is_usb_serial_port(top_dev, top_label):
            idx = self.port_combo.findData(prev_dev)
            if idx >= 0:
                self.port_combo.setCurrentIndex(idx)

    def update_state(self, snap: TelemetrySnapshot) -> None:
        st = snap.state
        bg, border, dot_c, fg = STATE_PILL_STYLES[st]
        self.status_pill.setStyleSheet(
            f"QFrame {{ background-color: {bg}; border: 1px solid {border}; border-radius: 13px; }}"
        )
        self.status_dot.setStyleSheet(f"color: {dot_c}; font-size: 9.5pt; border: none; background: transparent;")
        self.status_text.setText(st.value)
        self.status_text.setStyleSheet(
            f"color: {fg}; font-weight: 700; font-size: 8.8pt; border: none; background: transparent;"
        )

        connecting = st == MachineState.CONNECTING
        connected = st not in (MachineState.DISCONNECTED, MachineState.CONNECTING)

        self.connect_btn.setEnabled(not connecting)
        self.connect_btn.setText(
            "Connecting…" if connecting else ("Disconnect" if connected else "Connect")
        )
        repolish(self.connect_btn, "" if (connected or connecting) else "primaryBtn")

        for w in (
            self.dry_run_btn,
            self.live_hw_btn,
            self.port_combo,
            self.refresh_ports_btn,
            self.baud_combo,
        ):
            w.setEnabled(not connected and not connecting)

        self.estop_btn.setEnabled(connected)
        self.clear_fault_btn.setVisible(st == MachineState.FAULT)
        self.clear_fault_btn.setEnabled(st == MachineState.FAULT)
