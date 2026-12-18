"""Incremental probe jogs and fixed operator shortcuts."""

from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import QDoubleSpinBox, QFrame, QGridLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget

from chillmotion.gcode import MAX_MOTOR_JOG_DEG
from gui.transport.stream_worker import MachineState, TelemetrySnapshot


class JogPanel(QWidget):
    """Jog in Cartesian probe coordinates and run common operator actions."""

    step_requested = Signal(float, float)
    motor_rotation_requested = Signal(str, float)
    wafer_center_requested = Signal()
    read_settings_requested = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(8)

        jog_card = QFrame()
        jog_card.setObjectName("card")
        jog_layout = QVBoxLayout(jog_card)
        jog_layout.setContentsMargins(10, 8, 10, 8)
        jog_layout.setSpacing(6)
        jog_title = QLabel("Probe Jog")
        jog_title.setObjectName("sectionTitle")
        jog_layout.addWidget(jog_title)

        step_row = QHBoxLayout()
        step_label = QLabel("Step")
        self.step_spin = QDoubleSpinBox()
        self.step_spin.setRange(0.10, 10.00)
        self.step_spin.setDecimals(2)
        self.step_spin.setSingleStep(0.10)
        self.step_spin.setValue(1.0)
        self.step_spin.setSuffix(" mm")
        self.step_spin.setToolTip("Distance the probe moves per click in wafer-plane coordinates.")
        step_label.setBuddy(self.step_spin)
        step_row.addWidget(step_label)
        step_row.addWidget(self.step_spin)
        step_row.addStretch()
        jog_layout.addLayout(step_row)

        directions = QGridLayout()
        directions.setSpacing(6)
        self.x_minus_btn = QPushButton("X−")
        self.x_plus_btn = QPushButton("X+")
        self.y_minus_btn = QPushButton("Y−")
        self.y_plus_btn = QPushButton("Y+")
        self._jog_buttons = (self.x_minus_btn, self.x_plus_btn, self.y_minus_btn, self.y_plus_btn)
        for button, row, column, dx, dy, direction in (
            (self.x_minus_btn, 1, 0, -1, 0, "left"),
            (self.x_plus_btn, 1, 2, 1, 0, "right"),
            (self.y_minus_btn, 2, 1, 0, -1, "toward the motors"),
            (self.y_plus_btn, 0, 1, 0, 1, "away from the motors"),
        ):
            button.setToolTip(f"Move the probe one step {direction}.")
            button.clicked.connect(
                lambda _checked=False, x=dx, y=dy: self._request_step(x, y)
            )
            directions.addWidget(button, row, column)
        jog_layout.addLayout(directions)
        self.motion_hint = QLabel()
        self.motion_hint.setObjectName("mutedText")
        self.motion_hint.setWordWrap(True)
        jog_layout.addWidget(self.motion_hint)
        layout.addWidget(jog_card)

        macro_card = QFrame()
        macro_card.setObjectName("card")
        macro_layout = QVBoxLayout(macro_card)
        macro_layout.setContentsMargins(10, 8, 10, 8)
        macro_layout.setSpacing(6)
        macro_title = QLabel("Macros")
        macro_title.setObjectName("sectionTitle")
        macro_layout.addWidget(macro_title)

        self.wafer_center_btn = QPushButton("Go to Wafer Centre")
        self.wafer_center_btn.setToolTip("Move to the centre of the selected wafer layout.")
        self.wafer_center_btn.clicked.connect(self.wafer_center_requested.emit)
        macro_layout.addWidget(self.wafer_center_btn)

        self.read_settings_btn = QPushButton("Read GRBL Settings")
        self.read_settings_btn.setToolTip("Show the controller's current settings ($$) in the console.")
        self.read_settings_btn.clicked.connect(self.read_settings_requested.emit)
        macro_layout.addWidget(self.read_settings_btn)

        motor_row = QHBoxLayout()
        motor_label = QLabel("Motor step")
        self.motor_step_spin = QDoubleSpinBox()
        self.motor_step_spin.setRange(0.10, MAX_MOTOR_JOG_DEG)
        self.motor_step_spin.setDecimals(2)
        self.motor_step_spin.setSingleStep(0.10)
        self.motor_step_spin.setValue(1.0)
        self.motor_step_spin.setSuffix("°")
        self.motor_step_spin.setToolTip("Rotation of one motor per click, in degrees.")
        motor_label.setBuddy(self.motor_step_spin)
        motor_row.addWidget(motor_label)
        motor_row.addWidget(self.motor_step_spin)
        motor_row.addStretch()
        macro_layout.addLayout(motor_row)

        motor_grid = QGridLayout()
        motor_grid.setSpacing(6)
        self.left_ccw_btn = QPushButton("X-Left")
        self.left_cw_btn = QPushButton("X-Right")
        self.right_ccw_btn = QPushButton("Y-Left")
        self.right_cw_btn = QPushButton("Y-Right")
        self._motor_buttons = (
            self.left_cw_btn, self.left_ccw_btn, self.right_cw_btn, self.right_ccw_btn
        )
        for button, row, col, motor, sign, direction in (
            (self.left_ccw_btn, 0, 0, "left", 1, "anticlockwise"),
            (self.left_cw_btn, 0, 1, "left", -1, "clockwise"),
            (self.right_ccw_btn, 1, 0, "right", 1, "anticlockwise"),
            (self.right_cw_btn, 1, 1, "right", -1, "clockwise"),
        ):
            button.setToolTip(f"Rotate the {motor} motor {direction}, viewed from above the wafer.")
            button.clicked.connect(
                lambda _checked=False, side=motor, polarity=sign: self.motor_rotation_requested.emit(
                    side, polarity * self.motor_step_spin.value()
                )
            )
            motor_grid.addWidget(button, row, col)
        macro_layout.addLayout(motor_grid)

        layout.addWidget(macro_card)
        layout.addStretch()

    def _request_step(self, x_direction: int, y_direction: int) -> None:
        step = self.step_spin.value()
        self.step_requested.emit(x_direction * step, y_direction * step)

    def update_telemetry(self, snapshot: TelemetrySnapshot) -> None:
        idle = snapshot.state == MachineState.IDLE
        can_move_xy = idle and snapshot.is_homed and not snapshot.requires_rehome
        for button in self._jog_buttons:
            button.setEnabled(can_move_xy)
        for button in self._motor_buttons:
            button.setEnabled(idle and snapshot.last_grbl_state == "Idle")
        self.wafer_center_btn.setEnabled(can_move_xy)
        self.read_settings_btn.setEnabled(idle)

        if snapshot.state in (MachineState.DISCONNECTED, MachineState.CONNECTING):
            hint = "Connect the controller to jog."
        elif snapshot.state == MachineState.FAULT:
            hint = "Clear Fault in Operate."
        elif idle and not can_move_xy:
            hint = "Zero Home in Operate to enable probe jog."
        elif not idle:
            hint = "Jog is available when the controller is idle."
        else:
            hint = ""
        self.motion_hint.setText(hint)
        self.motion_hint.setVisible(bool(hint))
