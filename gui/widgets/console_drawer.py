"""True collapsible developer serial & G-code console drawer."""

from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)


class ConsoleDrawer(QFrame):
    """Collapsible developer drawer that hides raw GRBL input completely when collapsed."""

    COLLAPSED_HEIGHT: int = 36
    EXPANDED_HEIGHT: int = 172

    toggled = Signal(bool)
    raw_command_submitted = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("consoleBar")
        self._expanded: bool = False
        self._line_count: int = 0

        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 4, 8, 4)
        layout.setSpacing(6)

        # Always-visible slim header strip (no raw command input here!)
        hdr_row = QHBoxLayout()
        hdr_row.setSpacing(8)
        self.toggle_btn = QPushButton("▸ Developer Console (0)")
        self.toggle_btn.setObjectName("ghostBtn")
        self.toggle_btn.setToolTip("Expand or collapse raw GRBL serial log and command console.")

        self.latest_msg_lbl = QLabel("Idle — console collapsed")
        self.latest_msg_lbl.setObjectName("mutedText")

        self.clear_btn = QPushButton("Clear")
        self.clear_btn.setFixedWidth(58)
        self.clear_btn.setVisible(False)

        hdr_row.addWidget(self.toggle_btn)
        hdr_row.addWidget(self.latest_msg_lbl, stretch=1)
        hdr_row.addWidget(self.clear_btn)
        layout.addLayout(hdr_row)

        # Expandable body (log + raw GRBL command input completely hidden when collapsed)
        self.body_widget = QWidget()
        self.body_widget.setStyleSheet("background: transparent;")
        body_lay = QVBoxLayout(self.body_widget)
        body_lay.setContentsMargins(0, 0, 0, 2)
        body_lay.setSpacing(5)

        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(1500)
        body_lay.addWidget(self.log_view, stretch=1)

        cmd_row = QHBoxLayout()
        cmd_row.setSpacing(6)
        self.raw_cmd_edit = QLineEdit()
        self.raw_cmd_edit.setPlaceholderText("Raw GRBL command (e.g. ?, $$, $X) — connect first")
        self.raw_send_btn = QPushButton("Send")
        self.raw_send_btn.setFixedWidth(64)
        cmd_row.addWidget(self.raw_cmd_edit, stretch=1)
        cmd_row.addWidget(self.raw_send_btn)
        body_lay.addLayout(cmd_row)

        layout.addWidget(self.body_widget, stretch=1)

        self.toggle_btn.clicked.connect(self.toggle)
        self.clear_btn.clicked.connect(self.clear_log)
        self.raw_send_btn.clicked.connect(self._submit_cmd)
        self.raw_cmd_edit.returnPressed.connect(self._submit_cmd)

        self.set_expanded(False)

    @property
    def is_expanded(self) -> bool:
        return self._expanded

    def set_expanded(self, expanded: bool) -> None:
        self._expanded = bool(expanded)
        self.body_widget.setVisible(self._expanded)
        self.clear_btn.setVisible(self._expanded)
        self._refresh_toggle_text()
        if self._expanded:
            self.setMinimumHeight(135)
            self.setMaximumHeight(340)
        else:
            self.setMinimumHeight(self.COLLAPSED_HEIGHT)
            self.setMaximumHeight(self.COLLAPSED_HEIGHT)
        self.toggled.emit(self._expanded)

    def toggle(self) -> None:
        self.set_expanded(not self._expanded)

    def append_line(self, msg: str) -> None:
        self.log_view.appendPlainText(msg)
        self._line_count += 1
        preview = msg.strip().replace("\n", " ")
        if len(preview) > 96:
            preview = preview[:93] + "…"
        self.latest_msg_lbl.setText(preview)
        self._refresh_toggle_text()

    def clear_log(self) -> None:
        self.log_view.clear()
        self._line_count = 0
        self.latest_msg_lbl.setText("Log cleared")
        self._refresh_toggle_text()

    def log_text(self) -> str:
        return self.log_view.toPlainText()

    def set_input_state(self, *, connected: bool, streaming: bool) -> None:
        unlocked = connected and not streaming
        self.raw_cmd_edit.setEnabled(unlocked)
        self.raw_send_btn.setEnabled(unlocked)
        if not connected:
            self.raw_cmd_edit.setPlaceholderText("Raw GRBL command — connect first")
        elif streaming:
            self.raw_cmd_edit.setPlaceholderText("Raw console locked while job is running")
        else:
            self.raw_cmd_edit.setPlaceholderText("Enter raw GRBL command (e.g. ?, $$) and press Enter")

    def _refresh_toggle_text(self) -> None:
        arrow = "▾" if self._expanded else "▸"
        self.toggle_btn.setText(f"{arrow} Developer Console ({self._line_count})")

    def _submit_cmd(self) -> None:
        cmd = self.raw_cmd_edit.text().strip()
        if not cmd:
            return
        self.raw_command_submitted.emit(cmd)
        self.raw_cmd_edit.clear()
