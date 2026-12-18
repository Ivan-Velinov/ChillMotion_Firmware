"""Proportional live telemetry KPI strip with honest Disconnected display."""

from __future__ import annotations

from PySide6.QtWidgets import QFrame, QHBoxLayout, QLabel, QVBoxLayout, QWidget

from gui.theme import COLORS, mono_font_family
from gui.transport.stream_worker import MachineState, TelemetrySnapshot


class TelemetryStrip(QWidget):
    """Four proportional KPI cards displaying live pose and hardware state."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._mono = mono_font_family()

        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)

        c_xy, self.xy_lbl = self._make_card("POSITION (X, Y)", "—")
        c_ang, self.angles_lbl = self._make_card("MOTOR ANGLES (L / R)", "—")
        c_gam, self.gamma_lbl = self._make_card("TRANSMISSION γ", "—")
        c_hw, self.hw_state_lbl = self._make_card("CONTROLLER STATE", "Offline")

        layout.addWidget(c_xy, stretch=3)
        layout.addWidget(c_ang, stretch=3)
        layout.addWidget(c_gam, stretch=2)
        layout.addWidget(c_hw, stretch=4)

    def _make_card(self, title: str, initial_value: str) -> tuple[QFrame, QLabel]:
        card = QFrame()
        card.setObjectName("kpiCard")
        card.setFixedHeight(48)
        lay = QVBoxLayout(card)
        lay.setContentsMargins(10, 4, 10, 4)
        lay.setSpacing(1)
        hdr = QLabel(title)
        hdr.setStyleSheet(
            f"color: {COLORS['text_secondary']}; font-size: 7.2pt; font-weight: 700; "
            "letter-spacing: 0.5px; border: none; background: transparent;"
        )
        val = QLabel(initial_value)
        val.setStyleSheet(
            f"color: {COLORS['text_muted']}; font-family: '{self._mono}'; "
            "font-size: 9.5pt; font-weight: 700; border: none; background: transparent;"
        )
        lay.addWidget(hdr)
        lay.addWidget(val)
        return card, val

    def _set_val_style(self, lbl: QLabel, color: str, size_pt: float = 9.5) -> None:
        lbl.setStyleSheet(
            f"color: {color}; font-family: '{self._mono}'; font-size: {size_pt}pt; "
            "font-weight: 700; border: none; background: transparent;"
        )

    def update_telemetry(self, snap: TelemetrySnapshot, *, simulated: bool = False) -> None:
        st = snap.state
        connected = st not in (MachineState.DISCONNECTED, MachineState.CONNECTING)

        if not connected:
            self.xy_lbl.setText("—")
            self._set_val_style(self.xy_lbl, COLORS["text_muted"])
            self.angles_lbl.setText("—")
            self._set_val_style(self.angles_lbl, COLORS["text_muted"])
            self.gamma_lbl.setText("—")
            self._set_val_style(self.gamma_lbl, COLORS["text_muted"])
            self.hw_state_lbl.setText("Connecting…" if st == MachineState.CONNECTING else "Offline")
            self._set_val_style(
                self.hw_state_lbl,
                COLORS["accent_border"] if st == MachineState.CONNECTING else COLORS["text_muted"],
                size_pt=9.0,
            )
            return

        if not snap.is_homed:
            self.xy_lbl.setText("Unhomed")
            self._set_val_style(self.xy_lbl, COLORS["warn_text"])
            self.gamma_lbl.setText("—")
            self._set_val_style(self.gamma_lbl, COLORS["text_muted"])
        else:
            self.xy_lbl.setText(f"{snap.x_mm:6.2f}, {snap.y_mm:6.2f} mm")
            self._set_val_style(self.xy_lbl, COLORS["text_primary"])
            g_col = (
                COLORS["success_text"]
                if snap.gamma_deg >= 30.0
                else (COLORS["warn_text"] if snap.gamma_deg >= 20.0 else COLORS["danger_text"])
            )
            self.gamma_lbl.setText(f"{snap.gamma_deg:5.1f}°")
            self._set_val_style(self.gamma_lbl, g_col)

        if snap.is_homed or simulated:
            self.angles_lbl.setText(f"{snap.theta_l_deg:.2f}° / {snap.theta_r_deg:.2f}°")
            self._set_val_style(self.angles_lbl, COLORS["text_primary"])
        else:
            self.angles_lbl.setText("—")
            self._set_val_style(self.angles_lbl, COLORS["text_muted"])

        home_str = "Re-Home Req" if snap.requires_rehome else ("Homed" if snap.is_homed else "Unhomed")
        coil_str = "Coils Locked" if snap.coils_locked else "Coils Released"
        self.hw_state_lbl.setText(f"{home_str} · {coil_str}")
        if snap.requires_rehome or st == MachineState.FAULT:
            hw_col = COLORS["danger_text"]
        elif snap.is_homed and snap.coils_locked:
            hw_col = COLORS["success_text"]
        else:
            hw_col = COLORS["warn_text"]
        self._set_val_style(self.hw_state_lbl, hw_col, size_pt=8.8)
