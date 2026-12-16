"""Centralized design tokens, cross-platform typography, and scoped QSS for ChillMotion GUI."""

from __future__ import annotations

import sys

from PySide6.QtGui import QColor, QPalette
from PySide6.QtWidgets import QApplication, QLabel, QWidget

from gui.transport.stream_worker import MachineState

# =============================================================================
# COLOR PALETTE & SPACING TOKENS (4 / 8 / 12 / 16 px scale)
# =============================================================================
COLORS: dict[str, str] = {
    "bg_canvas": "#0f141d",
    "bg_surface": "#151c28",
    "bg_surface_alt": "#1a2232",
    "bg_input": "#111722",
    "bg_console": "#0b0f17",
    "border": "#263245",
    "border_hover": "#3f526e",
    "text_primary": "#f1f5f9",
    "text_secondary": "#94a3b8",
    "text_muted": "#64748b",
    "accent": "#0284c7",
    "accent_hover": "#0ea5e9",
    "accent_border": "#38bdf8",
    "success": "#16a34a",
    "success_hover": "#22c55e",
    "success_text": "#4ade80",
    "warn": "#d97706",
    "warn_hover": "#f59e0b",
    "warn_text": "#fbbf24",
    "danger": "#dc2626",
    "danger_hover": "#ef4444",
    "danger_text": "#f87171",
}

# (pill_bg, pill_border, dot_color, text_color)
STATE_PILL_STYLES: dict[MachineState, tuple[str, str, str, str]] = {
    MachineState.DISCONNECTED: ("#1a2230", "#334155", "#64748b", "#cbd5e1"),
    MachineState.CONNECTING: ("#13264d", "#1d4ed8", "#38bdf8", "#dbeafe"),
    MachineState.IDLE: ("#102a1f", "#166534", "#22c55e", "#bbf7d0"),
    MachineState.MOVING: ("#13264d", "#1d4ed8", "#38bdf8", "#dbeafe"),
    MachineState.SETTLING: ("#113033", "#0f766e", "#2dd4bf", "#ccfbf1"),
    MachineState.PROBING: ("#3b240b", "#b45309", "#f59e0b", "#fef3c7"),
    MachineState.PAUSED: ("#2e1647", "#7e22ce", "#c084fc", "#f3e8ff"),
    MachineState.STOPPING: ("#3b240b", "#d97706", "#fbbf24", "#fef3c7"),
    MachineState.FAULT: ("#451215", "#b91c1c", "#ef4444", "#fee2e2"),
}


def ui_font_family() -> str:
    """Return a native UI font family present on the current OS (avoids Qt alias warnings)."""
    if sys.platform == "darwin":
        return ".AppleSystemUIFont"
    if sys.platform == "win32":
        return "Segoe UI"
    return "DejaVu Sans"


def mono_font_family() -> str:
    """Return a native monospace font family present on the current OS."""
    if sys.platform == "darwin":
        return "Menlo"
    if sys.platform == "win32":
        return "Consolas"
    return "DejaVu Sans Mono"


def repolish(widget: QWidget, object_name: str) -> None:
    """Switch a widget's QSS objectName and trigger an immediate style refresh."""
    if widget.objectName() != object_name:
        widget.setObjectName(object_name)
        widget.style().unpolish(widget)
        widget.style().polish(widget)


def set_badge(lbl: QLabel, text: str, bg: str, fg: str, border: str) -> None:
    """Style a compact semantic status badge pill."""
    lbl.setText(text)
    lbl.setStyleSheet(
        f"background-color: {bg}; color: {fg}; border: 1px solid {border}; "
        f"border-radius: 4px; padding: 1px 6px; font-size: 7.8pt; font-weight: 700;"
    )


def build_stylesheet() -> str:
    """Build scoped, cross-platform dark-engineering QSS."""
    ui_font = ui_font_family()
    mono_font = mono_font_family()
    return f"""
QMainWindow, QWidget {{
    background-color: {COLORS["bg_canvas"]};
    color: {COLORS["text_primary"]};
    font-family: "{ui_font}";
    font-size: 9pt;
}}
QFrame#topBar {{
    background-color: {COLORS["bg_surface"]};
    border: 1px solid {COLORS["border"]};
    border-radius: 8px;
}}
QStackedWidget#modeStack, QWidget#modePage {{
    background: transparent;
    border: none;
}}
QFrame#card, QFrame#kpiCard, QFrame#consoleBar {{
    background-color: {COLORS["bg_surface"]};
    border: 1px solid {COLORS["border"]};
    border-radius: 7px;
}}
QFrame#readinessCard {{
    background-color: {COLORS["bg_surface_alt"]};
    border: 1px solid {COLORS["border"]};
    border-radius: 7px;
}}
QFrame#readinessCardWarn {{
    background-color: #2b1d0e;
    border: 1px solid #b45309;
    border-radius: 7px;
}}
QFrame#readinessCardReady {{
    background-color: #0e241b;
    border: 1px solid #166534;
    border-radius: 7px;
}}
QFrame#readinessCardFault {{
    background-color: #361215;
    border: 1px solid #b91c1c;
    border-radius: 7px;
}}
QFrame#healthCard {{
    background-color: {COLORS["bg_input"]};
    border: 1px solid {COLORS["border"]};
    border-radius: 6px;
}}
QFrame#barDivider {{
    background-color: {COLORS["border"]};
    border: none;
    max-width: 1px;
    min-width: 1px;
}}
QLabel {{
    background: transparent;
    border: none;
}}
QLabel#sectionTitle {{
    color: #93c5fd;
    font-size: 8.5pt;
    font-weight: 700;
    letter-spacing: 0.3px;
}}
QLabel#mutedText {{
    color: {COLORS["text_secondary"]};
    font-size: 8.3pt;
}}
QLabel#monoValue {{
    font-family: "{mono_font}";
    font-size: 9pt;
    font-weight: 600;
    color: {COLORS["text_primary"]};
}}
QPushButton {{
    background-color: #1e293b;
    border: 1px solid #35455e;
    border-radius: 5px;
    padding: 4px 10px;
    color: {COLORS["text_primary"]};
    font-weight: 500;
    min-height: 22px;
}}
QPushButton:hover {{
    background-color: #28354b;
    border-color: #536988;
}}
QPushButton:pressed {{
    background-color: #172030;
}}
QPushButton:focus {{
    border-color: {COLORS["accent_border"]};
}}
QPushButton:disabled {{
    background-color: #151c27;
    color: {COLORS["text_muted"]};
    border-color: #222c3c;
}}
QPushButton#modeSegLeft {{
    border-top-right-radius: 0px;
    border-bottom-right-radius: 0px;
    padding: 4px 10px;
    background-color: {COLORS["bg_input"]};
    color: {COLORS["text_secondary"]};
}}
QPushButton#modeSegRight {{
    border-top-left-radius: 0px;
    border-bottom-left-radius: 0px;
    border-left: none;
    padding: 4px 10px;
    background-color: {COLORS["bg_input"]};
    color: {COLORS["text_secondary"]};
}}
QPushButton#modeSegLeft:checked, QPushButton#modeSegRight:checked {{
    background-color: {COLORS["accent"]};
    border-color: {COLORS["accent_border"]};
    color: #ffffff;
    font-weight: 700;
}}
QPushButton#primaryBtn {{
    background-color: {COLORS["accent"]};
    border: 1px solid {COLORS["accent_border"]};
    color: #ffffff;
    font-weight: 700;
}}
QPushButton#primaryBtn:hover {{
    background-color: {COLORS["accent_hover"]};
}}
QPushButton#startBtn {{
    background-color: {COLORS["success"]};
    border: 1px solid #4ade80;
    color: #ffffff;
    font-weight: 700;
    font-size: 9.5pt;
    min-height: 28px;
}}
QPushButton#startBtn:hover {{
    background-color: {COLORS["success_hover"]};
}}
QPushButton#startBtn:disabled {{
    background-color: #15231d;
    border-color: #21372c;
    color: {COLORS["text_muted"]};
}}
QPushButton#warnBtn {{
    background-color: {COLORS["warn"]};
    border: 1px solid #fde68a;
    color: #ffffff;
    font-weight: 700;
}}
QPushButton#warnBtn:hover {{
    background-color: {COLORS["warn_hover"]};
}}
QPushButton#clearFaultBtn {{
    background-color: #9a3412;
    border: 1px solid #fdba74;
    color: #fff7ed;
    font-weight: 700;
}}
QPushButton#clearFaultBtn:hover {{
    background-color: #c2410c;
}}
QPushButton#estopBtn {{
    background-color: {COLORS["danger"]};
    border: 2px solid #fca5a5;
    color: #ffffff;
    font-weight: 800;
    font-size: 9.5pt;
    padding: 4px 14px;
}}
QPushButton#estopBtn:hover {{
    background-color: {COLORS["danger_hover"]};
}}
QPushButton#estopBtn:disabled {{
    background-color: #36181c;
    border: 1px solid #57252b;
    color: #9ca3af;
}}
QPushButton#ghostBtn {{
    background-color: transparent;
    border: 1px solid transparent;
    color: {COLORS["text_secondary"]};
    padding: 3px 8px;
    font-weight: 600;
}}
QPushButton#ghostBtn:hover {{
    background-color: #1e293b;
    color: {COLORS["text_primary"]};
}}
QCheckBox, QRadioButton {{
    spacing: 6px;
    color: {COLORS["text_primary"]};
    background: transparent;
}}
QCheckBox:disabled, QRadioButton:disabled {{
    color: {COLORS["text_muted"]};
}}
QCheckBox::indicator {{
    width: 14px;
    height: 14px;
    border-radius: 3px;
    border: 1.5px solid #64748b;
    background-color: {COLORS["bg_input"]};
}}
QCheckBox::indicator:checked {{
    background-color: {COLORS["accent_hover"]};
    border-color: #7dd3fc;
}}
QRadioButton::indicator {{
    width: 14px;
    height: 14px;
    border-radius: 7px;
    border: 1.5px solid #64748b;
    background-color: {COLORS["bg_input"]};
}}
QRadioButton::indicator:checked {{
    background-color: {COLORS["accent_hover"]};
    border: 3px solid #e0f2fe;
}}
QComboBox, QLineEdit, QSpinBox, QDoubleSpinBox {{
    background-color: {COLORS["bg_input"]};
    border: 1px solid #35455e;
    border-radius: 4px;
    padding: 3px 7px;
    color: {COLORS["text_primary"]};
    min-height: 21px;
}}
QComboBox:hover, QLineEdit:hover, QSpinBox:hover, QDoubleSpinBox:hover {{
    border-color: #536988;
}}
QComboBox:focus, QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus {{
    border-color: {COLORS["accent_border"]};
}}
QComboBox:disabled, QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled {{
    background-color: #131822;
    border-color: #222c3c;
    color: {COLORS["text_muted"]};
}}
QComboBox QAbstractItemView {{
    background-color: {COLORS["bg_surface"]};
    border: 1px solid #35455e;
    selection-background-color: {COLORS["accent"]};
    selection-color: #ffffff;
    color: {COLORS["text_primary"]};
}}
QSlider::groove:horizontal {{
    height: 5px;
    background: #243044;
    border-radius: 2.5px;
}}
QSlider::sub-page:horizontal {{
    background: {COLORS["accent"]};
    border-radius: 2.5px;
}}
QSlider::handle:horizontal {{
    width: 13px;
    height: 13px;
    margin: -4px 0;
    border-radius: 6.5px;
    background: {COLORS["accent_border"]};
    border: 1px solid #e0f2fe;
}}
QScrollBar:vertical {{
    background: {COLORS["bg_canvas"]};
    width: 7px;
    margin: 2px 0;
}}
QScrollBar::handle:vertical {{
    background: #334155;
    border-radius: 3px;
    min-height: 24px;
}}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
    height: 0px;
}}
QPlainTextEdit {{
    background-color: {COLORS["bg_console"]};
    border: 1px solid {COLORS["border"]};
    border-radius: 4px;
    color: #cbd5e1;
    font-family: "{mono_font}";
    font-size: 8.5pt;
}}
QTabWidget::pane {{
    border: 1px solid {COLORS["border"]};
    border-radius: 7px;
    background-color: {COLORS["bg_canvas"]};
    top: -1px;
}}
QTabBar::tab {{
    background: {COLORS["bg_surface"]};
    border: 1px solid {COLORS["border"]};
    border-bottom: none;
    border-top-left-radius: 6px;
    border-top-right-radius: 6px;
    padding: 6px 18px;
    margin-right: 4px;
    color: {COLORS["text_secondary"]};
    font-weight: 500;
}}
QTabBar::tab:selected {{
    background: #1f2a3d;
    color: {COLORS["text_primary"]};
    font-weight: 700;
}}
QProgressBar {{
    background-color: {COLORS["bg_input"]};
    border: 1px solid {COLORS["border"]};
    border-radius: 4px;
    text-align: center;
    color: {COLORS["text_primary"]};
    min-height: 18px;
    font-size: 8.2pt;
}}
QProgressBar::chunk {{
    background-color: {COLORS["accent_hover"]};
    border-radius: 3px;
}}
QSplitter::handle {{
    background-color: transparent;
}}
QSplitter::handle:hover {{
    background-color: #2a3a52;
}}
"""


def apply_app_theme(app: QApplication) -> None:
    """Apply Fusion style, dark palette, and scoped QSS to ``app``."""
    app.setStyle("Fusion")
    palette = QPalette()
    palette.setColor(QPalette.ColorRole.Window, QColor(COLORS["bg_canvas"]))
    palette.setColor(QPalette.ColorRole.WindowText, QColor(COLORS["text_primary"]))
    palette.setColor(QPalette.ColorRole.Base, QColor(COLORS["bg_input"]))
    palette.setColor(QPalette.ColorRole.Text, QColor(COLORS["text_primary"]))
    app.setPalette(palette)
    app.setStyleSheet(build_stylesheet())
