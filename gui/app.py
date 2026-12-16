"""Desktop application entrypoint for the ChillMotion 5-Bar Wafer Prober GUI."""

from __future__ import annotations

import argparse
import os
import sys
from typing import Sequence

from PySide6.QtCore import QLocale
from PySide6.QtWidgets import QApplication

from gui.main_window import ProberMainWindow
from gui.theme import apply_app_theme


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="ChillMotion Prober Desktop GUI")
    parser.add_argument(
        "--check-only",
        action="store_true",
        help="Instantiate GUI offscreen, verify safe defaults, and exit cleanly.",
    )
    args = parser.parse_args(argv)

    if args.check_only:
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

    # Enforce dot decimal separators (e.g. 204.30 mm) across all OS locales
    QLocale.setDefault(QLocale.c())

    app = QApplication(sys.argv if argv is None else [sys.argv[0], *argv])
    apply_app_theme(app)

    win = ProberMainWindow()
    if args.check_only:
        assert win.top_bar.is_dry_run, "Dry-Run Mode must default ON!"
        assert abs(win.config.gear_ratio - 1.0) < 1e-9, "GEAR_RATIO must default to 1.0!"
        assert win.telemetry_strip.xy_lbl.text() == "—", "Disconnected XY must show muted '—'!"
        assert win.telemetry_strip.hw_state_lbl.text() == "Offline", "Disconnected state must show Offline!"
        assert not win.console_drawer.is_expanded, "Console drawer must start collapsed!"
        assert not win.console_drawer.raw_cmd_edit.isVisible(), "Raw command input must be hidden when collapsed!"
        win.close()
        print("ChillMotion Prober GUI check-only PASS (Dry-Run=ON, GEAR_RATIO=1.0, Offline=clean).")
        return 0

    win.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
