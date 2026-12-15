"""Incremental dark-themed Matplotlib wafer map & live 5-bar linkage arm canvas."""

from __future__ import annotations

import math
import time
from typing import Sequence

from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.figure import Figure
from matplotlib.patches import Circle
import numpy as np
from PySide6.QtCore import Signal

from firmware import gcode_config as fw_cfg
from gui.stream_worker import TelemetrySnapshot


class WaferCanvas(FigureCanvasQTAgg):
    """Embedded 2D wafer, chamber, and live 5-bar arm canvas with incremental updates."""

    pad_clicked = Signal(float, float)

    _THROTTLE_INTERVAL_S: float = 0.08  # ~12.5 Hz incremental artist refresh

    def __init__(self, parent=None) -> None:
        self.fig = Figure(figsize=(6.8, 6.8), dpi=100, facecolor="#12161f")
        super().__init__(self.fig)
        if parent is not None:
            self.setParent(parent)

        self.ax = self.fig.add_subplot(111)
        self.fig.subplots_adjust(left=0.09, right=0.97, top=0.93, bottom=0.22)

        self._grid_pads: list[tuple[float, float]] = []
        self._planned_pads: list[tuple[float, float]] = []
        self._custom_mode: bool = False
        self._last_draw_s: float = 0.0
        self._last_probe_state: bool | None = None
        self._legend = None

        # Pre-created dynamic artists (mutated incrementally; never ax.clear() on ticks)
        self._arm_l_line = None
        self._arm_r_line = None
        self._elbow_scatter = None
        self._probe_marker = None
        self._active_pad_scatter = None
        self._completed_pad_scatter = None

        self.mpl_connect("button_press_event", self._on_mouse_press)

    def set_custom_click_enabled(self, enabled: bool) -> None:
        self._custom_mode = bool(enabled)

    def set_scene(
        self,
        *,
        wafer_center_y_mm: float,
        chamber_center_y_mm: float,
        all_grid_pads: Sequence[tuple[float, float]],
        planned_pads: Sequence[tuple[float, float]],
        skipped_pads: Sequence[tuple[float, float]] = (),
        travel_path: Sequence[tuple[float, float]] = (),
    ) -> None:
        """Rebuild the static chamber/wafer backdrop and reset reusable dynamic artists."""
        self.ax.clear()
        self.ax.set_facecolor("#181e2a")
        self.ax.set_aspect("equal")
        self.ax.grid(True, linestyle="--", linewidth=0.6, color="#2b3548", alpha=0.7)

        self._grid_pads = list(all_grid_pads)
        self._planned_pads = list(planned_pads)
        self._last_probe_state = None

        chamber_r = fw_cfg.CHAMBER_RADIUS_MM
        wafer_r = fw_cfg.WAFER_RADIUS_MM
        margin = 35.0
        self.ax.set_xlim(-chamber_r - margin, chamber_r + margin)
        self.ax.set_ylim(chamber_center_y_mm - chamber_r - margin, chamber_center_y_mm + chamber_r + margin)
        self.ax.set_xlabel("X (mm)", color="#cbd5e1", fontsize=9)
        self.ax.set_ylabel("Y from Motor Baseline (mm)", color="#cbd5e1", fontsize=9)
        self.ax.tick_params(colors="#94a3b8", labelsize=8)
        for spine in self.ax.spines.values():
            spine.set_color("#334155")

        # 500 mm chamber & 320 mm cold plate & 300 mm wafer
        self.ax.add_patch(
            Circle(
                (0.0, chamber_center_y_mm),
                chamber_r,
                facecolor="#1b2230",
                edgecolor="#64748b",
                linewidth=2.0,
                zorder=0,
                label="500 mm Chamber",
            )
        )
        self.ax.add_patch(
            Circle(
                (0.0, wafer_center_y_mm),
                160.0,
                facecolor="none",
                edgecolor="#b45309",
                linewidth=1.1,
                linestyle=":",
                zorder=1,
                label="320 mm Cold Plate",
            )
        )
        self.ax.add_patch(
            Circle(
                (0.0, wafer_center_y_mm),
                wafer_r,
                facecolor="#1e293b",
                edgecolor="#38bdf8",
                linewidth=1.5,
                zorder=2,
                label="300 mm Wafer",
            )
        )

        # All grid pads (pending slate)
        if all_grid_pads:
            arr = np.asarray(all_grid_pads, dtype=float)
            self.ax.scatter(
                arr[:, 0],
                arr[:, 1],
                s=18,
                marker="s",
                color="#334155",
                edgecolors="#475569",
                linewidths=0.4,
                zorder=3,
                label="Available Pads",
            )

        # Planned pattern pads (cyan)
        if planned_pads:
            arr_p = np.asarray(planned_pads, dtype=float)
            self.ax.scatter(
                arr_p[:, 0],
                arr_p[:, 1],
                s=34,
                marker="s",
                color="#0ea5e9",
                edgecolors="#bae6fd",
                linewidths=0.6,
                zorder=4,
                label=f"Planned ({len(planned_pads)})",
            )

        # Skipped / out-of-bounds pads (red X)
        if skipped_pads:
            arr_s = np.asarray(skipped_pads, dtype=float)
            self.ax.scatter(
                arr_s[:, 0],
                arr_s[:, 1],
                s=46,
                marker="x",
                color="#ef4444",
                linewidths=1.5,
                zorder=5,
                label=f"Skipped ({len(skipped_pads)})",
            )

        # Planned travel path
        if len(travel_path) >= 2:
            arr_t = np.asarray(travel_path, dtype=float)
            self.ax.plot(
                arr_t[:, 0],
                arr_t[:, 1],
                linestyle="--",
                linewidth=1.2,
                color="#38bdf8",
                alpha=0.55,
                zorder=5,
                label="Travel Path",
            )

        # Motor baseline (-D/2, 0) <-> (+D/2, 0)
        half_d = fw_cfg.D_MM * 0.5
        self.ax.plot(
            [-half_d, half_d],
            [0.0, 0.0],
            "s--",
            color="#94a3b8",
            linewidth=1.5,
            markersize=6,
            zorder=6,
            label=f"Motors (D={fw_cfg.D_MM:.0f} mm)",
        )

        # Home marker
        hx, hy = fw_cfg.HOME_END_EFFECTOR_IK_XY_MM
        self.ax.scatter([hx], [hy], s=110, marker="*", color="#c084fc", zorder=6, label="CAD Home")

        # Reusable dynamic artists for incremental live updates
        empty_xy = np.empty((0, 2), dtype=float)
        self._completed_pad_scatter = self.ax.scatter(
            empty_xy[:, 0],
            empty_xy[:, 1],
            s=40,
            marker="s",
            color="#22c55e",
            edgecolors="#dcfce7",
            linewidths=0.7,
            zorder=6,
            label="Completed",
        )
        self._active_pad_scatter = self.ax.scatter(
            empty_xy[:, 0],
            empty_xy[:, 1],
            s=72,
            marker="s",
            color="#f59e0b",
            edgecolors="#fef3c7",
            linewidths=1.0,
            zorder=7,
            label="Active Pad",
        )
        (self._arm_l_line,) = self.ax.plot(
            [], [], "-", color="#60a5fa", linewidth=3.2, zorder=8, label="Left Chain"
        )
        (self._arm_r_line,) = self.ax.plot(
            [], [], "-", color="#f87171", linewidth=3.2, zorder=8, label="Right Chain"
        )
        self._elbow_scatter = self.ax.scatter(
            empty_xy[:, 0],
            empty_xy[:, 1],
            s=52,
            color="#e2e8f0",
            edgecolors="#0f172a",
            linewidths=1.0,
            zorder=9,
        )
        (self._probe_marker,) = self.ax.plot(
            [], [], "o", color="#22d3ee", markeredgecolor="#0f172a", markersize=9.5, zorder=10
        )

        self._legend = self.ax.legend(
            loc="upper center",
            bbox_to_anchor=(0.5, -0.125),
            ncol=4,
            fontsize=7.6,
            facecolor="#161b26",
            edgecolor="#2a3446",
            labelcolor="#cbd5e1",
            framealpha=0.96,
            columnspacing=1.1,
            handletextpad=0.45,
            borderpad=0.5,
        )
        self.ax.set_title(
            f"Wafer Y={wafer_center_y_mm:.1f} mm | Chamber Y={chamber_center_y_mm:.1f} mm",
            color="#f1f5f9",
            fontsize=10.5,
            pad=8,
        )
        self.draw_idle()

    def update_pose(self, telemetry: TelemetrySnapshot, *, force: bool = False) -> bool:
        """Incrementally update live 5-bar arm, probe marker, and pad status artists.

        Returns True if artists were updated/redrawn, False if throttled.
        """
        if self._arm_l_line is None or self._arm_r_line is None:
            return False

        now_s = time.monotonic()
        if not force and (now_s - self._last_draw_s) < self._THROTTLE_INTERVAL_S:
            return False
        self._last_draw_s = now_s

        half_d = fw_cfg.D_MM * 0.5
        px, py = telemetry.x_mm, telemetry.y_mm
        eLx, eLy = telemetry.elbow_l
        eRx, eRy = telemetry.elbow_r

        self._arm_l_line.set_data([-half_d, eLx, px], [0.0, eLy, py])
        self._arm_r_line.set_data([half_d, eRx, px], [0.0, eRy, py])
        self._elbow_scatter.set_offsets(np.array([[eLx, eLy], [eRx, eRy]], dtype=float))
        self._probe_marker.set_data([px], [py])

        if self._last_probe_state != telemetry.probe_deployed:
            self._last_probe_state = telemetry.probe_deployed
            if telemetry.probe_deployed:
                self._probe_marker.set_markerfacecolor("#f59e0b")
                self._probe_marker.set_markersize(11.0)
            else:
                self._probe_marker.set_markerfacecolor("#22d3ee")
                self._probe_marker.set_markersize(9.0)

        # Update completed & active pad highlights incrementally
        completed_pts = [
            self._planned_pads[idx - 1]
            for idx in telemetry.completed_pads
            if 1 <= idx <= len(self._planned_pads)
        ]
        if completed_pts:
            self._completed_pad_scatter.set_offsets(np.asarray(completed_pts, dtype=float))
        else:
            self._completed_pad_scatter.set_offsets(np.empty((0, 2), dtype=float))

        if (
            1 <= telemetry.current_pad_idx <= len(self._planned_pads)
            and telemetry.current_pad_idx not in telemetry.completed_pads
        ):
            ax_pt = self._planned_pads[telemetry.current_pad_idx - 1]
            self._active_pad_scatter.set_offsets(np.array([ax_pt], dtype=float))
        else:
            self._active_pad_scatter.set_offsets(np.empty((0, 2), dtype=float))

        self.draw_idle()
        return True

    def _on_mouse_press(self, event) -> None:
        if not self._custom_mode or event.inaxes != self.ax or event.button != 1:
            return
        if event.xdata is None or event.ydata is None or not self._grid_pads:
            return
        nearest = min(
            self._grid_pads,
            key=lambda p: math.hypot(p[0] - event.xdata, p[1] - event.ydata),
        )
        if math.hypot(nearest[0] - event.xdata, nearest[1] - event.ydata) <= 8.0:
            self.pad_clicked.emit(nearest[0], nearest[1])
