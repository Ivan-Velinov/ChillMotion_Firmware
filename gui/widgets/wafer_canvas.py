"""Streamlined dark-themed Matplotlib 2D wafer map & live 5-bar linkage canvas."""

from __future__ import annotations

import math
import time
from typing import Sequence

from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.figure import Figure
from matplotlib.patches import Circle
import numpy as np
from PySide6.QtCore import Signal

from chillmotion import config as cfg
from gui.transport.stream_worker import TelemetrySnapshot


class WaferCanvas(FigureCanvasQTAgg):
    """Embedded 2D wafer, chamber, and live 5-bar arm canvas with incremental artist updates."""

    pad_clicked = Signal(float, float)

    _THROTTLE_INTERVAL_S: float = 0.08  # ~12.5 Hz incremental artist refresh

    def __init__(self, parent=None) -> None:
        self.fig = Figure(figsize=(6.8, 6.4), dpi=100, facecolor="#0f141d")
        super().__init__(self.fig)
        if parent is not None:
            self.setParent(parent)

        self.ax = self.fig.add_subplot(111)
        self.fig.subplots_adjust(left=0.10, right=0.97, top=0.93, bottom=0.13)

        self._grid_pads: list[tuple[float, float]] = []
        self._planned_pads: list[tuple[float, float]] = []
        self._custom_mode: bool = False
        self._last_draw_s: float = 0.0
        self._last_probe_state: bool | None = None
        self._legend = None
        self._hover_text = None

        # Pre-created dynamic artists (mutated incrementally; never ax.clear() on ticks)
        self._arm_l_line = None
        self._arm_r_line = None
        self._elbow_scatter = None
        self._probe_marker = None
        self._active_pad_scatter = None
        self._completed_pad_scatter = None

        self.mpl_connect("button_press_event", self._on_mouse_press)
        self.mpl_connect("motion_notify_event", self._on_mouse_move)

    @property
    def arm_artist_id(self) -> int:
        """Public handle identity for verifying incremental non-rebuilding redraws in tests."""
        return id(self._arm_l_line)

    @property
    def legend_item_count(self) -> int:
        """Return number of items currently shown in the canvas legend."""
        return len(self._legend.texts) if self._legend is not None else 0

    def legend_is_below_axes(self) -> bool:
        """Verify the legend bounding box sits cleanly below the plot axes."""
        if self._legend is None:
            return True
        self.draw()
        renderer = self.fig.canvas.get_renderer()
        leg_bbox = self._legend.get_window_extent(renderer)
        ax_bbox = self.ax.get_window_extent(renderer)
        return float(leg_bbox.y1) <= float(ax_bbox.y0) + 1.0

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
        home_xy: tuple[float, float] | None = None,
    ) -> None:
        """Rebuild the static chamber/wafer backdrop and reset reusable dynamic artists."""
        self.ax.clear()
        self.ax.set_facecolor("#141b27")
        self.ax.set_aspect("equal")
        self.ax.grid(True, linestyle="--", linewidth=0.55, color="#243044", alpha=0.65)

        self._grid_pads = list(all_grid_pads)
        self._planned_pads = list(planned_pads)
        self._last_probe_state = None

        chamber_r = cfg.CHAMBER_RADIUS_MM
        wafer_r = cfg.WAFER_RADIUS_MM
        margin = 30.0
        self.ax.set_xlim(-chamber_r - margin, chamber_r + margin)
        self.ax.set_ylim(
            chamber_center_y_mm - chamber_r - margin,
            chamber_center_y_mm + chamber_r + margin,
        )
        self.ax.set_xlabel("X (mm)", color="#94a3b8", fontsize=8.5)
        self.ax.set_ylabel("Y from Motor Baseline (mm)", color="#94a3b8", fontsize=8.5)
        self.ax.tick_params(colors="#64748b", labelsize=7.8)
        for spine in self.ax.spines.values():
            spine.set_color("#263245")

        # Static geometry (cleanly unlabeled so legend stays uncluttered)
        self.ax.add_patch(
            Circle(
                (0.0, chamber_center_y_mm),
                chamber_r,
                facecolor="#161f2e",
                edgecolor="#475569",
                linewidth=1.8,
                zorder=0,
            )
        )
        self.ax.add_patch(
            Circle(
                (0.0, wafer_center_y_mm),
                cfg.COLD_PLATE_RADIUS_MM,
                facecolor="none",
                edgecolor="#92400e",
                linewidth=1.0,
                linestyle=":",
                zorder=1,
            )
        )
        self.ax.add_patch(
            Circle(
                (0.0, wafer_center_y_mm),
                wafer_r,
                facecolor="#1b2638",
                edgecolor="#38bdf8",
                linewidth=1.4,
                zorder=2,
            )
        )

        # Available 657 die pad grid (subtle backdrop)
        if all_grid_pads:
            arr = np.asarray(all_grid_pads, dtype=float)
            self.ax.scatter(
                arr[:, 0],
                arr[:, 1],
                s=16,
                marker="s",
                color="#2c3a4f",
                edgecolors="#3b4d68",
                linewidths=0.35,
                zorder=3,
            )

        # Planned travel path
        if len(travel_path) >= 2:
            arr_t = np.asarray(travel_path, dtype=float)
            self.ax.plot(
                arr_t[:, 0],
                arr_t[:, 1],
                linestyle="--",
                linewidth=1.15,
                color="#38bdf8",
                alpha=0.50,
                zorder=4,
            )

        # Motor baseline (-D/2, 0) <-> (+D/2, 0)
        half_d = cfg.D_MM * 0.5
        self.ax.plot(
            [-half_d, half_d],
            [0.0, 0.0],
            "s--",
            color="#64748b",
            linewidth=1.4,
            markersize=5.5,
            zorder=5,
        )

        # === 5 STREAMLINED LEGEND ITEMS (Planned, Active, Completed, Skipped, Home) ===
        empty_xy = np.empty((0, 2), dtype=float)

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
                zorder=5,
                label=f"Planned ({len(planned_pads)})",
            )
        else:
            self.ax.scatter(
                empty_xy[:, 0],
                empty_xy[:, 1],
                s=34,
                marker="s",
                color="#0ea5e9",
                edgecolors="#bae6fd",
                linewidths=0.6,
                zorder=5,
                label="Planned (0)",
            )

        self._active_pad_scatter = self.ax.scatter(
            empty_xy[:, 0],
            empty_xy[:, 1],
            s=70,
            marker="s",
            color="#f59e0b",
            edgecolors="#fef3c7",
            linewidths=1.0,
            zorder=7,
            label="Active",
        )
        self._completed_pad_scatter = self.ax.scatter(
            empty_xy[:, 0],
            empty_xy[:, 1],
            s=38,
            marker="s",
            color="#22c55e",
            edgecolors="#dcfce7",
            linewidths=0.7,
            zorder=6,
            label="Completed",
        )

        if skipped_pads:
            arr_s = np.asarray(skipped_pads, dtype=float)
            self.ax.scatter(
                arr_s[:, 0],
                arr_s[:, 1],
                s=44,
                marker="x",
                color="#ef4444",
                linewidths=1.5,
                zorder=6,
                label=f"Skipped ({len(skipped_pads)})",
            )
        else:
            self.ax.scatter(
                empty_xy[:, 0],
                empty_xy[:, 1],
                s=44,
                marker="x",
                color="#ef4444",
                linewidths=1.5,
                zorder=6,
                label="Skipped",
            )

        hx, hy = cfg.HOME_END_EFFECTOR_IK_XY_MM if home_xy is None else home_xy
        self.ax.scatter([hx], [hy], s=105, marker="*", color="#c084fc", zorder=6, label="Home")

        # Dynamic 5-bar linkage arms, elbows, and probe marker
        (self._arm_l_line,) = self.ax.plot([], [], "-", color="#60a5fa", linewidth=3.0, zorder=8)
        (self._arm_r_line,) = self.ax.plot([], [], "-", color="#f87171", linewidth=3.0, zorder=8)
        self._elbow_scatter = self.ax.scatter(
            empty_xy[:, 0],
            empty_xy[:, 1],
            s=48,
            color="#e2e8f0",
            edgecolors="#0f172a",
            linewidths=1.0,
            zorder=9,
        )
        (self._probe_marker,) = self.ax.plot(
            [], [], "o", color="#22d3ee", markeredgecolor="#0f172a", markersize=9.0, zorder=10
        )

        self._hover_text = self.ax.text(
            0.98,
            0.02,
            "",
            transform=self.ax.transAxes,
            ha="right",
            va="bottom",
            fontsize=7.8,
            color="#94a3b8",
            zorder=11,
        )

        # Single-row 5-item legend tucked cleanly below the axes
        self._legend = self.ax.legend(
            loc="upper center",
            bbox_to_anchor=(0.5, -0.095),
            ncol=5,
            fontsize=7.8,
            facecolor="#151c28",
            edgecolor="#263245",
            labelcolor="#cbd5e1",
            framealpha=0.95,
            columnspacing=1.2,
            handletextpad=0.4,
            borderpad=0.4,
        )
        self.ax.set_title(
            f"300 mm Wafer Map · Wafer Y = {wafer_center_y_mm:.1f} mm · Chamber Y = {chamber_center_y_mm:.1f} mm",
            color="#e2e8f0",
            fontsize=9.5,
            fontweight="bold",
            pad=8,
        )
        self.draw_idle()

    def update_pose(self, telemetry: TelemetrySnapshot, *, force: bool = False) -> bool:
        """Incrementally update live 5-bar arm, probe marker, and pad status artists."""
        if self._arm_l_line is None or self._arm_r_line is None:
            return False

        now_s = time.monotonic()
        if not force and (now_s - self._last_draw_s) < self._THROTTLE_INTERVAL_S:
            return False
        self._last_draw_s = now_s

        half_d = cfg.D_MM * 0.5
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

    def _on_mouse_move(self, event) -> None:
        if self._hover_text is None:
            return
        if event.inaxes != self.ax or event.xdata is None or event.ydata is None:
            if self._hover_text.get_text():
                self._hover_text.set_text("")
                self.draw_idle()
            return
        hint = " (click to toggle)" if self._custom_mode else ""
        self._hover_text.set_text(f"({event.xdata:6.1f}, {event.ydata:5.1f}) mm{hint}")
        self.draw_idle()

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
