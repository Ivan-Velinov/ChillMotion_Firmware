"""Predefined wafer probing patterns and CSV waypoint helpers."""

from __future__ import annotations

import csv
from dataclasses import dataclass
from enum import Enum
import math
from pathlib import Path
from typing import Sequence

from firmware import gcode_config as fw_cfg
from firmware.gcode_controller import solve_5bar_ik


class PatternType(str, Enum):
    FULL_SERPENTINE = "Full Wafer Serpentine"
    FIVE_POINT_CAL = "5-Point Calibration"
    NINE_POINT_CHECK = "9-Point Quick Check"
    CROSSHAIR = "Crosshair (X & Y Axes)"
    CONCENTRIC_RINGS = "Concentric Rings"
    DEMO_SHOWCASE = "Demo Showcase Pattern"
    CUSTOM = "Custom / Interactive Selection"


ALL_PATTERN_NAMES: tuple[str, ...] = tuple(p.value for p in PatternType)


@dataclass(frozen=True)
class PatternResult:
    """Generated probing waypoints and reachability classification."""

    name: str
    waypoints: tuple[tuple[float, float], ...]
    skipped_points: tuple[tuple[float, float], ...]
    all_grid_pads: tuple[tuple[float, float], ...]


def get_wafer_pad_grid(wafer_center_y_mm: float) -> list[tuple[float, float]]:
    """Return all 10x10 mm pad centers fitting completely inside the 300 mm wafer."""
    max_ix = int(math.ceil(fw_cfg.WAFER_RADIUS_MM / fw_cfg.WAFER_PAD_WIDTH_MM))
    max_iy = int(math.ceil(fw_cfg.WAFER_RADIUS_MM / fw_cfg.WAFER_PAD_HEIGHT_MM))
    half_w = fw_cfg.WAFER_PAD_WIDTH_MM * 0.5
    half_h = fw_cfg.WAFER_PAD_HEIGHT_MM * 0.5

    pads: list[tuple[float, float]] = []
    for iy in range(-max_iy, max_iy + 1):
        for ix in range(-max_ix, max_ix + 1):
            cx = fw_cfg.WAFER_CENTER_X_MM + ix * fw_cfg.WAFER_PAD_WIDTH_MM
            cy = wafer_center_y_mm + iy * fw_cfg.WAFER_PAD_HEIGHT_MM
            corners = (
                (cx - half_w, cy - half_h),
                (cx + half_w, cy - half_h),
                (cx - half_w, cy + half_h),
                (cx + half_w, cy + half_h),
            )
            if all(
                math.hypot(px - fw_cfg.WAFER_CENTER_X_MM, py - wafer_center_y_mm)
                <= fw_cfg.WAFER_RADIUS_MM
                for px, py in corners
            ):
                pads.append((round(cx, 4), round(cy, 4)))
    return pads


def validate_waypoints(
    points: Sequence[tuple[float, float]],
    chamber_center_y_mm: float,
) -> tuple[list[tuple[float, float]], list[tuple[float, float]]]:
    """Filter `points` using exact `solve_5bar_ik` reach, chamber, and singularity bounds."""
    valid: list[tuple[float, float]] = []
    skipped: list[tuple[float, float]] = []
    for px, py in points:
        try:
            solve_5bar_ik(float(px), float(py), chamber_center_y_mm=chamber_center_y_mm)
            valid.append((float(px), float(py)))
        except ValueError:
            skipped.append((float(px), float(py)))
    return valid, skipped


def _serpentine_order(pads: Sequence[tuple[float, float]]) -> list[tuple[float, float]]:
    """Group pads by Y row and alternate L->R / R->L direction to minimize travel."""
    rows: dict[float, list[tuple[float, float]]] = {}
    for px, py in pads:
        rows.setdefault(round(py, 3), []).append((px, py))

    ordered: list[tuple[float, float]] = []
    for row_idx, y_key in enumerate(sorted(rows.keys())):
        row_pts = sorted(rows[y_key], key=lambda p: p[0], reverse=(row_idx % 2 == 1))
        ordered.extend(row_pts)
    return ordered


def generate_pattern(
    pattern_name: str,
    wafer_center_y_mm: float = fw_cfg.WAFER_CENTER_Y_MM,
    chamber_center_y_mm: float = fw_cfg.CHAMBER_CENTER_Y_MM,
    custom_points: Sequence[tuple[float, float]] | None = None,
) -> PatternResult:
    """Generate and validate probing pad coordinates for the requested pattern."""
    wy = float(wafer_center_y_mm)
    cy = float(chamber_center_y_mm)
    grid_pads = get_wafer_pad_grid(wy)
    grid_set = {(round(x, 3), round(y, 3)) for x, y in grid_pads}

    def snap_or_keep(pt: tuple[float, float]) -> tuple[float, float]:
        # Snap to nearest valid pad center within 5 mm if present
        best = min(
            grid_pads,
            key=lambda g: math.hypot(g[0] - pt[0], g[1] - pt[1]),
            default=pt,
        )
        if math.hypot(best[0] - pt[0], best[1] - pt[1]) <= 6.0:
            return best
        return pt

    if pattern_name == PatternType.FULL_SERPENTINE.value:
        candidates = _serpentine_order(grid_pads)

    elif pattern_name == PatternType.FIVE_POINT_CAL.value:
        candidates = [
            (0.0, wy),
            (0.0, wy + 120.0),
            (120.0, wy),
            (0.0, wy - 120.0),
            (-120.0, wy),
        ]

    elif pattern_name == PatternType.NINE_POINT_CHECK.value:
        candidates = [
            (0.0, wy),
            (0.0, wy + 120.0),
            (90.0, wy + 90.0),
            (120.0, wy),
            (90.0, wy - 90.0),
            (0.0, wy - 120.0),
            (-90.0, wy - 90.0),
            (-120.0, wy),
            (-90.0, wy + 90.0),
        ]

    elif pattern_name == PatternType.CROSSHAIR.value:
        horiz = [(float(x), wy) for x in range(-140, 141, 10) if (round(float(x), 3), round(wy, 3)) in grid_set]
        vert = [
            (0.0, wy + dy)
            for dy in range(-140, 141, 10)
            if dy != 0 and (0.0, round(wy + dy, 3)) in grid_set
        ]
        # Reverse vertical so probe smoothly descends from top after center/right
        candidates = horiz + list(reversed(vert))

    elif pattern_name == PatternType.CONCENTRIC_RINGS.value:
        candidates = []
        for target_r in (50.0, 100.0, 140.0):
            ring = [
                (px, py)
                for px, py in grid_pads
                if abs(math.hypot(px, py - wy) - target_r) <= 5.5
            ]
            ring.sort(key=lambda p: (math.atan2(p[1] - wy, p[0]) + math.pi / 2.0) % (2.0 * math.pi))
            # Subsample dense rings nicely while covering full 360 deg
            step = 2 if len(ring) > 24 else 1
            candidates.extend(ring[::step])

    elif pattern_name == PatternType.DEMO_SHOWCASE.value:
        candidates = [
            snap_or_keep((10.0, wy)),
            snap_or_keep((0.0, wy)),
            snap_or_keep((-100.0, wy)),
            snap_or_keep((0.0, wy + 100.0)),
            snap_or_keep((100.0, wy)),
            snap_or_keep((0.0, wy - 100.0)),
            snap_or_keep((0.0, wy)),
        ]

    elif pattern_name == PatternType.CUSTOM.value:
        candidates = list(custom_points) if custom_points else []

    else:
        raise ValueError(f"Unknown probing pattern: {pattern_name!r}")

    valid, skipped = validate_waypoints(candidates, chamber_center_y_mm=cy)
    return PatternResult(
        name=pattern_name,
        waypoints=tuple(valid),
        skipped_points=tuple(skipped),
        all_grid_pads=tuple(grid_pads),
    )


def wrap_with_home(
    waypoints: Sequence[tuple[float, float]],
    chamber_center_y_mm: float = fw_cfg.CHAMBER_CENTER_Y_MM,
) -> tuple[tuple[float, float], ...]:
    """Prepend and append the CAD home pose (validating reachability in active chamber)."""
    if not waypoints:
        raise ValueError("Pattern has no reachable waypoints to run.")
    home = fw_cfg.HOME_END_EFFECTOR_IK_XY_MM
    try:
        solve_5bar_ik(home[0], home[1], chamber_center_y_mm=chamber_center_y_mm)
        anchor = home
    except ValueError:
        anchor = waypoints[0]

    seq: list[tuple[float, float]] = [anchor]
    for pt in waypoints:
        if not seq or math.hypot(pt[0] - seq[-1][0], pt[1] - seq[-1][1]) > 1e-6:
            seq.append((float(pt[0]), float(pt[1])))
    if math.hypot(seq[-1][0] - anchor[0], seq[-1][1] - anchor[1]) > 1e-6:
        seq.append(anchor)
    if len(seq) < 2:
        seq.append(anchor)
    return tuple(seq)


def load_waypoints_csv(path: str | Path) -> list[tuple[float, float]]:
    """Load `(x_mm, y_mm)` waypoints from a CSV file (with optional header row)."""
    csv_path = Path(path)
    points: list[tuple[float, float]] = []
    with csv_path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.reader(f)
        for row_idx, row in enumerate(reader):
            if not row or all(not cell.strip() for cell in row):
                continue
            first = row[0].strip()
            if first.startswith("#"):
                continue
            if row_idx == 0 and any(ch.isalpha() for ch in first):
                continue
            if len(row) < 2:
                raise ValueError(f"CSV row {row_idx + 1} must have at least 2 columns (x_mm, y_mm).")
            x_val = float(row[0].strip())
            y_val = float(row[1].strip())
            if not (math.isfinite(x_val) and math.isfinite(y_val)):
                raise ValueError(f"Non-finite coordinate in CSV row {row_idx + 1}.")
            points.append((x_val, y_val))
    if not points:
        raise ValueError("CSV file contained no waypoint coordinates.")
    return points


def save_waypoints_csv(path: str | Path, waypoints: Sequence[tuple[float, float]]) -> Path:
    """Save `(x_mm, y_mm)` waypoints to CSV with `x_mm,y_mm` header."""
    csv_path = Path(path)
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    with csv_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["x_mm", "y_mm"])
        for x_val, y_val in waypoints:
            writer.writerow([f"{x_val:.4f}", f"{y_val:.4f}"])
    return csv_path
