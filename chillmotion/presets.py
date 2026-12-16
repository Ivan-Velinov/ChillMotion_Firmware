"""Tuning configuration, live hardware metrics, and JSON preset persistence.

Self-contained inside ``chillmotion`` (zero reverse dependency on ``gui/``).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from functools import lru_cache
import json
from pathlib import Path

from chillmotion import config as cfg
from chillmotion.gcode import GrblGcodeController
from chillmotion.kinematics import (
    compute_chamber_center_y,
    generate_wafer_pad_grid,
    solve_ik,
    worst_case_box_error_mm,
)

# =============================================================================
# LAYOUT & HARDWARE OPTIONS
# =============================================================================
LAYOUT_PRESETS: dict[str, tuple[str, float, float]] = {
    "baseline_204_3": ("Baseline CAD (204.3 mm / 54.3 mm gap)", 204.3, 104.3),
    "fixed_minus10_194_3": ("Fixed-Chamber -10 mm (194.3 mm / 44.3 mm gap)", 194.3, 104.3),
    "movable_opt_167_5": ("Movable-Chamber Optimum (167.5 mm / 17.5 mm gap)", 167.5, 79.76),
    "custom": ("Custom Layout", 204.3, 104.3),
}

GEAR_RATIO_OPTIONS: tuple[float, ...] = (1.0, 3.0, 4.0, 5.0, 6.0)
MICROSTEPPING_OPTIONS: tuple[int, ...] = (1, 2, 4, 8, 16, 32, 64, 128)
START_POSE_OPTIONS: dict[str, str] = {
    "base_bar": "Stacked Base Bar (0, 137.37 mm)",
    "wafer_center": "Wafer Center (0, Wafer Y)",
}
UNO_MAX_STEP_RATE_HZ: float = cfg.ARDUINO_UNO_GRBL_MAX_STEP_HZ
SPEC_MAX_POS_ERROR_MM: float = cfg.SPEC_MAX_POS_ERROR_MM

DEFAULT_PRESETS_PATH: Path = Path(__file__).resolve().parent / "default_presets.json"


@dataclass(frozen=True)
class ProberConfig:
    """Complete prober motion, dwell, hardware, and layout configuration."""

    # Motion & smoothness
    max_speed_deg_min: float = cfg.FEED_DEG_PER_MIN
    accel_deg_s2: float = cfg.MAX_JOINT_ACCEL_DEG_S2
    speed_scale_pct: int = 100
    step_mm: float = cfg.STEP_MM

    # Dwell & timing
    dwell_mode: str = "demo"  # "demo" | "official" | "custom"
    custom_dwell_s: float = 5.0
    settle_time_s: float = cfg.SETTLE_TIME_S
    post_dwell_hold_s: float = cfg.POST_DWELL_HOLD_S

    # Hardware & layout (defaults match real 1:1 A4988 benchtop rig)
    layout_preset: str = "baseline_204_3"
    wafer_center_y_mm: float = cfg.WAFER_CENTER_Y_MM
    chamber_center_y_mm: float = cfg.CHAMBER_CENTER_Y_MM
    gear_ratio: float = cfg.GEAR_RATIO
    microstepping: int = cfg.MICROSTEPPING
    start_pose: str = "base_bar"
    scurve_ramp: bool = cfg.SCURVE_ENABLED
    release_at_end: bool = False

    def validate(self) -> None:
        """Validate all tuning parameters before planning or streaming G-code."""
        if not (60.0 <= self.max_speed_deg_min <= 3600.0):
            raise ValueError("Max speed ($110/$111) must be between 60 and 3600 deg/min.")
        if not (5.0 <= self.accel_deg_s2 <= 600.0):
            raise ValueError("Acceleration ($120/$121) must be between 5 and 600 deg/s^2.")
        if not (25 <= self.speed_scale_pct <= 100):
            raise ValueError("Speed scale must be between 25% and 100%.")
        if not (0.2 <= self.step_mm <= 10.0):
            raise ValueError("Interpolation step size must be between 0.2 and 10.0 mm.")
        if self.dwell_mode not in ("demo", "official", "custom"):
            raise ValueError(f"Unsupported dwell_mode: {self.dwell_mode!r}")
        if not (0.1 <= self.custom_dwell_s <= 600.0):
            raise ValueError("Custom dwell must be between 0.1 and 600.0 s.")
        if not (0.0 <= self.settle_time_s <= 10.0):
            raise ValueError("Settle time must be between 0.0 and 10.0 s.")
        if not (0.0 <= self.post_dwell_hold_s <= 10.0):
            raise ValueError("Post-dwell hold must be between 0.0 and 10.0 s.")
        if self.gear_ratio <= 0.0 or self.gear_ratio > 20.0:
            raise ValueError("Gear ratio must be in (0, 20].")
        if self.microstepping not in (1, 2, 4, 8, 16, 32, 64, 128):
            raise ValueError(f"Unsupported microstepping divisor: {self.microstepping}")
        if not (140.0 <= self.wafer_center_y_mm <= 230.0):
            raise ValueError("WAFER_CENTER_Y must be between 140.0 and 230.0 mm.")
        if not (50.0 <= self.chamber_center_y_mm <= 180.0):
            raise ValueError("CHAMBER_CENTER_Y must be between 50.0 and 180.0 mm.")
        if self.start_pose not in START_POSE_OPTIONS:
            raise ValueError(f"Unsupported start_pose: {self.start_pose!r}")

    @property
    def start_pose_xy_mm(self) -> tuple[float, float]:
        """Return the active Cartesian (X, Y) start/home pose in mm."""
        if self.start_pose == "wafer_center":
            return (cfg.WAFER_CENTER_X_MM, float(self.wafer_center_y_mm))
        return cfg.HOME_END_EFFECTOR_IK_XY_MM

    @property
    def active_dwell_s(self) -> float:
        if self.dwell_mode == "demo":
            return cfg.DWELL_DEMO_S
        if self.dwell_mode == "official":
            return cfg.DWELL_OFFICIAL_S
        return float(self.custom_dwell_s)

    @property
    def steps_per_deg(self) -> float:
        return (cfg.FULL_STEPS_PER_REV * self.microstepping * self.gear_ratio) / 360.0

    @property
    def effective_feed_deg_min(self) -> float:
        return self.max_speed_deg_min * (self.speed_scale_pct / 100.0)


@dataclass(frozen=True)
class ConfigMetrics:
    """Live computed hardware, speed, and wafer accuracy metrics for a ProberConfig."""

    steps_per_deg: float
    steps_per_rev: int
    effective_feed_deg_min: float
    peak_step_rate_hz: float
    uno_step_limit_ok: bool
    active_dwell_s: float
    worst_case_pad_error_mm: float
    accuracy_spec_ok: bool
    min_gamma_deg: float
    reachable_pads: int
    total_pads: int
    min_wall_clearance_mm: float


@lru_cache(maxsize=64)
def _cached_wafer_metrics(
    wafer_center_y_mm: float,
    chamber_center_y_mm: float,
    microstepping: int,
    gear_ratio: float,
) -> tuple[float, float, int, int, float]:
    """Compute worst-case +/-0.5-step error, min gamma, reachability, and clearance across wafer pads."""
    steps_per_deg = (cfg.FULL_STEPS_PER_REV * microstepping * gear_ratio) / 360.0
    half_step_deg = 0.5 / steps_per_deg
    pads = generate_wafer_pad_grid(wafer_center_y_mm=wafer_center_y_mm)

    total_pads = len(pads)
    reachable_pads = 0
    worst_err = 0.0
    min_gamma = 180.0
    min_clr = float("inf")

    for cx, cy in pads:
        try:
            ik = solve_ik(cx, cy, chamber_center_y_mm=chamber_center_y_mm)
        except ValueError:
            continue

        reachable_pads += 1
        min_gamma = min(min_gamma, ik.transmission_deg)
        min_clr = min(min_clr, ik.wall_clearance_mm)

        err = worst_case_box_error_mm(
            cx,
            cy,
            ik.theta_l_deg,
            ik.theta_r_deg,
            half_step_deg,
            chamber_center_y_mm=chamber_center_y_mm,
        )
        if err > worst_err:
            worst_err = err

    if reachable_pads == 0:
        min_gamma = 0.0
        min_clr = -999.0
    return worst_err, min_gamma, reachable_pads, total_pads, min_clr


def compute_config_metrics(config: ProberConfig) -> ConfigMetrics:
    """Validate ``config`` and return live computed GRBL/accuracy summary metrics."""
    config.validate()
    steps_per_deg = config.steps_per_deg
    steps_per_rev = int(round(cfg.FULL_STEPS_PER_REV * config.microstepping * config.gear_ratio))
    eff_feed = config.effective_feed_deg_min
    peak_hz = (eff_feed / 60.0) * steps_per_deg
    worst_err, min_gamma, reachable, total, min_clr = _cached_wafer_metrics(
        round(config.wafer_center_y_mm, 4),
        round(config.chamber_center_y_mm, 4),
        config.microstepping,
        round(config.gear_ratio, 4),
    )
    return ConfigMetrics(
        steps_per_deg=steps_per_deg,
        steps_per_rev=steps_per_rev,
        effective_feed_deg_min=eff_feed,
        peak_step_rate_hz=peak_hz,
        uno_step_limit_ok=peak_hz <= UNO_MAX_STEP_RATE_HZ,
        active_dwell_s=config.active_dwell_s,
        worst_case_pad_error_mm=worst_err,
        accuracy_spec_ok=worst_err <= SPEC_MAX_POS_ERROR_MM,
        min_gamma_deg=min_gamma,
        reachable_pads=reachable,
        total_pads=total,
        min_wall_clearance_mm=min_clr,
    )


def build_controller(config: ProberConfig) -> GrblGcodeController:
    """Instantiate a ``GrblGcodeController`` strictly matching ``config``."""
    config.validate()
    dwell_override = config.custom_dwell_s if config.dwell_mode == "custom" else None
    return GrblGcodeController(
        demo_mode=(config.dwell_mode == "demo"),
        settle_time_s=config.settle_time_s,
        post_dwell_hold_s=config.post_dwell_hold_s,
        feed_deg_per_min=config.max_speed_deg_min,
        step_mm=config.step_mm,
        wafer_center_y_mm=config.wafer_center_y_mm,
        max_joint_accel_deg_s2=config.accel_deg_s2,
        microstepping=config.microstepping,
        gear_ratio=config.gear_ratio,
        dwell_s_override=dwell_override,
        chamber_center_y_mm=config.chamber_center_y_mm,
        speed_scale=config.speed_scale_pct / 100.0,
        scurve_ramp=config.scurve_ramp,
    )


def default_presets() -> dict[str, ProberConfig]:
    """Built-in starter hardware/tuning profiles."""
    return {
        "Bench 1:1 Direct Drive (Demo)": ProberConfig(
            dwell_mode="demo",
            layout_preset="baseline_204_3",
            wafer_center_y_mm=204.3,
            chamber_center_y_mm=104.3,
            gear_ratio=1.0,
            microstepping=16,
        ),
        "Fixed -10 mm + 4:1 Gear (Official)": ProberConfig(
            dwell_mode="official",
            layout_preset="fixed_minus10_194_3",
            wafer_center_y_mm=194.3,
            chamber_center_y_mm=104.3,
            gear_ratio=4.0,
            microstepping=16,
        ),
        "Movable-Chamber Optimum + 4:1 Gear": ProberConfig(
            dwell_mode="official",
            layout_preset="movable_opt_167_5",
            wafer_center_y_mm=167.5,
            chamber_center_y_mm=79.76,
            gear_ratio=4.0,
            microstepping=16,
        ),
        "Baseline CAD + 6:1 Gear (Official)": ProberConfig(
            dwell_mode="official",
            layout_preset="baseline_204_3",
            wafer_center_y_mm=204.3,
            chamber_center_y_mm=compute_chamber_center_y(204.3),
            gear_ratio=6.0,
            microstepping=16,
        ),
    }


class PresetStore:
    """Loads and saves named ``ProberConfig`` profiles in JSON format."""

    def __init__(self, path: str | Path | None = None) -> None:
        self.path: Path = DEFAULT_PRESETS_PATH if path is None else Path(path)

    def load_all(self) -> dict[str, ProberConfig]:
        """Return all presets from disk (creating defaults if file does not exist)."""
        if not self.path.exists():
            presets = default_presets()
            self.save_all(presets)
            return presets

        raw = json.loads(self.path.read_text(encoding="utf-8"))
        presets: dict[str, ProberConfig] = {}
        for name, values in raw.items():
            cfg_obj = ProberConfig(**values)
            cfg_obj.validate()
            presets[str(name)] = cfg_obj
        return presets

    def save_all(self, presets: dict[str, ProberConfig]) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        payload = {name: asdict(cfg_obj) for name, cfg_obj in presets.items()}
        self.path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")

    def save_preset(self, name: str, config: ProberConfig) -> dict[str, ProberConfig]:
        clean = name.strip()
        if not clean:
            raise ValueError("Preset name cannot be empty.")
        config.validate()
        presets = self.load_all() if self.path.exists() else default_presets()
        presets[clean] = config
        self.save_all(presets)
        return presets

    def delete_preset(self, name: str) -> dict[str, ProberConfig]:
        presets = self.load_all()
        if name in presets:
            del presets[name]
            self.save_all(presets)
        return presets
