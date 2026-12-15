"""ChillMotion Prober desktop GUI package."""

from chillmotion.patterns import ALL_PATTERN_NAMES, PatternResult, PatternType, generate_pattern
from chillmotion.presets import (
    LAYOUT_PRESETS,
    ConfigMetrics,
    PresetStore,
    ProberConfig,
    build_controller,
    compute_config_metrics,
)
from gui.stream_worker import MachineState, StreamSession, TelemetrySnapshot

__all__ = [
    "ALL_PATTERN_NAMES",
    "ConfigMetrics",
    "LAYOUT_PRESETS",
    "MachineState",
    "PatternResult",
    "PatternType",
    "PresetStore",
    "ProberConfig",
    "StreamSession",
    "TelemetrySnapshot",
    "build_controller",
    "compute_config_metrics",
    "generate_pattern",
]
