"""ChillMotion Prober PySide6 desktop GUI package."""

from chillmotion.patterns import ALL_PATTERN_NAMES, PatternResult, PatternType, generate_pattern
from chillmotion.presets import (
    LAYOUT_PRESETS,
    ConfigMetrics,
    PresetStore,
    ProberConfig,
    build_controller,
    compute_config_metrics,
)
from gui.transport import (
    GrblStatus,
    GrblTransport,
    MachineState,
    MockGrblTransport,
    PySerialGrblTransport,
    QtStreamWorker,
    StreamSession,
    TelemetrySnapshot,
    list_serial_ports,
    parse_grbl_status,
)

__all__ = [
    "ALL_PATTERN_NAMES",
    "ConfigMetrics",
    "GrblStatus",
    "GrblTransport",
    "LAYOUT_PRESETS",
    "MachineState",
    "MockGrblTransport",
    "PatternResult",
    "PatternType",
    "PresetStore",
    "ProberConfig",
    "PySerialGrblTransport",
    "QtStreamWorker",
    "StreamSession",
    "TelemetrySnapshot",
    "build_controller",
    "compute_config_metrics",
    "generate_pattern",
    "list_serial_ports",
    "parse_grbl_status",
]
