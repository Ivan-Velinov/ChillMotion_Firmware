"""GRBL 1.1 serial and mock dry-run transports with immediate real-time byte support."""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections import deque
from dataclasses import dataclass
import math
import re
import threading
import time
from typing import Any

import serial
from serial.tools import list_ports

from chillmotion import config as fw_cfg

_RE_STATUS = re.compile(r"^<([^|>]+)(.*)>$")
_RE_SETTING_ASSIGN = re.compile(r"^(\$\d+)=([+-]?\d+(?:\.\d+)?)$")
_RE_G1_LINE = re.compile(
    r"^G1(?:\s+X([+-]?\d+(?:\.\d+)?))?(?:\s+Y([+-]?\d+(?:\.\d+)?))?(?:\s+F([+-]?\d+(?:\.\d+)?))?$"
)
_RE_JOG_LINE = re.compile(r"^\$J=G21 G91 ([XY])([+-]?\d+(?:\.\d+)?) F(\d+(?:\.\d+)?)$")
_RE_G92_LINE = re.compile(r"^G92\s+X([+-]?\d+(?:\.\d+)?)\s+Y([+-]?\d+(?:\.\d+)?)$")
_RE_G4_LINE = re.compile(r"^G4\s+P([+-]?\d+(?:\.\d+)?)$")


@dataclass(frozen=True)
class GrblStatus:
    """Parsed GRBL 1.1 `<State|MPos/WPos:...>` real-time status report."""

    state: str
    mpos_x: float
    mpos_y: float
    wpos_x: float
    wpos_y: float
    wco_x: float
    wco_y: float
    raw: str


_SYSTEM_PORT_TOKENS: tuple[str, ...] = (
    "bluetooth-incoming-port",
    "debug-console",
    "wlan-debug",
)


def _is_usb_serial_port(device: str, description: str) -> bool:
    dev_l = device.lower()
    desc_l = description.lower()
    is_win_com = dev_l.startswith("com") and dev_l[3:].isdigit()
    return (
        is_win_com
        or any(
            tok in desc_l
            for tok in ("arduino", "ch340", "ch341", "cp210", "ftdi", "usb serial", "usb-serial")
        )
        or any(
            tok in dev_l for tok in ("usbmodem", "usbserial", "wchusbserial", "ttyacm", "ttyusb")
        )
    )


def _is_system_port(device: str) -> bool:
    dev_l = device.lower()
    return any(tok in dev_l for tok in _SYSTEM_PORT_TOKENS)


def _port_sort_key(device: str, description: str) -> tuple[int, str]:
    """Prioritize likely Arduino / USB-serial adapters above generic and system ports."""
    dev_l = device.lower()
    desc_l = description.lower()
    if any(
        tok in desc_l
        for tok in ("arduino", "ch340", "ch341", "cp210", "ftdi", "usb serial", "usb-serial")
    ):
        return (0, dev_l)
    if any(tok in dev_l for tok in ("usbmodem", "usbserial", "wchusbserial", "ttyacm", "ttyusb")):
        return (1, dev_l)
    if _is_system_port(device):
        return (3, dev_l)
    return (2, dev_l)


def filter_and_sort_serial_ports(
    raw_ports: list[tuple[str, str]],
) -> list[tuple[str, str]]:
    """Sort USB/Arduino ports to the top while keeping all OS serial ports visible."""
    items: list[tuple[tuple[int, str], str, str]] = []
    for device, desc in raw_ports:
        dev_l = device.lower()
        clean_desc = (desc or "").strip()
        if clean_desc and clean_desc.lower() not in ("n/a", dev_l):
            label = f"{device} — {clean_desc}"
        elif _is_system_port(device):
            label = f"{device} (system)"
        else:
            label = device
        items.append((_port_sort_key(device, clean_desc), device, label))
    items.sort(key=lambda item: item[0])
    return [(device, label) for _, device, label in items]


def list_serial_ports() -> list[tuple[str, str]]:
    """Return prioritized `(device, label)` pairs for available USB/COM serial ports."""
    raw = [(p.device, p.description or "") for p in list_ports.comports()]
    return filter_and_sort_serial_ports(raw)


def parse_grbl_status(
    line: str,
    last_wco: tuple[float, float] = (0.0, 0.0),
) -> tuple[GrblStatus | None, tuple[float, float]]:
    """Parse GRBL 1.1 status line; returns `(GrblStatus | None, updated_wco)`."""
    text = line.strip()
    m = _RE_STATUS.match(text)
    if not m:
        return None, last_wco

    state = m.group(1).split(":", 1)[0].strip()
    fields = m.group(2).split("|")

    wco_x, wco_y = last_wco
    mpos: tuple[float, float] | None = None
    wpos: tuple[float, float] | None = None

    for part in fields:
        try:
            if part.startswith("WCO:"):
                vals = part[4:].split(",")
                if len(vals) >= 2:
                    wx, wy = float(vals[0]), float(vals[1])
                    if not (math.isfinite(wx) and math.isfinite(wy)):
                        return None, last_wco
                    wco_x, wco_y = wx, wy
            elif part.startswith("MPos:"):
                vals = part[5:].split(",")
                if len(vals) >= 2:
                    mx, my = float(vals[0]), float(vals[1])
                    if not (math.isfinite(mx) and math.isfinite(my)):
                        return None, last_wco
                    mpos = (mx, my)
            elif part.startswith("WPos:"):
                vals = part[5:].split(",")
                if len(vals) >= 2:
                    wx, wy = float(vals[0]), float(vals[1])
                    if not (math.isfinite(wx) and math.isfinite(wy)):
                        return None, last_wco
                    wpos = (wx, wy)
        except ValueError:
            return None, last_wco

    if mpos is not None and wpos is None:
        wpos = (mpos[0] - wco_x, mpos[1] - wco_y)
    elif wpos is not None and mpos is None:
        mpos = (wpos[0] + wco_x, wpos[1] + wco_y)
    elif mpos is None and wpos is None:
        mpos = (0.0, 0.0)
        wpos = (-wco_x, -wco_y)

    return (
        GrblStatus(
            state=state,
            mpos_x=mpos[0],
            mpos_y=mpos[1],
            wpos_x=wpos[0],
            wpos_y=wpos[1],
            wco_x=wco_x,
            wco_y=wco_y,
            raw=text,
        ),
        (wco_x, wco_y),
    )


class GrblTransport(ABC):
    """Abstract transport interface for GRBL serial and dry-run mock backends."""

    def __init__(self) -> None:
        # Held ONLY for microsecond writes; NEVER held by read_line().
        self._write_lock = threading.Lock()

    @property
    @abstractmethod
    def is_open(self) -> bool:
        """Whether the transport connection is currently open."""

    @abstractmethod
    def open(self) -> None:
        """Open connection to GRBL."""

    @abstractmethod
    def close(self) -> None:
        """Close connection to GRBL."""

    @abstractmethod
    def write_line(self, cmd: str) -> None:
        """Write a newline-terminated GRBL command line."""

    @abstractmethod
    def write_realtime(self, rt_byte: bytes) -> None:
        """Write a single real-time GRBL control byte (`!`, `~`, `\\x18`, `?`) immediately."""

    @abstractmethod
    def read_line(self, timeout_s: float = 0.02) -> str | None:
        """Read one line if available within timeout_s, else return None."""


class PySerialGrblTransport(GrblTransport):
    """Real Arduino Uno GRBL 1.1 transport over pyserial."""

    def __init__(self, port: str, baud: int = 115200, reset_wait_s: float = 2.0) -> None:
        super().__init__()
        self.port = port
        self.baud = int(baud)
        self.reset_wait_s = float(reset_wait_s)
        self._ser: serial.Serial | None = None
        self._rx_buf = bytearray()
        self._rx_lines: deque[str] = deque()

    @property
    def is_open(self) -> bool:
        return self._ser is not None and bool(self._ser.is_open)

    def open(self) -> None:
        if self.is_open:
            return
        ser = serial.Serial(self.port, self.baud, timeout=0.02, write_timeout=0.5)
        try:
            ser.write(b"\r\n\r\n")
            ser.flush()
            time.sleep(self.reset_wait_s)
            ser.reset_input_buffer()
        except Exception:
            ser.close()
            raise
        self._rx_buf.clear()
        self._rx_lines.clear()
        self._ser = ser

    def close(self) -> None:
        with self._write_lock:
            ser = self._ser
            self._ser = None
            self._rx_buf.clear()
            self._rx_lines.clear()
            if ser is not None and ser.is_open:
                ser.close()

    def write_line(self, cmd: str) -> None:
        payload = (cmd.strip() + "\n").encode("ascii")
        with self._write_lock:
            if not self.is_open or self._ser is None:
                raise RuntimeError("Serial port is not open.")
            self._ser.write(payload)
            self._ser.flush()

    def write_realtime(self, rt_byte: bytes) -> None:
        with self._write_lock:
            if not self.is_open or self._ser is None:
                raise RuntimeError("Serial port is not open.")
            self._ser.write(rt_byte)
            self._ser.flush()

    def read_line(self, timeout_s: float = 0.02) -> str | None:
        """Buffer incoming serial bytes and emit ONLY complete '\\n'-terminated lines."""
        if self._rx_lines:
            return self._rx_lines.popleft()

        ser = self._ser
        if ser is None or not ser.is_open:
            time.sleep(timeout_s)
            return None

        deadline = time.monotonic() + max(0.0, timeout_s)
        while True:
            waiting = getattr(ser, "in_waiting", 0)
            if waiting > 0:
                chunk = ser.read(waiting)
            else:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None
                if ser.timeout != remaining:
                    ser.timeout = remaining
                chunk = ser.read(1)
                if chunk:
                    extra = getattr(ser, "in_waiting", 0)
                    if extra > 0:
                        chunk += ser.read(extra)
            if not chunk:
                return None

            self._rx_buf.extend(chunk)
            while True:
                nl_idx = self._rx_buf.find(b"\n")
                if nl_idx < 0:
                    break
                raw_line = bytes(self._rx_buf[:nl_idx])
                del self._rx_buf[: nl_idx + 1]
                line = raw_line.decode("ascii", errors="ignore").strip()
                if line:
                    self._rx_lines.append(line)

            if self._rx_lines:
                return self._rx_lines.popleft()


@dataclass
class _PlannerItem:
    kind: str  # "G1" | "Jog" | "G4" | "M3" | "D1"
    x_deg: float | None = None
    y_deg: float | None = None
    feed_deg_per_min: float = 1800.0
    duration_s: float = 0.0
    probe_deployed: bool = False
    lock_val: int = 255
    elapsed_s: float = 0.0
    start_x_deg: float = 0.0
    start_y_deg: float = 0.0
    initialized: bool = False


class MockGrblTransport(GrblTransport):
    """In-process GRBL 1.1 simulator for Dry-Run Mode and automated verification.

    Models a GRBL planner buffer (`ok` acknowledges buffering while motion and
    `G4` dwells execute asynchronously on wall-clock time), immediate `!`, `~`,
    `\\x18` soft-reset, and `?` status reports (`MPos` + `WCO`).
    """

    def __init__(
        self,
        time_scale: float = 1.0,
        max_planner_depth: int = 16,
        initial_settings: dict[str, float] | None = None,
    ) -> None:
        super().__init__()
        if time_scale <= 0.0:
            raise ValueError("time_scale must be > 0.")
        self.time_scale = float(time_scale)
        self.max_planner_depth = int(max_planner_depth)

        self._lock = threading.Lock()
        self._rx_event = threading.Event()
        self._open = False

        self._rx_queue: deque[str] = deque()
        self._planner: deque[_PlannerItem] = deque()
        self._active: _PlannerItem | None = None

        self._state: str = "Idle"
        self._mpos_x: float = fw_cfg.IK_HOME_ANGLE_LEFT_DEG
        self._mpos_y: float = fw_cfg.IK_HOME_ANGLE_RIGHT_DEG
        self._wco_x: float = 0.0
        self._wco_y: float = 0.0
        self._probe_deployed: bool = False
        self._settings: dict[str, float] = {
            k: float(v) for k, v in fw_cfg.get_grbl_settings_dict().items()
        }
        if initial_settings is not None:
            for k, v in initial_settings.items():
                self._settings[str(k)] = float(v)
        self._coils_locked: bool = int(round(self._settings.get("$1", 255.0))) == 255
        self._last_tick_s: float = time.monotonic()

        self.tx_lines: list[str] = []
        self.tx_realtime: list[bytes] = []

    @property
    def is_open(self) -> bool:
        return self._open

    def set_time_scale(self, scale: float) -> None:
        if scale <= 0.0:
            raise ValueError("time_scale must be > 0.")
        with self._lock:
            self._advance_locked(time.monotonic())
            self.time_scale = float(scale)

    def open(self) -> None:
        with self._lock:
            self._open = True
            self._state = "Idle"
            self._planner.clear()
            self._active = None
            self._rx_queue.clear()
            self._mpos_x = fw_cfg.IK_HOME_ANGLE_LEFT_DEG
            self._mpos_y = fw_cfg.IK_HOME_ANGLE_RIGHT_DEG
            self._wco_x = 0.0
            self._wco_y = 0.0
            self._probe_deployed = False
            self._coils_locked = int(round(self._settings.get("$1", 255.0))) == 255
            self._last_tick_s = time.monotonic()
            self._rx_queue.append("Grbl 1.1h ['$' for help] (Dry-Run Simulator)")
            self._rx_event.set()

    def close(self) -> None:
        with self._lock:
            self._open = False
            self._planner.clear()
            self._active = None
            self._rx_event.set()

    def _advance_locked(self, now_s: float) -> None:
        dt = max(0.0, now_s - self._last_tick_s) * self.time_scale
        self._last_tick_s = now_s

        if not self._open or self._state in ("Hold", "Alarm"):
            return

        remaining = dt
        while remaining >= 0.0:
            if self._active is None:
                if not self._planner:
                    if self._state in ("Run", "Jog"):
                        self._state = "Idle"
                    break
                self._active = self._planner.popleft()
                self._state = "Jog" if self._active.kind == "Jog" else "Run"

            item = self._active
            if item.kind == "M3":
                self._probe_deployed = item.probe_deployed
                self._active = None
                continue
            if item.kind == "D1":
                self._coils_locked = item.lock_val == 255
                self._active = None
                continue

            if item.kind in ("G1", "Jog"):
                if not item.initialized:
                    item.initialized = True
                    item.start_x_deg = self._mpos_x - self._wco_x
                    item.start_y_deg = self._mpos_y - self._wco_y
                    if item.kind == "Jog":
                        item.x_deg = item.start_x_deg + (item.x_deg or 0.0)
                        item.y_deg = item.start_y_deg + (item.y_deg or 0.0)
                    if item.x_deg is None:
                        item.x_deg = item.start_x_deg
                    if item.y_deg is None:
                        item.y_deg = item.start_y_deg
                    delta = max(
                        abs(item.x_deg - item.start_x_deg),
                        abs(item.y_deg - item.start_y_deg),
                    )
                    rate_deg_s = max(1e-3, item.feed_deg_per_min / 60.0)
                    item.duration_s = delta / rate_deg_s

                if item.duration_s <= 1e-9:
                    self._mpos_x = item.x_deg + self._wco_x
                    self._mpos_y = item.y_deg + self._wco_y
                    self._active = None
                    continue

                needed = item.duration_s - item.elapsed_s
                if remaining >= needed:
                    remaining -= needed
                    self._mpos_x = item.x_deg + self._wco_x
                    self._mpos_y = item.y_deg + self._wco_y
                    self._active = None
                    continue
                item.elapsed_s += remaining
                frac = item.elapsed_s / item.duration_s
                wx = item.start_x_deg + (item.x_deg - item.start_x_deg) * frac
                wy = item.start_y_deg + (item.y_deg - item.start_y_deg) * frac
                self._mpos_x = wx + self._wco_x
                self._mpos_y = wy + self._wco_y
                remaining = 0.0
                break

            if item.kind == "G4":
                needed = item.duration_s - item.elapsed_s
                if remaining >= needed:
                    remaining -= needed
                    self._active = None
                    continue
                item.elapsed_s += remaining
                remaining = 0.0
                break

            self._active = None

    def write_line(self, cmd: str) -> None:
        line = cmd.strip()
        if not line:
            return
        with self._write_lock:
            with self._lock:
                if not self._open:
                    raise RuntimeError("Mock transport is not open.")
                self._advance_locked(time.monotonic())
                self.tx_lines.append(line)

                if self._state == "Alarm" and line not in ("$X", "$H"):
                    self._rx_queue.append("error:9 (G-code locked out during alarm)")
                    self._rx_event.set()
                    return

                if line == "$X":
                    if self._state == "Alarm":
                        self._state = "Idle"
                    self._rx_queue.append("ok")
                    self._rx_event.set()
                    return

                if line == "$$":
                    for key in sorted(self._settings.keys(), key=lambda k: int(k[1:])):
                        val = self._settings[key]
                        if key == "$1":
                            self._rx_queue.append(f"{key}={int(round(val))}")
                        else:
                            self._rx_queue.append(f"{key}={val:.3f}")
                    self._rx_queue.append("ok")
                    self._rx_event.set()
                    return

                if line.startswith("$1="):
                    val = int(float(line.split("=", 1)[1]))
                    self._settings["$1"] = float(val)
                    if self._active is None and not self._planner:
                        self._coils_locked = val == 255
                    else:
                        self._planner.append(_PlannerItem(kind="D1", lock_val=val))
                        self._state = "Run"
                    self._rx_queue.append("ok")
                    self._rx_event.set()
                    return

                m_set = _RE_SETTING_ASSIGN.match(line)
                if m_set:
                    self._settings[m_set.group(1)] = float(m_set.group(2))
                    self._rx_queue.append("ok")
                    self._rx_event.set()
                    return

                if line.startswith("$J="):
                    jog = _RE_JOG_LINE.match(line)
                    if jog and self._state in ("Idle", "Jog"):
                        axis, delta, feed = jog.groups()
                        self._planner.append(_PlannerItem(
                            kind="Jog",
                            x_deg=float(delta) if axis == "X" else None,
                            y_deg=float(delta) if axis == "Y" else None,
                            feed_deg_per_min=float(feed),
                        ))
                        self._state = "Jog"
                        self._rx_queue.append("ok")
                    else:
                        self._rx_queue.append("error:8" if jog else "error:2")
                    self._rx_event.set()
                    return

                if line.startswith("$"):
                    self._rx_queue.append("ok")
                    self._rx_event.set()
                    return

                m_g92 = _RE_G92_LINE.match(line)
                if m_g92:
                    tx = float(m_g92.group(1))
                    ty = float(m_g92.group(2))
                    self._wco_x = self._mpos_x - tx
                    self._wco_y = self._mpos_y - ty
                    self._rx_queue.append("ok")
                    self._rx_event.set()
                    return

                if line == fw_cfg.PROBE_RETRACT_CMD:
                    self._planner.append(_PlannerItem(kind="M3", probe_deployed=False))
                    self._state = "Run"
                    self._rx_queue.append("ok")
                    self._rx_event.set()
                    return

                if line == fw_cfg.PROBE_DEPLOY_CMD:
                    self._planner.append(_PlannerItem(kind="M3", probe_deployed=True))
                    self._state = "Run"
                    self._rx_queue.append("ok")
                    self._rx_event.set()
                    return

                m_g1 = _RE_G1_LINE.match(line)
                if m_g1 and (m_g1.group(1) is not None or m_g1.group(2) is not None):
                    tx = float(m_g1.group(1)) if m_g1.group(1) is not None else None
                    ty = float(m_g1.group(2)) if m_g1.group(2) is not None else None
                    feed = float(m_g1.group(3)) if m_g1.group(3) else fw_cfg.FEED_DEG_PER_MIN
                    self._planner.append(
                        _PlannerItem(kind="G1", x_deg=tx, y_deg=ty, feed_deg_per_min=feed)
                    )
                    self._state = "Run"
                    self._rx_queue.append("ok")
                    self._rx_event.set()
                    return

                m_g4 = _RE_G4_LINE.match(line)
                if m_g4:
                    dur = float(m_g4.group(1))
                    self._planner.append(_PlannerItem(kind="G4", duration_s=dur))
                    self._state = "Run"
                    self._rx_queue.append("ok")
                    self._rx_event.set()
                    return

                # G21, G90, M30, or generic command
                self._rx_queue.append("ok")
                self._rx_event.set()

    def write_realtime(self, rt_byte: bytes) -> None:
        with self._write_lock:
            with self._lock:
                if not self._open:
                    raise RuntimeError("Mock transport is not open.")
                now_s = time.monotonic()
                self._advance_locked(now_s)
                self.tx_realtime.append(rt_byte)

                if rt_byte in (b"!", b"\x85") and self._state == "Jog":
                    self._planner.clear()
                    self._active = None
                    self._state = "Idle"
                elif rt_byte == b"!":
                    if self._state in ("Run", "Idle"):
                        self._state = "Hold"
                elif rt_byte == b"~":
                    if self._state == "Hold":
                        self._state = "Run" if (self._active or self._planner) else "Idle"
                elif rt_byte == b"\x18":
                    self._planner.clear()
                    self._active = None
                    # Real GRBL soft-reset clears G92 work coordinate offset
                    self._wco_x = 0.0
                    self._wco_y = 0.0
                    self._state = "Alarm"
                    self._rx_queue.append("Grbl 1.1h ['$' for help]")
                    self._rx_queue.append("[MSG:Reset to continue]")
                    self._rx_event.set()
                elif rt_byte == b"?":
                    state_str = "Hold:0" if self._state == "Hold" else self._state
                    status_line = (
                        f"<{state_str}|MPos:{self._mpos_x:.4f},{self._mpos_y:.4f},0.000"
                        f"|WCO:{self._wco_x:.4f},{self._wco_y:.4f},0.000>"
                    )
                    self._rx_queue.append(status_line)
                    self._rx_event.set()

    def read_line(self, timeout_s: float = 0.02) -> str | None:
        with self._lock:
            self._advance_locked(time.monotonic())
            if self._rx_queue:
                return self._rx_queue.popleft()
            self._rx_event.clear()

        self._rx_event.wait(timeout=timeout_s)
        with self._lock:
            self._advance_locked(time.monotonic())
            if self._rx_queue:
                return self._rx_queue.popleft()
            return None

    def snapshot_internal(self) -> dict[str, Any]:
        """Thread-safe inspection helper for unit tests."""
        with self._lock:
            self._advance_locked(time.monotonic())
            return {
                "state": self._state,
                "mpos": (self._mpos_x, self._mpos_y),
                "wpos": (self._mpos_x - self._wco_x, self._mpos_y - self._wco_y),
                "wco": (self._wco_x, self._wco_y),
                "probe_deployed": self._probe_deployed,
                "coils_locked": self._coils_locked,
                "planner_depth": len(self._planner) + (1 if self._active else 0),
                "active_kind": self._active.kind if self._active is not None else None,
                "settings": dict(self._settings),
                "tx_lines": list(self.tx_lines),
                "tx_realtime": list(self.tx_realtime),
            }
