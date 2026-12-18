"""Thread-safe GRBL streaming session with planner-buffer sync, E-stop guard, and Qt bridge."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
import re
import threading
import time
from typing import Callable, Sequence

from chillmotion import config as fw_cfg
from chillmotion.gcode import (
    GcodeProgram,
    GrblGcodeController,
    GrblNonBlockingStreamer,
)
from chillmotion.kinematics import grbl_deg_to_angle, solve_fk, solve_ik
from chillmotion.patterns import get_home_anchor
from chillmotion.presets import ProberConfig, build_controller
from gui.transport.serial_transport import GrblStatus, GrblTransport, MockGrblTransport, parse_grbl_status

_RE_SETTING_LINE = re.compile(r"^(\$\d+)=([+-]?\d+(?:\.\d+)?)$")
_RE_G92_CMD = re.compile(r"^G92\s+X([+-]?\d+(?:\.\d+)?)\s+Y([+-]?\d+(?:\.\d+)?)$", re.IGNORECASE)


class MachineState(str, Enum):
    DISCONNECTED = "Disconnected"
    CONNECTING = "Connecting"
    IDLE = "Idle"
    MOVING = "Moving"
    SETTLING = "Settling"
    PROBING = "Probing/Dwell"
    PAUSED = "Paused"
    STOPPING = "Stopping"
    FAULT = "Fault"


@dataclass(frozen=True)
class TelemetrySnapshot:
    """Thread-safe UI snapshot of current prober pose, status, and job progress."""

    state: MachineState
    x_mm: float
    y_mm: float
    theta_l_deg: float
    theta_r_deg: float
    elbow_l: tuple[float, float]
    elbow_r: tuple[float, float]
    gamma_deg: float
    probe_deployed: bool
    coils_locked: bool
    is_homed: bool
    requires_rehome: bool
    current_pad_idx: int
    total_pads: int
    completed_pads: tuple[int, ...]
    elapsed_s: float
    eta_s: float
    last_grbl_state: str
    status_message: str = ""


class StreamSession:
    """Headless thread-safe controller managing GRBL streaming, 5 Hz polling, and safety guards."""

    STATUS_POLL_INTERVAL_S: float = 0.20  # ~5 Hz GRBL `?` polling
    STOPPING_DWELL_MSG: str = "Stopping after current dwell… (use E-STOP for immediate halt)"
    STOPPING_MOVE_MSG: str = "Stopping safely — retracting probe and returning home…"

    def __init__(
        self,
        config: ProberConfig | None = None,
        on_telemetry: Callable[[TelemetrySnapshot], None] | None = None,
        on_log: Callable[[str], None] | None = None,
        on_error: Callable[[str], None] | None = None,
        on_job_finished: Callable[[bool, str], None] | None = None,
    ) -> None:
        self.config = config or ProberConfig()
        self.on_telemetry = on_telemetry
        self.on_log = on_log
        self.on_error = on_error
        self.on_job_finished = on_job_finished

        # Strict lock hierarchy: _sync_cmd_lock -> _lock -> transport._write_lock
        self._sync_cmd_lock = threading.Lock()
        self._lock = threading.RLock()
        self._transport: GrblTransport | None = None
        self._worker_thread: threading.Thread | None = None
        self._connect_thread: threading.Thread | None = None
        self._stop_thread = threading.Event()
        self._estop_event = threading.Event()
        self._stop_safely_event = threading.Event()

        # Synchronized idle-command handshake (prevents GRBL 'ok' desync)
        self._sync_reply_event = threading.Event()
        self._sync_awaiting_ok: bool = False
        self._sync_reply_status: str | None = None
        self._sync_rx_lines: list[str] = []

        # Cached GRBL $$ EEPROM settings (queried once on connect; updated on ack)
        self._grbl_settings: dict[str, float] = {}
        self._pending_stream_setting: tuple[str, float] | None = None

        self._state: MachineState = MachineState.DISCONNECTED
        self._last_grbl_state: str = "Disconnected"
        self._status_message: str = ""
        self._wco: tuple[float, float] = (0.0, 0.0)
        self._simulated_wco: tuple[float, float] = (0.0, 0.0)
        self._last_mpos: tuple[float, float] = (0.0, 0.0)
        self._status_seq: int = 0
        self._wait_idle_after_seq: int | None = None
        self._stop_wait_after_seq: int | None = None
        self._returning_home_on_stop: bool = False
        self._last_fk_warn_s: float = 0.0

        # Initialized to CAD home pose
        home_x, home_y = fw_cfg.HOME_END_EFFECTOR_IK_XY_MM
        ik0 = solve_ik(home_x, home_y, chamber_center_y_mm=self.config.chamber_center_y_mm)
        self._x_mm: float = home_x
        self._y_mm: float = home_y
        self._theta_l_deg: float = ik0.theta_l_deg
        self._theta_r_deg: float = ik0.theta_r_deg
        self._elbow_l: tuple[float, float] = ik0.elbow_l
        self._elbow_r: tuple[float, float] = ik0.elbow_r
        self._gamma_deg: float = ik0.transmission_deg

        self._probe_deployed: bool = False
        self._coils_locked: bool = False
        self._is_homed: bool = False
        self._requires_rehome: bool = False

        # Active streaming / job state
        self._streamer: GrblNonBlockingStreamer | None = None
        self._active_program: GcodeProgram | None = None
        self._pad_ranges: list[tuple[int, int, int, int, int]] = []
        self._active_pad_range_pos: int = 0
        self._waiting_pad_idle: bool = False
        self._waiting_job_idle: bool = False
        self._saw_grbl_run_since_pad_cmd: bool = False
        self._completed_pads: list[int] = []
        self._total_pads: int = 0
        self._current_pad_idx: int = 0
        self._job_start_s: float = 0.0
        self._estimated_total_s: float = 0.0
        self._paused: bool = False
        self._last_poll_s: float = 0.0
        self._last_tx_cmd: str = ""
        self._is_manual_jog: bool = False

    def update_config(self, config: ProberConfig) -> None:
        config.validate()
        with self._lock:
            if self._state not in (MachineState.DISCONNECTED, MachineState.IDLE, MachineState.FAULT):
                raise RuntimeError("Cannot change tuning parameters while streaming is active.")
            self.config = config

    def _emit_log(self, msg: str) -> None:
        if self.on_log is not None:
            self.on_log(msg)

    def _emit_error(self, msg: str) -> None:
        if self.on_error is not None:
            self.on_error(msg)

    def snapshot(self) -> TelemetrySnapshot:
        with self._lock:
            active_run_states = (
                MachineState.MOVING,
                MachineState.SETTLING,
                MachineState.PROBING,
                MachineState.PAUSED,
                MachineState.STOPPING,
            )
            elapsed = (
                max(0.0, time.monotonic() - self._job_start_s)
                if self._state in active_run_states and self._job_start_s > 0.0
                else 0.0
            )
            if self._total_pads > 0 and len(self._completed_pads) > 0 and elapsed > 0.0:
                per_pad = elapsed / len(self._completed_pads)
                eta = max(0.0, per_pad * (self._total_pads - len(self._completed_pads)))
            elif self._estimated_total_s > 0.0 and elapsed > 0.0:
                eta = max(0.0, self._estimated_total_s - elapsed)
            else:
                eta = 0.0

            return TelemetrySnapshot(
                state=self._state,
                x_mm=self._x_mm,
                y_mm=self._y_mm,
                theta_l_deg=self._theta_l_deg,
                theta_r_deg=self._theta_r_deg,
                elbow_l=self._elbow_l,
                elbow_r=self._elbow_r,
                gamma_deg=self._gamma_deg,
                probe_deployed=self._probe_deployed,
                coils_locked=self._coils_locked,
                is_homed=self._is_homed,
                requires_rehome=self._requires_rehome,
                current_pad_idx=self._current_pad_idx,
                total_pads=self._total_pads,
                completed_pads=tuple(self._completed_pads),
                elapsed_s=elapsed,
                eta_s=eta,
                last_grbl_state=self._last_grbl_state,
                status_message=self._status_message,
            )

    def _emit_telemetry(self) -> None:
        if self.on_telemetry is not None:
            self.on_telemetry(self.snapshot())

    def get_cached_grbl_settings(self) -> dict[str, float]:
        """Return a thread-safe copy of GRBL `$$` settings queried from the controller."""
        with self._lock:
            return dict(self._grbl_settings)

    def _record_setting_locked(self, key: str, val: float) -> None:
        self._grbl_settings[key] = float(val)
        if key == "$1":
            self._coils_locked = int(round(val)) == 255

    def _compute_mismatched_settings_locked(
        self, desired: dict[str, float | int]
    ) -> list[str]:
        """Return only the `$k=v` lines that differ from cached GRBL `$$` settings."""
        updates: list[str] = []
        for key, want in desired.items():
            cached = self._grbl_settings.get(key)
            if cached is None:
                updates.append(GrblGcodeController.format_grbl_setting(key, want))
                continue
            if key == "$1":
                if int(round(cached)) != int(want):
                    updates.append(GrblGcodeController.format_grbl_setting(key, want))
            else:
                tol = 1e-3 if key == "$11" else 1e-2
                if not math.isclose(cached, float(want), rel_tol=0.0, abs_tol=tol):
                    updates.append(GrblGcodeController.format_grbl_setting(key, want))
        return updates

    def _send_sync_command(
        self,
        cmd: str,
        *,
        timeout_s: float = 2.0,
        allow_fault: bool = False,
        allow_connecting: bool = False,
    ) -> list[str]:
        """Write one GRBL line and block until its matching `ok` or `error`/`ALARM` arrives."""
        clean = cmd.strip()
        if not clean:
            return []
        with self._sync_cmd_lock:
            with self._lock:
                if self._transport is None or not self._transport.is_open:
                    raise RuntimeError("Not connected to GRBL.")
                if not allow_fault and self._state == MachineState.FAULT:
                    raise RuntimeError("Controller is in FAULT state. Clear fault first.")
                if not allow_connecting and self._state == MachineState.CONNECTING:
                    raise RuntimeError("Controller is still connecting.")
                if self._streamer is not None:
                    raise RuntimeError("Cannot send synchronous command while streaming.")
                self._sync_reply_event.clear()
                self._sync_rx_lines = []
                self._sync_reply_status = None
                self._sync_awaiting_ok = True
                self._last_tx_cmd = clean
                transport = self._transport

            try:
                transport.write_line(clean)
                self._emit_log(f">> {clean}")
                signaled = self._sync_reply_event.wait(timeout=timeout_s)
            finally:
                with self._lock:
                    self._sync_awaiting_ok = False
                    status = self._sync_reply_status
                    lines = list(self._sync_rx_lines)

            if not signaled or status is None:
                raise RuntimeError(f"GRBL timed out waiting for 'ok' after '{clean}'.")
            if status != "ok":
                raise RuntimeError(f"GRBL rejected '{clean}': {status}")

            m_set = _RE_SETTING_LINE.match(clean)
            if m_set:
                with self._lock:
                    self._record_setting_locked(m_set.group(1), float(m_set.group(2)))
            return lines

    def _query_grbl_settings_on_connect(self) -> None:
        """Query `$$` once after connect so subsequent moves write only mismatched settings."""
        try:
            self._send_sync_command("$$", timeout_s=1.0, allow_connecting=True)
            with self._lock:
                n_read = len(self._grbl_settings)
            if n_read > 0:
                self._emit_log(f"[CONN] Read {n_read} GRBL settings via $$ (minimizing EEPROM writes).")
        except Exception as exc:
            self._emit_log(f"[WARN] Could not read $$ settings on connect ({exc}); will sync on first move.")

    def connect(self, transport: GrblTransport) -> None:
        """Synchronously open `transport`, start worker loop, and query GRBL `$$` settings."""
        with self._lock:
            if self._transport is not None and self._transport.is_open:
                self.disconnect()

        transport.open()

        with self._lock:
            self._transport = transport
            cal = fw_cfg.Calibration()
            self._simulated_wco = (cal.home_offset_l_deg, cal.home_offset_r_deg)
            self._stop_thread.clear()
            self._estop_event.clear()
            self._stop_safely_event.clear()
            self._paused = False
            self._grbl_settings = {}
            self._pending_stream_setting = None
            self._state = MachineState.CONNECTING
            self._last_grbl_state = "Idle"
            self._status_message = "Reading GRBL settings…"
            self._is_homed = False
            self._requires_rehome = False
            self._probe_deployed = False
            self._coils_locked = True
            self._status_seq = 0
            self._wait_idle_after_seq = None
            self._stop_wait_after_seq = None
            self._returning_home_on_stop = False
            self._last_poll_s = 0.0

            self._worker_thread = threading.Thread(
                target=self._run_loop, name="ChillMotionGrblWorker", daemon=True
            )
            self._worker_thread.start()

        self._query_grbl_settings_on_connect()

        with self._lock:
            if self._transport is not None and self._state == MachineState.CONNECTING:
                self._state = MachineState.IDLE
                self._status_message = ""
        self._emit_log("[CONN] Connected to GRBL transport.")
        self._emit_telemetry()

    def connect_async(self, transport: GrblTransport) -> None:
        """Open `transport` on a background thread so GUI callers never freeze during Uno reset."""
        with self._lock:
            if self._state != MachineState.DISCONNECTED:
                self.disconnect()
            self._state = MachineState.CONNECTING
            self._last_grbl_state = "Connecting"
            self._status_message = "Connecting to GRBL controller…"
        self._emit_telemetry()

        def _worker() -> None:
            try:
                self.connect(transport)
            except Exception as exc:
                with self._lock:
                    if self._state == MachineState.CONNECTING:
                        self._state = MachineState.DISCONNECTED
                        self._last_grbl_state = "Disconnected"
                        self._status_message = ""
                self._emit_error(f"Connection failed: {exc}")
                self._emit_telemetry()

        t = threading.Thread(target=_worker, name="ChillMotionGrblConnect", daemon=True)
        self._connect_thread = t
        t.start()

    def disconnect(self) -> None:
        thread: threading.Thread | None = None
        transport: GrblTransport | None = None
        with self._lock:
            self._stop_thread.set()
            if self._sync_awaiting_ok:
                self._sync_reply_status = "disconnected"
                self._sync_awaiting_ok = False
                self._sync_reply_event.set()
            thread = self._worker_thread
            self._worker_thread = None
            transport = self._transport
            self._transport = None
            self._streamer = None
            self._active_program = None
            self._grbl_settings = {}
            self._pending_stream_setting = None
            self._waiting_pad_idle = False
            self._waiting_job_idle = False
            self._wait_idle_after_seq = None
            self._stop_wait_after_seq = None
            self._returning_home_on_stop = False
            self._coils_locked = False
            self._is_homed = False
            self._requires_rehome = False
            self._state = MachineState.DISCONNECTED
            self._last_grbl_state = "Disconnected"
            self._status_message = ""

        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.5)
        if transport is not None:
            try:
                transport.close()
            except Exception:
                pass
        self._emit_log("[CONN] Disconnected.")
        self._emit_telemetry()

    @property
    def is_streaming(self) -> bool:
        with self._lock:
            return self._state in (
                MachineState.MOVING,
                MachineState.SETTLING,
                MachineState.PROBING,
                MachineState.PAUSED,
                MachineState.STOPPING,
            )

    def _require_idle_and_homed(self, *, require_home: bool = True) -> None:
        if self._transport is None or not self._transport.is_open:
            raise RuntimeError("Not connected to GRBL.")
        if self._state == MachineState.FAULT:
            raise RuntimeError("Controller is in FAULT state. Clear fault first.")
        if self._state != MachineState.IDLE:
            raise RuntimeError(f"Action rejected while controller is {self._state.value}.")
        if require_home and self._requires_rehome:
            raise RuntimeError(
                "Re-home required after Emergency Stop: click 'Set Home (G92)' before moving."
            )
        if require_home and not self._is_homed:
            raise RuntimeError(
                "Machine is unhomed: use Zero Home before starting or jogging the probe in XY."
            )

    def start_program(
        self,
        program: GcodeProgram,
        total_pads: int | None = None,
    ) -> None:
        """Start streaming a planned `GcodeProgram` on the background worker."""
        with self._lock:
            self._require_idle_and_homed(require_home=True)
            self._estop_event.clear()
            self._stop_safely_event.clear()
            self._paused = False
            self._is_manual_jog = False
            self._returning_home_on_stop = False
            self._status_message = ""

            raw_streamer = GrblNonBlockingStreamer.from_program(program, auto_ack=False)
            commands = list(raw_streamer.commands)
            pad_ranges = list(program.waypoint_cmd_ranges)

            # Deduplicate startup $k=v EEPROM writes against cached GRBL $$ settings
            # and ensure any missing/mismatched settings are synced once before first G1.
            first_g1_idx = next(
                (i for i, c in enumerate(commands) if c.startswith("G1 ")),
                len(commands),
            )
            header_cmds = commands[:first_g1_idx]
            body_cmds = commands[first_g1_idx:]

            desired_settings = build_controller(self.config).get_grbl_settings()
            needed_lines = self._compute_mismatched_settings_locked(desired_settings)
            needed_keys = {line.split("=", 1)[0] for line in needed_lines}

            filtered_header: list[str] = []
            emitted_keys: set[str] = set()
            for cmd in header_cmds:
                m_set = _RE_SETTING_LINE.match(cmd)
                if m_set:
                    key, val_s = m_set.group(1), m_set.group(2)
                    cached = self._grbl_settings.get(key)
                    val_f = float(val_s)
                    matches_cache = cached is not None and (
                        (int(round(cached)) == int(round(val_f)))
                        if key == "$1"
                        else math.isclose(
                            cached, val_f, rel_tol=0.0, abs_tol=(1e-3 if key == "$11" else 1e-2)
                        )
                    )
                    if matches_cache:
                        emitted_keys.add(key)
                        continue
                    emitted_keys.add(key)
                    filtered_header.append(cmd)
                else:
                    filtered_header.append(cmd)

            # Prepend any mismatched config settings that weren't in the program header
            missing_prefix = [
                line for line in needed_lines if line.split("=", 1)[0] not in emitted_keys
            ]
            new_header = missing_prefix + filtered_header
            idx_shift = len(new_header) - len(header_cmds)
            final_commands = new_header + body_cmds
            adjusted_ranges = [
                (wp, sc + idx_shift, dc + idx_shift, rc + idx_shift, ec + idx_shift)
                for wp, sc, dc, rc, ec in pad_ranges
            ]

            streamer = GrblNonBlockingStreamer(
                commands=final_commands,
                send_fn=self._on_streamer_send,
                auto_ack=False,
            )
            self._active_program = program
            self._streamer = streamer
            self._pad_ranges = adjusted_ranges
            self._active_pad_range_pos = 0
            self._waiting_pad_idle = False
            self._waiting_job_idle = False
            self._wait_idle_after_seq = None
            self._stop_wait_after_seq = None
            self._saw_grbl_run_since_pad_cmd = False
            self._completed_pads = []
            self._total_pads = (
                len(self._pad_ranges) if total_pads is None else int(total_pads)
            )
            self._current_pad_idx = self._pad_ranges[0][0] if self._pad_ranges else 0
            self._job_start_s = time.monotonic()

            dwell_total = len(self._pad_ranges) * (
                program.settle_s + program.dwell_s + program.post_dwell_hold_s
            )
            move_deg = sum(
                max(
                    abs(program.frames[i].theta_l_deg - program.frames[i - 1].theta_l_deg),
                    abs(program.frames[i].theta_r_deg - program.frames[i - 1].theta_r_deg),
                )
                for i in range(1, len(program.frames))
            )
            self._estimated_total_s = dwell_total + move_deg / max(
                1.0, program.feed_deg_per_min / 60.0
            )
            self._state = MachineState.MOVING

        self._emit_log(
            f"[JOB] Started stream ({len(streamer.commands)} commands, "
            f"{len(self._pad_ranges)} probed pads, {len(needed_keys)} EEPROM updates)."
        )
        self._emit_telemetry()

    def _on_streamer_send(self, cmd: str) -> None:
        if self._transport is None:
            return
        self._last_tx_cmd = cmd
        m_set = _RE_SETTING_LINE.match(cmd)
        if m_set:
            self._pending_stream_setting = (m_set.group(1), float(m_set.group(2)))
        else:
            self._pending_stream_setting = None

        if cmd == fw_cfg.PROBE_DEPLOY_CMD:
            self._probe_deployed = True
        elif cmd == fw_cfg.PROBE_RETRACT_CMD:
            self._probe_deployed = False
        elif cmd.startswith("$1="):
            self._coils_locked = cmd.strip() == "$1=255"
        elif cmd.startswith("G92 "):
            self._is_homed = True
            self._requires_rehome = False
        self._transport.write_line(cmd)
        self._emit_log(f">> {cmd}")

    def pause(self) -> None:
        """Immediately send GRBL feed-hold (`!`) without waiting for `ok`."""
        with self._lock:
            if self._transport is None or not self._transport.is_open:
                raise RuntimeError("Not connected to GRBL.")
            if self._state not in (MachineState.MOVING, MachineState.SETTLING, MachineState.PROBING):
                return
            # GRBL would cancel an incremental $J move on feed hold.
            if not self._is_homed:
                return
            self._paused = True
            self._transport.write_realtime(b"!")
            self._state = MachineState.PAUSED
        self._emit_log("!! [RT] Sent Pause / Feed Hold (!)")
        self._emit_telemetry()

    def resume(self) -> None:
        """Immediately send GRBL cycle-start (`~`) to resume from Pause."""
        with self._lock:
            if self._transport is None or not self._transport.is_open:
                raise RuntimeError("Not connected to GRBL.")
            if self._state != MachineState.PAUSED:
                return
            self._paused = False
            self._transport.write_realtime(b"~")
            self._state = self._infer_active_phase_locked()
        self._emit_log("~~ [RT] Sent Resume / Cycle Start (~)")
        self._emit_telemetry()

    def emergency_stop(self) -> None:
        """Immediately send GRBL soft-reset (`0x18`), abort stream, and require re-home."""
        with self._lock:
            self._estop_event.set()
            self._stop_safely_event.clear()
            self._paused = False
            self._streamer = None
            self._active_program = None
            self._pending_stream_setting = None
            self._waiting_pad_idle = False
            self._waiting_job_idle = False
            self._wait_idle_after_seq = None
            self._stop_wait_after_seq = None
            self._returning_home_on_stop = False
            self._is_homed = False
            self._requires_rehome = True
            self._state = MachineState.FAULT
            self._last_grbl_state = "Alarm"
            self._status_message = "Emergency Stop active — Clear Fault and Set Home (G92)."
            if self._sync_awaiting_ok:
                self._sync_reply_status = "e-stop"
                self._sync_awaiting_ok = False
                self._sync_reply_event.set()
            if self._transport is not None and self._transport.is_open:
                self._transport.write_realtime(b"\x18")
        self._emit_log("[E-STOP] Sent GRBL Soft-Reset (0x18). Fault clear & Set Home (G92) required!")
        self._emit_telemetry()

    def stop_and_release(self) -> None:
        """Halt motion, clear all queued G-code (0x18), and de-energize stepper coils ($1=25)."""
        with self._lock:
            if self._transport is None or not self._transport.is_open:
                return
            self._estop_event.clear()
            self._stop_safely_event.clear()
            self._paused = False
            self._streamer = None
            self._active_program = None
            self._pad_ranges = []
            self._active_pad_range_pos = 0
            self._completed_pads = []
            self._total_pads = 0
            self._current_pad_idx = 0
            self._pending_stream_setting = None
            self._waiting_pad_idle = False
            self._waiting_job_idle = False
            self._wait_idle_after_seq = None
            self._stop_wait_after_seq = None
            self._saw_grbl_run_since_pad_cmd = False
            self._returning_home_on_stop = False
            self._is_manual_jog = False
            self._is_homed = False
            self._requires_rehome = True
            self._state = MachineState.IDLE
            if self._sync_awaiting_ok:
                self._sync_reply_status = "stopped"
                self._sync_awaiting_ok = False
                self._sync_reply_event.set()
            transport = self._transport
            # 1. Immediate soft-reset to halt motion/dwell and flush GRBL planner & RX buffer
            transport.write_realtime(b"\x18")

        # 2. Unlock any post-reset alarm, set $1=25 (release holding lock), then soft-reset
        #    again so GRBL's st_reset()/st_go_idle() de-energizes the stepper ENABLE pin immediately.
        self._send_sync_command("$X", timeout_s=2.0, allow_fault=True)
        self._send_sync_command(
            f"$1={fw_cfg.GRBL_POST_HOLD_IDLE_MS}", timeout_s=2.0, allow_fault=True
        )
        with self._lock:
            if self._transport is not None and self._transport.is_open:
                self._transport.write_realtime(b"\x18")
        self._send_sync_command("$X", timeout_s=2.0, allow_fault=True)

        with self._lock:
            self._state = MachineState.IDLE
            self._last_grbl_state = "Idle"
            self._coils_locked = False
            self._grbl_settings["$1"] = float(fw_cfg.GRBL_POST_HOLD_IDLE_MS)
            self._is_homed = False
            self._requires_rehome = True
            self._status_message = (
                f"Motors released ($1={fw_cfg.GRBL_POST_HOLD_IDLE_MS}) & G-code cleared — "
                "Zero Home required for probe XY moves."
            )
        self._emit_log(
            f"[STOP] Cleared G-code buffer (0x18) and released stepper coils "
            f"($1={fw_cfg.GRBL_POST_HOLD_IDLE_MS}). Zero Home required for probe XY moves."
        )
        self._emit_telemetry()

    def stop_safely(self) -> None:
        """Abort remaining pads cleanly, wait for active block/dwell to finish, retract, and return home."""
        with self._lock:
            if self._transport is None or not self._transport.is_open:
                return
            if self._state == MachineState.STOPPING or not self._is_homed:
                return
            was_in_dwell = (
                self._state in (MachineState.PROBING, MachineState.SETTLING)
                or self._last_tx_cmd.startswith("G4 ")
            )
            if self._state == MachineState.PAUSED:
                self._paused = False
                self._transport.write_realtime(b"~")
            if self._state not in (
                MachineState.MOVING,
                MachineState.SETTLING,
                MachineState.PROBING,
                MachineState.PAUSED,
            ):
                return
            self._stop_safely_event.set()
            self._returning_home_on_stop = False
            self._stop_wait_after_seq = self._status_seq
            self._last_poll_s = 0.0  # Trigger immediate ? poll
            self._state = MachineState.STOPPING
            self._status_message = (
                self.STOPPING_DWELL_MSG if was_in_dwell else self.STOPPING_MOVE_MSG
            )
        if was_in_dwell:
            self._emit_log(
                f"[STOP] {self.STOPPING_DWELL_MSG}"
            )
        else:
            self._emit_log(f"[STOP] {self.STOPPING_MOVE_MSG}")
        self._emit_telemetry()

    def clear_fault(self) -> None:
        """Send `$X` unlock to GRBL, await `ok`, and exit `Fault` -> `Idle` (keeps `requires_rehome=True`)."""
        with self._lock:
            if self._transport is None or not self._transport.is_open:
                raise RuntimeError("Not connected to GRBL.")
            if self._state != MachineState.FAULT:
                return
            self._estop_event.clear()

        self._send_sync_command("$X", timeout_s=2.0, allow_fault=True)

        with self._lock:
            self._state = MachineState.IDLE
            self._last_grbl_state = "Idle"
            self._status_message = ""
        self._emit_log("[FAULT] Sent $X unlock. Click 'Set Home (G92)' to re-establish origin.")
        self._emit_telemetry()

    def set_home_g92(self) -> None:
        """Sync GRBL work coordinates (`G92`) to the configured start/home pose and clear re-home guard."""
        with self._lock:
            self._require_idle_and_homed(require_home=False)
            home_x, home_y = self.config.start_pose_xy_mm
            start_pose = self.config.start_pose
            ctrl = build_controller(self.config)
            ik_home = solve_ik(
                home_x,
                home_y,
                cal=ctrl.cal,
                chamber_center_y_mm=ctrl.chamber_center_y_mm,
            )
            gL, gR = (
                ik_home.theta_l_deg - ctrl.cal.home_offset_l_deg,
                ik_home.theta_r_deg - ctrl.cal.home_offset_r_deg,
            )
            need_coil_energize = not self._coils_locked
            setting_cmds = self._compute_mismatched_settings_locked(
                {"$1": fw_cfg.GRBL_STEP_IDLE_LOCK}
            )
            post_cmds = [ctrl.probe_retract_cmd, f"G92 X{gL:.4f} Y{gR:.4f}"]

        for cmd in setting_cmds:
            self._send_sync_command(cmd, timeout_s=2.0)

        # In GRBL 1.1, writing $1=255 does not drive the stepper ENABLE pin LOW until
        # st_reset()/st_go_idle() runs. Soft-resetting while idle (before G92) immediately
        # energizes both motors standing completely still with zero step pulses.
        if need_coil_energize:
            with self._lock:
                if self._transport is not None and self._transport.is_open:
                    self._transport.write_realtime(b"\x18")
            self._send_sync_command("$X", timeout_s=2.0, allow_fault=True)

        for cmd in post_cmds:
            self._send_sync_command(cmd, timeout_s=2.0)

        with self._lock:
            self._probe_deployed = False
            self._coils_locked = True
            self._is_homed = True
            self._requires_rehome = False
            self._status_message = ""
            # Compute the exact WCO = MPos - WPos that GRBL just established via G92,
            # so status reports omitting |WCO:... (real GRBL 1.1 with $10=1) stay accurate.
            self._wco = (self._last_mpos[0] - gL, self._last_mpos[1] - gR)
            if isinstance(self._transport, MockGrblTransport):
                self._simulated_wco = self._wco
            self._last_poll_s = 0.0
            self._x_mm = home_x
            self._y_mm = home_y
            self._theta_l_deg = ik_home.theta_l_deg
            self._theta_r_deg = ik_home.theta_r_deg
            self._elbow_l = ik_home.elbow_l
            self._elbow_r = ik_home.elbow_r
            self._gamma_deg = ik_home.transmission_deg
        pose_label = (
            "wafer center" if start_pose == "wafer_center" else "stacked base datum"
        )
        self._emit_log(
            f"[HOME] G92 synced to {pose_label} ({gL:.2f}°, {gR:.2f}°) -> "
            f"({home_x:.2f}, {home_y:.2f}) mm. Remove alignment straightedge/clip before jogging or starting a job."
        )
        self._emit_telemetry()

    def manual_probe_retract(self) -> None:
        with self._lock:
            self._require_idle_and_homed(require_home=False)
        self._send_sync_command(fw_cfg.PROBE_RETRACT_CMD, timeout_s=2.0)
        with self._lock:
            self._probe_deployed = False
        self._emit_telemetry()

    def manual_probe_deploy(self) -> None:
        with self._lock:
            # Require homed state so probe cannot be lowered onto an unknown location after E-Stop
            self._require_idle_and_homed(require_home=True)
            cmds = self._compute_mismatched_settings_locked({"$1": fw_cfg.GRBL_STEP_IDLE_LOCK})
            cmds.append(fw_cfg.PROBE_DEPLOY_CMD)
        for cmd in cmds:
            self._send_sync_command(cmd, timeout_s=2.0)
        with self._lock:
            self._probe_deployed = True
            self._coils_locked = True
        self._emit_telemetry()

    def manual_jog_xy(
        self, target_x_mm: float, target_y_mm: float, *, relative: bool = False
    ) -> None:
        """Retract and stream a Cartesian move, optionally relative to the latest probe pose."""
        with self._lock:
            self._require_idle_and_homed(require_home=True)
            target_x_mm, target_y_mm = float(target_x_mm), float(target_y_mm)
            if relative:
                target_x_mm += self._x_mm
                target_y_mm += self._y_mm
            ctrl = build_controller(self.config)
            lines, _ = ctrl.plan_manual_jog(
                (self._x_mm, self._y_mm),
                (target_x_mm, target_y_mm),
                probe_currently_deployed=self._probe_deployed,
                prev_angles_deg=(self._theta_l_deg, self._theta_r_deg),
            )
            self._start_manual_move_locked(ctrl, lines)
        self._emit_log(f"[JOG] Moving safely to ({target_x_mm:.2f}, {target_y_mm:.2f}) mm...")
        self._emit_telemetry()

    def manual_rotate_motor(self, motor: str, delta_deg: float) -> None:
        """Rotate one motor by a small signed joint angle from its current pose."""
        with self._lock:
            self._require_idle_and_homed(require_home=False)
            if self._last_grbl_state != "Idle" or self._sync_awaiting_ok:
                raise RuntimeError("Wait for GRBL to be idle before jogging a motor.")
            ctrl = build_controller(self.config)
            if self._is_homed and not self._requires_rehome:
                angles = (self._theta_l_deg, self._theta_r_deg)
                lines = ctrl.plan_motor_jog(angles, motor, delta_deg)
            else:
                lines = ctrl.plan_unhomed_motor_jog(motor, delta_deg)
            self._start_manual_move_locked(ctrl, lines)
        self._emit_log(f"[JOG] Rotating {motor} motor {delta_deg:+.2f}°.")
        self._emit_telemetry()

    def _start_manual_move_locked(self, ctrl: GrblGcodeController, lines: Sequence[str]) -> None:
        cleaned = [raw.split(";", 1)[0].strip() for raw in lines if raw.split(";", 1)[0].strip()]
        # Sync only mismatched $1/$100/$101/$110/$111/$120/$121 before moving
        setting_updates = self._compute_mismatched_settings_locked(ctrl.get_grbl_settings())
        final_cmds = setting_updates + cleaned

        self._estop_event.clear()
        self._stop_safely_event.clear()
        self._paused = False
        self._is_manual_jog = True
        self._returning_home_on_stop = False
        self._status_message = ""
        self._active_program = None
        self._pad_ranges = []
        self._active_pad_range_pos = 0
        self._waiting_pad_idle = False
        self._waiting_job_idle = False
        self._wait_idle_after_seq = None
        self._stop_wait_after_seq = None
        self._saw_grbl_run_since_pad_cmd = False
        self._job_start_s = time.monotonic()
        self._estimated_total_s = 0.0
        self._streamer = GrblNonBlockingStreamer(
            commands=final_cmds,
            send_fn=self._on_streamer_send,
            auto_ack=False,
        )
        self._state = MachineState.MOVING

    def send_raw_command(self, cmd: str) -> None:
        """Send a raw G-code/GRBL command from the console (strictly locked during streaming)."""
        clean = cmd.strip()
        if not clean:
            return
        with self._lock:
            if self._transport is None or not self._transport.is_open:
                raise RuntimeError("Not connected to GRBL.")
            if self._state not in (MachineState.IDLE, MachineState.FAULT):
                raise RuntimeError(
                    "Raw console input is locked while streaming to prevent 'ok' desync."
                )
            if clean == "!":
                self._transport.write_realtime(b"!")
                return
            if clean == "~":
                self._transport.write_realtime(b"~")
                return
            if clean == "?":
                self._transport.write_realtime(b"?")
                return
            allow_fault = self._state == MachineState.FAULT

        self._send_sync_command(clean, timeout_s=2.0, allow_fault=allow_fault)

        # Mirror state-affecting console commands so safety guards stay in sync
        with self._lock:
            upper = clean.upper()
            if upper == fw_cfg.PROBE_DEPLOY_CMD.upper():
                self._probe_deployed = True
            elif upper == fw_cfg.PROBE_RETRACT_CMD.upper():
                self._probe_deployed = False
            elif upper == "$X" and self._state == MachineState.FAULT:
                self._state = MachineState.IDLE
                self._last_grbl_state = "Idle"
                self._status_message = ""
            elif _RE_G92_CMD.match(clean):
                self._is_homed = True
                self._requires_rehome = False
        self._emit_telemetry()

    def _infer_active_phase_locked(self) -> MachineState:
        if self._paused:
            return MachineState.PAUSED
        if self._stop_safely_event.is_set() or self._returning_home_on_stop:
            return MachineState.STOPPING
        if self._streamer is None:
            return MachineState.IDLE
        if self._is_manual_jog or not self._pad_ranges:
            return MachineState.MOVING

        idx = min(self._active_pad_range_pos, len(self._pad_ranges) - 1)
        _, _, deploy_c, retract_c, end_c = self._pad_ranges[idx]
        sent = self._streamer.sent_count
        if sent < deploy_c:
            return MachineState.SETTLING if self._last_tx_cmd.startswith("G4 P") else MachineState.MOVING
        if sent < retract_c + 1:
            return MachineState.PROBING
        if sent <= end_c:
            return MachineState.SETTLING
        return MachineState.MOVING

    def _execute_stop_safely_locked(self) -> None:
        """Replace remaining streamer queue with retracted return-to-home sequence."""
        self._stop_safely_event.clear()
        self._returning_home_on_stop = True
        self._streamer = None
        self._pad_ranges = []
        self._waiting_pad_idle = False
        self._waiting_job_idle = False
        self._wait_idle_after_seq = None
        self._stop_wait_after_seq = None
        self._saw_grbl_run_since_pad_cmd = False
        self._is_manual_jog = True

        try:
            ctrl = build_controller(self.config)
            home_x, home_y = get_home_anchor(
                chamber_center_y_mm=ctrl.chamber_center_y_mm,
                fallback=(self._x_mm, self._y_mm),
                home_xy=self.config.start_pose_xy_mm,
            )
            lines, _ = ctrl.plan_manual_jog(
                (self._x_mm, self._y_mm),
                (home_x, home_y),
                probe_currently_deployed=True,  # Always enforce M3 S0 retract on Stop Safely
                prev_angles_deg=(self._theta_l_deg, self._theta_r_deg),
            )
        except Exception as exc:
            self._returning_home_on_stop = False
            self._state = MachineState.FAULT
            self._requires_rehome = True
            self._status_message = f"Stop Safely failed: {exc}"
            self._emit_error(f"Stop Safely return-home planning failed: {exc}")
            return

        cleaned = [raw.split(";", 1)[0].strip() for raw in lines if raw.split(";", 1)[0].strip()]
        if self.config.release_at_end:
            cleaned.append(f"$1={fw_cfg.GRBL_POST_HOLD_IDLE_MS}")

        self._streamer = GrblNonBlockingStreamer(
            commands=cleaned,
            send_fn=self._on_streamer_send,
            auto_ack=False,
        )
        self._state = MachineState.STOPPING
        self._status_message = self.STOPPING_MOVE_MSG

    def _apply_status_report_locked(self, status: GrblStatus) -> None:
        self._status_seq += 1
        self._last_grbl_state = status.state
        self._last_mpos = (status.mpos_x, status.mpos_y)
        self._wco = (status.wco_x, status.wco_y)

        if status.state == "Alarm":
            self._state = MachineState.FAULT
            self._streamer = None
            self._waiting_pad_idle = False
            self._waiting_job_idle = False
            self._wait_idle_after_seq = None
            self._stop_safely_event.clear()
            self._returning_home_on_stop = False
            self._is_homed = False
            self._requires_rehome = True
            return

        if status.state == "Run":
            self._saw_grbl_run_since_pad_cmd = True
        elif status.state == "Hold" and self.is_streaming and self._state != MachineState.STOPPING:
            self._state = MachineState.PAUSED

        simulated = isinstance(self._transport, MockGrblTransport)
        if not self._is_homed and not simulated:
            return

        wx, wy = status.wpos_x, status.wpos_y
        if simulated:
            if self._is_homed:
                self._simulated_wco = self._wco
            else:
                # The mock starts at the CAD datum. Preserve its alignment if GRBL clears G92.
                wx = status.mpos_x - self._simulated_wco[0]
                wy = status.mpos_y - self._simulated_wco[1]

        try:
            cal = fw_cfg.Calibration()
            tL, tR = grbl_deg_to_angle(wx, wy, cal=cal)
            fk = solve_fk(
                tL,
                tR,
                cal=cal,
                chamber_center_y_mm=self.config.chamber_center_y_mm,
            )
            if fk.probe_tip[1] < 0.0:
                raise ValueError(
                    f"Inverted-branch pose below motor baseline (y={fk.probe_tip[1]:.2f} mm)"
                )
            self._theta_l_deg = tL
            self._theta_r_deg = tR
            self._x_mm, self._y_mm = fk.probe_tip
            self._elbow_l = fk.elbow_l
            self._elbow_r = fk.elbow_r
            self._gamma_deg = fk.transmission_deg
        except ValueError as exc:
            now_s = time.monotonic()
            if now_s - self._last_fk_warn_s >= 5.0:
                self._last_fk_warn_s = now_s
                self._emit_log(
                    f"[WARN] Ignored out-of-domain GRBL joint coordinates ({wx:.2f}, {wy:.2f}): {exc}"
                )

    def _handle_transport_loss(self, reason: str) -> None:
        transport: GrblTransport | None = None
        with self._lock:
            if self._stop_thread.is_set():
                return
            transport = self._transport
            self._transport = None
            self._streamer = None
            self._active_program = None
            self._waiting_pad_idle = False
            self._waiting_job_idle = False
            self._wait_idle_after_seq = None
            self._stop_safely_event.clear()
            self._returning_home_on_stop = False
            self._coils_locked = False
            self._is_homed = False
            self._requires_rehome = True
            self._state = MachineState.FAULT
            self._last_grbl_state = "Disconnected"
            self._status_message = f"Serial link lost: {reason}"
            if self._sync_awaiting_ok:
                self._sync_reply_status = f"transport_error: {reason}"
                self._sync_awaiting_ok = False
                self._sync_reply_event.set()
        if transport is not None:
            try:
                transport.close()
            except Exception:
                pass
        self._emit_error(f"Serial connection lost: {reason}")
        self._emit_telemetry()

    def _run_loop(self) -> None:
        while not self._stop_thread.is_set():
            transport = self._transport
            if transport is None or not transport.is_open:
                break

            now_s = time.monotonic()

            # 1. Poll `?` at ~5 Hz (or 20 Hz when waiting on planner-buffer Idle sync / Stopping)
            fast_poll = (
                self._waiting_pad_idle
                or self._waiting_job_idle
                or self._stop_safely_event.is_set()
            )
            poll_period = 0.05 if fast_poll else self.STATUS_POLL_INTERVAL_S
            if now_s - self._last_poll_s >= poll_period:
                try:
                    transport.write_realtime(b"?")
                    self._last_poll_s = now_s
                except Exception as exc:
                    self._handle_transport_loss(f"status poll failed ({exc})")
                    break

            # 2. Drain available RX lines from GRBL
            transport_failed = False
            for _ in range(16):
                try:
                    rx = transport.read_line(timeout_s=0.005)
                except Exception as exc:
                    self._handle_transport_loss(f"serial read failed ({exc})")
                    transport_failed = True
                    break
                if rx is None:
                    break

                if rx.startswith("<"):
                    with self._lock:
                        parsed, new_wco = parse_grbl_status(rx, self._wco)
                        self._wco = new_wco
                        if parsed is not None:
                            self._apply_status_report_locked(parsed)
                    self._emit_telemetry()
                    continue

                self._emit_log(f"<< {rx}")

                # Capture $$ setting responses into cached EEPROM table
                m_set = _RE_SETTING_LINE.match(rx)
                if m_set:
                    with self._lock:
                        self._record_setting_locked(m_set.group(1), float(m_set.group(2)))
                        if self._sync_awaiting_ok:
                            self._sync_rx_lines.append(rx)
                    continue

                if rx == "ok":
                    with self._lock:
                        if self._sync_awaiting_ok:
                            self._sync_reply_status = "ok"
                            self._sync_awaiting_ok = False
                            self._sync_reply_event.set()
                        elif self._streamer is not None:
                            if self._pending_stream_setting is not None:
                                sk, sv = self._pending_stream_setting
                                self._record_setting_locked(sk, sv)
                                self._pending_stream_setting = None
                            self._streamer.ack_ok()
                elif rx.startswith("error") or rx.startswith("ALARM"):
                    with self._lock:
                        if self._sync_awaiting_ok:
                            self._sync_reply_status = rx
                            self._sync_awaiting_ok = False
                            self._sync_reply_event.set()
                            if rx.startswith("ALARM"):
                                self._state = MachineState.FAULT
                                self._requires_rehome = True
                        else:
                            self._state = MachineState.FAULT
                            self._streamer = None
                            self._pending_stream_setting = None
                            self._waiting_pad_idle = False
                            self._waiting_job_idle = False
                            self._wait_idle_after_seq = None
                            self._stop_safely_event.clear()
                            self._returning_home_on_stop = False
                            if rx.startswith("ALARM"):
                                self._requires_rehome = True
                    self._emit_error(f"GRBL reported {rx}")
                    self._emit_telemetry()
                else:
                    with self._lock:
                        if self._sync_awaiting_ok:
                            self._sync_rx_lines.append(rx)

            if transport_failed:
                break

            # 3. Advance streamer with fresh-poll planner-buffer synchronization
            job_done_msg: str | None = None
            emit_now = False
            tx_failure: str | None = None
            with self._lock:
                if self._estop_event.is_set() or self._sync_awaiting_ok:
                    continue

                # Safe Stop Safely: drain any in-flight command/dwell to fresh Idle before
                # queuing the retracted return-to-home leg (zero 'ok' desync).
                if self._stop_safely_event.is_set():
                    in_flight_ok = self._streamer is not None and self._streamer.awaiting_ok
                    if self._stop_wait_after_seq is None:
                        self._stop_wait_after_seq = self._status_seq
                        self._last_poll_s = 0.0
                    fresh_idle = (
                        not in_flight_ok
                        and self._status_seq > self._stop_wait_after_seq
                        and self._last_grbl_state == "Idle"
                    )
                    if fresh_idle:
                        self._execute_stop_safely_locked()
                        emit_now = True
                    # Do not feed more commands from the cancelled job while draining
                    streamer = None
                else:
                    streamer = self._streamer

                if streamer is not None and not self._paused:
                    # Check if we reached the end of current pad's commands and must wait for fresh GRBL Idle
                    if self._pad_ranges and self._active_pad_range_pos < len(self._pad_ranges):
                        wp_idx, _, _, _, end_cmd = self._pad_ranges[self._active_pad_range_pos]
                        if streamer.sent_count >= end_cmd and not streamer.awaiting_ok:
                            if not self._waiting_pad_idle:
                                self._waiting_pad_idle = True
                                self._wait_idle_after_seq = self._status_seq
                                self._last_poll_s = 0.0  # Immediate ? poll
                            # Require a FRESH status report received strictly after end_cmd ok
                            if (
                                self._wait_idle_after_seq is not None
                                and self._status_seq > self._wait_idle_after_seq
                                and self._last_grbl_state == "Idle"
                            ):
                                self._waiting_pad_idle = False
                                self._wait_idle_after_seq = None
                                self._saw_grbl_run_since_pad_cmd = False
                                if wp_idx <= self._total_pads:
                                    self._completed_pads.append(wp_idx)
                                self._active_pad_range_pos += 1
                                if self._active_pad_range_pos < len(self._pad_ranges):
                                    self._current_pad_idx = self._pad_ranges[self._active_pad_range_pos][0]
                                else:
                                    self._current_pad_idx = 0
                                emit_now = True
                        elif not self._waiting_pad_idle:
                            try:
                                sent_cmd = streamer.poll(now_s)
                            except Exception as exc:
                                tx_failure = f"serial write failed ({exc})"
                                sent_cmd = None
                            if sent_cmd is not None:
                                self._state = self._infer_active_phase_locked()
                    else:
                        if not streamer.is_done:
                            try:
                                sent_cmd = streamer.poll(now_s)
                            except Exception as exc:
                                tx_failure = f"serial write failed ({exc})"
                                sent_cmd = None
                            if sent_cmd is not None:
                                self._state = self._infer_active_phase_locked()
                        else:
                            # Final wait for planner buffer to drain completely to fresh Idle
                            if not self._waiting_job_idle:
                                self._waiting_job_idle = True
                                self._wait_idle_after_seq = self._status_seq
                                self._last_poll_s = 0.0
                            if (
                                self._wait_idle_after_seq is not None
                                and self._status_seq > self._wait_idle_after_seq
                                and self._last_grbl_state == "Idle"
                            ):
                                was_jog = self._is_manual_jog
                                was_stop_safely = self._returning_home_on_stop
                                self._streamer = None
                                self._active_program = None
                                self._waiting_job_idle = False
                                self._wait_idle_after_seq = None
                                self._is_manual_jog = False
                                self._returning_home_on_stop = False
                                self._state = MachineState.IDLE
                                self._status_message = ""
                                if was_stop_safely:
                                    job_done_msg = "Stopped safely and returned home."
                                elif was_jog:
                                    job_done_msg = "Manual move complete."
                                else:
                                    job_done_msg = (
                                        f"Probing job complete ({len(self._completed_pads)}/{self._total_pads} pads)."
                                    )

            if tx_failure is not None:
                self._handle_transport_loss(tx_failure)
                break
            if emit_now and job_done_msg is None:
                self._emit_telemetry()
            if job_done_msg is not None:
                self._emit_log(f"[DONE] {job_done_msg}")
                self._emit_telemetry()
                if self.on_job_finished is not None:
                    self.on_job_finished(True, job_done_msg)

            time.sleep(0.01)


try:
    from PySide6.QtCore import QObject, Signal

    class QtStreamWorker(QObject):
        """Qt signal bridge wrapping headless `StreamSession` for thread-safe GUI updates."""

        telemetry_updated = Signal(object)
        log_received = Signal(str)
        error_occurred = Signal(str)
        job_finished = Signal(bool, str)

        def __init__(self, config: ProberConfig | None = None, parent: QObject | None = None) -> None:
            super().__init__(parent)
            self.session = StreamSession(
                config=config,
                on_telemetry=self.telemetry_updated.emit,
                on_log=self.log_received.emit,
                on_error=self.error_occurred.emit,
                on_job_finished=self.job_finished.emit,
            )

except ImportError:
    QtStreamWorker = None  # type: ignore[misc, assignment]
