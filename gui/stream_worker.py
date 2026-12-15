"""Thread-safe GRBL streaming session with planner-buffer sync, E-stop guard, and Qt bridge."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
import threading
import time
from typing import Callable, Sequence

from firmware import gcode_config as fw_cfg
from firmware.gcode_controller import (
    GcodeProgram,
    GrblNonBlockingStreamer,
    solve_5bar_fk,
    solve_5bar_ik,
)
from gui.patterns import wrap_with_home
from gui.presets import ProberConfig, build_controller
from gui.serial_transport import GrblStatus, GrblTransport, parse_grbl_status


class MachineState(str, Enum):
    DISCONNECTED = "Disconnected"
    IDLE = "Idle"
    MOVING = "Moving"
    SETTLING = "Settling"
    PROBING = "Probing/Dwell"
    PAUSED = "Paused"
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


class StreamSession:
    """Headless thread-safe controller managing GRBL streaming, 5 Hz polling, and safety guards."""

    STATUS_POLL_INTERVAL_S: float = 0.20  # ~5 Hz GRBL `?` polling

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

        self._lock = threading.RLock()
        self._transport: GrblTransport | None = None
        self._worker_thread: threading.Thread | None = None
        self._stop_thread = threading.Event()
        self._estop_event = threading.Event()
        self._stop_safely_event = threading.Event()

        self._state: MachineState = MachineState.DISCONNECTED
        self._last_grbl_state: str = "Disconnected"
        self._wco: tuple[float, float] = (0.0, 0.0)

        # Initialized to CAD home pose
        home_x, home_y = fw_cfg.HOME_END_EFFECTOR_IK_XY_MM
        ik0 = solve_5bar_ik(home_x, home_y, chamber_center_y_mm=self.config.chamber_center_y_mm)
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
        self._pending_jog_lines: list[str] = []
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
            elapsed = (
                max(0.0, time.monotonic() - self._job_start_s)
                if self._state in (MachineState.MOVING, MachineState.SETTLING, MachineState.PROBING, MachineState.PAUSED)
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
            )

    def _emit_telemetry(self) -> None:
        if self.on_telemetry is not None:
            self.on_telemetry(self.snapshot())

    def connect(self, transport: GrblTransport) -> None:
        with self._lock:
            if self._transport is not None and self._transport.is_open:
                self.disconnect()
            transport.open()
            self._transport = transport
            self._stop_thread.clear()
            self._estop_event.clear()
            self._stop_safely_event.clear()
            self._paused = False
            self._state = MachineState.IDLE
            self._last_grbl_state = "Idle"
            self._is_homed = False
            self._requires_rehome = False
            self._probe_deployed = False
            self._coils_locked = True
            self._last_poll_s = 0.0

            self._worker_thread = threading.Thread(
                target=self._run_loop, name="ChillMotionGrblWorker", daemon=True
            )
            self._worker_thread.start()
        self._emit_log("[CONN] Connected to GRBL transport.")
        self._emit_telemetry()

    def disconnect(self) -> None:
        thread: threading.Thread | None = None
        transport: GrblTransport | None = None
        with self._lock:
            self._stop_thread.set()
            thread = self._worker_thread
            self._worker_thread = None
            transport = self._transport
            self._transport = None
            self._streamer = None
            self._active_program = None
            self._coils_locked = False
            self._is_homed = False
            self._requires_rehome = False
            self._state = MachineState.DISCONNECTED
            self._last_grbl_state = "Disconnected"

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
                "Machine is unhomed: click 'Set Home (G92)' before starting or jogging."
            )

    def _send_tx_line_locked(self, cmd: str) -> None:
        if self._transport is None or not self._transport.is_open:
            raise RuntimeError("Not connected to GRBL.")
        self._last_tx_cmd = cmd
        self._transport.write_line(cmd)
        self._emit_log(f">> {cmd}")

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

            streamer = GrblNonBlockingStreamer.from_program(
                program,
                send_fn=self._on_streamer_send,
                auto_ack=False,
            )
            self._active_program = program
            self._streamer = streamer
            self._pad_ranges = list(program.waypoint_cmd_ranges)
            self._active_pad_range_pos = 0
            self._waiting_pad_idle = False
            self._waiting_job_idle = False
            self._saw_grbl_run_since_pad_cmd = False
            self._completed_pads = []
            # Exclude final return-to-home segment if total_pads wasn't explicitly passed
            self._total_pads = (
                len(self._pad_ranges) if total_pads is None else int(total_pads)
            )
            self._current_pad_idx = 1 if self._pad_ranges else 0
            self._job_start_s = time.monotonic()

            # Estimate total job duration for ETA readout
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
            self._estimated_total_s = dwell_total + move_deg / max(1.0, program.feed_deg_per_min / 60.0)
            self._state = MachineState.MOVING

        self._emit_log(
            f"[JOB] Started stream ({len(streamer.commands)} commands, {len(self._pad_ranges)} waypoints)."
        )
        self._emit_telemetry()

    def _on_streamer_send(self, cmd: str) -> None:
        if self._transport is None:
            return
        self._last_tx_cmd = cmd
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
            self._paused = False
            self._streamer = None
            self._active_program = None
            self._waiting_pad_idle = False
            self._waiting_job_idle = False
            self._is_homed = False
            self._requires_rehome = True
            self._state = MachineState.FAULT
            self._last_grbl_state = "Alarm"
            if self._transport is not None and self._transport.is_open:
                self._transport.write_realtime(b"\x18")
        self._emit_log("[E-STOP] Sent GRBL Soft-Reset (0x18). Fault clear & Set Home (G92) required!")
        self._emit_telemetry()

    def stop_safely(self) -> None:
        """Abort remaining pads cleanly, retract probe, and return home."""
        with self._lock:
            if self._transport is None or not self._transport.is_open:
                return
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
        self._emit_log("[STOP] Stop Safely requested: retracting probe and returning home...")

    def clear_fault(self) -> None:
        """Send `$X` unlock to GRBL to exit `Fault` -> `Idle` (keeps `requires_rehome=True`)."""
        with self._lock:
            if self._transport is None or not self._transport.is_open:
                raise RuntimeError("Not connected to GRBL.")
            if self._state != MachineState.FAULT:
                return
            self._estop_event.clear()
            self._send_tx_line_locked("$X")
            self._state = MachineState.IDLE
            self._last_grbl_state = "Idle"
        self._emit_log("[FAULT] Sent $X unlock. Click 'Set Home (G92)' to re-establish origin.")
        self._emit_telemetry()

    def set_home_g92(self) -> None:
        """Sync GRBL work coordinates (`G92`) to stacked base-bar home datum and clear re-home guard."""
        with self._lock:
            self._require_idle_and_homed(require_home=False)
            home_x, home_y = fw_cfg.HOME_END_EFFECTOR_IK_XY_MM
            ctrl = build_controller(self.config)
            ik_home = solve_5bar_ik(
                home_x,
                home_y,
                cal=ctrl.cal,
                chamber_center_y_mm=ctrl.chamber_center_y_mm,
            )
            gL, gR = (
                ik_home.theta_l_deg - ctrl.cal.home_offset_l_deg,
                ik_home.theta_r_deg - ctrl.cal.home_offset_r_deg,
            )
            self._send_tx_line_locked("$1=255")
            self._send_tx_line_locked(ctrl.probe_retract_cmd)
            self._send_tx_line_locked(f"G92 X{gL:.4f} Y{gR:.4f}")
            self._probe_deployed = False
            self._coils_locked = True
            self._is_homed = True
            self._requires_rehome = False
            self._wco = (0.0, 0.0)
            self._x_mm = home_x
            self._y_mm = home_y
            self._theta_l_deg = ik_home.theta_l_deg
            self._theta_r_deg = ik_home.theta_r_deg
            self._elbow_l = ik_home.elbow_l
            self._elbow_r = ik_home.elbow_r
            self._gamma_deg = ik_home.transmission_deg
        self._emit_log(
            f"[HOME] G92 synced to stacked base datum ({gL:.2f}°, {gR:.2f}°) -> "
            f"({home_x:.2f}, {home_y:.2f}) mm. Remove alignment straightedge/clip before jogging or starting a job."
        )
        self._emit_telemetry()

    def manual_probe_retract(self) -> None:
        with self._lock:
            self._require_idle_and_homed(require_home=False)
            self._send_tx_line_locked(fw_cfg.PROBE_RETRACT_CMD)
            self._probe_deployed = False
        self._emit_telemetry()

    def manual_probe_deploy(self) -> None:
        with self._lock:
            self._require_idle_and_homed(require_home=False)
            self._send_tx_line_locked("$1=255")
            self._send_tx_line_locked(fw_cfg.PROBE_DEPLOY_CMD)
            self._probe_deployed = True
            self._coils_locked = True
        self._emit_telemetry()

    def manual_jog_xy(self, target_x_mm: float, target_y_mm: float) -> None:
        """Safely retract probe if deployed, then stream a retracted G1 jog to `(X, Y)`."""
        with self._lock:
            self._require_idle_and_homed(require_home=True)
            ctrl = build_controller(self.config)
            lines, _ = ctrl.plan_manual_jog(
                (self._x_mm, self._y_mm),
                (float(target_x_mm), float(target_y_mm)),
                probe_currently_deployed=self._probe_deployed,
                prev_angles_deg=(self._theta_l_deg, self._theta_r_deg),
            )
            cleaned = [raw.split(";", 1)[0].strip() for raw in lines if raw.split(";", 1)[0].strip()]
            # Ensure holding torque is locked before manual jog
            if not self._coils_locked:
                cleaned.insert(0, "$1=255")
            self._estop_event.clear()
            self._stop_safely_event.clear()
            self._paused = False
            self._is_manual_jog = True
            self._active_program = None
            self._pad_ranges = []
            self._active_pad_range_pos = 0
            self._waiting_pad_idle = False
            self._waiting_job_idle = True
            self._saw_grbl_run_since_pad_cmd = False
            self._streamer = GrblNonBlockingStreamer(
                commands=cleaned,
                send_fn=self._on_streamer_send,
                auto_ack=False,
            )
            self._state = MachineState.MOVING
        self._emit_log(f"[JOG] Moving safely to ({target_x_mm:.2f}, {target_y_mm:.2f}) mm...")
        self._emit_telemetry()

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
            elif clean == "~":
                self._transport.write_realtime(b"~")
            elif clean == "?":
                self._transport.write_realtime(b"?")
            else:
                self._send_tx_line_locked(clean)

    def _infer_active_phase_locked(self) -> MachineState:
        if self._paused:
            return MachineState.PAUSED
        if self._streamer is None:
            return MachineState.IDLE
        if self._is_manual_jog or not self._pad_ranges:
            return MachineState.MOVING

        idx = min(self._active_pad_range_pos, len(self._pad_ranges) - 1)
        _, start_c, deploy_c, retract_c, end_c = self._pad_ranges[idx]
        sent = self._streamer.sent_count
        if sent < deploy_c:
            return MachineState.SETTLING if self._last_tx_cmd.startswith("G4 P") else MachineState.MOVING
        if sent < retract_c + 1:
            return MachineState.PROBING
        if sent <= end_c:
            return MachineState.SETTLING
        return MachineState.MOVING

    def _execute_stop_safely_locked(self) -> None:
        """Replace remaining streamer queue with retract + return-to-home sequence."""
        self._stop_safely_event.clear()
        self._streamer = None
        self._pad_ranges = []
        self._waiting_pad_idle = False
        self._waiting_job_idle = True
        self._saw_grbl_run_since_pad_cmd = False
        self._is_manual_jog = True

        ctrl = build_controller(self.config)
        home_x, home_y = wrap_with_home(
            [(self._x_mm, self._y_mm)],
            chamber_center_y_mm=ctrl.chamber_center_y_mm,
        )[-1]
        lines, _ = ctrl.plan_manual_jog(
            (self._x_mm, self._y_mm),
            (home_x, home_y),
            probe_currently_deployed=True,  # Always enforce M3 S0 retract on Stop Safely
            prev_angles_deg=(self._theta_l_deg, self._theta_r_deg),
        )
        cleaned = [raw.split(";", 1)[0].strip() for raw in lines if raw.split(";", 1)[0].strip()]
        if self.config.release_at_end:
            cleaned.append(f"$1={fw_cfg.GRBL_POST_HOLD_IDLE_MS}")

        self._streamer = GrblNonBlockingStreamer(
            commands=cleaned,
            send_fn=self._on_streamer_send,
            auto_ack=False,
        )
        self._state = MachineState.MOVING

    def _apply_status_report_locked(self, status: GrblStatus) -> None:
        self._last_grbl_state = status.state
        self._wco = (status.wco_x, status.wco_y)

        if status.state == "Alarm":
            self._state = MachineState.FAULT
            self._streamer = None
            self._waiting_pad_idle = False
            self._waiting_job_idle = False
            self._is_homed = False
            self._requires_rehome = True
            return

        if status.state == "Run":
            self._saw_grbl_run_since_pad_cmd = True
        elif status.state == "Hold" and self.is_streaming:
            self._state = MachineState.PAUSED

        # Convert live WPos (theta_l, theta_r) -> live Cartesian arm pose via FK
        try:
            cal = fw_cfg.Calibration()
            tL = status.wpos_x + cal.home_offset_l_deg
            tR = status.wpos_y + cal.home_offset_r_deg
            fk = solve_5bar_fk(
                tL,
                tR,
                cal=cal,
                chamber_center_y_mm=self.config.chamber_center_y_mm,
            )
            self._theta_l_deg = tL
            self._theta_r_deg = tR
            self._x_mm, self._y_mm = fk.probe_tip
            self._elbow_l = fk.elbow_l
            self._elbow_r = fk.elbow_r
            self._gamma_deg = fk.transmission_deg
        except ValueError:
            pass

    def _run_loop(self) -> None:
        while not self._stop_thread.is_set():
            transport = self._transport
            if transport is None or not transport.is_open:
                break

            now_s = time.monotonic()

            # 1. Poll `?` at ~5 Hz (or faster when waiting on planner-buffer Idle sync)
            poll_period = 0.05 if (self._waiting_pad_idle or self._waiting_job_idle) else self.STATUS_POLL_INTERVAL_S
            if now_s - self._last_poll_s >= poll_period:
                try:
                    transport.write_realtime(b"?")
                    self._last_poll_s = now_s
                except Exception as exc:
                    self._emit_error(f"Status poll failed: {exc}")
                    break

            # 2. Drain available RX lines from GRBL
            for _ in range(16):
                try:
                    rx = transport.read_line(timeout_s=0.005)
                except Exception as exc:
                    self._emit_error(f"Serial read failed: {exc}")
                    rx = None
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
                if rx == "ok":
                    with self._lock:
                        if self._streamer is not None:
                            self._streamer.ack_ok()
                elif rx.startswith("error") or rx.startswith("ALARM"):
                    with self._lock:
                        self._state = MachineState.FAULT
                        self._streamer = None
                        self._waiting_pad_idle = False
                        self._waiting_job_idle = False
                        if rx.startswith("ALARM"):
                            self._requires_rehome = True
                    self._emit_error(f"GRBL reported {rx}")
                    self._emit_telemetry()

            # 3. Advance streamer with planner-buffer pad-boundary synchronization
            job_done_msg: str | None = None
            with self._lock:
                if self._estop_event.is_set():
                    continue
                if self._stop_safely_event.is_set():
                    self._execute_stop_safely_locked()

                streamer = self._streamer
                if streamer is not None and not self._paused:
                    # Check if we reached the end of current pad's commands and must wait for GRBL Idle
                    if self._pad_ranges and self._active_pad_range_pos < len(self._pad_ranges):
                        wp_idx, _, _, _, end_cmd = self._pad_ranges[self._active_pad_range_pos]
                        if streamer.sent_count >= end_cmd and not streamer.awaiting_ok:
                            if not self._waiting_pad_idle:
                                self._waiting_pad_idle = True
                            # Wait for GRBL `?` to report Idle after planner finishes this pad
                            if self._last_grbl_state == "Idle":
                                self._waiting_pad_idle = False
                                self._saw_grbl_run_since_pad_cmd = False
                                if wp_idx <= self._total_pads:
                                    self._completed_pads.append(wp_idx)
                                self._active_pad_range_pos += 1
                                if self._active_pad_range_pos < len(self._pad_ranges):
                                    self._current_pad_idx = self._pad_ranges[self._active_pad_range_pos][0]
                                self._emit_telemetry()
                        elif not self._waiting_pad_idle:
                            sent_cmd = streamer.poll(now_s)
                            if sent_cmd is not None:
                                self._state = self._infer_active_phase_locked()
                    else:
                        if not streamer.is_done:
                            sent_cmd = streamer.poll(now_s)
                            if sent_cmd is not None:
                                self._state = self._infer_active_phase_locked()
                        else:
                            # Final wait for planner buffer to drain completely to Idle
                            if self._last_grbl_state == "Idle":
                                was_jog = self._is_manual_jog
                                self._streamer = None
                                self._active_program = None
                                self._waiting_job_idle = False
                                self._is_manual_jog = False
                                self._state = MachineState.IDLE
                                job_done_msg = (
                                    "Manual move complete."
                                    if was_jog
                                    else f"Probing job complete ({len(self._completed_pads)}/{self._total_pads} pads)."
                                )
                            else:
                                self._waiting_job_idle = True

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
