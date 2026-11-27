# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Application controller bridging background CAN transports, SnapshotAssembler, recorder, and PySide6 views."""

from __future__ import annotations

import threading
import time
from collections import deque
from pathlib import Path

from PySide6.QtCore import QObject, QTimer, Signal

from ..domain.assembler import SnapshotAssembler
from ..domain.state import BatterySnapshot, CanTraceEntry, FaultEventRecord, SourceMode
from ..protocol.dbc_codec import DbcCodecEngine
from ..recording.exporter import export_cells_csv, export_faults_csv, export_summary_csv
from ..recording.recorder import SessionRecorder
from ..transport.base import CanTransportAdapter, RawCanFrame
from ..transport.firmware_sim import FirmwareSimBridgeAdapter
from ..transport.live_can import LiveCanAdapter
from ..transport.replay import AscReplayAdapter


class InspectorController(QObject):
    """Thread-safe controller throttling UI refreshes to <= 20 Hz and bounding trace/trend memory."""

    snapshot_updated = Signal(object, list, list, dict)
    error_reported = Signal(str)
    mode_changed = Signal(str)
    recording_changed = Signal(bool, str)
    replay_progress = Signal(int, int)

    def __init__(
        self,
        dbc_path: str | Path | None = None,
        ui_refresh_ms: int = 50,
        max_trace_entries: int = 2000,
        max_trend_points: int = 600,
    ) -> None:
        super().__init__()
        self.codec = DbcCodecEngine(dbc_path=dbc_path)
        self.assembler = SnapshotAssembler(self.codec, source_mode=SourceMode.DISCONNECTED)
        self.recorder = SessionRecorder()
        self._lock = threading.Lock()
        self._adapter: CanTransportAdapter | None = None
        self._trace_buf: deque[CanTraceEntry] = deque(maxlen=max_trace_entries)
        self._trend_t: deque[float] = deque(maxlen=max_trend_points)
        self._trend_v: deque[float] = deque(maxlen=max_trend_points)
        self._trend_i: deque[float] = deque(maxlen=max_trend_points)
        self._trend_soc: deque[float] = deque(maxlen=max_trend_points)
        self._trend_dcl: deque[float] = deque(maxlen=max_trend_points)
        self._trend_ccl: deque[float] = deque(maxlen=max_trend_points)
        self._dirty = False
        self._last_rx_wall_ms = 0.0
        self._replay_pos = 0
        self._replay_tot = 0

        self._ui_timer = QTimer(self)
        self._ui_timer.setInterval(ui_refresh_ms)
        self._ui_timer.timeout.connect(self._on_ui_tick)
        self._ui_timer.start()

    @property
    def current_snapshot(self) -> BatterySnapshot:
        with self._lock:
            return self.assembler.snapshot_copy()

    @property
    def trace_entries(self) -> list[CanTraceEntry]:
        with self._lock:
            return list(self._trace_buf)

    @property
    def fault_events(self) -> list[FaultEventRecord]:
        with self._lock:
            return list(self.assembler.fault_events)

    def _on_raw_frame(self, frame: RawCanFrame) -> None:
        now_ms = frame.rx_time_ms
        if self.recorder.recording:
            ok = self.recorder.write_frame(frame.can_id, frame.dlc, frame.data, now_ms)
            if not ok and self.recorder.last_error:
                self.error_reported.emit(self.recorder.last_error)
                self.recording_changed.emit(False, self.recorder.last_error)

        with self._lock:
            _, trace, _ = self.assembler.ingest_raw(frame.can_id, frame.dlc, frame.data, now_ms)
            self._trace_buf.append(trace)
            self._last_rx_wall_ms = time.monotonic() * 1000.0
            snap = self.assembler.snap
            if frame.can_id in (0x102, 0x105, 0x106):
                self._trend_t.append(now_ms / 1000.0)
                self._trend_v.append(snap.pack_v_sum_v if snap.pack_v_sum_v is not None else float("nan"))
                self._trend_i.append(snap.pack_curr_a if snap.pack_curr_a is not None else float("nan"))
                self._trend_soc.append(snap.soc_pct if snap.soc_pct is not None else float("nan"))
                self._trend_dcl.append(snap.dcl_a if snap.dcl_a is not None else float("nan"))
                self._trend_ccl.append(snap.ccl_a if snap.ccl_a is not None else float("nan"))
            self._dirty = True

    def _on_transport_error(self, msg: str) -> None:
        self.error_reported.emit(msg)

    def _on_ui_tick(self) -> None:
        with self._lock:
            if self.assembler.snap.connected and self._last_rx_wall_ms > 0.0:
                now_est_ms = self.assembler.snap.rx_time_ms + max(0.0, (time.monotonic() * 1000.0) - self._last_rx_wall_ms)
                prev_q = self.assembler.snap.overall_quality
                self.assembler.evaluate_staleness(now_est_ms)
                if self.assembler.snap.overall_quality != prev_q:
                    self._dirty = True
            if not self._dirty:
                return
            self._dirty = False
            snap = self.assembler.snapshot_copy()
            traces = list(self._trace_buf)
            events = list(self.assembler.fault_events)
            trends = {
                "t": list(self._trend_t),
                "v": list(self._trend_v),
                "i": list(self._trend_i),
                "soc": list(self._trend_soc),
                "dcl": list(self._trend_dcl),
                "ccl": list(self._trend_ccl),
            }
        self.snapshot_updated.emit(snap, traces, events, trends)
        if self._replay_tot > 0:
            self.replay_progress.emit(self._replay_pos, self._replay_tot)

    def _reset_session(self, mode: SourceMode, connected: bool) -> None:
        with self._lock:
            self.assembler.reset_for_mode(mode, connected=connected)
            self._trace_buf.clear()
            self._trend_t.clear()
            self._trend_v.clear()
            self._trend_i.clear()
            self._trend_soc.clear()
            self._trend_dcl.clear()
            self._trend_ccl.clear()
            self._last_rx_wall_ms = 0.0
            self._replay_pos = 0
            self._replay_tot = 0
            self._dirty = True

    def disconnect_source(self) -> None:
        if self._adapter is not None:
            self._adapter.stop()
            self._adapter = None
        self._reset_session(SourceMode.DISCONNECTED, connected=False)
        self.mode_changed.emit(SourceMode.DISCONNECTED.value)
        self._on_ui_tick()

    def start_simulation(self, scenario: str = "healthy", ticks: int = 80, pace_ms: float = 2.0) -> None:
        self.disconnect_source()
        self._reset_session(SourceMode.SIMULATION, connected=True)
        adapter = FirmwareSimBridgeAdapter(scenario=scenario, ticks=ticks, pace_ms=pace_ms)
        self._adapter = adapter
        self.mode_changed.emit(SourceMode.SIMULATION.value)
        adapter.start(self._on_raw_frame, self._on_transport_error)

    def start_replay(self, asc_path: str | Path, speed: float = 1.0, loop: bool = False) -> None:
        self.disconnect_source()
        self._reset_session(SourceMode.REPLAY, connected=True)
        adapter = AscReplayAdapter(asc_path=asc_path, speed=speed, loop=loop)

        def _prog(pos: int, tot: int) -> None:
            self._replay_pos = pos
            self._replay_tot = tot

        adapter.set_progress_callback(_prog)
        self._adapter = adapter
        self.mode_changed.emit(SourceMode.REPLAY.value)
        adapter.start(self._on_raw_frame, self._on_transport_error)

    def start_live_can(self, interface: str = "socketcan", channel: str = "can0", bitrate: int = 500000) -> None:
        self.disconnect_source()
        self._reset_session(SourceMode.LIVE, connected=True)
        adapter = LiveCanAdapter(interface=interface, channel=channel, bitrate=bitrate)
        self._adapter = adapter
        self.mode_changed.emit(SourceMode.LIVE.value)
        adapter.start(self._on_raw_frame, self._on_transport_error)

    def set_replay_paused(self, paused: bool) -> None:
        if isinstance(self._adapter, AscReplayAdapter):
            self._adapter.set_paused(paused)

    def set_replay_speed(self, speed: float) -> None:
        if isinstance(self._adapter, AscReplayAdapter):
            self._adapter.set_speed(speed)

    def seek_replay_fraction(self, frac: float) -> None:
        if isinstance(self._adapter, AscReplayAdapter):
            self._adapter.seek_fraction(frac)

    def toggle_recording(self, asc_path: str | Path | None = None) -> bool:
        if self.recorder.recording:
            out_path = str(self.recorder.active_path or "")
            self.recorder.stop()
            self.recording_changed.emit(False, out_path)
            return False
        if asc_path is None:
            return False
        snap = self.current_snapshot
        ok = self.recorder.start(asc_path, snap.source_mode, f"mode={snap.source_mode.value}")
        if not ok:
            err = self.recorder.last_error or "Recording failed"
            self.error_reported.emit(err)
            self.recording_changed.emit(False, err)
            return False
        self.recording_changed.emit(True, str(asc_path))
        return True

    def export_all_csv(self, out_dir: str | Path) -> list[Path]:
        base = Path(out_dir)
        snap = self.current_snapshot
        events = self.fault_events
        return [
            export_summary_csv(base / "krbms_summary.csv", snap),
            export_cells_csv(base / "krbms_cells.csv", snap),
            export_faults_csv(base / "krbms_faults.csv", events, snap.source_mode.value),
        ]

    def flush_ui_now(self) -> None:
        """Synchronously emit current state (useful for deterministic headless testing/screenshots)."""
        with self._lock:
            self._dirty = True
        self._on_ui_tick()

    def shutdown(self) -> None:
        self._ui_timer.stop()
        if self.recorder.recording:
            self.recorder.stop()
        if self._adapter is not None:
            self._adapter.stop()
            self._adapter = None
