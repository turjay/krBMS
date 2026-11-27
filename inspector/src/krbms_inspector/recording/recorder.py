# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Vector ASCII (.asc) session recorder with companion .meta.json provenance and safe error handling."""

from __future__ import annotations

import json
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import TextIO

from ..domain.state import SourceMode
from ..protocol.spec_constants import PROTO_MAJOR, PROTO_MINOR


class SessionRecorder:
    """Thread-safe .asc + .meta.json CAN logger with safe disk-error latching."""

    def __init__(self, flush_interval_frames: int = 50) -> None:
        self._lock = threading.Lock()
        self._fh: TextIO | None = None
        self._asc_path: Path | None = None
        self._meta_path: Path | None = None
        self._t0_ms: float | None = None
        self._frames_written: int = 0
        self._flush_interval = max(1, flush_interval_frames)
        self.last_error: str | None = None
        self.recording: bool = False
        self._meta: dict[str, object] = {}

    @property
    def active_path(self) -> Path | None:
        return self._asc_path

    @property
    def frames_written(self) -> int:
        return self._frames_written

    def start(
        self,
        asc_path: str | Path,
        source_mode: SourceMode,
        channel_info: str,
        notes: str = "",
    ) -> bool:
        self.stop()
        path = Path(asc_path)
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            fh = path.open("w", encoding="utf-8", buffering=65536)
            utc_now = datetime.now(timezone.utc)
            fh.write(f"date {utc_now.strftime('%a %b %d %H:%M:%S %Y')}\n")
            fh.write("base hex  timestamps absolute\n")
            fh.write("no internal events logged\n")
            fh.flush()
        except OSError as exc:
            self.last_error = f"Cannot start recording at {path}: {exc}"
            self.recording = False
            return False

        meta_path = Path(str(path) + ".meta.json")
        self._meta = {
            "app": "krBMS Inspector",
            "protocol_version": f"{PROTO_MAJOR}.{PROTO_MINOR}",
            "source_mode": source_mode.value,
            "channel_info": channel_info,
            "started_utc": utc_now.isoformat(),
            "notes": notes,
            "frames_written": 0,
        }
        with self._lock:
            self._fh = fh
            self._asc_path = path
            self._meta_path = meta_path
            self._t0_ms = None
            self._frames_written = 0
            self.last_error = None
            self.recording = True
        return True

    def write_frame(self, can_id: int, dlc: int, data: bytes, rx_time_ms: float) -> bool:
        with self._lock:
            if not self.recording or self._fh is None:
                return False
            if self._t0_ms is None:
                self._t0_ms = rx_time_ms
            rel_s = max(0.0, (rx_time_ms - self._t0_ms) / 1000.0)
            hex_bytes = " ".join(f"{b:02X}" for b in data[: max(0, min(dlc, len(data)))])
            line = f" {rel_s:9.6f} 1  {can_id:03X}             Rx   d {dlc} {hex_bytes}\n"
            try:
                self._fh.write(line)
                self._frames_written += 1
                if (self._frames_written % self._flush_interval) == 0:
                    self._fh.flush()
                return True
            except OSError as exc:
                self.last_error = f"Recording write failed: {exc}"
                self._close_locked()
                return False

    def stop(self) -> None:
        with self._lock:
            self._close_locked()

    def _close_locked(self) -> None:
        if self._fh is not None:
            try:
                self._fh.flush()
                self._fh.close()
            except OSError as exc:
                if self.last_error is None:
                    self.last_error = f"Recording close failed: {exc}"
            self._fh = None
        if self._meta_path is not None and self.recording:
            self._meta["frames_written"] = self._frames_written
            self._meta["ended_utc"] = datetime.now(timezone.utc).isoformat()
            try:
                self._meta_path.write_text(json.dumps(self._meta, indent=2), encoding="utf-8")
            except OSError as exc:
                if self.last_error is None:
                    self.last_error = f"Metadata write failed: {exc}"
        self.recording = False
