# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Vector ASCII (.asc) log replay adapter with pause, speed scaling, and seek support."""

from __future__ import annotations

import json
import re
import threading
import time
from pathlib import Path
from typing import Callable

from .base import CanTransportAdapter, RawCanFrame

_ASC_LINE_RE = re.compile(
    r"^\s*([0-9]+(?:\.[0-9]+)?)\s+\d+\s+([0-9A-Fa-f]+)(x)?\s+(?:Rx|Tx)\s+d\s+(\d+)\s*(.*)$"
)


def parse_asc_file(asc_path: Path) -> list[RawCanFrame]:
    """Parse standard Vector ASCII (.asc) CAN frames without dropping malformed headers."""
    frames: list[RawCanFrame] = []
    with asc_path.open("r", encoding="utf-8", errors="replace") as fh:
        for line in fh:
            m = _ASC_LINE_RE.match(line)
            if not m:
                continue
            t_sec = float(m.group(1))
            can_id = int(m.group(2), 16)
            ext = m.group(3) is not None
            dlc = int(m.group(4))
            hex_tokens = m.group(5).strip().split()
            raw_bytes = bytes(int(tok, 16) for tok in hex_tokens[: max(0, min(dlc, len(hex_tokens)))])
            frames.append(
                RawCanFrame(
                    can_id=can_id,
                    dlc=dlc,
                    data=raw_bytes,
                    rx_time_ms=t_sec * 1000.0,
                    extended=ext,
                    is_fd=False,
                )
            )
    return frames


def load_companion_meta(asc_path: Path) -> dict[str, object]:
    meta_path = Path(str(asc_path) + ".meta.json")
    if meta_path.is_file():
        try:
            return dict(json.loads(meta_path.read_text(encoding="utf-8")))
        except Exception:
            return {}
    alt_meta = asc_path.with_suffix(".meta.json")
    if alt_meta.is_file():
        try:
            return dict(json.loads(alt_meta.read_text(encoding="utf-8")))
        except Exception:
            return {}
    return {}


class AscReplayAdapter(CanTransportAdapter):
    """Deterministic time-paced .asc trace replay adapter with pause, speed, and seek."""

    def __init__(self, asc_path: str | Path, speed: float = 1.0, loop: bool = False) -> None:
        self.asc_path = Path(asc_path)
        self.speed = max(0.1, min(speed, 50.0))
        self.loop = loop
        self.frames: list[RawCanFrame] = []
        self.meta: dict[str, object] = {}
        self._cursor: int = 0
        self._paused = False
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None
        self._running = False
        self._on_progress: Callable[[int, int], None] | None = None

    def set_progress_callback(self, cb: Callable[[int, int], None] | None) -> None:
        self._on_progress = cb

    def set_paused(self, paused: bool) -> None:
        self._paused = paused

    def set_speed(self, speed: float) -> None:
        self.speed = max(0.1, min(speed, 50.0))

    def seek_index(self, idx: int) -> None:
        with self._lock:
            if not self.frames:
                self._cursor = 0
            else:
                self._cursor = max(0, min(idx, len(self.frames) - 1))

    def seek_fraction(self, frac: float) -> None:
        with self._lock:
            if not self.frames:
                self._cursor = 0
                return
            frac = max(0.0, min(frac, 1.0))
            self._cursor = min(int(frac * (len(self.frames) - 1)), len(self.frames) - 1)

    def start(self, on_frame: Callable[[RawCanFrame], None], on_error: Callable[[str], None]) -> None:
        if self._running:
            return
        if not self.asc_path.is_file():
            on_error(f"Replay file not found: {self.asc_path}")
            return
        try:
            self.frames = parse_asc_file(self.asc_path)
            self.meta = load_companion_meta(self.asc_path)
        except Exception as exc:
            on_error(f"Failed to parse .asc trace: {exc}")
            return
        if not self.frames:
            on_error(f"No valid CAN frames found in {self.asc_path.name}")
            return

        self._cursor = 0
        self._stop_evt.clear()
        self._running = True
        self._thread = threading.Thread(
            target=self._run_loop,
            args=(on_frame,),
            name="krBMS-AscReplay",
            daemon=True,
        )
        self._thread.start()

    def _run_loop(self, on_frame: Callable[[RawCanFrame], None]) -> None:
        total = len(self.frames)
        last_frame_ms: float | None = None
        try:
            while not self._stop_evt.is_set():
                if self._paused:
                    time.sleep(0.02)
                    continue
                with self._lock:
                    idx = self._cursor
                    if idx >= total:
                        if self.loop:
                            self._cursor = 0
                            idx = 0
                            last_frame_ms = None
                        else:
                            break
                    frame = self.frames[idx]
                    self._cursor = idx + 1

                if last_frame_ms is not None and frame.rx_time_ms > last_frame_ms:
                    dt_s = min((frame.rx_time_ms - last_frame_ms) / 1000.0 / self.speed, 0.25)
                    if dt_s > 0.001:
                        self._stop_evt.wait(dt_s)
                        if self._stop_evt.is_set():
                            break
                last_frame_ms = frame.rx_time_ms
                on_frame(frame)
                if self._on_progress is not None:
                    self._on_progress(idx + 1, total)
        finally:
            self._running = False

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._thread = None
        self._running = False

    def is_running(self) -> bool:
        return self._running
