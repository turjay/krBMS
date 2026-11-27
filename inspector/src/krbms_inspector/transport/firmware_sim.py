# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Firmware SIL bridge adapter running real C11 krBMS encoder/scheduler/emulator."""

from __future__ import annotations

import json
import os
import subprocess
import threading
import time
from pathlib import Path
from typing import Callable

from .base import CanTransportAdapter, RawCanFrame

AVAILABLE_SCENARIOS = [
    "demo",
    "healthy",
    "imbalance",
    "ov",
    "ot",
    "current_step",
    "stale",
    "isospi_break",
    "est_div",
    "invalid_lim",
    "sim_bal",
    "bal_unintended",
    "can_drop",
    "restart",
    "all",
]


def default_bridge_executable() -> Path:
    here = Path(__file__).resolve()
    repo_root = here.parents[4]
    candidates = [
        repo_root / "build" / "sil" / "kr_can_sil_bridge.exe",
        repo_root / "build" / "sil" / "kr_can_sil_bridge",
        repo_root / "build" / "host-test" / "kr_can_sil_bridge.exe",
        repo_root / "build" / "host-test" / "kr_can_sil_bridge",
    ]
    for c in candidates:
        if c.is_file():
            return c
    return candidates[0]


class FirmwareSimBridgeAdapter(CanTransportAdapter):
    """Runs the compiled C11 kr_can_sil_bridge binary and streams authentic firmware CAN frames."""

    def __init__(
        self,
        scenario: str = "healthy",
        ticks: int = 80,
        pace_ms: float = 2.0,
        bridge_path: str | Path | None = None,
    ) -> None:
        self.scenario = scenario if scenario in AVAILABLE_SCENARIOS else "healthy"
        self.ticks = ticks
        self.pace_ms = pace_ms
        self.bridge_path = Path(bridge_path) if bridge_path else default_bridge_executable()
        self._proc: subprocess.Popen[str] | None = None
        self._thread: threading.Thread | None = None
        self._stop_evt = threading.Event()
        self._running = False

    def start(self, on_frame: Callable[[RawCanFrame], None], on_error: Callable[[str], None]) -> None:
        if self._running:
            return
        if not self.bridge_path.is_file():
            on_error(f"Firmware SIL bridge not found: {self.bridge_path}")
            return

        self._stop_evt.clear()
        self._running = True
        self._thread = threading.Thread(
            target=self._run_bridge,
            args=(on_frame, on_error),
            name=f"krBMS-SimBridge-{self.scenario}",
            daemon=True,
        )
        self._thread.start()

    def _run_bridge(self, on_frame: Callable[[RawCanFrame], None], on_error: Callable[[str], None]) -> None:
        cmd = [str(self.bridge_path), self.scenario, "", str(self.ticks)]
        creation_flags = 0x08000000 if os.name == "nt" else 0
        try:
            self._proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                creationflags=creation_flags,
            )
            assert self._proc.stdout is not None
            for line in self._proc.stdout:
                if self._stop_evt.is_set():
                    break
                line = line.strip()
                if not line or not line.startswith("{"):
                    continue
                rec = json.loads(line)
                raw_bytes = bytes.fromhex(str(rec["hex"]))
                on_frame(
                    RawCanFrame(
                        can_id=int(rec["id"]),
                        dlc=int(rec["dlc"]),
                        data=raw_bytes,
                        rx_time_ms=float(rec["t_ms"]),
                    )
                )
                if self.pace_ms > 0.0:
                    time.sleep(self.pace_ms / 1000.0)
            rc = self._proc.wait(timeout=2.0)
            if rc != 0 and not self._stop_evt.is_set():
                err_txt = self._proc.stderr.read().strip() if self._proc.stderr else ""
                on_error(f"Simulation bridge exited with code {rc}: {err_txt}")
        except Exception as exc:
            if not self._stop_evt.is_set():
                on_error(f"Simulation bridge failure: {exc}")
        finally:
            self._terminate_proc()
            self._running = False

    def _terminate_proc(self) -> None:
        if self._proc is not None and self._proc.poll() is None:
            try:
                self._proc.terminate()
                self._proc.wait(timeout=1.0)
            except Exception:
                try:
                    self._proc.kill()
                except Exception:
                    pass
        self._proc = None

    def stop(self) -> None:
        self._stop_evt.set()
        self._terminate_proc()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._thread = None
        self._running = False

    def is_running(self) -> bool:
        return self._running
