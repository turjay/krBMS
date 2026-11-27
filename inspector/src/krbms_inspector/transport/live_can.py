# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Strictly read-only Classical CAN 2.0A live adapter built on python-can."""

from __future__ import annotations

import threading
import time
from typing import Any, Callable

import can

from .base import CanTransportAdapter, RawCanFrame


class ReadOnlyPolicyError(RuntimeError):
    """Raised if any caller attempts to transmit via the read-only Inspector adapter."""


class LiveCanAdapter(CanTransportAdapter):
    """Listen-only Classical CAN 2.0A adapter using python-can (500 kbit/s nominal).

    This adapter NEVER invokes bus.send() and explicitly enforces Classical CAN 2.0A
    read-only reception semantics for Formula Student safety isolation.
    """

    def __init__(
        self,
        interface: str = "socketcan",
        channel: str = "can0",
        bitrate: int = 500000,
        bus_factory: Callable[..., Any] | None = None,
    ) -> None:
        self.interface = interface
        self.channel = channel
        self.bitrate = bitrate
        self._bus_factory = bus_factory or can.Bus
        self._bus: Any = None
        self._thread: threading.Thread | None = None
        self._stop_evt = threading.Event()
        self._running = False

    def send(self, *_args: Any, **_kwargs: Any) -> None:  # pragma: no cover - defensive trap
        raise ReadOnlyPolicyError("krBMS Inspector LiveCanAdapter is strictly read-only; CAN TX is forbidden.")

    def start(self, on_frame: Callable[[RawCanFrame], None], on_error: Callable[[str], None]) -> None:
        if self._running:
            return
        self._stop_evt.clear()
        try:
            self._bus = self._bus_factory(
                interface=self.interface,
                channel=self.channel,
                bitrate=self.bitrate,
                fd=False,
                receive_own_messages=False,
            )
        except Exception as exc:
            on_error(f"Live CAN open failed ({self.interface}:{self.channel}): {exc}")
            self._bus = None
            return

        self._running = True
        self._thread = threading.Thread(
            target=self._rx_loop,
            args=(on_frame, on_error),
            name="krBMS-LiveCanRx",
            daemon=True,
        )
        self._thread.start()

    def _rx_loop(self, on_frame: Callable[[RawCanFrame], None], on_error: Callable[[str], None]) -> None:
        t0 = time.monotonic()
        try:
            while not self._stop_evt.is_set() and self._bus is not None:
                try:
                    msg = self._bus.recv(timeout=0.05)
                except Exception as exc:
                    if not self._stop_evt.is_set():
                        on_error(f"Live CAN receive error: {exc}")
                    break
                if msg is None:
                    continue
                if getattr(msg, "is_error_frame", False) or getattr(msg, "is_remote_frame", False):
                    continue
                rx_ms = (time.monotonic() - t0) * 1000.0
                on_frame(
                    RawCanFrame(
                        can_id=int(msg.arbitration_id),
                        dlc=int(msg.dlc),
                        data=bytes(msg.data),
                        rx_time_ms=rx_ms,
                        extended=bool(getattr(msg, "is_extended_id", False)),
                        is_fd=bool(getattr(msg, "is_fd", False)),
                    )
                )
        finally:
            self._running = False

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._thread = None
        if self._bus is not None:
            try:
                self._bus.shutdown()
            except Exception:
                pass
            self._bus = None
        self._running = False

    def is_running(self) -> bool:
        return self._running
