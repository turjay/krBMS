# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Transport abstraction and canonical raw frame type for krBMS Inspector."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Callable


@dataclass(frozen=True)
class RawCanFrame:
    can_id: int
    dlc: int
    data: bytes
    rx_time_ms: float
    extended: bool = False
    is_fd: bool = False


class CanTransportAdapter(ABC):
    """Abstract transport adapter feeding RawCanFrame events to Inspector."""

    @abstractmethod
    def start(self, on_frame: Callable[[RawCanFrame], None], on_error: Callable[[str], None]) -> None:
        """Start receiving frames."""

    @abstractmethod
    def stop(self) -> None:
        """Stop cleanly and release OS resources."""

    @abstractmethod
    def is_running(self) -> bool:
        """Return whether adapter is currently active."""
