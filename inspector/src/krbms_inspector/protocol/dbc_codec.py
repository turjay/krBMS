# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""DbcCodecEngine: canonical cantools DBC decoder + CRC-8 / DLC / protocol version validation."""

from __future__ import annotations

from dataclasses import dataclass
import pathlib
from typing import Any

import cantools

from .spec_constants import PROTO_MAJOR, PROTO_MINOR

REPO_ROOT = pathlib.Path(__file__).resolve().parents[4]
DEFAULT_DBC_PATH = REPO_ROOT / "protocol" / "krBMS.dbc"

CRC8_PROTECTED_IDS = {0x100, 0x106, 0x107}


def crc8_sae_j1850(data: bytes) -> int:
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x1D) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc ^ 0xFF


@dataclass(frozen=True)
class DecodedFrame:
    can_id: int
    dlc: int
    raw_hex: str
    msg_name: str
    signals: dict[str, Any]
    status: str  # "OK", "BAD_DLC", "UNKNOWN_ID", "CRC_ERR", "UNSUPPORTED_PROTO", "DECODE_ERR"


class DbcCodecEngine:
    """Thread-safe stateless DBC decoder backed by cantools."""

    def __init__(self, dbc_path: pathlib.Path | str | None = None) -> None:
        path = pathlib.Path(dbc_path) if dbc_path is not None else DEFAULT_DBC_PATH
        self.dbc_path = path
        self.db = cantools.database.load_file(str(path), database_format="dbc")
        self._msg_by_id = {m.frame_id: m for m in self.db.messages}

    @property
    def message_count(self) -> int:
        return len(self.db.messages)

    @property
    def expected_proto(self) -> tuple[int, int]:
        return (PROTO_MAJOR, PROTO_MINOR)

    def decode(self, can_id: int, dlc: int, data: bytes) -> DecodedFrame:
        raw_hex = data.hex().upper()
        msg_def = self._msg_by_id.get(can_id)
        if msg_def is None:
            return DecodedFrame(can_id, dlc, raw_hex, f"UNKNOWN_0x{can_id:03X}", {}, "UNKNOWN_ID")
        if dlc != msg_def.length or len(data) != msg_def.length:
            return DecodedFrame(can_id, dlc, raw_hex, msg_def.name, {}, "BAD_DLC")
        if can_id in CRC8_PROTECTED_IDS and crc8_sae_j1850(data[:7]) != data[7]:
            return DecodedFrame(can_id, dlc, raw_hex, msg_def.name, {}, "CRC_ERR")
        try:
            sigs = msg_def.decode(data, decode_choices=False)
        except Exception:
            return DecodedFrame(can_id, dlc, raw_hex, msg_def.name, {}, "DECODE_ERR")
        if can_id in (0x100, 0x601) and int(sigs.get("proto_major", 0)) != PROTO_MAJOR:
            return DecodedFrame(can_id, dlc, raw_hex, msg_def.name, sigs, "UNSUPPORTED_PROTO")
        return DecodedFrame(can_id, dlc, raw_hex, msg_def.name, sigs, "OK")
