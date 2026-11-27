# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Tests for read-only LiveCanAdapter policy, .asc recorder/replay, and CSV export."""

from __future__ import annotations

import csv
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from krbms_inspector.domain.assembler import SnapshotAssembler
from krbms_inspector.domain.state import SourceMode
from krbms_inspector.protocol.dbc_codec import DbcCodecEngine, crc8_sae_j1850
from krbms_inspector.recording.exporter import export_cells_csv, export_faults_csv, export_summary_csv
from krbms_inspector.recording.recorder import SessionRecorder
from krbms_inspector.transport.base import RawCanFrame
from krbms_inspector.transport.live_can import LiveCanAdapter, ReadOnlyPolicyError
from krbms_inspector.transport.replay import AscReplayAdapter


class _FakeBus:
    def __init__(self, **_kwargs) -> None:
        self.tx_called = False
        self._delivered = False

    def send(self, *_args, **_kwargs) -> None:
        self.tx_called = True
        raise AssertionError("LiveCanAdapter must never call bus.send()")

    def recv(self, timeout: float = 0.05):
        if not self._delivered:
            self._delivered = True
            return SimpleNamespace(
                arbitration_id=0x102,
                dlc=8,
                data=bytes([0x10, 0x12, 0x10, 0x12, 0x00, 0x00, 0x03, 0x00]),
                is_error_frame=False,
                is_remote_frame=False,
                is_extended_id=False,
                is_fd=False,
            )
        time.sleep(0.01)
        return None

    def shutdown(self) -> None:
        pass


def test_live_can_strictly_read_only() -> None:
    fake_bus = _FakeBus()
    adapter = LiveCanAdapter(interface="virtual", channel="vcan0", bus_factory=lambda **_k: fake_bus)
    with pytest.raises(ReadOnlyPolicyError):
        adapter.send(b"123")

    got: list[RawCanFrame] = []
    errs: list[str] = []
    adapter.start(got.append, errs.append)
    time.sleep(0.1)
    adapter.stop()
    assert not errs
    assert len(got) == 1
    assert got[0].can_id == 0x102
    assert not fake_bus.tx_called


def test_record_replay_and_csv_export(tmp_path: Path) -> None:
    rec = SessionRecorder(flush_interval_frames=2)
    asc_file = tmp_path / "rec.asc"
    assert rec.start(asc_file, SourceMode.SIMULATION, "test_chan")
    # Write 4 frames (including valid golden heartbeat)
    codec = DbcCodecEngine()
    hb_raw = bytearray.fromhex("100511000A000000")
    hb_raw[7] = crc8_sae_j1850(bytes(hb_raw[:7]))
    hb = bytes(hb_raw)
    rec.write_frame(0x100, 8, hb, 100.0)
    rec.write_frame(0x100, 8, hb, 150.0)
    rec.stop()
    assert asc_file.is_file()
    assert Path(str(asc_file) + ".meta.json").is_file()

    # Safe disk error handling: invalid directory target must fail gracefully
    bad_rec = SessionRecorder()
    assert not bad_rec.start(tmp_path, SourceMode.SIMULATION, "dir_as_file")
    assert bad_rec.last_error is not None

    # Replay back via AscReplayAdapter with speed 10x
    replay = AscReplayAdapter(asc_file, speed=10.0)
    rx: list[RawCanFrame] = []
    errs: list[str] = []
    replay.start(rx.append, errs.append)
    time.sleep(0.15)
    replay.stop()
    assert not errs
    assert len(rx) == 2

    # CSV exports keep unavailable values explicit
    asm = SnapshotAssembler(codec, source_mode=SourceMode.REPLAY)
    asm.ingest_raw(0x100, 8, hb, 100.0)
    snap = asm.snapshot_copy()
    p_sum = export_summary_csv(tmp_path / "sum.csv", snap)
    p_cells = export_cells_csv(tmp_path / "cells.csv", snap)
    p_flt = export_faults_csv(tmp_path / "faults.csv", asm.fault_events, snap.source_mode.value)

    rows = list(csv.reader(p_sum.open("r", encoding="utf-8")))
    assert any(r[0] == "pack_v_sum" and r[1] == "UNAVAILABLE" for r in rows)
    cell_rows = list(csv.reader(p_cells.open("r", encoding="utf-8")))
    assert len(cell_rows) == 131  # header + 130 SG
    assert p_flt.is_file()
