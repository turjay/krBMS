# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Inspector disconnect, reconnect, and replay recovery verification."""

from __future__ import annotations

import subprocess
from pathlib import Path

from krbms_inspector.domain.assembler import SnapshotAssembler
from krbms_inspector.domain.state import DataQuality, SourceMode
from krbms_inspector.protocol.dbc_codec import DbcCodecEngine
from krbms_inspector.transport.replay import parse_asc_file

REPO_ROOT = Path(__file__).resolve().parents[2]


def test_disconnect_and_replay_recovery() -> None:
    asc_path = REPO_ROOT / "inspector" / "examples" / "system_validation_session.asc"
    sil_exe = REPO_ROOT / "build" / "sil" / "kr_system_integration_sil.exe"
    if sil_exe.is_file() and not asc_path.is_file():
        subprocess.run([str(sil_exe)], check=True)
    assert asc_path.is_file(), f"Missing system validation trace at {asc_path}"

    frames = parse_asc_file(asc_path)
    assert len(frames) >= 40

    codec = DbcCodecEngine(REPO_ROOT / "protocol" / "krBMS.dbc")
    asm = SnapshotAssembler(codec, source_mode=SourceMode.REPLAY)

    # First partial playback, then explicit disconnect -> UNAVAILABLE/DISCONNECTED
    for f in frames[:15]:
        dec, _, _ = asm.ingest_raw(f.can_id, f.dlc, f.data, f.rx_time_ms)
        assert dec.status == "OK"
    assert asm.snap.connected

    asm.reset_for_mode(SourceMode.DISCONNECTED, connected=False)
    assert not asm.snap.connected
    assert asm.snap.overall_quality == DataQuality.DISCONNECTED
    assert asm.snap.pack_v_sum_v is None

    # Reconnect in REPLAY over full trace log -> recovers cleanly
    asm.reset_for_mode(SourceMode.REPLAY, connected=True)
    for f in frames:
        dec, _, _ = asm.ingest_raw(f.can_id, f.dlc, f.data, f.rx_time_ms)
        assert dec.status == "OK"
    assert asm.snap.connected
    assert asm.snap.cell_sweep_complete
    assert asm.snap.bms_state is not None
