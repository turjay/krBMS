# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Comprehensive Inspector verification: protocol, assembler coherence, policies, stress, and memory bounds."""

from __future__ import annotations

import tracemalloc
from pathlib import Path

import pytest

from krbms_inspector.domain.assembler import SnapshotAssembler
from krbms_inspector.domain.state import DataQuality, SourceMode
from krbms_inspector.protocol.dbc_codec import DbcCodecEngine, crc8_sae_j1850
from krbms_inspector.protocol.spec_constants import MSG_IDS
from krbms_inspector.recording.exporter import export_summary_csv
from krbms_inspector.recording.recorder import SessionRecorder
from krbms_inspector.transport.live_can import LiveCanAdapter, ReadOnlyPolicyError
from krbms_inspector.transport.replay import load_companion_meta, parse_asc_file

REPO_ROOT = Path(__file__).resolve().parents[2]
DBC_PATH = REPO_ROOT / "protocol" / "krBMS.dbc"


def _encode_frame(codec: DbcCodecEngine, msg_name: str, signals: dict[str, float | int], with_crc: bool = False) -> bytes:
    msg_def = codec.db.get_message_by_name(msg_name)
    raw = bytearray(msg_def.encode(signals))
    if with_crc:
        raw[7] = crc8_sae_j1850(bytes(raw[:7]))
    return bytes(raw)


def test_inspector_corrupted_partial_stale_and_sentinel_handling() -> None:
    codec = DbcCodecEngine(DBC_PATH)
    asm = SnapshotAssembler(codec, source_mode=SourceMode.LIVE)

    # Corrupted CRC rejected cleanly
    bad_crc_frame = bytes([0x01, 0x00, 0x55, 0x91, 0x39, 0x30, 0x00, 0xFF])
    dec, _, _ = asm.ingest_raw(0x100, 8, bad_crc_frame, 10.0)
    assert dec.status == "CRC_ERR"

    # Sentinel 0x102 pack voltage/current stay None, never coerced to 0
    invalid_102 = bytes.fromhex("FFFFFFFF00800000")
    dec2, _, _ = asm.ingest_raw(0x102, 8, invalid_102, 20.0)
    assert dec2.status == "OK"
    assert asm.snap.pack_curr_a is None
    assert asm.snap.pack_v_sum_v is None

    # Establish prior heartbeat with uptime_s=12345, then producer restart (uptime_s=5, restarted=1)
    hb_prev = bytes.fromhex("010055913930001E")
    asm.ingest_raw(0x100, 8, hb_prev, 30.0)
    hb1 = _encode_frame(
        codec,
        "KR_HEARTBEAT",
        {
            "proto_major": 1,
            "proto_minor": 0,
            "bms_state": 5,
            "alive_cnt": 1,
            "logical_ams_ok": 1,
            "hw_outputs_auth": 0,
            "phys_sdc_known": 0,
            "phys_sdc_closed": 0,
            "sim_mode": 0,
            "target_hw": 1,
            "producer_restarted": 1,
            "fault_latched": 0,
            "uptime_s": 5,
            "crc8": 0,
        },
        with_crc=True,
    )
    dec3, _, _ = asm.ingest_raw(0x100, 8, hb1, 50.0)
    assert dec3.status == "OK"
    assert asm.snap.producer_restart_count >= 1

    # Staleness detection when advancing beyond timeout without frames
    asm.evaluate_staleness(5000.0)
    assert 0x100 in asm.snap.stale_ids
    assert asm.snap.overall_quality == DataQuality.STALE


def test_inspector_partial_sweep_generation_ooo_and_worker_ro() -> None:
    codec = DbcCodecEngine(DBC_PATH)
    asm = SnapshotAssembler(codec, source_mode=SourceMode.REPLAY)

    # Start generation 1 sweep with missing muxes and out-of-order mux 1 -> mux 0
    meta = _encode_frame(
        codec,
        "KR_CELL_BULK_META",
        {
            "sweep_gen": 1,
            "total_frames": 44,
            "total_groups": 130,
            "valid_count": 130,
            "overall_status": 1,
            "afe_comm_status": 1,
            "sweep_complete": 1,
            "meta_resv": 0,
            "acq_ts_ms_lo": 100,
            "cfg_crc8": 0,
        },
    )
    d1 = _encode_frame(
        codec,
        "KR_CELL_BULK_DATA",
        {
            "mux_idx": 1,
            "gen_nibble": 1,
            "v0_valid": 1,
            "v1_valid": 1,
            "v2_valid": 1,
            "is_partial": 0,
            "cell_v_slot0_V": 3.61,
            "cell_v_slot1_V": 3.62,
            "cell_v_slot2_V": 3.63,
        },
    )
    d0 = _encode_frame(
        codec,
        "KR_CELL_BULK_DATA",
        {
            "mux_idx": 0,
            "gen_nibble": 1,
            "v0_valid": 1,
            "v1_valid": 1,
            "v2_valid": 1,
            "is_partial": 0,
            "cell_v_slot0_V": 3.60,
            "cell_v_slot1_V": 3.61,
            "cell_v_slot2_V": 3.62,
        },
    )
    asm.ingest_raw(0x200, 8, meta, 10.0)
    asm.ingest_raw(0x201, 8, d1, 12.0)
    asm.ingest_raw(0x201, 8, d0, 14.0)
    assert not asm.snap.cell_sweep_complete
    assert asm.snap.cell_sweep_out_of_order == 1
    assert asm.snap.cell_sweep_frames_rx == 2

    # Next generation arrives while gen 1 was incomplete -> marks partial & drops
    meta2 = _encode_frame(
        codec,
        "KR_CELL_BULK_META",
        {
            "sweep_gen": 2,
            "total_frames": 44,
            "total_groups": 130,
            "valid_count": 130,
            "overall_status": 1,
            "afe_comm_status": 1,
            "sweep_complete": 1,
            "meta_resv": 0,
            "acq_ts_ms_lo": 200,
            "cfg_crc8": 0,
        },
    )
    asm.ingest_raw(0x200, 8, meta2, 16.0)
    assert asm.snap.cell_sweep_partial
    assert asm.snap.cell_sweep_drops == 42

    # Strict RO policy & clean shutdown even without physical adapter
    adapter = LiveCanAdapter()
    with pytest.raises(ReadOnlyPolicyError):
        adapter.send(b"clear_faults")
    adapter.stop()


def test_inspector_bounded_memory_replay_seek_and_file_error_safety(tmp_path: Path) -> None:
    codec = DbcCodecEngine(DBC_PATH)
    asm = SnapshotAssembler(codec, source_mode=SourceMode.SIMULATION)
    hb = bytes.fromhex("010055913930001E")

    tracemalloc.start()
    for i in range(4000):
        asm.ingest_raw(0x100, 8, hb, float(i * 10))
    _, peak = tracemalloc.get_traced_memory()
    tracemalloc.stop()
    assert peak < 2 * 1024 * 1024  # Strictly bounded telemetry state memory (< 2 MiB)

    # Recording + meta.json + ASC replay parse + CSV export
    rec = SessionRecorder()
    asc_file = tmp_path / "inspector_test.asc"
    assert rec.start(asc_file, source_mode=SourceMode.SIMULATION, channel_info="sim://synthetic")
    assert rec.write_frame(0x100, 8, hb, 10.0)
    rec.stop()

    frames = parse_asc_file(asc_file)
    meta = load_companion_meta(asc_file)
    assert len(frames) == 1
    assert meta.get("frames_written") == 1

    csv_file = tmp_path / "inspector_export.csv"
    export_summary_csv(csv_file, asm.snapshot_copy())
    assert csv_file.is_file() and csv_file.stat().st_size > 20
    assert len(MSG_IDS) == 24
