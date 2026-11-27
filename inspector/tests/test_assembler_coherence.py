# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Generation-coherent sweep assembly, fault/restart isolation, and staleness tests."""

from __future__ import annotations

from pathlib import Path

from krbms_inspector.domain.assembler import SnapshotAssembler
from krbms_inspector.domain.state import DataQuality, SourceMode
from krbms_inspector.protocol.dbc_codec import DbcCodecEngine, crc8_sae_j1850

REPO_ROOT = Path(__file__).resolve().parents[2]


def _encode(codec: DbcCodecEngine, name: str, sigs: dict[str, object]) -> tuple[int, bytes]:
    msg = codec.db.get_message_by_name(name)
    raw = bytearray(msg.encode(sigs, strict=False))
    if "crc8" in {s.name for s in msg.signals}:
        raw[7] = crc8_sae_j1850(bytes(raw[:7]))
    return msg.frame_id, bytes(raw)


def _cell_hdr(codec: DbcCodecEngine, gen: int, ts_ms: int = 100) -> tuple[int, bytes]:
    return _encode(codec, "KR_CELL_BULK_META", {
        "sweep_gen": gen,
        "total_frames": 44,
        "total_groups": 130,
        "valid_count": 130,
        "overall_status": 0,
        "afe_comm_status": 0,
        "sweep_complete": 1,
        "meta_resv": 0,
        "acq_ts_ms_lo": ts_ms & 0xFFFF,
        "cfg_crc8": 0,
    })


def _cell_slot(codec: DbcCodecEngine, mux: int, gen: int, mv0: int, mv1: int, mv2: int, v0=1, v1=1, v2=1) -> tuple[int, bytes]:
    return _encode(codec, "KR_CELL_BULK_DATA", {
        "mux_idx": mux,
        "gen_nibble": gen & 0x0F,
        "v0_valid": v0,
        "v1_valid": v1,
        "v2_valid": v2,
        "is_partial": 0,
        "cell_v_slot0_V": mv0 / 1000.0,
        "cell_v_slot1_V": mv1 / 1000.0,
        "cell_v_slot2_V": mv2 / 1000.0,
    })


def test_sweep_generation_isolation_and_drop_duplication_ooo() -> None:
    codec = DbcCodecEngine(REPO_ROOT / "protocol" / "krBMS.dbc")
    asm = SnapshotAssembler(codec, source_mode=SourceMode.LIVE)

    # Start gen 1, only send mux 0 (incomplete), then interrupt with gen 2 -> drops counted, no mix
    cid, hdr1 = _cell_hdr(codec, gen=1)
    asm.ingest_raw(cid, 8, hdr1, 10.0)
    cid_d, d1 = _cell_slot(codec, 0, 1, 3500, 3500, 3500)
    asm.ingest_raw(cid_d, 8, d1, 12.0)
    assert not asm.snap.cell_sweep_complete

    # Mismatched gen 1 slot during gen 2 header must NOT corrupt gen 2
    cid, hdr2 = _cell_hdr(codec, gen=2)
    asm.ingest_raw(cid, 8, hdr2, 20.0)
    assert asm.snap.cell_sweep_drops == 43
    assert asm.snap.cell_sweep_partial
    asm.ingest_raw(cid_d, 8, d1, 21.0)  # stale gen=1 ignored

    # Send full 44 frames of gen 2 (with one OOO swapped pair)
    for m in range(44):
        idx = 2 if m == 1 else (1 if m == 2 else m)
        cid_d, d2 = _cell_slot(
            codec, idx, 2, 3800 + idx, 3801 + idx, 3802 + idx,
            v1=0 if idx == 43 else 1, v2=0 if idx == 43 else 1,
        )
        asm.ingest_raw(cid_d, 8, d2, 30.0 + m)
    assert asm.snap.cell_sweep_complete
    assert not asm.snap.cell_sweep_partial
    assert asm.snap.cell_sweep_gen == 2
    assert asm.snap.cell_sweep_out_of_order >= 1
    assert asm.snap.cell_mv[0] == 3800
    assert asm.snap.cell_mv[129] == 3800 + 43
    assert asm.snap.cell_valid[129]


def test_unavailable_signals_never_turn_into_zero() -> None:
    codec = DbcCodecEngine(REPO_ROOT / "protocol" / "krBMS.dbc")
    asm = SnapshotAssembler(codec, source_mode=SourceMode.LIVE)

    # Raw wire sentinel bytes: pack_v_sum=0xFFFF, pack_v_hv=0xFFFF, pack_curr=0x8000 (-32768), plaus_checked=0
    pkt = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x80, 0x00, 0x00])
    asm.ingest_raw(0x102, 8, pkt, 100.0)
    assert asm.snap.pack_v_sum_v is None
    assert asm.snap.pack_v_hv_v is None
    assert asm.snap.pack_curr_a is None
    assert asm.snap.plaus_ok is None


def test_producer_restart_and_staleness_handling() -> None:
    codec = DbcCodecEngine(REPO_ROOT / "protocol" / "krBMS.dbc")
    asm = SnapshotAssembler(codec, source_mode=SourceMode.LIVE)

    cid_hb, hb1 = _encode(codec, "KR_HEARTBEAT", {
        "proto_major": 1, "proto_minor": 0, "bms_state": 5, "alive_cnt": 10,
        "logical_ams_ok": 1, "hw_outputs_auth": 0, "phys_sdc_known": 0, "phys_sdc_closed": 0,
        "sim_mode": 0, "target_hw": 0, "producer_restarted": 0, "fault_latched": 0,
        "uptime_s": 50, "crc8": 0,
    })
    asm.ingest_raw(cid_hb, 8, hb1, 100.0)

    # Partial cell sweep before reset
    cid, hdr = _cell_hdr(codec, gen=3)
    asm.ingest_raw(cid, 8, hdr, 110.0)
    cid_s, s_raw = _cell_slot(codec, 0, 3, 3700, 3700, 3700)
    asm.ingest_raw(cid_s, 8, s_raw, 112.0)

    # Producer restarts (uptime goes back to 1)
    cid_hb, hb2 = _encode(codec, "KR_HEARTBEAT", {
        "proto_major": 1, "proto_minor": 0, "bms_state": 1, "alive_cnt": 1,
        "logical_ams_ok": 0, "hw_outputs_auth": 0, "phys_sdc_known": 0, "phys_sdc_closed": 0,
        "sim_mode": 0, "target_hw": 0, "producer_restarted": 1, "fault_latched": 0,
        "uptime_s": 1, "crc8": 0,
    })
    asm.ingest_raw(cid_hb, 8, hb2, 200.0)
    assert asm.snap.producer_restarted
    assert asm.snap.producer_restart_count == 1
    assert not asm.snap.cell_sweep_complete

    # Advance clock past 60 ms -> heartbeat becomes STALE
    asm.evaluate_staleness(900.0)
    assert 0x100 in asm.snap.stale_ids
    assert asm.snap.overall_quality == DataQuality.STALE
