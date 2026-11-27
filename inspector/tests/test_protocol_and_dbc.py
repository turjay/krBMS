# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Protocol, DBC parity, golden vectors, and negative CAN frame tests."""

from __future__ import annotations

import json
from pathlib import Path

from krbms_inspector.protocol.dbc_codec import DbcCodecEngine

REPO_ROOT = Path(__file__).resolve().parents[2]


def test_dbc_loads_24_classical_messages() -> None:
    codec = DbcCodecEngine(REPO_ROOT / "protocol" / "krBMS.dbc")
    assert codec.message_count == 24
    for msg in codec.db.messages:
        assert not msg.is_extended_frame
        assert msg.length == 8
        assert not msg.is_fd


def test_golden_vectors_match_dbc_codec() -> None:
    codec = DbcCodecEngine(REPO_ROOT / "protocol" / "krBMS.dbc")
    vectors = json.loads((REPO_ROOT / "protocol" / "golden_vectors.json").read_text(encoding="utf-8"))["vectors"]
    assert len(vectors) >= 28
    seen_ids = {int(str(vec["id"]), 0) for vec in vectors}
    dbc_ids = {msg.frame_id for msg in codec.db.messages}
    assert dbc_ids.issubset(seen_ids), f"Missing CAN IDs in golden vectors: {sorted(dbc_ids - seen_ids)}"
    for vec in vectors:
        can_id = int(str(vec["id"]), 0)
        dlc = int(vec["dlc"])
        data = bytes.fromhex(vec["hex"])
        dec = codec.decode(can_id, dlc, data)
        assert dec.status == "OK", f"{vec['name']} failed: {dec}"
        for sig_name, expected in vec["expected_signals"].items():
            got = dec.signals[sig_name]
            if isinstance(expected, float):
                assert abs(float(got) - expected) <= 1e-3, f"{vec['name']}.{sig_name}: {got} != {expected}"
            else:
                assert int(got) == int(expected), f"{vec['name']}.{sig_name}: {got} != {expected}"


def test_negative_frames_rejected() -> None:
    codec = DbcCodecEngine(REPO_ROOT / "protocol" / "krBMS.dbc")
    vectors = json.loads((REPO_ROOT / "protocol" / "golden_vectors.json").read_text(encoding="utf-8"))["vectors"]
    hb = next(v for v in vectors if int(str(v["id"]), 0) == 0x100)
    raw = bytes.fromhex(hb["hex"])

    assert codec.decode(0x100, 7, raw[:7]).status == "BAD_DLC"
    assert codec.decode(0x7FE, 8, raw).status == "UNKNOWN_ID"

    bad_crc = bytearray(raw)
    bad_crc[7] ^= 0x55
    assert codec.decode(0x100, 8, bytes(bad_crc)).status == "CRC_ERR"

    # Unsupported major version (byte 0 -> proto_major=3) with valid CRC
    from krbms_inspector.protocol.dbc_codec import crc8_sae_j1850
    bad_ver = bytearray(raw)
    bad_ver[0] = 3
    bad_ver[7] = crc8_sae_j1850(bytes(bad_ver[:7]))
    assert codec.decode(0x100, 8, bytes(bad_ver)).status == "UNSUPPORTED_PROTO"
