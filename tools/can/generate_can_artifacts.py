#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Canonical generator and parity verifier for krBMS Classical CAN 2.0A artifacts."""

from __future__ import annotations

import argparse
import json
import pathlib
import sys
from typing import Any

ROOT = pathlib.Path(__file__).resolve().parents[2]
SPEC_PATH = ROOT / "protocol" / "krbms_can_spec.json"
GOLDEN_PATH = ROOT / "protocol" / "golden_vectors.json"
DBC_PATH = ROOT / "protocol" / "krBMS.dbc"
C_HEADER_PATH = ROOT / "firmware" / "include" / "kr_can_ids.h"
PY_SPEC_PATH = ROOT / "inspector" / "src" / "krbms_inspector" / "protocol" / "spec_constants.py"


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


def resolve_messages(spec: dict[str, Any]) -> list[dict[str, Any]]:
    by_name = {m["name"]: m for m in spec["messages"]}
    resolved: list[dict[str, Any]] = []
    for m in spec["messages"]:
        msg = dict(m)
        if "copy_signals_from" in msg:
            msg["signals"] = by_name[msg["copy_signals_from"]]["signals"]
        seen_bits: set[int] = set()
        for sig in msg["signals"]:
            for b in range(sig["start_bit"], sig["start_bit"] + sig["length"]):
                if b in seen_bits or b >= 64:
                    raise ValueError(f"Signal bit collision/overflow in {msg['name']}.{sig['name']} at bit {b}")
                seen_bits.add(b)
        resolved.append(msg)
    return resolved


def render_dbc(spec: dict[str, Any], messages: list[dict[str, Any]]) -> str:
    lines: list[str] = [
        'VERSION ""',
        "",
        "NS_ :",
        "\tNS_DESC_",
        "\tCM_",
        "\tBA_DEF_",
        "\tBA_",
        "\tVAL_",
        "\tCAT_DEF_",
        "\tCAT_",
        "\tFILTER",
        "\tBA_DEF_DEF_",
        "\tEV_DATA_",
        "\tENVVAR_DATA_",
        "\tSGTYPE_",
        "\tSGTYPE_VAL_",
        "\tBA_DEF_SGTYPE_",
        "\tBA_SGTYPE_",
        "\tSIG_TYPE_REF_",
        "\tVAL_TABLE_",
        "\tSIG_GROUP_",
        "\tSIG_VALTYPE_",
        "\tSIGTYPE_VALTYPE_",
        "\tBO_TX_BU_",
        "\tBA_DEF_REL_",
        "\tBA_REL_",
        "\tBA_DEF_DEF_REL_",
        "\tBU_SG_REL_",
        "\tBU_EV_REL_",
        "\tBU_BO_REL_",
        "\tSG_MUL_VAL_",
        "",
        "BS_:",
        "",
        "BU_: krBMS_Master VCU Inspector Logger",
        "",
    ]

    for msg in messages:
        lines.append(f"BO_ {msg['id']} {msg['name']}: {msg['dlc']} {msg['producer']}")
        for sig in msg["signals"]:
            sign_ch = "-" if sig["signed"] else "+"
            consumers = ",".join(msg["consumers"])
            lines.append(
                f" SG_ {sig['name']} : {sig['start_bit']}|{sig['length']}@1{sign_ch} "
                f"({sig['scale']},{sig['offset']}) [{sig['min']}|{sig['max']}] "
                f'"{sig["unit"]}"  {consumers}'
            )
        lines.append("")

    lines.extend(
        [
            'BA_DEF_  "BusType" STRING ;',
            'BA_DEF_ BO_  "GenMsgCycleTime" INT 0 65535;',
            'BA_DEF_ BO_  "VFrameFormat" ENUM  "StandardCAN","ExtendedCAN";',
            'BA_DEF_DEF_  "BusType" "CAN";',
            'BA_DEF_DEF_  "GenMsgCycleTime" 0;',
            'BA_DEF_DEF_  "VFrameFormat" "StandardCAN";',
            'BA_ "BusType" "CAN";',
        ]
    )
    for msg in messages:
        lines.append(f'CM_ BO_ {msg["id"]} "{msg["comment"]}";')
        lines.append(f'BA_ "GenMsgCycleTime" BO_ {msg["id"]} {msg["period_ms"]};')
        lines.append(f'BA_ "VFrameFormat" BO_ {msg["id"]} 0;')
    lines.append("")
    return "\n".join(lines)


def render_c_header(spec: dict[str, Any], messages: list[dict[str, Any]]) -> str:
    lines = [
        "// SPDX-License-Identifier: Apache-2.0",
        "// Copyright 2026 Türkay Kurtaran",
        "/**",
        " * @file kr_can_ids.h",
        " * @brief AUTO-GENERATED Classical CAN 2.0A identifiers & protocol constants.",
        " * Source of truth: protocol/krbms_can_spec.json (generated via tools/can/generate_can_artifacts.py).",
        " */",
        "",
        "#ifndef KR_CAN_IDS_H",
        "#define KR_CAN_IDS_H",
        "",
        f"#define KR_CAN_PROTO_MAJOR          ({spec['protocol_major']}U)",
        f"#define KR_CAN_PROTO_MINOR          ({spec['protocol_minor']}U)",
        f"#define KR_CAN_BITRATE_BPS          ({spec['bus']['bitrate_bps']}UL)",
        f"#define KR_CAN_MSG_COUNT            ({len(messages)}U)",
        "",
    ]
    for msg in messages:
        lines.append(f"#define KR_CAN_ID_{msg['name']:<24s} (0x{msg['id']:03X}U)")
        if msg["period_ms"] > 0:
            lines.append(f"#define KR_CAN_PERIOD_{msg['name']:<20s} ({msg['period_ms']}UL)")
    lines.extend(["", "#endif /* KR_CAN_IDS_H */", ""])
    return "\n".join(lines)


def render_py_constants(spec: dict[str, Any], messages: list[dict[str, Any]]) -> str:
    id_map = {msg["name"]: msg["id"] for msg in messages}
    period_map = {msg["id"]: msg["period_ms"] for msg in messages}
    timeout_map = {msg["id"]: msg["timeout_ms"] for msg in messages}
    return (
        "# SPDX-License-Identifier: Apache-2.0\n"
        "# Copyright 2026 Türkay Kurtaran\n"
        '"""AUTO-GENERATED Classical CAN 2.0A protocol constants from protocol/krbms_can_spec.json."""\n\n'
        f"PROTO_MAJOR: int = {spec['protocol_major']}\n"
        f"PROTO_MINOR: int = {spec['protocol_minor']}\n"
        f"BITRATE_BPS: int = {spec['bus']['bitrate_bps']}\n"
        f"MSG_IDS: dict[str, int] = {json.dumps(id_map, indent=4)}\n"
        f"MSG_PERIODS_MS: dict[int, int] = {repr(period_map)}\n"
        f"MSG_TIMEOUTS_MS: dict[int, int] = {repr(timeout_map)}\n"
    )


def verify_with_cantools_and_golden(dbc_text: str, expected_count: int) -> None:
    import cantools  # noqa: PLC0415

    db = cantools.database.load_string(dbc_text, database_format="dbc")
    if len(db.messages) != expected_count:
        raise RuntimeError(f"Expected {expected_count} DBC messages, got {len(db.messages)}")
    for msg in db.messages:
        if msg.is_extended_frame or msg.is_fd or msg.length != 8:
            raise RuntimeError(f"Non-Classical CAN frame in DBC: {msg.name}")

    # Verify independent golden vectors byte-for-byte
    golden = json.loads(GOLDEN_PATH.read_text(encoding="utf-8"))
    for vec in golden["vectors"]:
        can_id = int(vec["id"], 16)
        raw = bytes.fromhex(vec["hex"])
        assert len(raw) == vec["dlc"] == 8
        decoded = db.decode_message(can_id, raw, decode_choices=False)
        for sig_name, expected_val in vec["expected_signals"].items():
            actual = decoded[sig_name]
            if isinstance(expected_val, float):
                if abs(float(actual) - expected_val) > 1e-4:
                    raise AssertionError(
                        f"{vec['name']}.{sig_name}: expected {expected_val}, got {actual}"
                    )
            else:
                if int(actual) != int(expected_val):
                    raise AssertionError(
                        f"{vec['name']}.{sig_name}: expected {expected_val}, got {actual}"
                    )
        if "crc8" in decoded:
            calc_crc = crc8_sae_j1850(raw[:7])
            if calc_crc != int(decoded["crc8"]):
                raise AssertionError(
                    f"{vec['name']}: CRC mismatch wire={decoded['crc8']:02X} calc={calc_crc:02X}"
                )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true", help="Check artifacts without modifying files.")
    parser.add_argument("--skip-cantools", action="store_true", help="Skip cantools verification.")
    args = parser.parse_args()

    spec = json.loads(SPEC_PATH.read_text(encoding="utf-8"))
    messages = resolve_messages(spec)

    dbc_text = render_dbc(spec, messages)
    c_hdr_text = render_c_header(spec, messages)
    py_text = render_py_constants(spec, messages)

    if not args.skip_cantools:
        verify_with_cantools_and_golden(dbc_text, len(messages))

    outputs = [
        (DBC_PATH, dbc_text),
        (C_HEADER_PATH, c_hdr_text),
        (PY_SPEC_PATH, py_text),
    ]

    if args.check:
        for path, expected in outputs:
            if not path.exists() or path.read_text(encoding="utf-8") != expected:
                print(f"OUT OF SYNC: {path}", file=sys.stderr)
                return 1
        print(f"PARITY_OK: {len(messages)} CAN messages, DBC + C header + Python constants + golden vectors verified.")
        return 0

    for path, content in outputs:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content, encoding="utf-8", newline="\n")
    print(f"GENERATED_OK: {len(messages)} CAN messages -> DBC, {C_HEADER_PATH.name}, {PY_SPEC_PATH.name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
