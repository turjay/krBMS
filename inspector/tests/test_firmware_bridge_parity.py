# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""End-to-end parity tests running real C11 kr_can_sil_bridge.exe into SnapshotAssembler."""

from __future__ import annotations

import json
import subprocess
from pathlib import Path

from krbms_inspector.domain.assembler import SnapshotAssembler
from krbms_inspector.domain.state import DataQuality, SourceMode
from krbms_inspector.protocol.dbc_codec import DbcCodecEngine
from krbms_inspector.transport.firmware_sim import default_bridge_executable


def _run_scenario(scenario: str, ticks: int = 40) -> tuple[SnapshotAssembler, int]:
    exe = default_bridge_executable()
    assert exe.is_file(), f"Missing bridge binary at {exe}"
    proc = subprocess.run([str(exe), scenario, "", str(ticks)], capture_output=True, text=True, check=True)
    codec = DbcCodecEngine()
    asm = SnapshotAssembler(codec, source_mode=SourceMode.SIMULATION)
    count = 0
    last_t = 0.0
    for line in proc.stdout.splitlines():
        if not line.strip().startswith("{"):
            continue
        rec = json.loads(line)
        last_t = float(rec["t_ms"])
        dec, _, _ = asm.ingest_raw(int(rec["id"]), int(rec["dlc"]), bytes.fromhex(rec["hex"]), last_t)
        assert dec.status == "OK", f"{scenario}: decode failure {dec}"
        count += 1
    return asm, count


def test_firmware_bridge_healthy_and_imbalance() -> None:
    asm, n = _run_scenario("healthy", ticks=60)
    assert n > 100
    assert asm.snap.cell_sweep_complete
    assert all(asm.snap.cell_valid[i] for i in range(130))
    assert asm.snap.active_temp_count > 0
    assert asm.snap.soc_valid and asm.snap.soc_pct is not None
    assert asm.snap.oplim_valid and asm.snap.dcl_a is not None
    assert not asm.snap.hw_outputs_auth
    assert asm.snap.overall_quality in (DataQuality.SIMULATED, DataQuality.FRESH)

    asm_imb, _ = _run_scenario("imbalance", ticks=50)
    assert asm_imb.snap.min_cell_v is not None and asm_imb.snap.max_cell_v is not None
    assert (asm_imb.snap.max_cell_v - asm_imb.snap.min_cell_v) >= 0.04


def test_firmware_bridge_fault_scenarios() -> None:
    asm_ov, _ = _run_scenario("ov", ticks=50)
    assert (asm_ov.snap.latched_fault_mask_lo & (1 << 1)) != 0
    assert asm_ov.snap.bms_state == 7  # FAULT_LATCHED

    asm_ot, _ = _run_scenario("ot", ticks=80)
    assert ((asm_ot.snap.latched_fault_mask_lo & (1 << 3)) != 0) or ((asm_ot.snap.latched_fault_mask_lo & (1 << 4)) != 0)

    asm_iso, _ = _run_scenario("isospi_break", ticks=60)
    assert (asm_iso.snap.latched_fault_mask_lo & (1 << 17)) != 0

    asm_unint, _ = _run_scenario("bal_unintended", ticks=60)
    assert (asm_unint.snap.latched_fault_mask_lo & (1 << 28)) != 0
    assert asm_unint.snap.bal_unintended_active

    asm_rst, _ = _run_scenario("restart", ticks=40)
    assert asm_rst.snap.producer_restart_count >= 1
