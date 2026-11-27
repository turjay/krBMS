#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Controlled Mutation Testing Campaign for krBMS safety, protocol, and acquisition modules.

Applies one non-equivalent source mutation at a time inside a try/finally restore block,
verifies exact SHA-256 hash restoration after every mutant, builds only the targeted test
binaries in build/host-test, records KILLED / SURVIVED status, and never leaves mutated files behind.
"""

from __future__ import annotations

import hashlib
import pathlib
import subprocess
import sys
from dataclasses import dataclass

ROOT = pathlib.Path(__file__).resolve().parents[2]
BUILD_DIR = ROOT / "build" / "host-test"


@dataclass(frozen=True)
class Mutant:
    mutant_id: str
    rel_path: str
    category: str
    old: str
    new: str
    targets: tuple[str, ...]


MUTANTS: list[Mutant] = [
    Mutant(
        "MUT-01",
        "firmware/safety/kr_soa.c",
        "Boundary off-by-one (> vs >= on OV trip threshold)",
        "            if (mv > sc->cell_ov_trip_mv) {\n                if (!ov_hit) {\n                    out->ov_sg_idx = i;",
        "            if (mv >= sc->cell_ov_trip_mv) {\n                if (!ov_hit) {\n                    out->ov_sg_idx = i;",
        ("test_soa_and_safety_cfg", "test_safety_invariants"),
    ),
    Mutant(
        "MUT-02",
        "firmware/safety/kr_soa.c",
        "Polarity/validity bypass (force cell_v_obs_valid = true)",
        "    out->cell_v_obs_valid = (all_valid && (out->cell_freshness == KR_SOA_OK));",
        "    out->cell_v_obs_valid = true;",
        ("test_soa_and_safety_cfg", "test_safety_invariants"),
    ),
    Mutant(
        "MUT-03",
        "firmware/safety/kr_fault_mgr.c",
        "Unknown sample safety preservation bypassed (UNKNOWN clears recovery)",
        "    if (cond == KR_COND_UNKNOWN_INVALID) {\n        rec->clear_onset_valid = false;\n        return KR_OK;\n    }",
        "    if (false && (cond == KR_COND_UNKNOWN_INVALID)) {\n        rec->clear_onset_valid = false;\n        return KR_OK;\n    }",
        ("test_fault_mgr_and_events", "test_safety_invariants"),
    ),
    Mutant(
        "MUT-04",
        "firmware/safety/kr_fault_mgr.c",
        "Persistence comparison off-by-1ms (>= changed to >)",
        "        if ((persist_ms == 0U) || (elapsed >= (uint32_t)persist_ms)) {",
        "        if ((persist_ms == 0U) || (elapsed > (uint32_t)persist_ms)) {",
        ("test_fault_mgr_and_events", "test_fault_injection_and_timing"),
    ),
    Mutant(
        "MUT-05",
        "firmware/safety/kr_safety_sup.c",
        "Skip mandatory SDC interface shutdown request",
        "    (void)kr_sdc_if_set_request(g_sup.sm_out.logical_ams_in_permitted, NULL);",
        "    (void)g_sup.sm_out.logical_ams_in_permitted;",
        ("test_safety_supervisor", "test_safety_invariants"),
    ),
    Mutant(
        "MUT-06",
        "firmware/safety/kr_safety_sup.c",
        "Target output auth gate bypassed",
        "    g_sup.hw_outputs_authorized = (g_sup.cfg_valid && is_target && cfg_allows_outputs && hw_req);",
        "    g_sup.hw_outputs_authorized = (g_sup.cfg_valid && hw_req);",
        ("test_safety_supervisor", "test_safety_invariants"),
    ),
    Mutant(
        "MUT-07",
        "firmware/acquisition/kr_sensor_conv.c",
        "Accept uncalibrated NTC thermistor conversion",
        "    if (!calib->calibrated || (calib->ntc_pullup_rp_ohm == 0UL) || !raw->raw_valid || (raw->vref2_mv == 0U)) {",
        "    if ((calib->ntc_pullup_rp_ohm == 0UL) || !raw->raw_valid || (raw->vref2_mv == 0U)) {",
        ("test_calib_and_sensors", "test_configuration_boundaries"),
    ),
    Mutant(
        "MUT-08",
        "firmware/acquisition/kr_meas_val.c",
        "Disable cell redundancy plausibility cross-check",
        "    *consistent_out = (diff <= (int64_t)max_delta_uv);",
        "    *consistent_out = (diff >= 0LL);",
        ("test_meas_val", "test_fault_injection_and_timing"),
    ),
    Mutant(
        "MUT-09",
        "firmware/drivers/adi/kr_adi_proto.c",
        "Corrupt ADI PEC15 CRC polynomial",
        "            if ((in_bit ^ msb) != 0U) {\n                rem ^= KR_ADI_PEC15_POLY;\n            }",
        "            if ((in_bit ^ msb) != 0U) {\n                rem ^= (uint16_t)(KR_ADI_PEC15_POLY + 1U);\n            }",
        ("test_adi_proto", "test_fuzz_properties"),
    ),
    Mutant(
        "MUT-10",
        "firmware/services/kr_cfg.c",
        "Allow zero pack_v_plaus_tol_mv to disable plausibility",
        "        (s->pack_v_plaus_tol_mv == 0U) ||",
        "        (s->pack_v_plaus_tol_mv == 65535U) ||",
        ("test_cfg", "test_configuration_boundaries"),
    ),
    Mutant(
        "MUT-11",
        "firmware/services/kr_cfg.c",
        "Allow verified target safety limits under TARGET_HW_UNVERIFIED origin",
        "        if (s->limits_source_synthetic ||\n            (bundle->hw.origin != KR_CFG_ORIGIN_TARGET_HW_VERIFIED)) {",
        "        if (s->limits_source_synthetic ||\n            (bundle->hw.origin == KR_CFG_ORIGIN_SIMULATION)) {",
        ("test_cfg", "test_configuration_boundaries", "test_safety_invariants"),
    ),
    Mutant(
        "MUT-12",
        "firmware/safety/kr_sys_mon.c",
        "Watchdog kick permits hung SafetySup execution token",
        "        summary_out->wdg_kick_permitted =\n            summary_out->all_mandatory_exec_healthy &&",
        "        summary_out->wdg_kick_permitted =\n            true &&",
        ("test_sys_mon_and_diag_log", "test_safety_invariants"),
    ),
    Mutant(
        "MUT-13",
        "firmware/safety/kr_sys_mon.c",
        "Suppress deadline miss & overrun detection",
        "        if (kr_time_is_deadline_reached(end_ms, deadline_ms) || (missed_activations > 0UL)) {",
        "        if (false && (kr_time_is_deadline_reached(end_ms, deadline_ms) || (missed_activations > 0UL))) {",
        ("test_sys_mon_and_diag_log", "test_fault_injection_and_timing"),
    ),
    Mutant(
        "MUT-14",
        "firmware/safety/kr_sdc_if.c",
        "Allow logical AMS OK request after SW latch active",
        "    if (!g_sdc_if.state.hw_cfg_valid ||\n        g_sdc_if.state.fault_latch_sw_active ||",
        "    if (!g_sdc_if.state.hw_cfg_valid ||\n        false ||",
        ("test_platform_safety", "test_safety_invariants"),
    ),
    Mutant(
        "MUT-15",
        "firmware/control/kr_balancing.c",
        "Relax per-IC concurrent balancing cap (>= to >)",
        "            if ((g_bal.cfg.max_concurrent_per_ic > 0U) &&\n                (ic_counts[d] >= g_bal.cfg.max_concurrent_per_ic)) {",
        "            if ((g_bal.cfg.max_concurrent_per_ic > 0U) &&\n                (ic_counts[d] > g_bal.cfg.max_concurrent_per_ic)) {",
        ("test_balancing", "test_ctrl_integration", "test_safety_invariants"),
    ),
    Mutant(
        "MUT-16",
        "firmware/can/kr_can_codec.c",
        "Accept CAN 0x100 RX frame with bad CRC8",
        "            if ((frame->std_id == KR_CAN_ID_KR_HEARTBEAT) &&\n                (kr_can_crc8_j1850(frame->data, 7U) != frame->data[7])) {\n                return KR_CAN_RX_ERR_CRC_MISMATCH;",
        "            if ((frame->std_id == KR_CAN_ID_KR_HEARTBEAT) &&\n                (kr_can_crc8_j1850(frame->data, 7U) != frame->data[7])) {\n                return KR_CAN_RX_OK_READONLY_IGNORED;",
        ("test_can_codec", "test_fuzz_properties"),
    ),
    Mutant(
        "MUT-17",
        "firmware/can/kr_can_codec.c",
        "Coerce unavailable pack current to 0 A instead of invalid sentinel",
        "    int16_t curr_da = KR_CAN_INV_I16;",
        "    int16_t curr_da = 0;",
        ("test_can_codec", "test_safety_invariants"),
    ),
    Mutant(
        "MUT-18",
        "firmware/acquisition/kr_afe_acq.c",
        "Allow balancing request execution without target HW verification",
        "        if (g_acq.is_target_hw || !g_acq.sim_allow_emulated_bal) {",
        "        if (false && (g_acq.is_target_hw || !g_acq.sim_allow_emulated_bal)) {",
        ("test_afe_acq_pipeline", "test_safety_invariants"),
    ),
]


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def run_cmd(cmd: list[str]) -> tuple[int, str]:
    proc = subprocess.run(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    return proc.returncode, proc.stdout


def main() -> int:
    if not BUILD_DIR.exists():
        print("Missing build/host-test; configure & build HostTest first.", file=sys.stderr)
        return 2

    originals: dict[pathlib.Path, tuple[bytes, str]] = {}
    for m in MUTANTS:
        p = ROOT / m.rel_path
        if p not in originals:
            raw = p.read_bytes()
            originals[p] = (raw, sha256_bytes(raw))
        text = originals[p][0].decode("utf-8")
        cnt = text.count(m.old)
        if cnt != 1:
            print(f"INVALID MUTANT {m.mutant_id}: expected 1 occurrence in {m.rel_path}, found {cnt}", file=sys.stderr)
            return 2

    killed = 0
    survived = 0
    for m in MUTANTS:
        p = ROOT / m.rel_path
        orig_bytes, orig_sha = originals[p]
        orig_text = orig_bytes.decode("utf-8")
        mutated_text = orig_text.replace(m.old, m.new, 1)
        status = "ERROR"
        detector = "-"
        try:
            p.write_bytes(mutated_text.encode("utf-8"))
            b_rc, b_out = run_cmd(["cmake", "--build", "--preset", "HostTest", "--target", *m.targets])
            if b_rc != 0:
                status = "BUILD_FAIL"
                detector = "compile"
            else:
                detected_by: list[str] = []
                for t in m.targets:
                    exe = BUILD_DIR / f"{t}.exe"
                    if not exe.exists():
                        exe = BUILD_DIR / t
                    t_rc, _ = run_cmd([str(exe)])
                    if t_rc != 0:
                        detected_by.append(t)
                if detected_by:
                    status = "KILLED"
                    detector = ",".join(detected_by)
                    killed += 1
                else:
                    status = "SURVIVED"
                    survived += 1
        finally:
            p.write_bytes(orig_bytes)
            assert sha256_bytes(p.read_bytes()) == orig_sha, f"SHA mismatch restoring {m.rel_path}"

        print(f"{m.mutant_id:<7} | {status:<8} | {m.rel_path:<36} | {detector:<42} | {m.category}")

    # Rebuild clean unmutated targets so build/host-test matches original sources
    all_targets = sorted({t for m in MUTANTS for t in m.targets})
    b_rc, _ = run_cmd(["cmake", "--build", "--preset", "HostTest", "--target", *all_targets])
    if b_rc != 0:
        print("Clean rebuild failed after mutation restoration!", file=sys.stderr)
        return 1

    print("-" * 120)
    print(f"MUTATION_SUMMARY: total={len(MUTANTS)} killed={killed} survived={survived} score={100.0 * killed / len(MUTANTS):.1f}%")
    for p, (_, sha) in originals.items():
        if sha256_bytes(p.read_bytes()) != sha:
            print(f"HASH MISMATCH ON {p}", file=sys.stderr)
            return 1
    print("RESTORE_VERIFIED: All mutated files restored to exact pre-run SHA-256 hashes.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
