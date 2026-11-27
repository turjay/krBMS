# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""CSV exporters with explicit units, provenance, and safe error handling."""

from __future__ import annotations

import csv
from pathlib import Path

from ..domain.state import (
    BAL_STATE_NAMES,
    BMS_STATE_NAMES,
    EST_STATE_NAMES,
    OPLIM_STATE_NAMES,
    BatterySnapshot,
    FaultEventRecord,
)


def _fmt(val: object, fmt: str = "") -> str:
    if val is None:
        return "UNAVAILABLE"
    if fmt:
        return format(val, fmt)
    return str(val)


def export_summary_csv(path: str | Path, snap: BatterySnapshot) -> Path:
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["parameter", "value", "unit", "source_mode", "quality"])
        q = snap.overall_quality.value
        m = snap.source_mode.value
        rows = [
            ("bms_state", BMS_STATE_NAMES.get(-1 if snap.bms_state is None else snap.bms_state, "UNAVAILABLE"), "enum", m, q),
            ("fw_version", snap.fw_version, "semver", m, q),
            ("uptime_s", _fmt(snap.uptime_s), "s", m, q),
            ("pack_v_sum", _fmt(snap.pack_v_sum_v, ".2f"), "V", m, q),
            ("pack_v_hv", _fmt(snap.pack_v_hv_v, ".2f"), "V", m, q),
            ("pack_v_diff", _fmt(snap.pack_v_diff_v, ".2f"), "V", m, q),
            ("pack_current", _fmt(snap.pack_curr_a, ".2f"), "A", m, q),
            ("min_cell_v", _fmt(snap.min_cell_v, ".3f"), "V", m, q),
            ("max_cell_v", _fmt(snap.max_cell_v, ".3f"), "V", m, q),
            ("avg_cell_v", _fmt(snap.avg_cell_v, ".3f"), "V", m, q),
            ("min_temp_c", _fmt(snap.min_temp_c, ".1f"), "degC", m, q),
            ("max_temp_c", _fmt(snap.max_temp_c, ".1f"), "degC", m, q),
            ("soc_pct", _fmt(snap.soc_pct, ".2f"), "%", m, q),
            ("soh_cap_pct", _fmt(snap.soh_cap_pct, ".1f"), "%", m, q),
            ("soh_res_pct", _fmt(snap.soh_res_pct, ".1f"), "%", m, q),
            ("est_state", EST_STATE_NAMES.get(-1 if snap.est_state is None else snap.est_state, "UNAVAILABLE"), "enum", m, q),
            ("dcl_a", _fmt(snap.dcl_a, ".1f"), "A", m, q),
            ("ccl_a", _fmt(snap.ccl_a, ".1f"), "A", m, q),
            ("oplim_state", OPLIM_STATE_NAMES.get(-1 if snap.oplim_state is None else snap.oplim_state, "UNAVAILABLE"), "enum", m, q),
            ("bal_state", BAL_STATE_NAMES.get(-1 if snap.bal_state is None else snap.bal_state, "UNAVAILABLE"), "enum", m, q),
            ("active_fault_mask_lo", f"0x{snap.active_fault_mask_lo:08X}", "bitmask", m, q),
            ("latched_fault_mask_lo", f"0x{snap.latched_fault_mask_lo:08X}", "bitmask", m, q),
        ]
        w.writerows(rows)
    return out


def export_cells_csv(path: str | Path, snap: BatterySnapshot) -> Path:
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["sg_idx", "segment", "local_cell", "voltage_mV", "valid", "bal_requested", "bal_observed", "sweep_gen", "source_mode"])
        for sg in range(130):
            seg = sg // 26
            loc = sg % 26
            mv = snap.cell_mv[sg]
            w.writerow([
                sg,
                seg,
                loc,
                "" if mv is None else mv,
                int(snap.cell_valid[sg]),
                int(snap.bal_req_mask[sg]),
                int(snap.bal_obs_mask[sg]),
                "" if snap.cell_sweep_gen is None else snap.cell_sweep_gen,
                snap.source_mode.value,
            ])
    return out


def export_faults_csv(path: str | Path, events: list[FaultEventRecord], source_mode: str) -> Path:
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["rx_time_ms", "fault_id", "fault_name", "event_type", "severity", "channel_or_dev", "meas_value", "bms_state", "meas_status", "seq_lsb", "source_mode"])
        for ev in events:
            w.writerow([
                f"{ev.rx_time_ms:.2f}",
                ev.fault_id,
                ev.fault_name,
                ev.event_type,
                ev.severity,
                ev.channel_or_dev,
                ev.meas_value,
                ev.bms_state,
                ev.meas_status,
                ev.seq_lsb,
                source_mode,
            ])
    return out
