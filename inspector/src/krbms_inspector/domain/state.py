# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Explicit data-quality, provenance & immutable domain snapshot dataclasses."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class SourceMode(str, Enum):
    DISCONNECTED = "DISCONNECTED"
    SIMULATION = "SIMULATION"
    REPLAY = "REPLAY"
    LIVE = "LIVE"


class DataQuality(str, Enum):
    FRESH = "FRESH"
    STALE = "STALE"
    INVALID = "INVALID"
    UNAVAILABLE = "UNAVAILABLE"
    SIMULATED = "SIMULATED"
    PARTIAL_GENERATION = "PARTIAL_GENERATION"
    UNSUPPORTED_PROTOCOL = "UNSUPPORTED_PROTOCOL"
    DISCONNECTED = "DISCONNECTED"


BMS_STATE_NAMES = {
    0: "BOOT",
    1: "INITIALIZATION",
    2: "SELF_TEST",
    3: "IDLE",
    4: "STANDBY",
    5: "MONITORING",
    6: "CHARGING",
    7: "FAULT_LATCHED",
    8: "SHUTDOWN",
}

OPLIM_STATE_NAMES = {
    0: "UNINITIALIZED",
    1: "UNAVAILABLE",
    2: "INVALID_INPUT",
    3: "STALE_INPUT",
    4: "INHIBITED",
    5: "VALID_DEGRADED_EST",
    6: "VALID_FULL",
}

BAL_STATE_NAMES = {
    0: "DISABLED",
    1: "UNAVAILABLE",
    2: "IDLE",
    3: "ELIGIBILITY_CHECK",
    4: "REQUEST_PENDING",
    5: "SIMULATED_ACTIVE",
    6: "READBACK_PENDING",
    7: "INHIBITED",
    8: "FAULTED",
}

EST_STATE_NAMES = {
    0: "UNINIT",
    1: "INIT",
    2: "VALID",
    3: "DEGRADED",
    4: "DIVERGED",
    5: "UNAVAILABLE",
}


@dataclass
class FaultEventRecord:
    rx_time_ms: float
    fault_id: int
    fault_name: str
    event_type: int
    severity: int
    channel_or_dev: int
    meas_value: int
    bms_state: int
    meas_status: int
    seq_lsb: int


@dataclass
class CanTraceEntry:
    rx_time_ms: float
    can_id: int
    dlc: int
    raw_hex: str
    msg_name: str
    status: str
    summary: str


@dataclass
class BatterySnapshot:
    source_mode: SourceMode = SourceMode.DISCONNECTED
    connected: bool = False
    rx_time_ms: float = 0.0
    protocol_supported: bool = True
    proto_major: int | None = None
    proto_minor: int | None = None
    producer_restarted: bool = False
    producer_restart_count: int = 0

    # Heartbeat & Build Identity
    bms_state: int | None = None
    alive_cnt: int | None = None
    uptime_s: int | None = None
    fw_version: str = "UNAVAILABLE"
    cfg_origin: int | None = None
    is_target_hw: bool | None = None
    calibrated: bool | None = None
    hw_outputs_auth: bool = False
    phys_sdc_known: bool = False
    phys_sdc_closed: bool = False
    logical_ams_ok: bool | None = None
    sdc_sw_latch: bool = False
    ext_latch_active: bool = False
    cfg_crc16: int | None = None

    # Pack Electrical
    pack_v_sum_v: float | None = None
    pack_v_hv_v: float | None = None
    pack_v_diff_v: float | None = None
    pack_curr_a: float | None = None
    plaus_ok: bool | None = None
    plaus_checked: bool = False
    oc_hw_alert: bool = False
    cum_net_charge_ah: float | None = None
    cum_abs_throughput_ah: float | None = None

    # Cell & Temp Stats
    min_cell_v: float | None = None
    max_cell_v: float | None = None
    avg_cell_v: float | None = None
    min_cell_sg: int | None = None
    max_cell_sg: int | None = None
    min_temp_c: float | None = None
    max_temp_c: float | None = None
    avg_temp_c: float | None = None
    min_temp_idx: int | None = None
    max_temp_idx: int | None = None

    # Estimation & Limits
    soc_pct: float | None = None
    soc_valid: bool = False
    soh_cap_pct: float | None = None
    soh_res_pct: float | None = None
    soh_valid: bool = False
    soh_cap_valid: bool = False
    soh_res_valid: bool = False
    est_r0_mohm: float | None = None
    soc_conf_pct: int | None = None
    est_state: int | None = None
    model_id: int | None = None
    est_prov: int | None = None
    dcl_a: float | None = None
    ccl_a: float | None = None
    oplim_state: int | None = None
    oplim_valid: bool = False
    oplim_prov: int | None = None
    dcl_inhib: bool = False
    ccl_inhib: bool = False
    dcl_reason: int | None = None
    ccl_reason: int | None = None
    dcl_lim_ch: int | None = None

    # Safety & Balancing
    active_fault_mask_lo: int = 0
    latched_fault_mask_lo: int = 0
    first_crit_fault: int = 0
    crit_event_cnt: int = 0
    bal_state: int | None = None
    bal_prov: int | None = None
    bal_hw_auth: bool = False
    bal_obs_known: bool = False
    bal_active: bool = False
    bal_mute_active: bool = False
    bal_readback_mismatch: bool = False
    bal_unintended_active: bool = False
    bal_state_unverifiable: bool = False
    bal_cmd_rejected: bool = False
    bal_not_achieved: bool = False
    bal_obs_unavailable: bool = False
    bal_inhibit_reason: int | None = None
    bal_req_cnt: int | None = None
    bal_obs_cnt: int | None = None
    bal_req_mask: list[bool] = field(default_factory=lambda: [False] * 130)
    bal_obs_mask: list[bool] = field(default_factory=lambda: [False] * 130)

    # Diagnostics & isoSPI
    afe_valid_cnt: int | None = None
    port_a_ok: bool | None = None
    port_b_ok: bool | None = None
    redundant_ring: bool | None = None
    can_bus_off: bool = False
    can_err_passive: bool = False
    can_tec: int | None = None
    can_rec: int | None = None
    tx_ovf_cnt: int = 0
    rx_ovf_cnt: int = 0

    # Bulk 130-group & Temp Channels
    cell_mv: list[int | None] = field(default_factory=lambda: [None] * 130)
    cell_valid: list[bool] = field(default_factory=lambda: [False] * 130)
    cell_sweep_gen: int | None = None
    cell_sweep_complete: bool = False
    cell_sweep_frames_rx: int = 0
    cell_sweep_partial: bool = False
    cell_sweep_drops: int = 0
    cell_sweep_duplicates: int = 0
    cell_sweep_out_of_order: int = 0

    active_temp_count: int = 0
    temp_c: list[float | None] = field(default_factory=lambda: [None] * 160)
    temp_valid: list[bool] = field(default_factory=lambda: [False] * 160)
    temp_sweep_gen: int | None = None
    temp_sweep_complete: bool = False

    # Segment summary
    seg_min_mv: list[int | None] = field(default_factory=lambda: [None] * 5)
    seg_max_mv: list[int | None] = field(default_factory=lambda: [None] * 5)
    seg_min_temp_c: list[int | None] = field(default_factory=lambda: [None] * 5)
    seg_max_temp_c: list[int | None] = field(default_factory=lambda: [None] * 5)
    seg_valid_cells: list[int] = field(default_factory=lambda: [0] * 5)

    # Per-message freshness timestamps (rx_time_ms)
    last_msg_rx_ms: dict[int, float] = field(default_factory=dict)
    stale_ids: set[int] = field(default_factory=set)
    bad_frame_count: int = 0
    unsupported_id_count: int = 0
    total_rx_frames: int = 0
    overall_quality: DataQuality = DataQuality.DISCONNECTED
