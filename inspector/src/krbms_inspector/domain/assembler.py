# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Generation-coherent Classical CAN 2.0A snapshot assembler and staleness evaluator."""

from __future__ import annotations

from dataclasses import replace

from ..protocol.dbc_codec import DbcCodecEngine, DecodedFrame
from ..protocol.spec_constants import MSG_TIMEOUTS_MS
from .fault_catalog import FAULT_CATALOG
from .state import (
    BatterySnapshot,
    CanTraceEntry,
    DataQuality,
    FaultEventRecord,
    SourceMode,
)


class _PendingSweep:
    def __init__(self, expected_frames: int, gen: int) -> None:
        self.expected_frames = expected_frames
        self.gen = gen
        self.received_mux: set[int] = set()
        self.last_mux: int = -1
        self.values: dict[int, float | int | None] = {}
        self.valid: dict[int, bool] = {}


class SnapshotAssembler:
    """Builds coherent, staleness-checked BatterySnapshot views from raw Classical CAN frames."""

    def __init__(self, codec: DbcCodecEngine, source_mode: SourceMode = SourceMode.SIMULATION) -> None:
        self.codec = codec
        self.source_mode = source_mode
        self.snap = BatterySnapshot(source_mode=source_mode)
        self._cell_pending: _PendingSweep | None = None
        self._temp_pending: _PendingSweep | None = None
        self._bal_mask_pending_req: dict[int, int] = {}
        self._bal_mask_pending_obs: dict[int, int] = {}
        self._last_alive: int | None = None
        self._last_uptime_s: int | None = None
        self.fault_events: list[FaultEventRecord] = []

    def reset_for_mode(self, mode: SourceMode, connected: bool) -> None:
        self.source_mode = mode
        self.snap = BatterySnapshot(
            source_mode=mode,
            connected=connected,
            overall_quality=DataQuality.DISCONNECTED if not connected else DataQuality.UNAVAILABLE,
        )
        self._cell_pending = None
        self._temp_pending = None
        self._bal_mask_pending_req.clear()
        self._bal_mask_pending_obs.clear()
        self._last_alive = None
        self._last_uptime_s = None
        self.fault_events.clear()

    def _handle_producer_restart(self) -> None:
        self.snap.producer_restarted = True
        self.snap.producer_restart_count += 1
        # Invalidate partially assembled multi-frame sweeps so old/new gens never mix
        self._cell_pending = None
        self._temp_pending = None
        self._bal_mask_pending_req.clear()
        self._bal_mask_pending_obs.clear()
        self.snap.cell_sweep_complete = False
        self.snap.temp_sweep_complete = False

    def ingest_raw(
        self, can_id: int, dlc: int, data: bytes, rx_time_ms: float
    ) -> tuple[DecodedFrame, CanTraceEntry, FaultEventRecord | None]:
        dec = self.codec.decode(can_id, dlc, data)
        self.snap.connected = True
        self.snap.rx_time_ms = rx_time_ms
        self.snap.total_rx_frames += 1

        new_fault_evt: FaultEventRecord | None = None

        if dec.status == "UNKNOWN_ID":
            self.snap.unsupported_id_count += 1
            trace = CanTraceEntry(rx_time_ms, can_id, dlc, dec.raw_hex, dec.msg_name, dec.status, "Unsupported CAN ID")
            self.evaluate_staleness(rx_time_ms)
            return dec, trace, None

        if dec.status in ("BAD_DLC", "CRC_ERR", "DECODE_ERR"):
            self.snap.bad_frame_count += 1
            trace = CanTraceEntry(rx_time_ms, can_id, dlc, dec.raw_hex, dec.msg_name, dec.status, f"Rejected ({dec.status})")
            self.evaluate_staleness(rx_time_ms)
            return dec, trace, None

        if dec.status == "UNSUPPORTED_PROTO":
            self.snap.protocol_supported = False
            self.snap.proto_major = int(dec.signals.get("proto_major", 0))
            self.snap.proto_minor = int(dec.signals.get("proto_minor", 0))
            trace = CanTraceEntry(
                rx_time_ms,
                can_id,
                dlc,
                dec.raw_hex,
                dec.msg_name,
                dec.status,
                f"Incompatible protocol v{self.snap.proto_major}.{self.snap.proto_minor}",
            )
            self.evaluate_staleness(rx_time_ms)
            return dec, trace, None

        self.snap.last_msg_rx_ms[can_id] = rx_time_ms
        s = dec.signals

        if can_id == 0x100:
            self.snap.proto_major = int(s["proto_major"])
            self.snap.proto_minor = int(s["proto_minor"])
            self.snap.protocol_supported = True
            alive = int(s["alive_cnt"])
            up_s = int(s["uptime_s"])
            restarted_flag = bool(s["producer_restarted"])
            if (self._last_uptime_s is not None and up_s < self._last_uptime_s) or (
                self._last_alive is not None and restarted_flag and alive <= self._last_alive
            ):
                self._handle_producer_restart()
            else:
                self.snap.producer_restarted = restarted_flag
            self._last_alive = alive
            self._last_uptime_s = up_s
            self.snap.bms_state = int(s["bms_state"])
            self.snap.alive_cnt = alive
            self.snap.uptime_s = up_s
            self.snap.logical_ams_ok = bool(s["logical_ams_ok"])
            self.snap.hw_outputs_auth = bool(s["hw_outputs_auth"])
            self.snap.phys_sdc_known = bool(s["phys_sdc_known"])
            self.snap.phys_sdc_closed = bool(s["phys_sdc_closed"])

        elif can_id == 0x101:
            self.snap.active_fault_mask_lo = int(s["active_fault_mask_lo"])
            self.snap.latched_fault_mask_lo = int(s["latched_fault_mask_lo"])

        elif can_id == 0x102:
            raw_sum = int(round(float(s["pack_v_sum_V"]) * 10.0))
            raw_hv = int(round(float(s["pack_v_hv_V"]) * 10.0))
            raw_cur = int(round(float(s["pack_curr_A"]) * 10.0))
            self.snap.pack_v_sum_v = None if raw_sum >= 65535 else float(s["pack_v_sum_V"])
            self.snap.pack_v_hv_v = None if raw_hv >= 65535 else float(s["pack_v_hv_V"])
            self.snap.pack_curr_a = None if raw_cur <= -32768 else float(s["pack_curr_A"])
            self.snap.plaus_checked = bool(s["plaus_checked"])
            self.snap.plaus_ok = bool(s["plaus_ok"]) if self.snap.plaus_checked else None
            self.snap.oc_hw_alert = bool(s["oc_hw_alert"])

        elif can_id == 0x103:
            vmin = int(round(float(s["min_cell_V"]) * 1000.0))
            vmax = int(round(float(s["max_cell_V"]) * 1000.0))
            vavg = int(round(float(s["avg_cell_V"]) * 1000.0))
            self.snap.min_cell_v = None if vmin >= 65535 else float(s["min_cell_V"])
            self.snap.max_cell_v = None if vmax >= 65535 else float(s["max_cell_V"])
            self.snap.avg_cell_v = None if vavg >= 65535 else float(s["avg_cell_V"])
            self.snap.min_cell_sg = None if int(s["min_cell_sg"]) >= 255 else int(s["min_cell_sg"])
            self.snap.max_cell_sg = None if int(s["max_cell_sg"]) >= 255 else int(s["max_cell_sg"])

        elif can_id == 0x104:
            tmin = int(round(float(s["min_temp_C"]) * 10.0))
            tmax = int(round(float(s["max_temp_C"]) * 10.0))
            tavg = int(round(float(s["avg_temp_C"]) * 10.0))
            self.snap.min_temp_c = None if tmin <= -32768 else float(s["min_temp_C"])
            self.snap.max_temp_c = None if tmax <= -32768 else float(s["max_temp_C"])
            self.snap.avg_temp_c = None if tavg <= -32768 else float(s["avg_temp_C"])
            self.snap.min_temp_idx = None if int(s["min_sensor_idx"]) >= 255 else int(s["min_sensor_idx"])
            self.snap.max_temp_idx = None if int(s["max_sensor_idx"]) >= 255 else int(s["max_sensor_idx"])

        elif can_id == 0x105:
            soc_r = int(round(float(s["soc_pct"]) * 100.0))
            cap_r = int(round(float(s["soh_cap_pct"]) * 2.0))
            res_r = int(round(float(s["soh_res_pct"]) * 2.0))
            r0_r = int(round(float(s["est_r0_mOhm"]) * 2.0))
            conf_r = int(s["soc_conf_pct"])
            self.snap.soc_valid = bool(s["soc_valid"])
            self.snap.soh_valid = bool(s["soh_valid"])
            self.snap.soh_cap_valid = bool(s["soh_cap_valid"])
            self.snap.soh_res_valid = bool(s["soh_res_valid"])
            self.snap.soc_pct = float(s["soc_pct"]) if (self.snap.soc_valid and soc_r < 65535) else None
            self.snap.soh_cap_pct = float(s["soh_cap_pct"]) if (self.snap.soh_cap_valid and cap_r < 255) else None
            self.snap.soh_res_pct = float(s["soh_res_pct"]) if (self.snap.soh_res_valid and res_r < 255) else None
            self.snap.est_r0_mohm = None if r0_r >= 255 else float(s["est_r0_mOhm"])
            self.snap.soc_conf_pct = None if conf_r >= 255 else conf_r
            self.snap.est_state = int(s["est_state"])
            self.snap.model_id = int(s["model_id"])
            self.snap.est_prov = int(s["provenance"])

        elif can_id == 0x106:
            dcl_r = int(round(float(s["dcl_A"]) * 10.0))
            ccl_r = int(round(float(s["ccl_A"]) * 10.0))
            self.snap.oplim_valid = bool(s["oplim_valid"])
            self.snap.oplim_state = int(s["oplim_state"])
            self.snap.oplim_prov = int(s["oplim_prov"])
            self.snap.dcl_inhib = bool(s["dcl_inhib"])
            self.snap.dcl_reason = int(s["dcl_reason"])
            self.snap.ccl_reason = int(s["ccl_reason"])
            lim_ch = int(s["dcl_lim_ch"])
            self.snap.dcl_lim_ch = None if lim_ch >= 255 else lim_ch
            self.snap.dcl_a = float(s["dcl_A"]) if (self.snap.oplim_valid and dcl_r < 65535) else None
            self.snap.ccl_a = float(s["ccl_A"]) if (self.snap.oplim_valid and ccl_r < 65535) else None

        elif can_id == 0x107:
            diff_r = int(round(float(s["pack_v_diff_V"]) * 100.0))
            self.snap.bms_state = int(s["bms_state"])
            self.snap.logical_ams_ok = bool(s["logical_ams_ok"])
            self.snap.sdc_sw_latch = bool(s["sdc_sw_latch"])
            self.snap.phys_sdc_known = bool(s["phys_sdc_known"])
            self.snap.phys_sdc_closed = bool(s["phys_sdc_closed"])
            self.snap.ext_latch_active = bool(s["ext_latch_active"])
            self.snap.hw_outputs_auth = bool(s["hw_auth"])
            self.snap.pack_v_diff_v = None if diff_r <= -32768 else float(s["pack_v_diff_V"])
            self.snap.first_crit_fault = int(s["first_crit_fault"])
            self.snap.crit_event_cnt = int(s["crit_event_cnt"])
            self.snap.can_bus_off = bool(s["can_bus_off"])
            self.snap.can_err_passive = bool(s["can_err_passive"])
            self.snap.port_a_ok = bool(s["port_a_ok"])
            self.snap.port_b_ok = bool(s["port_b_ok"])
            self.snap.redundant_ring = bool(s["redundant_ring"])
            self.snap.ccl_inhib = bool(s["ccl_inhib"])

        elif can_id == 0x108:
            self.snap.bal_state = int(s["bal_state"])
            self.snap.bal_prov = int(s["bal_prov"])
            self.snap.bal_hw_auth = bool(s["bal_hw_auth"])
            self.snap.bal_obs_known = bool(s["obs_state_known"])
            self.snap.bal_inhibit_reason = int(s["inhibit_reason"])
            rc = int(s["req_channel_cnt"])
            oc = int(s["obs_channel_cnt"])
            self.snap.bal_req_cnt = None if rc >= 255 else rc
            self.snap.bal_obs_cnt = None if oc >= 255 else oc
            self.snap.bal_active = bool(s["bal_active"])
            self.snap.bal_mute_active = bool(s["mute_active"])
            self.snap.bal_readback_mismatch = bool(s["readback_mismatch"])
            self.snap.bal_unintended_active = bool(s["unintended_active"])
            self.snap.bal_state_unverifiable = bool(s["state_unverifiable"])
            self.snap.bal_cmd_rejected = bool(s["cmd_rejected"])
            self.snap.bal_not_achieved = bool(s["not_achieved"])
            self.snap.bal_obs_unavailable = bool(s["obs_unavailable"])

        elif can_id == 0x10A:
            net_mah = int(round(float(s["cum_net_charge_Ah"]) * 1000.0))
            abs_mah = int(round(float(s["cum_abs_throughput_Ah"]) * 1000.0))
            self.snap.cum_net_charge_ah = None if net_mah <= -2147483648 else float(s["cum_net_charge_Ah"])
            self.snap.cum_abs_throughput_ah = None if abs_mah >= 4294967295 else float(s["cum_abs_throughput_Ah"])

        elif can_id == 0x10B:
            self.snap.fw_version = f"{int(s['fw_major'])}.{int(s['fw_minor'])}.{int(s['fw_patch'])}"
            self.snap.afe_valid_cnt = int(s["afe_valid_cnt"])
            self.snap.tx_ovf_cnt = int(s["tx_ovf_cnt"])
            self.snap.rx_ovf_cnt = int(s["rx_ovf_cnt"])
            self.snap.can_tec = int(s["can_tec"])
            self.snap.can_rec = int(s["can_rec"])

        elif 0x120 <= can_id <= 0x124:
            seg = can_id - 0x120
            vmin = int(round(float(s["seg_min_V"]) * 1000.0))
            vmax = int(round(float(s["seg_max_V"]) * 1000.0))
            tmin = int(s["seg_min_temp_C"])
            tmax = int(s["seg_max_temp_C"])
            self.snap.seg_min_mv[seg] = None if vmin >= 65535 else vmin
            self.snap.seg_max_mv[seg] = None if vmax >= 65535 else vmax
            self.snap.seg_min_temp_c[seg] = None if tmin <= -128 else tmin
            self.snap.seg_max_temp_c[seg] = None if tmax <= -128 else tmax
            self.snap.seg_valid_cells[seg] = int(s["seg_valid_cells"])

        elif can_id == 0x200:
            gen = int(s["sweep_gen"]) & 0x0F
            tot_frames = int(s["total_frames"])
            if self._cell_pending is not None and len(self._cell_pending.received_mux) < self._cell_pending.expected_frames:
                self.snap.cell_sweep_drops += self._cell_pending.expected_frames - len(self._cell_pending.received_mux)
                self.snap.cell_sweep_partial = True
            self._cell_pending = _PendingSweep(tot_frames, gen)
            self.snap.cell_sweep_frames_rx = 0

        elif can_id == 0x201:
            mux = int(s["mux_idx"])
            gen_nib = int(s["gen_nibble"])
            if self._cell_pending is None or self._cell_pending.gen != gen_nib:
                # Ignore or start fresh cleanly ONLY from matching generation; never mix gens
                self.snap.cell_sweep_partial = True
            else:
                if mux in self._cell_pending.received_mux:
                    self.snap.cell_sweep_duplicates += 1
                elif mux < self._cell_pending.last_mux:
                    self.snap.cell_sweep_out_of_order += 1
                self._cell_pending.last_mux = mux
                self._cell_pending.received_mux.add(mux)
                self.snap.cell_sweep_frames_rx = len(self._cell_pending.received_mux)
                for k in range(3):
                    sg = mux * 3 + k
                    if sg < 130:
                        ok = bool(s[f"v{k}_valid"])
                        mv = int(round(float(s[f"cell_v_slot{k}_V"]) * 1000.0))
                        self._cell_pending.valid[sg] = ok and (mv < 65535)
                        self._cell_pending.values[sg] = mv if (ok and mv < 65535) else None
                if len(self._cell_pending.received_mux) == self._cell_pending.expected_frames:
                    for sg in range(130):
                        v_val = self._cell_pending.values.get(sg)
                        self.snap.cell_mv[sg] = int(v_val) if isinstance(v_val, (int, float)) else None
                        self.snap.cell_valid[sg] = bool(self._cell_pending.valid.get(sg, False))
                    self.snap.cell_sweep_gen = self._cell_pending.gen
                    self.snap.cell_sweep_complete = True
                    self.snap.cell_sweep_partial = False

        elif can_id == 0x202:
            mux = int(s["mask_mux_idx"])
            chunk = int(s["bitmap_chunk_48"])
            if mux < 3:
                self._bal_mask_pending_req[mux] = chunk
                if len(self._bal_mask_pending_req) == 3:
                    for m in range(3):
                        c = self._bal_mask_pending_req[m]
                        for b in range(48):
                            sg = m * 48 + b
                            if sg < 130:
                                self.snap.bal_req_mask[sg] = bool((c >> b) & 1)
            elif mux < 6:
                local = mux - 3
                self._bal_mask_pending_obs[local] = chunk
                if len(self._bal_mask_pending_obs) == 3:
                    for m in range(3):
                        c = self._bal_mask_pending_obs[m]
                        for b in range(48):
                            sg = m * 48 + b
                            if sg < 130:
                                self.snap.bal_obs_mask[sg] = bool((c >> b) & 1)

        elif can_id == 0x300:
            gen = int(s["sweep_gen"]) & 0x0F
            tot_frames = int(s["total_frames"])
            self.snap.active_temp_count = int(s["active_sensor_cnt"])
            self._temp_pending = _PendingSweep(tot_frames, gen)

        elif can_id == 0x301:
            mux = int(s["mux_idx"])
            gen_nib = int(s["gen_nibble"])
            if self._temp_pending is not None and self._temp_pending.gen == gen_nib:
                self._temp_pending.received_mux.add(mux)
                for k in range(3):
                    ch = mux * 3 + k
                    if ch < self.snap.active_temp_count and ch < 160:
                        ok = bool(s[f"t{k}_valid"])
                        raw_t = int(round(float(s[f"temp_slot{k}_C"]) * 10.0))
                        self._temp_pending.valid[ch] = ok and (raw_t > -32768)
                        self._temp_pending.values[ch] = float(s[f"temp_slot{k}_C"]) if (ok and raw_t > -32768) else None
                if len(self._temp_pending.received_mux) == self._temp_pending.expected_frames:
                    for ch in range(self.snap.active_temp_count):
                        t_val = self._temp_pending.values.get(ch)
                        self.snap.temp_c[ch] = float(t_val) if t_val is not None else None
                        self.snap.temp_valid[ch] = bool(self._temp_pending.valid.get(ch, False))
                    self.snap.temp_sweep_gen = self._temp_pending.gen
                    self.snap.temp_sweep_complete = True

        elif can_id == 0x600:
            fid = int(s["fault_id"])
            meta = FAULT_CATALOG.get(fid)
            fname = meta.name if meta else f"FAULT_{fid}"
            new_fault_evt = FaultEventRecord(
                rx_time_ms=rx_time_ms,
                fault_id=fid,
                fault_name=fname,
                event_type=int(s["event_type"]),
                severity=int(s["severity"]),
                channel_or_dev=int(s["channel_or_dev"]),
                meas_value=int(s["meas_value_i16"]),
                bms_state=int(s["bms_state"]),
                meas_status=int(s["meas_status"]),
                seq_lsb=int(s["event_seq_lsb"]),
            )
            self.fault_events.append(new_fault_evt)
            if len(self.fault_events) > 512:
                self.fault_events.pop(0)

        elif can_id == 0x601:
            self.snap.proto_major = int(s["proto_major"])
            self.snap.proto_minor = int(s["proto_minor"])
            self.snap.fw_version = f"{int(s['fw_major'])}.{int(s['fw_minor'])}.{int(s['fw_patch'])}"
            self.snap.cfg_origin = int(s["cfg_origin"])
            self.snap.is_target_hw = bool(s["is_target_hw"])
            self.snap.calibrated = bool(s["calibrated"])
            self.snap.cfg_crc16 = int(s["cfg_crc16_lo"])

        self.evaluate_staleness(rx_time_ms)
        summary = ", ".join(f"{k}={v}" for k, v in list(s.items())[:4])
        trace = CanTraceEntry(rx_time_ms, can_id, dlc, dec.raw_hex, dec.msg_name, dec.status, summary)
        return dec, trace, new_fault_evt

    def evaluate_staleness(self, now_ms: float) -> BatterySnapshot:
        if not self.snap.connected:
            self.snap.overall_quality = DataQuality.DISCONNECTED
            return self.snap
        stale: set[int] = set()
        for can_id, ts in self.snap.last_msg_rx_ms.items():
            to_ms = MSG_TIMEOUTS_MS.get(can_id, 0)
            if to_ms > 0 and (now_ms - ts) > float(to_ms):
                stale.add(can_id)
        self.snap.stale_ids = stale

        if not self.snap.protocol_supported:
            self.snap.overall_quality = DataQuality.UNSUPPORTED_PROTOCOL
        elif 0x100 in stale or 0x101 in stale or 0x102 in stale:
            self.snap.overall_quality = DataQuality.STALE
        elif self.snap.cell_sweep_partial:
            self.snap.overall_quality = DataQuality.PARTIAL_GENERATION
        elif self.source_mode == SourceMode.SIMULATION:
            self.snap.overall_quality = DataQuality.SIMULATED
        elif self.snap.min_cell_v is None and self.snap.pack_v_sum_v is None:
            self.snap.overall_quality = DataQuality.INVALID
        else:
            self.snap.overall_quality = DataQuality.FRESH
        return self.snap

    def snapshot_copy(self) -> BatterySnapshot:
        return replace(
            self.snap,
            bal_req_mask=list(self.snap.bal_req_mask),
            bal_obs_mask=list(self.snap.bal_obs_mask),
            cell_mv=list(self.snap.cell_mv),
            cell_valid=list(self.snap.cell_valid),
            temp_c=list(self.snap.temp_c),
            temp_valid=list(self.snap.temp_valid),
            seg_min_mv=list(self.snap.seg_min_mv),
            seg_max_mv=list(self.snap.seg_max_mv),
            seg_min_temp_c=list(self.snap.seg_min_temp_c),
            seg_max_temp_c=list(self.snap.seg_max_temp_c),
            seg_valid_cells=list(self.snap.seg_valid_cells),
            last_msg_rx_ms=dict(self.snap.last_msg_rx_ms),
            stale_ids=set(self.snap.stale_ids),
        )
