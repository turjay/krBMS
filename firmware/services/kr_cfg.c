// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_cfg.c
 * @brief 5-domain static configuration validation, 9-point AFE map check, and canonical CRC-32.
 */

#include "kr_cfg.h"
#include "kr_timebase.h"

#include <string.h>

static uint32_t crc32_update_byte(uint32_t crc, uint8_t byte) {
    uint32_t i;
    uint32_t c = crc ^ (uint32_t)byte;
    for (i = 0U; i < 8U; i++) {
        if ((c & 1UL) != 0UL) {
            c = (c >> 1U) ^ 0xEDB88320UL;
        } else {
            c >>= 1U;
        }
    }
    return c;
}

static uint32_t crc_u8(uint32_t crc, uint8_t v) {
    return crc32_update_byte(crc, v);
}

static uint32_t crc_bool(uint32_t crc, bool v) {
    return crc32_update_byte(crc, v ? 1U : 0U);
}

static uint32_t crc_u16(uint32_t crc, uint16_t v) {
    crc = crc_u8(crc, (uint8_t)(v & 0xFFU));
    crc = crc_u8(crc, (uint8_t)((v >> 8U) & 0xFFU));
    return crc;
}

static uint32_t crc_i16(uint32_t crc, int16_t v) {
    return crc_u16(crc, (uint16_t)v);
}

static uint32_t crc_u32(uint32_t crc, uint32_t v) {
    crc = crc_u8(crc, (uint8_t)(v & 0xFFUL));
    crc = crc_u8(crc, (uint8_t)((v >> 8U) & 0xFFUL));
    crc = crc_u8(crc, (uint8_t)((v >> 16U) & 0xFFUL));
    crc = crc_u8(crc, (uint8_t)((v >> 24U) & 0xFFUL));
    return crc;
}

static uint32_t crc_i32(uint32_t crc, int32_t v) {
    return crc_u32(crc, (uint32_t)v);
}

static uint32_t crc_f32(uint32_t crc, float32_t v) {
    uint32_t raw = 0U;
    memcpy(&raw, &v, sizeof(raw));
    return crc_u32(crc, raw);
}

static bool float32_is_finite_and_nonneg(float32_t v, bool allow_zero) {
    uint32_t raw = 0U;
    uint32_t exp_bits;
    uint32_t sign_bit;
    memcpy(&raw, &v, sizeof(raw));
    exp_bits = raw & 0x7F800000UL;
    sign_bit = raw & 0x80000000UL;
    if (exp_bits == 0x7F800000UL) {
        return false; /* NaN or +/-Inf */
    }
    if ((raw & 0x7FFFFFFFUL) == 0UL) {
        return allow_zero; /* +/-0.0f */
    }
    if (sign_bit != 0UL) {
        return false;
    }
    return true;
}

uint32_t kr_cfg_compute_crc32(const kr_cfg_bundle_t *bundle) {
    uint32_t crc = 0xFFFFFFFFUL;
    uint8_t i;
    uint8_t ch;
    uint16_t s;

    if (bundle == NULL) {
        return 0U;
    }

    /* Header (excluding crc32 field itself) */
    crc = crc_u16(crc, bundle->schema_major);
    crc = crc_u16(crc, bundle->schema_minor);
    crc = crc_u32(crc, bundle->config_id);

    /* Domain 1: Pack */
    crc = crc_u16(crc, bundle->pack.series_groups);
    crc = crc_u8(crc, bundle->pack.parallel_cells);
    crc = crc_u8(crc, bundle->pack.segment_count);
    crc = crc_u8(crc, bundle->pack.seg_series_groups);
    crc = crc_u16(crc, bundle->pack.physical_cells);
    crc = crc_u16(crc, bundle->pack.min_temp_monitored_cells);
    crc = crc_u16(crc, bundle->pack.cell_nom_mv);
    crc = crc_u16(crc, bundle->pack.cell_mfr_max_mv);
    crc = crc_u16(crc, bundle->pack.cell_mfr_min_mv);
    crc = crc_u32(crc, bundle->pack.pack_typ_cap_mah);

    /* Domain 2: Hardware & AFE map */
    crc = crc_u32(crc, (uint32_t)bundle->hw.origin);
    crc = crc_u16(crc, bundle->hw.board_rev_id);
    crc = crc_u8(crc, bundle->hw.afe_count);
    for (i = 0U; i < KR_AFE_COUNT_MAX; i++) {
        const kr_afe_dev_cfg_t *d = &bundle->hw.afe_map[i];
        crc = crc_u8(crc, d->device_id);
        crc = crc_u8(crc, d->chain_position);
        crc = crc_u8(crc, d->segment_index);
        crc = crc_u16(crc, d->expected_ic_type_id);
        crc = crc_u16(crc, d->active_channel_mask);
        crc = crc_u16(crc, d->unused_short_expected_mask);
        for (ch = 0U; ch < KR_AFE_CHANNELS_MAX; ch++) {
            crc = crc_i16(crc, d->local_to_global_sg[ch]);
        }
        crc = crc_u16(crc, d->balance_capable_mask);
        crc = crc_u8(crc, d->physical_temp_count);
    }
    crc = crc_u32(crc, (uint32_t)bundle->hw.curr_backend);
    crc = crc_bool(crc, bundle->hw.pack_monitor_fitted);
    crc = crc_u16(crc, bundle->hw.pack_monitor_variant_id);
    crc = crc_u16(crc, bundle->hw.temp_sensor_count);
    crc = crc_u16(crc, bundle->hw.temp_monitored_cell_count);
    for (s = 0U; s < KR_MAX_TEMP_SENSORS; s++) {
        crc = crc_u8(crc, bundle->hw.temp_seg_assignment[s]);
    }
    crc = crc_bool(crc, bundle->hw.sdc_ams_in_active_high);
    crc = crc_bool(crc, bundle->hw.sdc_hw_buffer_verified);
    crc = crc_bool(crc, bundle->hw.bal_hw_verified);

    /* Domain 3: Calibration */
    crc = crc_bool(crc, bundle->calib.calibrated);
    crc = crc_u32(crc, (uint32_t)bundle->calib.temp_method);
    crc = crc_u32(crc, bundle->calib.shunt_resistance_uohm);
    crc = crc_u8(crc, (uint8_t)bundle->calib.current_sign_mult);
    crc = crc_f32(crc, bundle->calib.analog_hall_sens_mv_per_a);
    crc = crc_f32(crc, bundle->calib.analog_hall_vref_mv);
    crc = crc_f32(crc, bundle->calib.hv_divider_gain);
    crc = crc_u32(crc, bundle->calib.ntc_r25_ohm);
    crc = crc_u32(crc, bundle->calib.ntc_pullup_rp_ohm);
    crc = crc_f32(crc, bundle->calib.ntc_beta_k);
    crc = crc_f32(crc, bundle->calib.meas_uncertainty_v_mv);
    crc = crc_f32(crc, bundle->calib.meas_uncertainty_t_c);

    /* Domain 4: Safety */
    crc = crc_bool(crc, bundle->safety.limits_verified_for_target_hw);
    crc = crc_bool(crc, bundle->safety.limits_source_synthetic);
    crc = crc_u16(crc, bundle->safety.cell_ov_trip_mv);
    crc = crc_u16(crc, bundle->safety.cell_ov_clear_mv);
    crc = crc_u16(crc, bundle->safety.cell_uv_trip_mv);
    crc = crc_u16(crc, bundle->safety.cell_uv_clear_mv);
    crc = crc_i16(crc, bundle->safety.cell_ot_discharge_ddegc);
    crc = crc_i16(crc, bundle->safety.cell_ot_discharge_clear_ddegc);
    crc = crc_i16(crc, bundle->safety.cell_ot_charge_ddegc);
    crc = crc_i16(crc, bundle->safety.cell_ot_charge_clear_ddegc);
    crc = crc_i16(crc, bundle->safety.cell_ut_charge_ddegc);
    crc = crc_i16(crc, bundle->safety.cell_ut_charge_clear_ddegc);
    crc = crc_i16(crc, bundle->safety.cell_ut_discharge_ddegc);
    crc = crc_i16(crc, bundle->safety.cell_ut_discharge_clear_ddegc);
    crc = crc_i32(crc, bundle->safety.pack_oc_discharge_ma);
    crc = crc_i32(crc, bundle->safety.pack_oc_discharge_clear_ma);
    crc = crc_i32(crc, bundle->safety.pack_oc_charge_ma);
    crc = crc_i32(crc, bundle->safety.pack_oc_charge_clear_ma);
    crc = crc_u16(crc, bundle->safety.ov_uv_oc_persist_ms);
    crc = crc_u16(crc, bundle->safety.ot_ut_persist_ms);
    crc = crc_u16(crc, bundle->safety.open_wire_persist_ms);
    crc = crc_u16(crc, bundle->safety.link_break_persist_ms);
    crc = crc_u16(crc, bundle->safety.meas_invalid_persist_ms);
    crc = crc_u16(crc, bundle->safety.comm_timeout_ms);
    crc = crc_u16(crc, bundle->safety.cell_v_freshness_ms);
    crc = crc_u16(crc, bundle->safety.temp_freshness_ms);
    crc = crc_u16(crc, bundle->safety.pack_vi_freshness_ms);
    crc = crc_u16(crc, bundle->safety.pack_v_plaus_tol_mv);
    crc = crc_u16(crc, bundle->safety.pack_v_max_skew_ms);
    crc = crc_u16(crc, bundle->safety.required_temp_sensors);

    /* Domain 5: Classical CAN 2.0A */
    crc = crc_u32(crc, bundle->can.bitrate_bps);
    crc = crc_bool(crc, bundle->can.classical_can_only);
    crc = crc_bool(crc, bundle->can.fd_frames_enabled);
    crc = crc_bool(crc, bundle->can.brs_enabled);
    crc = crc_u16(crc, bundle->can.protocol_version);
    crc = crc_u16(crc, bundle->can.critical_tx_period_ms);
    crc = crc_u16(crc, bundle->can.cell_sweep_period_ms);
    crc = crc_u16(crc, bundle->can.temp_sweep_period_ms);
    crc = crc_u16(crc, bundle->can.charger_rx_timeout_ms);

    return (crc ^ 0xFFFFFFFFUL);
}

kr_status_t kr_cfg_validate_afe_map(const kr_hw_cfg_t *hw_cfg, kr_afe_map_diag_t *diag) {
    kr_afe_map_diag_t local;
    uint8_t sg_seen[KR_PACK_SERIES_GROUPS];
    uint8_t ic_seen[KR_AFE_COUNT_MAX];
    uint8_t chain_seen[KR_AFE_COUNT_MAX];
    uint8_t seg_sg_count[KR_PACK_SEGMENTS];
    uint8_t i;
    uint8_t ch;
    uint16_t sg_idx;

    memset(&local, 0, sizeof(local));
    local.status = KR_OK;
    local.first_offending_sg = -1;
    local.first_offending_afe = -1;
    local.first_offending_ch = -1;

    if ((hw_cfg == NULL) || (hw_cfg->afe_count == 0U) || (hw_cfg->afe_count > KR_AFE_COUNT_MAX)) {
        local.status = KR_ERR_INVALID_CFG;
        if (diag != NULL) {
            *diag = local;
        }
        return local.status;
    }

    memset(sg_seen, 0, sizeof(sg_seen));
    memset(ic_seen, 0, sizeof(ic_seen));
    memset(chain_seen, 0, sizeof(chain_seen));
    memset(seg_sg_count, 0, sizeof(seg_sg_count));

    for (i = 0U; i < hw_cfg->afe_count; i++) {
        const kr_afe_dev_cfg_t *dev = &hw_cfg->afe_map[i];

        /* Check 1 & 2: Valid device ID, chain position, segment membership, non-zero IC type */
        if ((dev->device_id >= hw_cfg->afe_count) ||
            (dev->chain_position >= hw_cfg->afe_count) ||
            (dev->segment_index >= KR_PACK_SEGMENTS) ||
            (dev->expected_ic_type_id == 0U)) {
            local.out_of_range_count++;
            if (local.first_offending_afe < 0) {
                local.first_offending_afe = (int8_t)i;
            }
            continue;
        }

        /* Check 3: Unique device ID and unique chain position */
        if ((ic_seen[dev->device_id] != 0U) || (chain_seen[dev->chain_position] != 0U)) {
            local.out_of_range_count++;
            if (local.first_offending_afe < 0) {
                local.first_offending_afe = (int8_t)i;
            }
        }
        ic_seen[dev->device_id] = 1U;
        chain_seen[dev->chain_position] = 1U;

        /* Check 4: Non-empty active mask; balance mask subset; unused-short mask disjoint */
        if (dev->active_channel_mask == 0U) {
            local.mask_mismatch_count++;
            if (local.first_offending_afe < 0) {
                local.first_offending_afe = (int8_t)i;
            }
        }
        if ((dev->balance_capable_mask & (uint16_t)(~dev->active_channel_mask)) != 0U) {
            local.mask_mismatch_count++;
            if (local.first_offending_afe < 0) {
                local.first_offending_afe = (int8_t)i;
            }
        }
        if ((dev->unused_short_expected_mask & dev->active_channel_mask) != 0U) {
            local.mask_mismatch_count++;
            if (local.first_offending_afe < 0) {
                local.first_offending_afe = (int8_t)i;
            }
        }

        /* Check 5, 6, 7, 8: Per-channel mapping integrity and segment boundary */
        for (ch = 0U; ch < KR_AFE_CHANNELS_MAX; ch++) {
            const uint16_t bit = (uint16_t)(1U << ch);
            const bool mask_active = ((dev->active_channel_mask & bit) != 0U);
            const int16_t sg = dev->local_to_global_sg[ch];

            if (mask_active) {
                uint8_t expected_seg;
                local.active_channel_total++;
                if ((sg < 0) || (sg >= (int16_t)KR_PACK_SERIES_GROUPS)) {
                    local.out_of_range_count++;
                    if (local.first_offending_afe < 0) {
                        local.first_offending_afe = (int8_t)i;
                        local.first_offending_ch = (int8_t)ch;
                    }
                    continue;
                }
                sg_seen[(uint16_t)sg]++;
                if (sg_seen[(uint16_t)sg] > 1U) {
                    local.duplicate_sg_count++;
                    if (local.first_offending_sg < 0) {
                        local.first_offending_sg = sg;
                        local.first_offending_afe = (int8_t)i;
                        local.first_offending_ch = (int8_t)ch;
                    }
                }
                expected_seg = (uint8_t)((uint16_t)sg / KR_SEG_SERIES_GROUPS);
                if (expected_seg != dev->segment_index) {
                    local.segment_violation_count++;
                    if (local.first_offending_sg < 0) {
                        local.first_offending_sg = sg;
                        local.first_offending_afe = (int8_t)i;
                        local.first_offending_ch = (int8_t)ch;
                    }
                } else {
                    seg_sg_count[expected_seg]++;
                }
            } else {
                if (sg != -1) {
                    local.mask_mismatch_count++;
                    if (local.first_offending_afe < 0) {
                        local.first_offending_afe = (int8_t)i;
                        local.first_offending_ch = (int8_t)ch;
                    }
                }
            }
        }
    }

    /* Check 9: Complete coverage of all 130 global series groups and 26 per segment */
    for (sg_idx = 0U; sg_idx < KR_PACK_SERIES_GROUPS; sg_idx++) {
        if (sg_seen[sg_idx] == 0U) {
            local.missing_sg_count++;
            if (local.first_offending_sg < 0) {
                local.first_offending_sg = (int16_t)sg_idx;
            }
        }
    }

    for (i = 0U; i < KR_PACK_SEGMENTS; i++) {
        if (seg_sg_count[i] != KR_SEG_SERIES_GROUPS) {
            local.segment_violation_count++;
        }
    }

    if ((local.active_channel_total != KR_PACK_SERIES_GROUPS) ||
        (local.missing_sg_count != 0U) ||
        (local.duplicate_sg_count != 0U) ||
        (local.out_of_range_count != 0U) ||
        (local.mask_mismatch_count != 0U) ||
        (local.segment_violation_count != 0U)) {
        local.status = KR_ERR_INVALID_CFG;
    }

    if (diag != NULL) {
        *diag = local;
    }
    return local.status;
}

static bool validate_pack_domain(const kr_pack_cfg_t *p) {
    if ((p->series_groups != KR_PACK_SERIES_GROUPS) ||
        (p->parallel_cells != KR_PACK_PARALLEL_CELLS) ||
        (p->segment_count != KR_PACK_SEGMENTS) ||
        (p->seg_series_groups != KR_SEG_SERIES_GROUPS) ||
        (p->physical_cells != KR_PACK_PHYSICAL_CELLS) ||
        (p->min_temp_monitored_cells < KR_MIN_MONITORED_TEMP_CELLS)) {
        return false;
    }
    if ((p->cell_mfr_min_mv == 0U) ||
        (p->cell_mfr_min_mv >= p->cell_nom_mv) ||
        (p->cell_nom_mv >= p->cell_mfr_max_mv) ||
        (p->pack_typ_cap_mah == 0U)) {
        return false;
    }
    return true;
}

static bool validate_can_domain(const kr_can_cfg_t *c) {
    /* Enforce Classical CAN 2.0A invariant: Exclusively Classical CAN 2.0A at 500 kbit/s */
    if ((c->bitrate_bps != 500000UL) ||
        (!c->classical_can_only) ||
        (c->fd_frames_enabled) ||
        (c->brs_enabled) ||
        (c->protocol_version == 0U)) {
        return false;
    }
    if ((kr_time_validate_interval_ms(c->critical_tx_period_ms) != KR_OK) ||
        (kr_time_validate_interval_ms(c->cell_sweep_period_ms) != KR_OK) ||
        (kr_time_validate_interval_ms(c->temp_sweep_period_ms) != KR_OK) ||
        (kr_time_validate_interval_ms(c->charger_rx_timeout_ms) != KR_OK)) {
        return false;
    }
    return true;
}

static bool validate_safety_domain(const kr_cfg_bundle_t *bundle) {
    const kr_safety_cfg_t *s = &bundle->safety;

    /* Cell V trip/hysteresis & charge/discharge direction bounds */
    if ((s->cell_ov_trip_mv == 0U) ||
        (s->cell_ov_clear_mv >= s->cell_ov_trip_mv) ||
        (s->cell_uv_trip_mv >= s->cell_uv_clear_mv) ||
        (s->cell_uv_clear_mv >= s->cell_ov_clear_mv)) {
        return false;
    }

    /* Thermal discharge and charge windows + hysteresis */
    if ((s->cell_ot_discharge_clear_ddegc >= s->cell_ot_discharge_ddegc) ||
        (s->cell_ot_charge_clear_ddegc >= s->cell_ot_charge_ddegc) ||
        (s->cell_ut_charge_ddegc >= s->cell_ut_charge_clear_ddegc) ||
        (s->cell_ut_charge_clear_ddegc >= s->cell_ot_charge_clear_ddegc) ||
        (s->cell_ut_discharge_ddegc >= s->cell_ut_discharge_clear_ddegc) ||
        (s->cell_ut_discharge_clear_ddegc >= s->cell_ot_discharge_clear_ddegc)) {
        return false;
    }

    /* Current limits & hysteresis per pack current sign convention (+ discharge, - charge) */
    if ((s->pack_oc_discharge_ma <= 0L) ||
        (s->pack_oc_discharge_clear_ma <= 0L) ||
        (s->pack_oc_discharge_clear_ma >= s->pack_oc_discharge_ma) ||
        (s->pack_oc_charge_ma >= 0L) ||
        (s->pack_oc_charge_clear_ma >= 0L) ||
        (s->pack_oc_charge_clear_ma <= s->pack_oc_charge_ma)) {
        return false;
    }

    /* Freshness, plausibility, and persistence regulatory ceilings (EV 5.8.10 / T 11.9.4 / FSG26) */
    if ((kr_time_validate_interval_ms(s->comm_timeout_ms) != KR_OK) ||
        (kr_time_validate_interval_ms(s->cell_v_freshness_ms) != KR_OK) ||
        (kr_time_validate_interval_ms(s->temp_freshness_ms) != KR_OK) ||
        (kr_time_validate_interval_ms(s->pack_vi_freshness_ms) != KR_OK) ||
        (s->comm_timeout_ms > 500U) ||
        (s->ov_uv_oc_persist_ms >= 500U) ||
        (s->open_wire_persist_ms >= 500U) ||
        (s->meas_invalid_persist_ms >= 500U) ||
        (s->ot_ut_persist_ms >= 1000U) ||
        (s->link_break_persist_ms >= 1000U) ||
        (s->cell_v_freshness_ms >= 500U) ||
        (s->pack_vi_freshness_ms >= 500U) ||
        (s->temp_freshness_ms >= 1000U) ||
        (s->pack_v_plaus_tol_mv == 0U) ||
        (s->pack_v_max_skew_ms == 0U)) {
        return false;
    }

    if (s->limits_verified_for_target_hw) {
        int32_t unc_mv = (int32_t)bundle->calib.meas_uncertainty_v_mv;
        int32_t unc_dd = (int32_t)(bundle->calib.meas_uncertainty_t_c * 10.0f);
        if (s->limits_source_synthetic ||
            (bundle->hw.origin != KR_CFG_ORIGIN_TARGET_HW_VERIFIED)) {
            return false;
        }
        if (((int32_t)s->cell_ov_trip_mv + unc_mv > (int32_t)bundle->pack.cell_mfr_max_mv) ||
            ((int32_t)s->cell_uv_trip_mv < (int32_t)bundle->pack.cell_mfr_min_mv + unc_mv) ||
            ((int32_t)s->cell_ot_discharge_ddegc + unc_dd > 600L) ||
            (s->cell_ot_charge_ddegc > 450) ||
            (s->cell_ut_charge_ddegc < 0)) {
            return false;
        }
    }

    return true;
}

static bool validate_calib_domain(const kr_calib_cfg_t *c) {
    if ((c->current_sign_mult != 1) && (c->current_sign_mult != -1)) {
        return false;
    }
    if (!float32_is_finite_and_nonneg(c->analog_hall_sens_mv_per_a, true) ||
        !float32_is_finite_and_nonneg(c->analog_hall_vref_mv, true) ||
        !float32_is_finite_and_nonneg(c->hv_divider_gain, true) ||
        !float32_is_finite_and_nonneg(c->ntc_beta_k, true) ||
        !float32_is_finite_and_nonneg(c->meas_uncertainty_v_mv, true) ||
        !float32_is_finite_and_nonneg(c->meas_uncertainty_t_c, true)) {
        return false;
    }
    if (c->calibrated) {
        if ((c->temp_method == KR_TEMP_CONV_NONE) ||
            (c->ntc_r25_ohm == 0U) ||
            (c->ntc_pullup_rp_ohm == 0U)) {
            return false;
        }
    }
    return true;
}

static bool validate_hw_domain_extra(const kr_hw_cfg_t *hw) {
    uint16_t s;
    /* KR_MAX_TEMP_SENSORS (160) is software design capacity, not confirmed count */
    if (hw->temp_sensor_count > KR_MAX_TEMP_SENSORS) {
        return false;
    }
    for (s = 0U; s < hw->temp_sensor_count; s++) {
        if (hw->temp_seg_assignment[s] >= KR_PACK_SEGMENTS) {
            return false;
        }
    }
    if ((hw->origin != KR_CFG_ORIGIN_SIMULATION) &&
        (hw->origin != KR_CFG_ORIGIN_TARGET_HW_UNVERIFIED) &&
        (hw->origin != KR_CFG_ORIGIN_TARGET_HW_VERIFIED)) {
        return false;
    }
    return true;
}

kr_status_t kr_cfg_validate_bundle(const kr_cfg_bundle_t *bundle,
                                   uint32_t computed_crc32,
                                   bool *allow_physical_outputs_out) {
    bool outputs_allowed = false;

    if (allow_physical_outputs_out != NULL) {
        *allow_physical_outputs_out = false;
    }

    if (bundle == NULL) {
        return KR_ERR_INVALID_ARG;
    }

    if ((bundle->schema_major != KR_CFG_SCHEMA_MAJOR) ||
        (bundle->schema_minor != KR_CFG_SCHEMA_MINOR)) {
        return KR_ERR_INVALID_CFG;
    }

    if ((bundle->crc32 == 0U) || (bundle->crc32 != computed_crc32)) {
        return KR_ERR_CFG_CRC;
    }

    if (!validate_pack_domain(&bundle->pack) ||
        !validate_hw_domain_extra(&bundle->hw) ||
        !validate_calib_domain(&bundle->calib) ||
        !validate_safety_domain(bundle) ||
        !validate_can_domain(&bundle->can)) {
        return KR_ERR_INVALID_CFG;
    }

    if (kr_cfg_validate_afe_map(&bundle->hw, NULL) != KR_OK) {
        return KR_ERR_INVALID_CFG;
    }

    /*
     * Fail-closed output authorization gate:
     * Only TARGET_HW_VERIFIED + calibrated + non-synthetic verified limits + sdc_hw_buffer_verified
     * can ever authorize physical Tractive System / SDC outputs.
     */
    if ((bundle->hw.origin == KR_CFG_ORIGIN_TARGET_HW_VERIFIED) &&
        (bundle->calib.calibrated) &&
        (bundle->calib.shunt_resistance_uohm > 0U ||
         float32_is_finite_and_nonneg(bundle->calib.analog_hall_sens_mv_per_a, false)) &&
        (float32_is_finite_and_nonneg(bundle->calib.hv_divider_gain, false)) &&
        (bundle->safety.limits_verified_for_target_hw) &&
        (!bundle->safety.limits_source_synthetic) &&
        (bundle->safety.required_temp_sensors > 0U) &&
        (bundle->hw.sdc_hw_buffer_verified) &&
        (bundle->hw.temp_monitored_cell_count >= KR_MIN_MONITORED_TEMP_CELLS)) {
        outputs_allowed = true;
    }

    if (allow_physical_outputs_out != NULL) {
        *allow_physical_outputs_out = outputs_allowed;
    }

    return KR_OK;
}

kr_status_t kr_cfg_validate_for_target(const kr_cfg_bundle_t *bundle,
                                       bool is_target_hw,
                                       bool *allow_physical_outputs_out) {
    uint32_t crc;
    kr_status_t st;

    if (allow_physical_outputs_out != NULL) {
        *allow_physical_outputs_out = false;
    }
    if (bundle == NULL) {
        return KR_ERR_INVALID_ARG;
    }

    crc = kr_cfg_compute_crc32(bundle);
    st = kr_cfg_validate_bundle(bundle, crc, allow_physical_outputs_out);
    if (st != KR_OK) {
        return st;
    }

    if (is_target_hw && (bundle->hw.origin == KR_CFG_ORIGIN_SIMULATION)) {
        if (allow_physical_outputs_out != NULL) {
            *allow_physical_outputs_out = false;
        }
        return KR_ERR_NOT_AUTHORIZED;
    }

    return KR_OK;
}
