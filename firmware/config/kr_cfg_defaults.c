// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_cfg_defaults.c
 * @brief Static default Simulation and Target-Unverified 5-domain configuration bundles.
 *
 * Notice:
 *  - Simulation defaults represent host/SIL baseline parameters only (`ORIGIN_SIMULATION`).
 *  - Target defaults remain explicitly UNVERIFIED (`ORIGIN_TARGET_HW_UNVERIFIED`) with
 *    `calibrated = false`, `limits_verified_for_target_hw = false`, and
 *    `sdc_hw_buffer_verified = false`, preventing physical Tractive System authorization.
 */

#include "kr_cfg_defaults.h"
#include "simulation/sim_default_cfg.h"
#include "target/target_unverified_cfg.h"

#include <string.h>

#if defined(KRBMS_TARGET_STM32G4)
#define KR_CFG_RODATA_SEC __attribute__((section(".kr_cfg_rodata")))
#else
#define KR_CFG_RODATA_SEC
#endif

static const kr_cfg_bundle_t g_target_fallback_template KR_CFG_RODATA_SEC = {
    .schema_major = KR_CFG_SCHEMA_MAJOR,
    .schema_minor = KR_CFG_SCHEMA_MINOR,
    .config_id = KR_TARGET_UNVERIFIED_CFG_ID,
    .crc32 = 0U, /* Template only; runtime loader builds canonical CRC-verified instance */
    .pack = {
        .series_groups = KR_PACK_SERIES_GROUPS,
        .parallel_cells = KR_PACK_PARALLEL_CELLS,
        .segment_count = KR_PACK_SEGMENTS,
        .seg_series_groups = KR_SEG_SERIES_GROUPS,
        .physical_cells = KR_PACK_PHYSICAL_CELLS,
        .min_temp_monitored_cells = KR_MIN_MONITORED_TEMP_CELLS,
        .cell_nom_mv = 3600U,
        .cell_mfr_max_mv = 4200U,
        .cell_mfr_min_mv = 2500U,
        .pack_typ_cap_mah = 16800UL
    },
    .hw = {
        .origin = KR_CFG_ORIGIN_TARGET_HW_UNVERIFIED,
        .board_rev_id = 0U,
        .afe_count = KR_AFE_COUNT_MAX,
        .afe_map = { { 0 } },
        .curr_backend = KR_CURR_BACKEND_NONE,
        .pack_monitor_fitted = false,
        .pack_monitor_variant_id = 0U,
        .temp_sensor_count = 0U, /* Unconfirmed physical count */
        .temp_monitored_cell_count = 0U,
        .temp_seg_assignment = { 0U },
        .sdc_ams_in_active_high = true,
        .sdc_hw_buffer_verified = false,
        .bal_hw_verified = false
    },
    .calib = {
        .calibrated = false,
        .temp_method = KR_TEMP_CONV_NONE,
        .shunt_resistance_uohm = 0UL,
        .current_sign_mult = 1,
        .analog_hall_sens_mv_per_a = 0.0f,
        .analog_hall_vref_mv = 0.0f,
        .hv_divider_gain = 0.0f,
        .ntc_r25_ohm = 0UL,
        .ntc_pullup_rp_ohm = 0UL,
        .ntc_beta_k = 0.0f,
        .meas_uncertainty_v_mv = 0.0f,
        .meas_uncertainty_t_c = 0.0f
    },
    .safety = {
        .limits_verified_for_target_hw = false,
        .limits_source_synthetic = false,
        .cell_ov_trip_mv = 4200U,
        .cell_ov_clear_mv = 4150U,
        .cell_uv_trip_mv = 2500U,
        .cell_uv_clear_mv = 2600U,
        .cell_ot_discharge_ddegc = 600,
        .cell_ot_discharge_clear_ddegc = 550,
        .cell_ot_charge_ddegc = 450,
        .cell_ot_charge_clear_ddegc = 420,
        .cell_ut_charge_ddegc = 0,
        .cell_ut_charge_clear_ddegc = 30,
        .cell_ut_discharge_ddegc = -200,
        .cell_ut_discharge_clear_ddegc = -150,
        .pack_oc_discharge_ma = 200000L,
        .pack_oc_discharge_clear_ma = 180000L,
        .pack_oc_charge_ma = -50000L,
        .pack_oc_charge_clear_ma = -40000L,
        .ov_uv_oc_persist_ms = 100U,
        .ot_ut_persist_ms = 400U,
        .open_wire_persist_ms = 200U,
        .link_break_persist_ms = 200U,
        .meas_invalid_persist_ms = 100U,
        .comm_timeout_ms = 100U,
        .cell_v_freshness_ms = 100U,
        .temp_freshness_ms = 300U,
        .pack_vi_freshness_ms = 50U,
        .pack_v_plaus_tol_mv = 5000U,
        .pack_v_max_skew_ms = 20U,
        .required_temp_sensors = 0U
    },
    .can = {
        .bitrate_bps = 500000UL,
        .classical_can_only = true,
        .fd_frames_enabled = false,
        .brs_enabled = false,
        .protocol_version = 1U,
        .critical_tx_period_ms = 20U,
        .cell_sweep_period_ms = 200U,
        .temp_sweep_period_ms = 500U,
        .charger_rx_timeout_ms = 1000U
    }
};

static void populate_equal_13_13_afe_map(kr_hw_cfg_t *hw, bool enable_balance) {
    uint8_t i;
    uint8_t ch;

    hw->afe_count = KR_AFE_COUNT_MAX;
    for (i = 0U; i < KR_AFE_COUNT_MAX; i++) {
        kr_afe_dev_cfg_t *d = &hw->afe_map[i];
        d->device_id = i;
        d->chain_position = i;
        d->segment_index = (uint8_t)(i / 2U);
        d->expected_ic_type_id = 0x6830U;
        d->active_channel_mask = 0x1FFFU; /* 13 active inputs C0..C12 */
        d->unused_short_expected_mask = 0xE000U;
        d->balance_capable_mask = enable_balance ? 0x1FFFU : 0x0000U;
        d->physical_temp_count = 0U;
        for (ch = 0U; ch < KR_AFE_CHANNELS_MAX; ch++) {
            if (ch < 13U) {
                d->local_to_global_sg[ch] = (int16_t)(((uint16_t)i * 13U) + (uint16_t)ch);
            } else {
                d->local_to_global_sg[ch] = -1;
            }
        }
    }
}

void kr_cfg_build_simulation_default(kr_cfg_bundle_t *out) {
    uint16_t s;
    if (out == NULL) {
        return;
    }
    *out = g_target_fallback_template;
    out->config_id = KR_SIM_CFG_ID;
    out->hw.origin = KR_CFG_ORIGIN_SIMULATION;
    out->hw.curr_backend = KR_CURR_BACKEND_SIMULATION;
    out->hw.temp_sensor_count = KR_SIM_TEMP_SENSOR_CAPACITY_USED;
    out->hw.temp_monitored_cell_count = KR_MIN_MONITORED_TEMP_CELLS;
    for (s = 0U; s < KR_SIM_TEMP_SENSOR_CAPACITY_USED; s++) {
        out->hw.temp_seg_assignment[s] = (uint8_t)(s / 32U);
    }
    populate_equal_13_13_afe_map(&out->hw, true);
    out->calib.temp_method = KR_TEMP_CONV_BETA;
    out->calib.ntc_r25_ohm = 10000UL;
    out->calib.ntc_pullup_rp_ohm = 10000UL;
    out->calib.ntc_beta_k = 3977.0f;
    out->calib.calibrated = true;
    out->safety.limits_verified_for_target_hw = false;
    out->safety.limits_source_synthetic = true;
    out->safety.required_temp_sensors = out->hw.temp_sensor_count;
    out->crc32 = kr_cfg_compute_crc32(out);
}

void kr_cfg_build_target_unverified_default(kr_cfg_bundle_t *out) {
    if (out == NULL) {
        return;
    }
    *out = g_target_fallback_template;
    populate_equal_13_13_afe_map(&out->hw, false);
    out->hw.origin = KR_CFG_ORIGIN_TARGET_HW_UNVERIFIED;
    out->hw.sdc_hw_buffer_verified = false;
    out->hw.bal_hw_verified = false;
    out->calib.calibrated = false;
    out->safety.limits_verified_for_target_hw = false;
    out->safety.limits_source_synthetic = false;
    out->safety.required_temp_sensors = 0U;
    out->crc32 = kr_cfg_compute_crc32(out);
}

const kr_cfg_bundle_t *kr_cfg_get_target_fallback_template(void) {
    return &g_target_fallback_template;
}
