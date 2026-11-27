// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_afe_acq.c
 * @brief Deterministic bounded battery acquisition orchestrator (`Task_AfeAcq` owner).
 *
 * Enforces:
 *  - Zero heap allocation (all scratch & snapshot state stored statically in BSS).
 *  - Zero Data Manager mutexes held during SPI/isoSPI I/O or conversion waits.
 *  - Non-masking reversible link diagnostics (`FSG26 #90`).
 *  - Explicit separation of valid over/undervoltage excursions vs invalid/stale failures.
 */

#include "kr_afe_acq.h"
#include "kr_curr_integ.h"
#include "kr_hr_time.h"
#include "kr_meas_val.h"
#include "kr_timebase.h"

#include <string.h>

#define KR_ACQ_DM_PUB_TIMEOUT_MS         (2UL)
#define KR_ACQ_CONV_WAIT_US              (1100UL)
#define KR_ACQ_DEFAULT_REDUNDANCY_UV     (20000L)  /* 20 mV synthetic/default delta */
#define KR_ACQ_DEFAULT_OW_THRESH_UV      (100000L) /* 100 mV PUP-PDN delta */
#define KR_ACQ_DEFAULT_PACK_PLAUS_MV     (5000L)
#define KR_ACQ_DEFAULT_PACK_SKEW_MS      (20UL)

static struct {
    bool initialized;
    bool hw_ready;
    bool ow_requested;
    bool use_redundant_s_adc;
    bool is_target_hw;
    bool sim_allow_emulated_bal;
    bool bal_active_emu;
    uint16_t bal_expected_dev_dcc[KR_AFE_COUNT_MAX];
    kr_bal_afe_fb_t bal_fb;
    kr_acq_state_t state;
    kr_cfg_bundle_t cfg;
    kr_isospi_ctx_t owned_isospi;
    kr_isospi_ctx_t *isospi;
    kr_adi_chain_ctx_t chain;
    kr_adi_chain_cfg_t chain_cfg;
    kr_acq_temp_sensor_map_t temp_map[KR_MAX_TEMP_SENSORS];
    uint16_t temp_map_count;
    int32_t redundancy_max_delta_uv;
    int32_t open_wire_delta_uv;
    int32_t pack_v_plaus_tol_mv;
    uint32_t pack_v_max_skew_ms;
    uint32_t cycle_count;
    uint8_t recovery_attempts;
    kr_acq_diag_obs_t obs;
    kr_acq_sim_pack_in_t sim_pack_in;
    kr_curr_accum_t curr_accum;

    /* Persistent acquisition timestamps & validity tracking (never refreshed on fail!) */
    bool has_valid_cell_v;
    bool has_valid_temp;
    bool has_valid_pack;
    uint32_t last_cell_v_acq_ms;
    uint32_t last_temp_acq_ms;
    uint32_t last_pack_acq_ms;
    uint32_t last_good_scan_ms;

    /* Scratch buffers in static BSS to keep RTOS stack frames minimal */
    int32_t c_uv[KR_PACK_SERIES_GROUPS];
    int32_t s_uv[KR_PACK_SERIES_GROUPS];
    kr_meas_status_t c_st[KR_PACK_SERIES_GROUPS];
    kr_meas_status_t s_st[KR_PACK_SERIES_GROUPS];
    uint16_t cell_mv[KR_PACK_SERIES_GROUPS];
    kr_meas_status_t sg_st[KR_PACK_SERIES_GROUPS];
    bool ow_flags[KR_PACK_SERIES_GROUPS];
    bool ow_latched[KR_PACK_SERIES_GROUPS];
    int32_t pup_uv[KR_PACK_SERIES_GROUPS];
    int32_t pdn_uv[KR_PACK_SERIES_GROUPS];
    kr_meas_status_t pup_st[KR_PACK_SERIES_GROUPS];
    kr_meas_status_t pdn_st[KR_PACK_SERIES_GROUPS];

    int32_t dev_gpio_uv[KR_ADI_CHAIN_MAX_DEVICES][KR_6830B_AUX_CHANNELS];
    kr_meas_status_t dev_gpio_st[KR_ADI_CHAIN_MAX_DEVICES][KR_6830B_AUX_CHANNELS];
    int32_t dev_vref2_uv[KR_ADI_CHAIN_MAX_DEVICES];
    kr_meas_status_t dev_vref2_st[KR_ADI_CHAIN_MAX_DEVICES];
    int16_t temp_ddegc[KR_MAX_TEMP_SENSORS];
    kr_meas_status_t temp_st[KR_MAX_TEMP_SENSORS];
    uint8_t temp_seg_assign[KR_MAX_TEMP_SENSORS];

    kr_cell_v_snapshot_t snap_cell;
    kr_temp_snapshot_t snap_temp;
    kr_pack_snapshot_t snap_pack;
} g_acq;

static void reset_invalid_domain_snapshots(uint32_t now_ms, kr_comm_status_t comm_st) {
    uint16_t i;

    memset(&g_acq.snap_cell, 0, sizeof(g_acq.snap_cell));
    g_acq.snap_cell.acq_timestamp_ms = g_acq.has_valid_cell_v ? g_acq.last_cell_v_acq_ms : now_ms;
    g_acq.snap_cell.cfg_crc32 = g_acq.cfg.crc32;
    g_acq.snap_cell.afe_comm_status = comm_st;
    g_acq.snap_cell.overall_status = KR_MEAS_INVALID;

    memset(&g_acq.snap_temp, 0, sizeof(g_acq.snap_temp));
    g_acq.snap_temp.acq_timestamp_ms = g_acq.has_valid_temp ? g_acq.last_temp_acq_ms : now_ms;
    g_acq.snap_temp.cfg_crc32 = g_acq.cfg.crc32;
    g_acq.snap_temp.afe_comm_status = comm_st;
    g_acq.snap_temp.overall_status = KR_MEAS_INVALID;
    g_acq.snap_temp.active_sensor_count = g_acq.temp_map_count;
    for (i = 0U; i < g_acq.temp_map_count; i++) {
        if (g_acq.temp_map[i].active) {
            g_acq.snap_temp.monitored_physical_cells += g_acq.temp_map[i].covered_cell_count;
        }
    }

    memset(&g_acq.snap_pack, 0, sizeof(g_acq.snap_pack));
    g_acq.snap_pack.acq_timestamp_ms = g_acq.has_valid_pack ? g_acq.last_pack_acq_ms : now_ms;
    g_acq.snap_pack.cfg_crc32 = g_acq.cfg.crc32;
    g_acq.snap_pack.pack_comm_status = comm_st;
    g_acq.snap_pack.curr_status = KR_MEAS_INVALID;
    g_acq.snap_pack.pack_v_hv_status = KR_MEAS_INVALID;
    g_acq.snap_pack.pack_v_sum_status = KR_MEAS_INVALID;
    g_acq.snap_pack.curr_backend = g_acq.cfg.hw.curr_backend;
}

static void project_cfg_afe_map_to_chain(const kr_cfg_bundle_t *cfg, kr_adi_chain_cfg_t *out_chain) {
    uint8_t d;

    kr_adi_chain_build_candidate_130s4p_cfg(out_chain, 1U);
    out_chain->device_count = cfg->hw.afe_count;
    for (d = 0U; d < cfg->hw.afe_count; d++) {
        uint8_t ch;
        out_chain->devices[d].logical_id = cfg->hw.afe_map[d].device_id;
        out_chain->devices[d].segment_index = cfg->hw.afe_map[d].segment_index;
        out_chain->devices[d].variant = KR_ADI_DEV_ADBMS6830B;
        out_chain->devices[d].cell_map.active_mask = cfg->hw.afe_map[d].active_channel_mask;
        for (ch = 0U; ch < KR_6830B_CELL_CHANNELS; ch++) {
            out_chain->devices[d].cell_map.local_to_pack_sg[ch] =
                cfg->hw.afe_map[d].local_to_global_sg[ch];
        }
    }
    if (cfg->hw.pack_monitor_fitted && (out_chain->device_count < KR_ADI_CHAIN_MAX_DEVICES)) {
        uint8_t idx = out_chain->device_count;
        out_chain->devices[idx].logical_id = idx;
        out_chain->devices[idx].segment_index = 0xFFU;
        out_chain->devices[idx].variant =
            (cfg->hw.pack_monitor_variant_id == 0x2950U)
                ? KR_ADI_DEV_ADBMS2950_UNRESOLVED
                : KR_ADI_DEV_ADBMS2950B_CANDIDATE;
        out_chain->device_count++;
    }
}

static void record_chain_failure_diag(kr_status_t err_st) {
    uint8_t d;
    if (err_st == KR_ERR_COMM_PEC) {
        g_acq.obs.pec_errors++;
    } else if (err_st == KR_ERR_COMM_CCNT) {
        g_acq.obs.ccnt_errors++;
    } else if (err_st == KR_ERR_TIMEOUT) {
        g_acq.obs.timeouts++;
    } else if (err_st == KR_ERR_COMM_CHAIN_BREAK) {
        g_acq.obs.partial_chain_events++;
    } else if (err_st == KR_ERR_NOT_SUPPORTED) {
        g_acq.obs.unsupported_cap_events++;
    } else if (err_st == KR_ERR_INVALID_DATA) {
        g_acq.obs.cfg_mismatches++;
    }

    for (d = 0U; d < g_acq.chain_cfg.device_count; d++) {
        if (g_acq.chain.dev_state[d].unexpected_reset_seen) {
            g_acq.obs.dev_resets++;
        }
        if (!g_acq.chain.dev_state[d].last_pec_ok && (err_st == KR_ERR_COMM_PEC)) {
            g_acq.obs.missing_dev_events++;
            break;
        }
    }
}

static void populate_diag_out(uint32_t now_ms, kr_comm_status_t status, kr_afe_chain_diag_t *out) {
    kr_adi_chain_health_t h;

    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->status = status;
    out->last_good_scan_ms = g_acq.last_good_scan_ms;

    if (g_acq.chain.initialized) {
        uint32_t now_us = 0UL;
        kr_status_t h_st;
        (void)kr_platform_hr_time_get_us(&now_us);
        h_st = kr_adi_chain_eval_health(&g_acq.chain, now_us, &h);
        if (h_st == KR_OK) {
            kr_isospi_diag_t id;
            (void)kr_isospi_get_diag(g_acq.isospi, &id);
            out->pec_error_count = h.total_pec_errors + g_acq.obs.pec_errors;
            out->ccnt_error_count = h.total_ccnt_errors + g_acq.obs.ccnt_errors;
            out->retry_count = id.retry_count;
            out->active_chain_bitmap = h.valid_device_bitmap;
            out->port_a_ok = h.port_a_ok;
            out->port_b_ok = h.port_b_ok;
            out->broken_chain_detected = h.broken_chain_detected;
            out->cfg_shadow_mismatch = (g_acq.obs.cfg_mismatches > 0UL);
            g_acq.obs.port_a_fault_latched = id.port_a_fault_latched;
            g_acq.obs.port_b_fault_latched = id.port_b_fault_latched;
            return;
        }
    }
    (void)now_ms;
    out->pec_error_count = g_acq.obs.pec_errors;
    out->ccnt_error_count = g_acq.obs.ccnt_errors;
    out->port_a_ok = false;
    out->port_b_ok = false;
}

static void publish_if_dm_ready(bool pub_cell, bool pub_temp, bool pub_pack) {
    bool dm_init = false;
    if ((kr_data_mgr_is_initialized(&dm_init) != KR_OK) || (!dm_init)) {
        return;
    }
    if (pub_cell && (kr_data_publish_cell_v(&g_acq.snap_cell, KR_ACQ_DM_PUB_TIMEOUT_MS) != KR_OK)) {
        g_acq.obs.pub_fail_count++;
    }
    if (pub_temp && (kr_data_publish_temp(&g_acq.snap_temp, KR_ACQ_DM_PUB_TIMEOUT_MS) != KR_OK)) {
        g_acq.obs.pub_fail_count++;
    }
    if (pub_pack && (kr_data_publish_pack(&g_acq.snap_pack, KR_ACQ_DM_PUB_TIMEOUT_MS) != KR_OK)) {
        g_acq.obs.pub_fail_count++;
    }
}

static kr_status_t execute_open_wire_pass(void) {
    kr_status_t st;
    uint16_t i;

    st = kr_adi_chain_start_adcv(&g_acq.chain, false, false, false, false, 1U);
    if (st != KR_OK) {
        return st;
    }
    (void)kr_platform_hr_delay_us(KR_ACQ_CONV_WAIT_US);
    st = kr_adi_chain_read_all_cells(&g_acq.chain, g_acq.pup_uv, g_acq.pup_st);
    if (st != KR_OK) {
        return st;
    }

    st = kr_adi_chain_start_adcv(&g_acq.chain, false, false, false, false, 2U);
    if (st != KR_OK) {
        return st;
    }
    (void)kr_platform_hr_delay_us(KR_ACQ_CONV_WAIT_US);
    st = kr_adi_chain_read_all_cells(&g_acq.chain, g_acq.pdn_uv, g_acq.pdn_st);
    if (st != KR_OK) {
        return st;
    }

    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        bool ow = false;
        if ((g_acq.pup_st[i] == KR_MEAS_VALID) && (g_acq.pdn_st[i] == KR_MEAS_VALID)) {
            (void)kr_6830b_eval_open_wire(g_acq.pup_uv[i], g_acq.pdn_uv[i],
                                          g_acq.open_wire_delta_uv, &ow);
        }
        g_acq.ow_latched[i] = ow;
        if (ow) {
            g_acq.obs.open_wire_count++;
        }
    }
    return KR_OK;
}

static kr_status_t execute_temp_aux_slot(uint32_t now_ms) {
    kr_status_t st;
    uint16_t i;

    if (g_acq.temp_map_count == 0U) {
        memset(&g_acq.snap_temp, 0, sizeof(g_acq.snap_temp));
        g_acq.snap_temp.acq_timestamp_ms = now_ms;
        g_acq.snap_temp.cfg_crc32 = g_acq.cfg.crc32;
        g_acq.snap_temp.afe_comm_status = KR_COMM_OK;
        g_acq.snap_temp.overall_status = KR_MEAS_INVALID;
        return KR_OK;
    }

    g_acq.state = KR_ACQ_STATE_DIAG_PENDING;
    st = kr_adi_chain_start_adax(&g_acq.chain, false, false, 0U);
    if (st != KR_OK) {
        return st;
    }
    (void)kr_platform_hr_delay_us(KR_ACQ_CONV_WAIT_US);
    st = kr_adi_chain_read_aux_and_vref2(&g_acq.chain, g_acq.dev_gpio_uv, g_acq.dev_gpio_st,
                                         g_acq.dev_vref2_uv, g_acq.dev_vref2_st);
    if (st != KR_OK) {
        return st;
    }

    g_acq.snap_temp.monitored_physical_cells = 0U;
    for (i = 0U; i < g_acq.temp_map_count; i++) {
        const kr_acq_temp_sensor_map_t *tm = &g_acq.temp_map[i];
        kr_ntc_raw_t raw;
        kr_temp_sample_t t_sample;

        g_acq.temp_seg_assign[i] = tm->segment_index;
        g_acq.temp_ddegc[i] = 0;
        g_acq.temp_st[i] = KR_MEAS_INVALID;

        if (!tm->active) {
            g_acq.temp_st[i] = KR_MEAS_MASKED;
            continue;
        }
        g_acq.snap_temp.monitored_physical_cells += tm->covered_cell_count;

        /* Never drive unknown hardware multiplexer */
        if (tm->mux_present) {
            g_acq.obs.unsupported_cap_events++;
            g_acq.temp_st[i] = KR_MEAS_INVALID;
            continue;
        }
        if ((tm->dev_idx >= g_acq.chain_cfg.device_count) ||
            (tm->aux_ch >= KR_6830B_AUX_CHANNELS)) {
            g_acq.temp_st[i] = KR_MEAS_INVALID;
            continue;
        }

        if (!g_acq.cfg.calib.calibrated || (g_acq.cfg.calib.ntc_pullup_rp_ohm == 0UL)) {
            g_acq.obs.invalid_cal_events++;
            g_acq.temp_st[i] = KR_MEAS_INVALID;
            continue;
        }

        memset(&raw, 0, sizeof(raw));
        raw.raw_acq_timestamp_ms = now_ms;
        if ((g_acq.dev_gpio_st[tm->dev_idx][tm->aux_ch] == KR_MEAS_VALID) &&
            (g_acq.dev_vref2_st[tm->dev_idx] == KR_MEAS_VALID) &&
            (g_acq.dev_gpio_uv[tm->dev_idx][tm->aux_ch] >= 0L) &&
            (g_acq.dev_vref2_uv[tm->dev_idx] > 0L)) {
            raw.gpio_mv = (uint16_t)(g_acq.dev_gpio_uv[tm->dev_idx][tm->aux_ch] / 1000L);
            raw.vref2_mv = (uint16_t)(g_acq.dev_vref2_uv[tm->dev_idx] / 1000L);
            raw.raw_valid = true;
        }

        (void)kr_sensor_convert_temp(&g_acq.cfg.calib, &raw, &t_sample);
        g_acq.temp_ddegc[i] = t_sample.temp_ddegc;
        g_acq.temp_st[i] = t_sample.status;
        if (t_sample.status != KR_MEAS_VALID) {
            g_acq.obs.invalid_sensor_count++;
        }
    }

    (void)kr_meas_compute_temp_stats(g_acq.temp_map_count, g_acq.temp_ddegc,
                                     g_acq.temp_st, g_acq.temp_seg_assign, &g_acq.snap_temp);
    g_acq.snap_temp.acq_timestamp_ms = now_ms;
    g_acq.snap_temp.cfg_crc32 = g_acq.cfg.crc32;
    g_acq.snap_temp.afe_comm_status = KR_COMM_OK;
    if (g_acq.snap_temp.complete) {
        g_acq.has_valid_temp = true;
        g_acq.last_temp_acq_ms = now_ms;
    }
    return KR_OK;
}

static void assemble_pack_snapshot(uint32_t now_ms, kr_comm_status_t comm_st) {
    kr_2950_raw_meas_t raw2950;
    bool has_2950 = false;
    kr_curr_sample_t c_sample;
    kr_pack_v_sample_t v_sample;
    bool plaus_ok = false;
    int32_t diff_mv = 0L;

    memset(&g_acq.snap_pack, 0, sizeof(g_acq.snap_pack));
    g_acq.snap_pack.cfg_crc32 = g_acq.cfg.crc32;
    g_acq.snap_pack.pack_comm_status = comm_st;
    g_acq.snap_pack.curr_backend = g_acq.cfg.hw.curr_backend;
    g_acq.snap_pack.curr_status = KR_MEAS_INVALID;
    g_acq.snap_pack.pack_v_hv_status = KR_MEAS_INVALID;
    g_acq.snap_pack.pack_v_sum_mv = g_acq.snap_cell.pack_v_sum_mv;
    g_acq.snap_pack.pack_v_sum_complete = g_acq.snap_cell.complete;
    g_acq.snap_pack.pack_v_sum_status = g_acq.snap_cell.overall_status;
    g_acq.snap_pack.sum_v_acq_timestamp_ms = g_acq.snap_cell.acq_timestamp_ms;

    /* 1. Current & HV Pack V acquisition respecting calibration and variant gating */
    if (!g_acq.cfg.calib.calibrated) {
        g_acq.obs.invalid_cal_events++;
        g_acq.snap_pack.acq_timestamp_ms = now_ms;
        return;
    }

    if ((g_acq.cfg.hw.curr_backend == KR_CURR_BACKEND_ADBMS2950) &&
        (kr_adi_chain_read_pack_mon(&g_acq.chain, &raw2950, &has_2950) == KR_OK) &&
        has_2950 && (raw2950.status == KR_MEAS_VALID)) {
        (void)kr_sensor_convert_current(&g_acq.cfg.calib, KR_CURR_BACKEND_ADBMS2950,
                                        raw2950.i1_raw, 0U, false, now_ms, &c_sample);
        g_acq.snap_pack.pack_curr_ma = c_sample.current_ma;
        g_acq.snap_pack.curr_status = c_sample.status;
        g_acq.snap_pack.curr_acq_timestamp_ms = now_ms;

        (void)kr_sensor_convert_pack_v(&g_acq.cfg.calib, (int32_t)raw2950.vb1_raw / INT32_C(10),
                                       now_ms, &v_sample);
        g_acq.snap_pack.pack_v_hv_mv = v_sample.pack_mv;
        g_acq.snap_pack.pack_v_hv_status = v_sample.status;
        g_acq.snap_pack.hv_v_acq_timestamp_ms = now_ms;
    } else if ((g_acq.cfg.hw.origin == KR_CFG_ORIGIN_SIMULATION) &&
               (!g_acq.is_target_hw) &&
               g_acq.sim_pack_in.valid) {
        (void)kr_sensor_convert_current(&g_acq.cfg.calib, g_acq.cfg.hw.curr_backend,
                                        g_acq.sim_pack_in.raw_curr_input,
                                        g_acq.sim_pack_in.hall_vref_mv,
                                        g_acq.sim_pack_in.hw_oc_asserted,
                                        g_acq.sim_pack_in.acq_timestamp_ms, &c_sample);
        g_acq.snap_pack.pack_curr_ma = c_sample.current_ma;
        g_acq.snap_pack.curr_status = c_sample.status;
        g_acq.snap_pack.oc_hw_alert_active = c_sample.hw_oc_flag;
        g_acq.snap_pack.curr_acq_timestamp_ms = g_acq.sim_pack_in.acq_timestamp_ms;

        if (g_acq.cfg.calib.hv_divider_gain > 0.0f) {
            (void)kr_sensor_convert_pack_v(&g_acq.cfg.calib, g_acq.sim_pack_in.hv_divider_node_mv,
                                           g_acq.sim_pack_in.acq_timestamp_ms, &v_sample);
            g_acq.snap_pack.pack_v_hv_mv = v_sample.pack_mv;
            g_acq.snap_pack.pack_v_hv_status = v_sample.status;
            g_acq.snap_pack.hv_v_acq_timestamp_ms = g_acq.sim_pack_in.acq_timestamp_ms;
        }
    }

    g_acq.snap_pack.acq_timestamp_ms =
        (g_acq.snap_pack.curr_status == KR_MEAS_VALID) ? g_acq.snap_pack.curr_acq_timestamp_ms : now_ms;
    if (g_acq.snap_pack.curr_status == KR_MEAS_VALID) {
        g_acq.has_valid_pack = true;
        g_acq.last_pack_acq_ms = g_acq.snap_pack.curr_acq_timestamp_ms;
    }

    (void)kr_curr_accum_update(&g_acq.curr_accum,
                               g_acq.snap_pack.acq_timestamp_ms,
                               g_acq.snap_pack.pack_curr_ma,
                               g_acq.snap_pack.curr_status);
    g_acq.snap_pack.curr_sample_seq = g_acq.curr_accum.sample_seq;
    g_acq.snap_pack.cum_charge_ma_ms = g_acq.curr_accum.cum_charge_ma_ms;
    g_acq.snap_pack.cum_abs_charge_ma_ms = g_acq.curr_accum.cum_abs_charge_ma_ms;
    g_acq.snap_pack.valid_curr_accum_ms = g_acq.curr_accum.valid_accum_ms;
    g_acq.snap_pack.curr_gap_count = g_acq.curr_accum.gap_count;

    (void)kr_meas_val_pack_v_plausibility(
        g_acq.snap_pack.pack_v_sum_mv,
        g_acq.snap_pack.pack_v_sum_complete,
        g_acq.snap_pack.sum_v_acq_timestamp_ms,
        g_acq.snap_pack.pack_v_hv_mv,
        g_acq.snap_pack.pack_v_hv_status,
        g_acq.snap_pack.hv_v_acq_timestamp_ms,
        g_acq.pack_v_max_skew_ms,
        g_acq.pack_v_plaus_tol_mv,
        &plaus_ok,
        &diff_mv);
    g_acq.snap_pack.pack_v_plausibility_ok = plaus_ok;
    g_acq.snap_pack.pack_v_diff_mv = diff_mv;
    if ((g_acq.snap_pack.pack_v_hv_status == KR_MEAS_VALID) &&
        g_acq.snap_pack.pack_v_sum_complete && !plaus_ok) {
        g_acq.obs.pack_plaus_fail_count++;
    }
}

static kr_status_t handle_cycle_failure_and_stale(uint32_t now_ms,
                                                  kr_status_t err_st,
                                                  kr_cell_v_snapshot_t *cell_v_out,
                                                  kr_temp_snapshot_t *temp_out,
                                                  kr_pack_snapshot_t *pack_out,
                                                  kr_afe_chain_diag_t *diag_out) {
    kr_meas_status_t cell_f_st = KR_MEAS_INVALID;
    kr_meas_status_t temp_f_st = KR_MEAS_INVALID;
    kr_meas_status_t pack_f_st = KR_MEAS_INVALID;

    record_chain_failure_diag(err_st);

    if (g_acq.recovery_attempts < KR_ACQ_MAX_RECOVERY_RETRIES) {
        g_acq.recovery_attempts++;
        g_acq.state = KR_ACQ_STATE_RECOVERY;
    } else {
        g_acq.state = KR_ACQ_STATE_DEGRADED;
    }

    (void)kr_meas_eval_freshness_ms(now_ms, g_acq.last_cell_v_acq_ms,
                                    g_acq.cfg.safety.cell_v_freshness_ms,
                                    g_acq.has_valid_cell_v, &cell_f_st);
    (void)kr_meas_eval_freshness_ms(now_ms, g_acq.last_temp_acq_ms,
                                    g_acq.cfg.safety.temp_freshness_ms,
                                    g_acq.has_valid_temp, &temp_f_st);
    (void)kr_meas_eval_freshness_ms(now_ms, g_acq.last_pack_acq_ms,
                                    g_acq.cfg.safety.pack_vi_freshness_ms,
                                    g_acq.has_valid_pack, &pack_f_st);

    if (cell_f_st == KR_MEAS_STALE) {
        g_acq.obs.stale_events++;
    }
    if (temp_f_st == KR_MEAS_STALE) {
        g_acq.obs.stale_events++;
    }
    if (pack_f_st == KR_MEAS_STALE) {
        g_acq.obs.stale_events++;
    }

    g_acq.snap_cell.afe_comm_status = KR_COMM_FAULT;
    g_acq.snap_cell.overall_status = KR_MEAS_INVALID;
    g_acq.snap_cell.complete = false;
    g_acq.snap_temp.afe_comm_status = KR_COMM_FAULT;
    g_acq.snap_temp.overall_status = (temp_f_st == KR_MEAS_STALE) ? KR_MEAS_STALE : KR_MEAS_INVALID;
    g_acq.snap_temp.complete = false;
    g_acq.snap_pack.pack_comm_status = KR_COMM_FAULT;
    if (pack_f_st != KR_MEAS_VALID) {
        g_acq.snap_pack.curr_status = pack_f_st;
    }
    (void)kr_curr_accum_update(&g_acq.curr_accum, now_ms, 0L, KR_MEAS_INVALID);
    g_acq.snap_pack.curr_sample_seq = g_acq.curr_accum.sample_seq;
    g_acq.snap_pack.cum_charge_ma_ms = g_acq.curr_accum.cum_charge_ma_ms;
    g_acq.snap_pack.cum_abs_charge_ma_ms = g_acq.curr_accum.cum_abs_charge_ma_ms;
    g_acq.snap_pack.valid_curr_accum_ms = g_acq.curr_accum.valid_accum_ms;
    g_acq.snap_pack.curr_gap_count = g_acq.curr_accum.gap_count;

    publish_if_dm_ready(true, true, true);
    if (cell_v_out != NULL) {
        *cell_v_out = g_acq.snap_cell;
    }
    if (temp_out != NULL) {
        *temp_out = g_acq.snap_temp;
    }
    if (pack_out != NULL) {
        *pack_out = g_acq.snap_pack;
    }
    populate_diag_out(now_ms, KR_COMM_FAULT, diag_out);
    return err_st;
}

kr_status_t kr_afe_acq_init_ext(const kr_cfg_bundle_t *cfg, const kr_acq_ext_cfg_t *ext) {
    kr_status_t st;
    kr_isospi_cfg_t iso_cfg;
    bool target_mode;
    bool allow_phys = false;

    memset(&g_acq, 0, sizeof(g_acq));
    g_acq.state = KR_ACQ_STATE_UNINIT;

    if (cfg == NULL) {
        return KR_ERR_INVALID_ARG;
    }

    g_acq.state = KR_ACQ_STATE_CFG_VALIDATE;
    g_acq.cfg = *cfg;
    target_mode = (ext != NULL) ? ext->is_target_hw : true;
    g_acq.is_target_hw = target_mode;
    g_acq.sim_allow_emulated_bal = (!target_mode) &&
                                   (cfg->hw.origin == KR_CFG_ORIGIN_SIMULATION) &&
                                   (ext != NULL) && ext->sim_allow_emulated_bal;
    g_acq.bal_fb.unavailable = true;

    st = kr_cfg_validate_for_target(cfg, target_mode, &allow_phys);
    (void)allow_phys;
    if ((st != KR_OK) && (st != KR_ERR_NOT_AUTHORIZED)) {
        g_acq.state = KR_ACQ_STATE_UNAVAILABLE;
        return st;
    }
    if (st == KR_ERR_NOT_AUTHORIZED) {
        g_acq.state = KR_ACQ_STATE_UNAVAILABLE;
        return st;
    }

    if ((ext != NULL) && (ext->pack_v_plaus_tol_mv < 0L)) {
        /* Reject negative plausibility tolerance cleanly (never silently disable plausibility) */
        g_acq.state = KR_ACQ_STATE_UNAVAILABLE;
        return KR_ERR_INVALID_CFG;
    }

    g_acq.use_redundant_s_adc = (ext != NULL) ? ext->use_redundant_s_adc : false;
    g_acq.redundancy_max_delta_uv = ((ext != NULL) && (ext->redundancy_max_delta_uv > 0L))
                                        ? ext->redundancy_max_delta_uv
                                        : KR_ACQ_DEFAULT_REDUNDANCY_UV;
    g_acq.open_wire_delta_uv = ((ext != NULL) && (ext->open_wire_delta_uv > 0L))
                                   ? ext->open_wire_delta_uv
                                   : KR_ACQ_DEFAULT_OW_THRESH_UV;
    if ((ext != NULL) && (ext->pack_v_plaus_tol_mv > 0L)) {
        g_acq.pack_v_plaus_tol_mv = ext->pack_v_plaus_tol_mv;
    } else if (cfg->safety.pack_v_plaus_tol_mv > 0U) {
        g_acq.pack_v_plaus_tol_mv = (int32_t)cfg->safety.pack_v_plaus_tol_mv;
    } else {
        g_acq.pack_v_plaus_tol_mv = KR_ACQ_DEFAULT_PACK_PLAUS_MV;
    }
    g_acq.pack_v_max_skew_ms = ((ext != NULL) && (ext->pack_v_max_skew_ms > 0UL))
                                   ? ext->pack_v_max_skew_ms
                                   : KR_ACQ_DEFAULT_PACK_SKEW_MS;

    if ((ext != NULL) && (ext->temp_map != NULL)) {
        if (ext->temp_map_count > KR_MAX_TEMP_SENSORS) {
            g_acq.state = KR_ACQ_STATE_UNAVAILABLE;
            return KR_ERR_INVALID_ARG;
        }
        if (ext->temp_map_count > 0U) {
            memcpy(g_acq.temp_map, ext->temp_map,
                   (size_t)ext->temp_map_count * sizeof(kr_acq_temp_sensor_map_t));
            g_acq.temp_map_count = ext->temp_map_count;
        }
    }

    if ((ext != NULL) && (ext->chain_cfg != NULL)) {
        g_acq.chain_cfg = *ext->chain_cfg;
    } else {
        project_cfg_afe_map_to_chain(cfg, &g_acq.chain_cfg);
    }
#if defined(KRBMS_TARGET_HOST) && !defined(KRBMS_TARGET_STM32G4)
    g_acq.chain_cfg.host_emu_bal_enabled = g_acq.sim_allow_emulated_bal;
#endif

    g_acq.state = KR_ACQ_STATE_DEV_INIT;
    if ((ext != NULL) && (ext->isospi != NULL)) {
        g_acq.isospi = ext->isospi;
    } else {
        g_acq.isospi = &g_acq.owned_isospi;
        if ((ext != NULL) && (ext->isospi_cfg != NULL)) {
            iso_cfg = *ext->isospi_cfg;
        } else {
            kr_isospi_get_default_cfg(&iso_cfg, 1U);
        }
        st = kr_isospi_init(g_acq.isospi, &iso_cfg);
        if (st != KR_OK) {
            g_acq.initialized = true;
            g_acq.hw_ready = false;
            g_acq.state = KR_ACQ_STATE_UNAVAILABLE;
            reset_invalid_domain_snapshots(0UL, KR_COMM_FAULT);
            return st;
        }
    }

    st = kr_adi_chain_init(&g_acq.chain, g_acq.isospi, &g_acq.chain_cfg);
    if (st != KR_OK) {
        g_acq.initialized = true;
        g_acq.hw_ready = false;
        g_acq.state = KR_ACQ_STATE_UNAVAILABLE;
        reset_invalid_domain_snapshots(0UL, KR_COMM_FAULT);
        return st;
    }

    g_acq.initialized = true;
    g_acq.hw_ready = true;
    g_acq.state = KR_ACQ_STATE_WAKE_PENDING;
    (void)kr_curr_accum_init(&g_acq.curr_accum);
    reset_invalid_domain_snapshots(0UL, KR_COMM_UNKNOWN);
    return KR_OK;
}

kr_status_t kr_afe_acq_init(const kr_cfg_bundle_t *cfg) {
    return kr_afe_acq_init_ext(cfg, NULL);
}

kr_status_t kr_afe_acq_run_cycle(uint32_t now_ms,
                                 kr_cell_v_snapshot_t *cell_v_out,
                                 kr_temp_snapshot_t *temp_out,
                                 kr_pack_snapshot_t *pack_out,
                                 kr_afe_chain_diag_t *diag_out) {
    kr_status_t st;
    uint16_t i;
    bool run_temp;
    bool run_ow;
    kr_comm_status_t comm_st = KR_COMM_OK;
    kr_adi_chain_health_t health;
    uint32_t now_us = 0UL;

    if (diag_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_acq.initialized) {
        memset(diag_out, 0, sizeof(*diag_out));
        diag_out->status = KR_COMM_UNKNOWN;
        return KR_ERR_NOT_INITIALIZED;
    }

    if ((g_acq.state == KR_ACQ_STATE_UNAVAILABLE) || !g_acq.hw_ready) {
        reset_invalid_domain_snapshots(now_ms, KR_COMM_FAULT);
        publish_if_dm_ready(true, true, true);
        if (cell_v_out != NULL) {
            *cell_v_out = g_acq.snap_cell;
        }
        if (temp_out != NULL) {
            *temp_out = g_acq.snap_temp;
        }
        if (pack_out != NULL) {
            *pack_out = g_acq.snap_pack;
        }
        populate_diag_out(now_ms, KR_COMM_FAULT, diag_out);
        return KR_ERR_NOT_SUPPORTED;
    }

    /* Boot / Recovery phase: Reset CCNT, Verify Silicon IDs, Write & Verify Config */
    if ((g_acq.state == KR_ACQ_STATE_WAKE_PENDING) ||
        (g_acq.state == KR_ACQ_STATE_RECOVERY)) {
        g_acq.state = KR_ACQ_STATE_CFG_CHECK;
        st = kr_adi_chain_reset_ccnt(&g_acq.chain);
        if (st == KR_OK) {
            st = kr_adi_chain_identify(&g_acq.chain);
        }
        if (st == KR_OK) {
            st = kr_adi_chain_write_and_verify_cfg(&g_acq.chain);
        }
        if (st != KR_OK) {
            return handle_cycle_failure_and_stale(now_ms, st, cell_v_out, temp_out, pack_out, diag_out);
        }
        g_acq.recovery_attempts = 0U;
    } else {
        g_acq.state = KR_ACQ_STATE_CFG_CHECK;
        st = kr_adi_chain_verify_cfg(&g_acq.chain);
        if (st != KR_OK) {
            return handle_cycle_failure_and_stale(now_ms, st, cell_v_out, temp_out, pack_out, diag_out);
        }
    }

    /* Trigger C-ADC (and optional redundant S-ADC), muting simulated balancing first */
    g_acq.state = KR_ACQ_STATE_CONV_REQUEST;
#if defined(KRBMS_TARGET_HOST) && !defined(KRBMS_TARGET_STM32G4)
    if (g_acq.sim_allow_emulated_bal && g_acq.bal_active_emu) {
        (void)kr_adi_chain_set_mute(&g_acq.chain, true);
        g_acq.bal_fb.mute_active = true;
    }
#endif
    st = kr_adi_chain_start_adcv(&g_acq.chain, g_acq.use_redundant_s_adc, false, false, false, 0U);
    if (st != KR_OK) {
#if defined(KRBMS_TARGET_HOST) && !defined(KRBMS_TARGET_STM32G4)
        if (g_acq.bal_fb.mute_active) {
            if (st != KR_ERR_TIMEOUT) { (void)kr_adi_chain_set_mute(&g_acq.chain, false); }
            g_acq.bal_fb.mute_active = false;
        }
#endif
        return handle_cycle_failure_and_stale(now_ms, st, cell_v_out, temp_out, pack_out, diag_out);
    }

    g_acq.state = KR_ACQ_STATE_CONV_PENDING;
    (void)kr_platform_hr_delay_us(KR_ACQ_CONV_WAIT_US);

    g_acq.state = KR_ACQ_STATE_READ_PENDING;
    st = kr_adi_chain_set_snap(&g_acq.chain, true);
    if (st == KR_OK) {
        st = kr_adi_chain_read_all_cells(&g_acq.chain, g_acq.c_uv, g_acq.c_st);
    }
    if ((st == KR_OK) && g_acq.use_redundant_s_adc) {
        st = kr_adi_chain_read_all_s_cells(&g_acq.chain, g_acq.s_uv, g_acq.s_st);
    }
    if (st == KR_OK) {
        (void)kr_adi_chain_set_snap(&g_acq.chain, false);
    }
    if (st != KR_OK) {
#if defined(KRBMS_TARGET_HOST) && !defined(KRBMS_TARGET_STM32G4)
        if (g_acq.bal_fb.mute_active) {
            if (st != KR_ERR_TIMEOUT) { (void)kr_adi_chain_set_mute(&g_acq.chain, false); }
            g_acq.bal_fb.mute_active = false;
        }
#endif
        return handle_cycle_failure_and_stale(now_ms, st, cell_v_out, temp_out, pack_out, diag_out);
    }

    /* Optional / scheduled ADOW open-wire diagnostics (every 10 cycles or on demand) */
    run_ow = g_acq.ow_requested || ((g_acq.cycle_count % 10UL) == 5UL);
    if (run_ow) {
        g_acq.ow_requested = false;
        st = execute_open_wire_pass();
        if (st != KR_OK) {
#if defined(KRBMS_TARGET_HOST) && !defined(KRBMS_TARGET_STM32G4)
            if (g_acq.bal_fb.mute_active) {
                if (st != KR_ERR_TIMEOUT) { (void)kr_adi_chain_set_mute(&g_acq.chain, false); }
                g_acq.bal_fb.mute_active = false;
            }
#endif
            return handle_cycle_failure_and_stale(now_ms, st, cell_v_out, temp_out, pack_out, diag_out);
        }
    }
#if defined(KRBMS_TARGET_HOST) && !defined(KRBMS_TARGET_STM32G4)
    if (g_acq.bal_fb.mute_active) {
        (void)kr_adi_chain_set_mute(&g_acq.chain, false);
        g_acq.bal_fb.mute_active = false;
    }
#endif

    /* Validate per-channel range, open-wire, & S-ADC redundancy, convert uV -> mV */
    g_acq.state = KR_ACQ_STATE_RESP_VALIDATE;
    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        kr_meas_status_t eff_st = g_acq.c_st[i];
        uint16_t mv = 0U;
        g_acq.ow_flags[i] = g_acq.ow_latched[i];

        if (g_acq.ow_flags[i] && (eff_st == KR_MEAS_VALID)) {
            eff_st = KR_MEAS_OPEN_WIRE;
        }
        if ((eff_st == KR_MEAS_VALID) && g_acq.use_redundant_s_adc) {
            bool consistent = false;
            if ((g_acq.s_st[i] != KR_MEAS_VALID) ||
                (kr_meas_val_cell_redundancy(g_acq.c_uv[i], g_acq.s_uv[i],
                                             g_acq.redundancy_max_delta_uv, &consistent) != KR_OK) ||
                (!consistent)) {
                eff_st = KR_MEAS_INVALID;
                g_acq.obs.redundancy_mismatches++;
            }
        }
        (void)kr_meas_uv_to_mv_rounded(g_acq.c_uv[i], eff_st, &mv, &g_acq.sg_st[i]);
        g_acq.cell_mv[i] = mv;
    }

    /* Prepare complete CELL_V snapshot cleanly OUTSIDE Data Manager mutex */
    g_acq.state = KR_ACQ_STATE_CONVERT_AND_PUB;
    memset(&g_acq.snap_cell, 0, sizeof(g_acq.snap_cell));
    (void)kr_meas_compute_cell_stats(g_acq.cell_mv, g_acq.sg_st, g_acq.ow_flags, &g_acq.snap_cell);
    g_acq.snap_cell.acq_timestamp_ms = now_ms;
    g_acq.snap_cell.cfg_crc32 = g_acq.cfg.crc32;

    (void)kr_platform_hr_time_get_us(&now_us);
    if (kr_adi_chain_eval_health(&g_acq.chain, now_us, &health) == KR_OK) {
        comm_st = health.comm_status;
    }
    g_acq.snap_cell.afe_comm_status = comm_st;
    if (g_acq.snap_cell.complete) {
        g_acq.has_valid_cell_v = true;
        g_acq.last_cell_v_acq_ms = now_ms;
        g_acq.last_good_scan_ms = now_ms;
    }

    /* Scheduled 50 ms TEMP acquisition slot (every 5th 10 ms cycle) */
    run_temp = ((g_acq.cycle_count % 5UL) == 0UL);
    if (run_temp) {
        st = execute_temp_aux_slot(now_ms);
        if (st != KR_OK) {
            return handle_cycle_failure_and_stale(now_ms, st, cell_v_out, temp_out, pack_out, diag_out);
        }
    }

    /* Pack current & HV voltage conversion + sum-vs-HV plausibility */
    assemble_pack_snapshot(now_ms, comm_st);

    /* Publish prepared snapshots cleanly to Data Manager */
    publish_if_dm_ready(true, run_temp, true);

    if (cell_v_out != NULL) {
        *cell_v_out = g_acq.snap_cell;
    }
    if (temp_out != NULL) {
        *temp_out = g_acq.snap_temp;
    }
    if (pack_out != NULL) {
        *pack_out = g_acq.snap_pack;
    }
    populate_diag_out(now_ms, comm_st, diag_out);

    g_acq.cycle_count++;
    g_acq.state = (comm_st == KR_COMM_DEGRADED) ? KR_ACQ_STATE_DEGRADED : KR_ACQ_STATE_CFG_CHECK;
    return KR_OK;
}

kr_status_t kr_afe_acq_trigger_open_wire(void) {
    if (!g_acq.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    g_acq.ow_requested = true;
    return KR_OK;
}

kr_acq_state_t kr_afe_acq_get_state(bool *ready_for_meas_out) {
    if (ready_for_meas_out != NULL) {
        *ready_for_meas_out = (g_acq.initialized && g_acq.hw_ready &&
                               (g_acq.state != KR_ACQ_STATE_UNAVAILABLE));
    }
    return g_acq.state;
}

kr_status_t kr_afe_acq_get_diag_obs(kr_acq_diag_obs_t *obs_out) {
    if (obs_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    *obs_out = g_acq.obs;
    return KR_OK;
}

kr_status_t kr_afe_acq_set_sim_pack_inputs(const kr_acq_sim_pack_in_t *in) {
    if (in == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_acq.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (g_acq.is_target_hw || (g_acq.cfg.hw.origin != KR_CFG_ORIGIN_SIMULATION)) {
        return KR_ERR_NOT_AUTHORIZED;
    }
    g_acq.sim_pack_in = *in;
    return KR_OK;
}

static void map_dev_dcc_to_sg_mask(const kr_adi_chain_cfg_t *ccfg,
                                   const uint16_t dev_dcc[KR_AFE_COUNT_MAX],
                                   uint32_t sg_mask_out[KR_BITMAP_WORDS_130]) {
    uint8_t d;
    memset(sg_mask_out, 0, sizeof(uint32_t) * KR_BITMAP_WORDS_130);
    for (d = 0U; (d < ccfg->device_count) && (d < KR_AFE_COUNT_MAX); d++) {
        uint8_t ch;
        const kr_adi_chain_dev_cfg_t *dc = &ccfg->devices[d];
        for (ch = 0U; ch < KR_6830B_CELL_CHANNELS; ch++) {
            if ((((unsigned int)dev_dcc[d] >> ch) & 1U) != 0U) {
                int16_t sg = dc->cell_map.local_to_pack_sg[ch];
                if ((sg >= 0) && (sg < (int16_t)KR_PACK_SERIES_GROUPS)) {
                    sg_mask_out[(uint16_t)sg >> 5U] |= (UINT32_C(1) << ((uint16_t)sg & 31U));
                }
            }
        }
    }
}

kr_status_t kr_afe_acq_process_bal_req(uint32_t now_ms,
                                       bool safety_ok,
                                       const kr_bal_afe_req_t *req,
                                       kr_bal_afe_fb_t *fb_out) {
    uint16_t req_dcc[KR_ADI_CHAIN_MAX_DEVICES];
    uint16_t obs_dcc[KR_ADI_CHAIN_MAX_DEVICES];
    kr_adi_chain_health_t health;
    uint32_t now_us = 0UL;
    uint8_t d;
    bool nonzero_req = false;
    bool comm_ok = false;
    kr_status_t st;

    if (fb_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_acq.initialized) {
        memset(fb_out, 0, sizeof(*fb_out));
        fb_out->unavailable = true;
        fb_out->state_unverifiable = true;
        return KR_ERR_NOT_INITIALIZED;
    }

    memset(&g_acq.bal_fb, 0, sizeof(g_acq.bal_fb));
    g_acq.bal_fb.acq_timestamp_ms = now_ms;
    g_acq.bal_fb.generation++;
    g_acq.bal_fb.hw_authorized = false;
    g_acq.bal_fb.emu_mode_active = g_acq.sim_allow_emulated_bal;
    g_acq.bal_fb.unavailable = !g_acq.sim_allow_emulated_bal;

    memset(req_dcc, 0, sizeof(req_dcc));
    memset(obs_dcc, 0, sizeof(obs_dcc));

    if (req != NULL) {
        g_acq.bal_fb.last_req_gen = req->generation;
        for (d = 0U; d < KR_AFE_COUNT_MAX; d++) {
            if (req->dev_dcc_mask[d] != 0U) {
                nonzero_req = true;
                break;
            }
        }
    }

    (void)kr_platform_hr_time_get_us(&now_us);
    comm_ok = (kr_adi_chain_eval_health(&g_acq.chain, now_us, &health) == KR_OK) &&
              health.chain_healthy && !health.broken_chain_detected &&
              health.port_a_ok && health.port_b_ok;

    if (!g_acq.hw_ready || (g_acq.state == KR_ACQ_STATE_UNAVAILABLE)) {
        g_acq.bal_fb.obs_state_known = false;
        g_acq.bal_fb.state_unverifiable = true;
        g_acq.bal_fb.unavailable = true;
        if ((req != NULL) && req->valid && nonzero_req && !req->clear_all) {
            g_acq.bal_fb.req_rejected = true;
            g_acq.bal_fb.reject_reason = 19U; /* COMM_LOSS / UNAVAILABLE */
        }
        *fb_out = g_acq.bal_fb;
        return KR_OK;
    }

    /* Validate target hardware vs host-only emulation boundary & request preconditions */
    if ((req != NULL) && req->valid && !req->clear_all && nonzero_req) {
        uint32_t ttl_ms = kr_elapsed_ms(req->expiry_ms, req->req_timestamp_ms);
        bool expired = (ttl_ms == 0UL) || (kr_elapsed_ms(now_ms, req->req_timestamp_ms) > ttl_ms);
        if (g_acq.is_target_hw || !g_acq.sim_allow_emulated_bal) {
            g_acq.bal_fb.req_rejected = true;
            g_acq.bal_fb.reject_reason = 1U; /* HW_UNVERIFIED */
        } else if (!safety_ok || !req->safety_ok_at_gen) {
            g_acq.bal_fb.req_rejected = true;
            g_acq.bal_fb.reject_reason = 3U; /* SAFETY_FAULT */
        } else if (expired) {
            g_acq.bal_fb.req_rejected = true;
            g_acq.bal_fb.reject_reason = 14U; /* REQ_STALE_OR_EXPIRED */
        } else if (req->cfg_crc32 != g_acq.cfg.crc32) {
            g_acq.bal_fb.req_rejected = true;
            g_acq.bal_fb.reject_reason = 15U; /* CFG_MISMATCH */
        } else if (!comm_ok) {
            g_acq.bal_fb.req_rejected = true;
            g_acq.bal_fb.reject_reason = 19U; /* COMM_LOSS / BROKEN_CHAIN */
        } else {
            memcpy(req_dcc, req->dev_dcc_mask, sizeof(uint16_t) * KR_AFE_COUNT_MAX);
            g_acq.bal_fb.req_accepted = true;
        }
    } else if ((req != NULL) && req->valid && req->clear_all) {
        g_acq.bal_fb.req_accepted = true;
    }

    memcpy(g_acq.bal_expected_dev_dcc, req_dcc, sizeof(uint16_t) * KR_AFE_COUNT_MAX);
    g_acq.bal_active_emu = g_acq.bal_fb.req_accepted && nonzero_req && !g_acq.bal_fb.req_rejected;

#if defined(KRBMS_TARGET_HOST) && !defined(KRBMS_TARGET_STM32G4)
    if (g_acq.sim_allow_emulated_bal) {
        st = kr_adi_chain_apply_sim_bal_and_verify(&g_acq.chain, req_dcc, obs_dcc);
    } else {
        st = kr_adi_chain_read_cfgb_dcc(&g_acq.chain, obs_dcc);
    }
#else
    st = kr_adi_chain_read_cfgb_dcc(&g_acq.chain, obs_dcc);
#endif

    if (st != KR_OK) {
        g_acq.bal_fb.obs_state_known = false;
        g_acq.bal_fb.state_unverifiable = true;
        *fb_out = g_acq.bal_fb;
        return KR_OK;
    }

    g_acq.bal_fb.obs_state_known = true;
    memcpy(g_acq.bal_fb.obs_dev_dcc_mask, obs_dcc, sizeof(uint16_t) * KR_AFE_COUNT_MAX);
    map_dev_dcc_to_sg_mask(&g_acq.chain.cfg, obs_dcc, g_acq.bal_fb.obs_sg_mask);

    for (d = 0U; (d < g_acq.chain.cfg.device_count) && (d < KR_AFE_COUNT_MAX); d++) {
        uint16_t unexpected = (uint16_t)(obs_dcc[d] & (uint16_t)(~req_dcc[d]));
        uint16_t missing = (uint16_t)(req_dcc[d] & (uint16_t)(~obs_dcc[d]));
        if (unexpected != 0U) {
            g_acq.bal_fb.unintended_active = true;
            g_acq.bal_fb.readback_mismatch = true;
        }
        if (missing != 0U) {
            g_acq.bal_fb.not_achieved = true;
            g_acq.bal_fb.readback_mismatch = true;
        }
    }

    *fb_out = g_acq.bal_fb;
    return KR_OK;
}

kr_status_t kr_afe_acq_get_bal_fb(kr_bal_afe_fb_t *fb_out) {
    if (fb_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_acq.initialized) {
        memset(fb_out, 0, sizeof(*fb_out));
        fb_out->unavailable = true;
        return KR_ERR_NOT_INITIALIZED;
    }
    *fb_out = g_acq.bal_fb;
    return KR_OK;
}
