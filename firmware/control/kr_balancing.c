// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_balancing.c
 * @brief Passive Cell Balancing Selection, Config Mapping, Session SM & Supervision.
 *
 * Strictly logical selection and supervision only. Physical hardware DCC programming remains
 * inhibited (`kr_bal_hw_authorized() == false`) on unverified targets.
 */

#include "kr_balancing.h"
#include "kr_meas_val.h"
#include "kr_timebase.h"

#include <string.h>

static struct {
    bool initialized;
    bool hw_authorized;
    kr_cfg_bundle_t sys_cfg;
    kr_bal_cfg_t cfg;
    kr_bal_state_t state;
    uint32_t snapshot_gen;
    uint32_t req_gen;
    uint32_t prev_req_mask[KR_BITMAP_WORDS_130];
    bool relax_dwell_started;
    uint32_t relax_start_ms;
    bool session_active;
    uint32_t session_start_ms;
    bool cooldown_active;
    uint32_t cooldown_start_ms;
    uint32_t last_req_ts_ms;
    uint32_t last_req_expiry_ms;
} g_bal;

static bool sg_bit_get(const uint32_t *bm, uint16_t sg) {
    return ((bm[sg >> 5U] >> (sg & 31U)) & 1UL) != 0UL;
}

static void sg_bit_set(uint32_t *bm, uint16_t sg) {
    bm[sg >> 5U] |= (UINT32_C(1) << (sg & 31U));
}

static bool sg_eligible_by_hw_map(const kr_hw_cfg_t *hw, uint16_t sg) {
    uint8_t d;
    for (d = 0U; (d < hw->afe_count) && (d < KR_AFE_COUNT_MAX); d++) {
        uint8_t ch;
        const kr_afe_dev_cfg_t *dev = &hw->afe_map[d];
        for (ch = 0U; ch < KR_AFE_CHANNELS_MAX; ch++) {
            uint16_t bit = (uint16_t)(1U << ch);
            if (((dev->active_channel_mask & dev->balance_capable_mask) & bit) != 0U) {
                if (dev->local_to_global_sg[ch] == (int16_t)sg) {
                    return true;
                }
            }
        }
    }
    return false;
}

static kr_status_t validate_bal_cfg(const kr_bal_ext_cfg_t *ext) {
    const kr_bal_cfg_t *bc;
    if ((ext == NULL) || (ext->sys_cfg == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    bc = &ext->bal_cfg;
    if (bc->is_target_hw && !ext->sys_cfg->hw.bal_hw_verified) {
        return KR_OK; /* Fail-closed target mode initializes cleanly in UNAVAILABLE */
    }
    if ((bc->provenance == KR_CTRL_PROV_UNSPECIFIED) ||
        (bc->start_delta_mv == 0U) ||
        (bc->stop_delta_mv >= bc->start_delta_mv) ||
        (bc->min_cell_mv >= bc->max_cell_mv) ||
        (bc->max_abs_curr_ma < 0L) ||
        (bc->min_temp_ddegc >= bc->max_temp_ddegc) ||
        (kr_time_validate_interval_ms(bc->max_meas_age_ms) != KR_OK) ||
        (bc->max_meas_age_ms == 0U) ||
        (kr_time_validate_interval_ms(bc->max_session_ms) != KR_OK) ||
        (bc->req_ttl_ms == 0U)) {
        return KR_ERR_INVALID_CFG;
    }
    if (bc->is_target_hw && (bc->provenance == KR_CTRL_PROV_SYNTHETIC_SIM)) {
        return KR_ERR_NOT_AUTHORIZED;
    }
    return KR_OK;
}

void kr_bal_build_target_unverified_cfg(kr_bal_cfg_t *cfg_out) {
    if (cfg_out == NULL) {
        return;
    }
    memset(cfg_out, 0, sizeof(*cfg_out));
    cfg_out->provenance = KR_CTRL_PROV_UNSPECIFIED;
    cfg_out->is_target_hw = true;
    cfg_out->sim_allow_logical_bal = false;
    cfg_out->enabled = false;
    cfg_out->max_meas_age_ms = 250U;
    cfg_out->req_ttl_ms = 250U;
}

void kr_bal_build_sim_default_cfg(kr_bal_cfg_t *cfg_out) {
    if (cfg_out == NULL) {
        return;
    }
    memset(cfg_out, 0, sizeof(*cfg_out));
    /* Explicitly marked SYNTHETIC */
    cfg_out->provenance = KR_CTRL_PROV_SYNTHETIC_SIM;
    cfg_out->is_target_hw = false;
    cfg_out->sim_allow_logical_bal = true;
    cfg_out->enabled = true;
    cfg_out->start_delta_mv = 15U;
    cfg_out->stop_delta_mv = 6U;
    cfg_out->min_cell_mv = 3400U;
    cfg_out->max_cell_mv = 4200U;
    cfg_out->max_abs_curr_ma = 5000L;
    cfg_out->relax_dwell_ms = 200UL;
    cfg_out->min_temp_ddegc = 50;  /* 5.0 degC */
    cfg_out->max_temp_ddegc = 450; /* 45.0 degC */
    cfg_out->max_meas_age_ms = 250U;
    cfg_out->max_session_ms = 60000UL;
    cfg_out->cooldown_ms = 1000UL;
    cfg_out->req_ttl_ms = 250U;
    cfg_out->max_concurrent_per_ic = 4U;
    cfg_out->max_concurrent_pack = 16U;
    cfg_out->meas_uncert_v_mv = 2U;
}

kr_status_t kr_bal_init_ext(const kr_bal_ext_cfg_t *ext) {
    kr_afe_map_diag_t map_diag;
    kr_status_t st;

    memset(&g_bal, 0, sizeof(g_bal));
    g_bal.state = KR_BAL_STATE_UNAVAILABLE;

    if ((ext == NULL) || (ext->sys_cfg == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (kr_cfg_validate_afe_map(&ext->sys_cfg->hw, &map_diag) != KR_OK) {
        return KR_ERR_INVALID_CFG;
    }
    st = validate_bal_cfg(ext);
    if (st != KR_OK) {
        return st;
    }

    g_bal.sys_cfg = *ext->sys_cfg;
    g_bal.cfg = ext->bal_cfg;
    if (g_bal.cfg.is_target_hw) {
        g_bal.cfg.sim_allow_logical_bal = false;
    }

    /* Fail closed on physical authorization unless target HW + verified PCB/cal provenance */
    g_bal.hw_authorized = (g_bal.cfg.is_target_hw &&
                           (g_bal.sys_cfg.hw.origin == KR_CFG_ORIGIN_TARGET_HW_VERIFIED) &&
                           g_bal.sys_cfg.hw.bal_hw_verified &&
                           g_bal.sys_cfg.calib.calibrated &&
                           (g_bal.cfg.provenance == KR_CTRL_PROV_PHYSICALLY_VALIDATED));

    if (!g_bal.hw_authorized && !g_bal.cfg.sim_allow_logical_bal) {
        g_bal.state = KR_BAL_STATE_UNAVAILABLE;
    } else if (!g_bal.cfg.enabled) {
        g_bal.state = KR_BAL_STATE_DISABLED;
    } else {
        g_bal.state = KR_BAL_STATE_IDLE;
    }

    g_bal.initialized = true;
    return KR_OK;
}

kr_status_t kr_bal_init(const kr_cfg_bundle_t *cfg) {
    kr_bal_ext_cfg_t ext;
    if (cfg == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(&ext, 0, sizeof(ext));
    ext.sys_cfg = cfg;
    if (cfg->hw.origin == KR_CFG_ORIGIN_SIMULATION) {
        kr_bal_build_sim_default_cfg(&ext.bal_cfg);
    } else {
        kr_bal_build_target_unverified_cfg(&ext.bal_cfg);
    }
    return kr_bal_init_ext(&ext);
}

kr_status_t kr_bal_project_sg_mask_to_afe(const kr_hw_cfg_t *hw,
                                          const uint32_t sg_mask[KR_BITMAP_WORDS_130],
                                          uint16_t dev_dcc_out[KR_AFE_COUNT_MAX],
                                          bool *clipped_invalid_out) {
    uint8_t d;
    uint32_t covered[KR_BITMAP_WORDS_130];

    if ((hw == NULL) || (sg_mask == NULL) || (dev_dcc_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    memset(dev_dcc_out, 0, sizeof(uint16_t) * KR_AFE_COUNT_MAX);
    memset(covered, 0, sizeof(covered));
    if (clipped_invalid_out != NULL) {
        *clipped_invalid_out = false;
    }

    for (d = 0U; (d < hw->afe_count) && (d < KR_AFE_COUNT_MAX); d++) {
        uint8_t ch;
        const kr_afe_dev_cfg_t *dev = &hw->afe_map[d];
        for (ch = 0U; ch < KR_AFE_CHANNELS_MAX; ch++) {
            uint16_t bit = (uint16_t)(1U << ch);
            int16_t mapped_sg = dev->local_to_global_sg[ch];
            if ((mapped_sg >= 0) && (mapped_sg < (int16_t)KR_PACK_SERIES_GROUPS)) {
                if (sg_bit_get(sg_mask, (uint16_t)mapped_sg)) {
                    if (((dev->active_channel_mask & dev->balance_capable_mask) & bit) != 0U) {
                        dev_dcc_out[d] |= bit;
                        sg_bit_set(covered, (uint16_t)mapped_sg);
                    } else if (clipped_invalid_out != NULL) {
                        *clipped_invalid_out = true;
                    }
                }
            }
        }
    }

    if (clipped_invalid_out != NULL) {
        uint16_t sg;
        for (sg = 0U; sg < KR_PACK_SERIES_GROUPS; sg++) {
            if (sg_bit_get(sg_mask, sg) && !sg_bit_get(covered, sg)) {
                *clipped_invalid_out = true;
                break;
            }
        }
    }
    return KR_OK;
}

static void build_selected_mask_with_caps(const kr_cell_v_snapshot_t *cv,
                                          uint16_t v_min_mv,
                                          uint32_t out_mask[KR_BITMAP_WORDS_130],
                                          uint16_t *count_out) {
    uint8_t ic_counts[KR_AFE_COUNT_MAX];
    uint16_t pack_cnt = 0U;
    uint16_t step;

    memset(ic_counts, 0, sizeof(ic_counts));
    memset(out_mask, 0, sizeof(uint32_t) * KR_BITMAP_WORDS_130);

    for (step = 0U; step < KR_PACK_SERIES_GROUPS; step++) {
        uint8_t best_d = 0xFFU;
        uint8_t best_ch = 0xFFU;
        uint16_t best_sg = 0xFFFFU;
        uint16_t best_v = 0U;
        uint8_t d;

        if ((g_bal.cfg.max_concurrent_pack > 0U) &&
            (pack_cnt >= g_bal.cfg.max_concurrent_pack)) {
            break;
        }

        for (d = 0U; (d < g_bal.sys_cfg.hw.afe_count) && (d < KR_AFE_COUNT_MAX); d++) {
            const kr_afe_dev_cfg_t *dev = &g_bal.sys_cfg.hw.afe_map[d];
            uint8_t ch;
            if ((g_bal.cfg.max_concurrent_per_ic > 0U) &&
                (ic_counts[d] >= g_bal.cfg.max_concurrent_per_ic)) {
                continue;
            }
            for (ch = 0U; ch < KR_AFE_CHANNELS_MAX; ch++) {
                uint16_t bit = (uint16_t)(1U << ch);
                int16_t sg_i = dev->local_to_global_sg[ch];
                uint16_t sg;
                uint16_t v_cell;
                uint16_t req_thresh;
                bool was_req;

                if (((dev->active_channel_mask & dev->balance_capable_mask) & bit) == 0U) {
                    continue;
                }
                if ((sg_i < 0) || (sg_i >= (int16_t)KR_PACK_SERIES_GROUPS)) {
                    continue;
                }
                sg = (uint16_t)sg_i;
                if (sg_bit_get(out_mask, sg) || !sg_bit_get(cv->valid_bitmap, sg)) {
                    continue;
                }
                v_cell = cv->cell_mv[sg];
                if ((v_cell < g_bal.cfg.min_cell_mv) || (v_cell > g_bal.cfg.max_cell_mv)) {
                    continue;
                }
                was_req = sg_bit_get(g_bal.prev_req_mask, sg);
                req_thresh = was_req ? g_bal.cfg.stop_delta_mv : g_bal.cfg.start_delta_mv;
                if ((uint32_t)v_cell <= ((uint32_t)v_min_mv + (uint32_t)req_thresh +
                                         (uint32_t)g_bal.cfg.meas_uncert_v_mv)) {
                    continue;
                }
                if (v_cell > best_v) {
                    best_v = v_cell;
                    best_d = d;
                    best_ch = ch;
                    best_sg = sg;
                }
            }
        }

        if (best_sg == 0xFFFFU) {
            break;
        }
        (void)best_ch;
        sg_bit_set(out_mask, best_sg);
        ic_counts[best_d]++;
        pack_cnt++;
    }
    *count_out = pack_cnt;
}

static void populate_fb_snapshot_and_obs(const kr_bal_afe_fb_t *afe_fb,
                                         kr_bal_snapshot_t *bal_out,
                                         kr_bal_safety_obs_t *obs_out) {
    uint16_t sg;
    uint8_t d;
    uint16_t obs_cnt = 0U;

    if (afe_fb == NULL) {
        bal_out->obs_state_known = false;
        return;
    }

    bal_out->obs_state_known = afe_fb->obs_state_known;
    bal_out->acq_mute_active = afe_fb->mute_active;
    bal_out->readback_mismatch = afe_fb->readback_mismatch;
    bal_out->obs_unintended_active = afe_fb->unintended_active;
    bal_out->obs_state_unverifiable = afe_fb->state_unverifiable;
    bal_out->obs_cmd_rejected = afe_fb->req_rejected;
    bal_out->obs_not_achieved = afe_fb->not_achieved;
    bal_out->obs_unavailable = afe_fb->unavailable;

    memcpy(bal_out->active_mask, afe_fb->obs_sg_mask, sizeof(bal_out->active_mask));
    for (d = 0U; d < KR_AFE_COUNT_MAX; d++) {
        bal_out->dev_obs_dcc_mask[d] = afe_fb->obs_dev_dcc_mask[d];
    }
    for (sg = 0U; sg < KR_PACK_SERIES_GROUPS; sg++) {
        if (sg_bit_get(afe_fb->obs_sg_mask, sg)) {
            obs_cnt++;
        }
    }
    bal_out->obs_channel_count = obs_cnt;
    bal_out->bal_active = (obs_cnt > 0U);

    if (obs_out != NULL) {
        obs_out->unavailable = afe_fb->unavailable || !g_bal.hw_authorized;
        obs_out->cmd_rejected = afe_fb->req_rejected;
        obs_out->not_achieved = afe_fb->not_achieved;
        obs_out->unintended_active = afe_fb->unintended_active;
        obs_out->state_unverifiable = afe_fb->state_unverifiable;
        obs_out->readback_mismatch = afe_fb->readback_mismatch;
    }
}

kr_status_t kr_bal_eval(uint32_t now_ms,
                        const kr_cell_v_snapshot_t *cell_v,
                        const kr_temp_snapshot_t *temp,
                        const kr_pack_snapshot_t *pack,
                        const kr_safety_snapshot_t *safety,
                        const kr_bal_afe_fb_t *afe_fb,
                        kr_bal_snapshot_t *bal_out,
                        kr_bal_afe_req_t *req_out,
                        kr_bal_safety_obs_t *obs_out) {
    kr_bal_reason_t reason = KR_BAL_REASON_NONE;
    uint32_t sel_mask[KR_BITMAP_WORDS_130];
    uint16_t sel_cnt = 0U;
    uint16_t v_min = UINT16_MAX;
    bool allow_logical;
    bool clipped = false;
    uint16_t i;

    if (bal_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(bal_out, 0, sizeof(*bal_out));
    bal_out->eval_timestamp_ms = now_ms;
    if (req_out != NULL) {
        memset(req_out, 0, sizeof(*req_out));
        req_out->req_timestamp_ms = now_ms;
        req_out->cfg_crc32 = g_bal.sys_cfg.crc32;
    }
    if (obs_out != NULL) {
        memset(obs_out, 0, sizeof(*obs_out));
    }

    if (!g_bal.initialized) {
        bal_out->bal_state = (uint8_t)KR_BAL_STATE_UNAVAILABLE;
        bal_out->inhibit_reason = (uint8_t)KR_BAL_REASON_HW_UNVERIFIED;
        if (obs_out != NULL) { obs_out->unavailable = true; }
        return KR_ERR_NOT_INITIALIZED;
    }

    g_bal.snapshot_gen++;
    bal_out->generation = g_bal.snapshot_gen;
    bal_out->bal_hw_authorized = g_bal.hw_authorized;
    bal_out->provenance = (uint8_t)g_bal.cfg.provenance;
    bal_out->cfg_crc32 = g_bal.sys_cfg.crc32;

    populate_fb_snapshot_and_obs(afe_fb, bal_out, obs_out);

    /* Supervision feedback fault ALWAYS takes precedence even if disabled/idle */
    if ((afe_fb != NULL) &&
        (afe_fb->unintended_active || afe_fb->readback_mismatch || afe_fb->state_unverifiable)) {
        g_bal.session_active = false;
        g_bal.relax_dwell_started = false;
        memset(g_bal.prev_req_mask, 0, sizeof(g_bal.prev_req_mask));
        g_bal.state = KR_BAL_STATE_FAULTED;
        bal_out->bal_state = (uint8_t)g_bal.state;
        bal_out->inhibit_reason = afe_fb->unintended_active
                                      ? (uint8_t)KR_BAL_REASON_UNINTENDED_ACTIVE
                                      : (afe_fb->readback_mismatch
                                             ? (uint8_t)KR_BAL_REASON_READBACK_MISMATCH
                                             : (uint8_t)KR_BAL_REASON_STATE_UNVERIFIABLE);
        if (req_out != NULL) {
            g_bal.req_gen++;
            req_out->valid = true;
            req_out->clear_all = true;
            req_out->generation = g_bal.req_gen;
            req_out->expiry_ms = now_ms + (uint32_t)g_bal.cfg.req_ttl_ms;
        }
        return KR_OK;
    }

    allow_logical = g_bal.hw_authorized || (!g_bal.cfg.is_target_hw && g_bal.cfg.sim_allow_logical_bal);
    if (!allow_logical) {
        g_bal.session_active = false;
        g_bal.relax_dwell_started = false;
        memset(g_bal.prev_req_mask, 0, sizeof(g_bal.prev_req_mask));
        g_bal.state = KR_BAL_STATE_UNAVAILABLE;
        bal_out->bal_state = (uint8_t)g_bal.state;
        bal_out->inhibit_reason = (uint8_t)KR_BAL_REASON_HW_UNVERIFIED;
        if (obs_out != NULL) { obs_out->unavailable = true; }
        return KR_OK;
    }

    if (!g_bal.cfg.enabled) {
        g_bal.session_active = false;
        g_bal.relax_dwell_started = false;
        memset(g_bal.prev_req_mask, 0, sizeof(g_bal.prev_req_mask));
        g_bal.state = KR_BAL_STATE_DISABLED;
        bal_out->bal_state = (uint8_t)g_bal.state;
        bal_out->inhibit_reason = (uint8_t)KR_BAL_REASON_DISABLED_BY_CFG;
        if (obs_out != NULL) { obs_out->unavailable = true; }
        return KR_OK;
    }

    /* Check mandatory safety, freshness, thermal, and rest-current eligibility */
    do {
        kr_meas_status_t cf = KR_MEAS_INVALID;
        kr_meas_status_t tf = KR_MEAS_INVALID;
        kr_meas_status_t pf = KR_MEAS_INVALID;
        int32_t abs_curr;

        if ((safety == NULL) || !safety->logical_ams_in_ok_req ||
            ((safety->active_fault_mask_lo & ~KR_FLT_NON_CRITICAL_WARN_MASK_LO) != 0UL) ||
            (safety->latched_fault_mask_lo != 0UL) ||
            (safety->active_fault_mask_hi != 0UL) ||
            (safety->latched_fault_mask_hi != 0UL)) {
            reason = KR_BAL_REASON_SAFETY_FAULT;
            break;
        }
        if ((safety->bms_state != (uint8_t)KR_STATE_MONITORING) &&
            (safety->bms_state != (uint8_t)KR_STATE_CHARGING)) {
            reason = KR_BAL_REASON_BMS_STATE_BLOCKED;
            break;
        }
        if ((cell_v == NULL) || !cell_v->complete || (cell_v->overall_status != KR_MEAS_VALID) ||
            (cell_v->valid_count != KR_PACK_SERIES_GROUPS) ||
            (temp == NULL) || !temp->complete || (temp->overall_status != KR_MEAS_VALID) ||
            (temp->valid_count < temp->active_sensor_count) || (temp->active_sensor_count == 0U) ||
            (pack == NULL) || (pack->curr_status != KR_MEAS_VALID) ||
            (pack->pack_comm_status == KR_COMM_FAULT) ||
            (cell_v->afe_comm_status == KR_COMM_FAULT)) {
            reason = KR_BAL_REASON_MEAS_INVALID;
            break;
        }
        (void)kr_meas_eval_freshness_ms(now_ms, cell_v->acq_timestamp_ms, g_bal.cfg.max_meas_age_ms, true, &cf);
        (void)kr_meas_eval_freshness_ms(now_ms, temp->acq_timestamp_ms, g_bal.cfg.max_meas_age_ms, true, &tf);
        (void)kr_meas_eval_freshness_ms(now_ms, pack->curr_acq_timestamp_ms, g_bal.cfg.max_meas_age_ms, true, &pf);
        if ((cf != KR_MEAS_VALID) || (tf != KR_MEAS_VALID) || (pf != KR_MEAS_VALID)) {
            reason = KR_BAL_REASON_MEAS_STALE;
            break;
        }
        if ((temp->min_temp_ddegc < g_bal.cfg.min_temp_ddegc) ||
            (temp->max_temp_ddegc > g_bal.cfg.max_temp_ddegc)) {
            reason = KR_BAL_REASON_TEMP_OUT_OF_RANGE;
            break;
        }
        abs_curr = (pack->pack_curr_ma >= 0L) ? pack->pack_curr_ma : -pack->pack_curr_ma;
        if (abs_curr > g_bal.cfg.max_abs_curr_ma) {
            reason = KR_BAL_REASON_CURRENT_TOO_HIGH;
            break;
        }
    } while (false);

    if (reason != KR_BAL_REASON_NONE) {
        g_bal.session_active = false;
        g_bal.relax_dwell_started = false;
        memset(g_bal.prev_req_mask, 0, sizeof(g_bal.prev_req_mask));
        g_bal.state = KR_BAL_STATE_INHIBITED;
        bal_out->bal_state = (uint8_t)g_bal.state;
        bal_out->inhibit_reason = (uint8_t)reason;
        if (req_out != NULL) {
            g_bal.req_gen++;
            req_out->valid = true;
            req_out->clear_all = true;
            req_out->safety_ok_at_gen = false;
            req_out->provenance = (uint8_t)g_bal.cfg.provenance;
            req_out->generation = g_bal.req_gen;
            req_out->expiry_ms = now_ms + (uint32_t)g_bal.cfg.req_ttl_ms;
        }
        return KR_OK;
    }

    /* Check cooldown & session expiration timers */
    if (g_bal.cooldown_active) {
        if (kr_elapsed_ms(now_ms, g_bal.cooldown_start_ms) < g_bal.cfg.cooldown_ms) {
            g_bal.state = KR_BAL_STATE_INHIBITED;
            bal_out->bal_state = (uint8_t)g_bal.state;
            bal_out->inhibit_reason = (uint8_t)KR_BAL_REASON_COOLDOWN_ACTIVE;
            return KR_OK;
        }
        g_bal.cooldown_active = false;
    }

    if (g_bal.session_active &&
        (kr_elapsed_ms(now_ms, g_bal.session_start_ms) >= g_bal.cfg.max_session_ms)) {
        g_bal.session_active = false;
        g_bal.relax_dwell_started = false;
        memset(g_bal.prev_req_mask, 0, sizeof(g_bal.prev_req_mask));
        g_bal.cooldown_active = true;
        g_bal.cooldown_start_ms = now_ms;
        g_bal.state = KR_BAL_STATE_INHIBITED;
        bal_out->bal_state = (uint8_t)g_bal.state;
        bal_out->inhibit_reason = (uint8_t)KR_BAL_REASON_SESSION_TIMEOUT;
        if (req_out != NULL) {
            g_bal.req_gen++;
            req_out->valid = true;
            req_out->clear_all = true;
            req_out->safety_ok_at_gen = true;
            req_out->provenance = (uint8_t)g_bal.cfg.provenance;
            req_out->generation = g_bal.req_gen;
            req_out->expiry_ms = now_ms + (uint32_t)g_bal.cfg.req_ttl_ms;
        }
        return KR_OK;
    }

    /* Compute hardware-eligible minimum cell voltage as balancing floor */
    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        if (sg_bit_get(cell_v->valid_bitmap, i) && sg_eligible_by_hw_map(&g_bal.sys_cfg.hw, i)) {
            if (cell_v->cell_mv[i] < v_min) {
                v_min = cell_v->cell_mv[i];
            }
        }
    }
    if (v_min == UINT16_MAX) {
        g_bal.state = KR_BAL_STATE_INHIBITED;
        bal_out->bal_state = (uint8_t)g_bal.state;
        bal_out->inhibit_reason = (uint8_t)KR_BAL_REASON_INVALID_MAPPING;
        return KR_OK;
    }

    build_selected_mask_with_caps(cell_v, v_min, sel_mask, &sel_cnt);
    if (sel_cnt == 0U) {
        g_bal.session_active = false;
        g_bal.relax_dwell_started = false;
        memset(g_bal.prev_req_mask, 0, sizeof(g_bal.prev_req_mask));
        g_bal.state = KR_BAL_STATE_IDLE;
        bal_out->bal_state = (uint8_t)g_bal.state;
        bal_out->inhibit_reason = (uint8_t)KR_BAL_REASON_SPREAD_BELOW_THRESH;
        return KR_OK;
    }

    /* Enforce relaxation dwell before starting a fresh balancing session */
    if (!g_bal.session_active) {
        if (!g_bal.relax_dwell_started) {
            g_bal.relax_dwell_started = true;
            g_bal.relax_start_ms = now_ms;
        }
        if (kr_elapsed_ms(now_ms, g_bal.relax_start_ms) < g_bal.cfg.relax_dwell_ms) {
            g_bal.state = KR_BAL_STATE_ELIGIBILITY_CHECK;
            bal_out->bal_state = (uint8_t)g_bal.state;
            bal_out->inhibit_reason = (uint8_t)KR_BAL_REASON_RELAX_DWELL_PENDING;
            return KR_OK;
        }
        g_bal.session_active = true;
        g_bal.session_start_ms = now_ms;
    }

    /* Populate validated logical request & project to AFE device DCC masks */
    memcpy(g_bal.prev_req_mask, sel_mask, sizeof(sel_mask));
    memcpy(bal_out->req_mask, sel_mask, sizeof(sel_mask));
    bal_out->active_channel_count = sel_cnt;
    (void)kr_bal_project_sg_mask_to_afe(&g_bal.sys_cfg.hw, sel_mask, bal_out->dev_req_dcc_mask, &clipped);
    (void)clipped;

    g_bal.req_gen++;
    g_bal.last_req_ts_ms = now_ms;
    g_bal.last_req_expiry_ms = now_ms + (uint32_t)g_bal.cfg.req_ttl_ms;

    if ((afe_fb != NULL) && (afe_fb->last_req_gen == (g_bal.req_gen - UINT32_C(1))) &&
        afe_fb->req_accepted && !afe_fb->req_rejected && !afe_fb->not_achieved &&
        (bal_out->obs_channel_count > 0U)) {
        g_bal.state = KR_BAL_STATE_SIMULATED_ACTIVE;
    } else if ((afe_fb != NULL) && afe_fb->req_rejected) {
        g_bal.state = KR_BAL_STATE_INHIBITED;
        bal_out->inhibit_reason = afe_fb->reject_reason;
    } else {
        g_bal.state = KR_BAL_STATE_REQUEST_PENDING;
    }

    bal_out->bal_state = (uint8_t)g_bal.state;
    bal_out->req_generation = g_bal.req_gen;
    bal_out->req_timestamp_ms = g_bal.last_req_ts_ms;
    bal_out->req_expiry_ms = g_bal.last_req_expiry_ms;
    bal_out->session_elapsed_ms = kr_elapsed_ms(now_ms, g_bal.session_start_ms);

    if (req_out != NULL) {
        req_out->valid = true;
        req_out->clear_all = false;
        req_out->safety_ok_at_gen = true;
        req_out->provenance = (uint8_t)g_bal.cfg.provenance;
        req_out->generation = g_bal.req_gen;
        req_out->req_timestamp_ms = g_bal.last_req_ts_ms;
        req_out->expiry_ms = g_bal.last_req_expiry_ms;
        req_out->cfg_crc32 = g_bal.sys_cfg.crc32;
        memcpy(req_out->req_sg_mask, sel_mask, sizeof(sel_mask));
        memcpy(req_out->dev_dcc_mask, bal_out->dev_req_dcc_mask, sizeof(req_out->dev_dcc_mask));
    }
    return KR_OK;
}

kr_status_t kr_bal_compute(uint32_t now_ms,
                           const kr_bms_sm_output_t *sm_state,
                           const kr_cell_v_snapshot_t *cell_v,
                           const kr_temp_snapshot_t *temp,
                           const kr_safety_snapshot_t *safety,
                           kr_bal_snapshot_t *bal_out) {
    kr_pack_snapshot_t quiet_pack;
    (void)sm_state;
    memset(&quiet_pack, 0, sizeof(quiet_pack));
    quiet_pack.curr_acq_timestamp_ms = now_ms;
    quiet_pack.curr_status = KR_MEAS_VALID;
    quiet_pack.pack_comm_status = KR_COMM_OK;
    return kr_bal_eval(now_ms, cell_v, temp, &quiet_pack, safety, NULL, bal_out, NULL, NULL);
}

bool kr_bal_hw_authorized(void) {
    return g_bal.hw_authorized;
}

kr_bal_state_t kr_bal_get_state(void) {
    return g_bal.state;
}
