// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_safety_sup.c
 * @brief Safety Supervisor Orchestrator (`Task_SafetySup` owner,).
 *
 * Strictly guarantees:
 *  - Zero dependency on SOC/SOH estimator, CAN communication, or event logging completion.
 *  - Zero heap allocation (static BSS context).
 *  - Mandatory logical shutdown executes BEFORE event ring push or Data Manager publication.
 *  - Physical outputs stay unauthorized unless verified target HW config & buffer confirmed.
 */

#include "kr_bms_sm.h"
#include "kr_fault_event.h"
#include "kr_fault_mgr.h"
#include "kr_platform.h"
#include "kr_safety.h"
#include "kr_soa.h"

#include <string.h>

static struct {
    bool initialized;
    bool cfg_valid;
    bool hw_outputs_authorized;
    bool logical_auth;
    bool first_valid_full_scan;
    uint32_t generation;
    kr_cfg_bundle_t cfg;
    kr_safety_ext_cfg_t ext;
    kr_soa_result_t soa;
    kr_fault_mgr_ctx_t fmgr;
    kr_fault_event_ring_t ring;
    kr_bms_sm_output_t sm_out;
} g_sup;

typedef struct {
    kr_fault_id_t id;
    kr_cond_state_t cond;
    uint16_t persist_ms;
    uint16_t recover_ms;
    uint16_t chan_dev;
    int32_t meas_val;
    kr_meas_status_t meas_st;
} kr_sup_eval_row_t;

static kr_status_t record_fault_transition(uint32_t now_ms,
                                           const kr_sup_eval_row_t *row,
                                           bool act_evt,
                                           bool latch_evt,
                                           bool rec_evt) {
    const kr_fault_meta_t *meta = kr_fault_get_meta(row->id);
    kr_fault_event_t evt;
    kr_status_t worst = KR_OK;

    if (!act_evt && !latch_evt && !rec_evt) {
        return KR_OK;
    }

    memset(&evt, 0, sizeof(evt));
    evt.timestamp_ms = now_ms;
    evt.cfg_crc32 = g_sup.cfg.crc32;
    evt.occurrence_count = g_sup.fmgr.records[row->id].occurrence_count;
    evt.fault_id = row->id;
    evt.channel_or_dev = row->chan_dev;
    evt.meas_value = row->meas_val;
    evt.meas_validity = row->meas_st;
    evt.bms_state = (uint8_t)g_sup.sm_out.state;

    if (act_evt) {
        kr_status_t st;
        uint32_t cs;
        evt.event_type = KR_FLT_EVT_ACTIVATE;
        cs = kr_platform_enter_critical();
        st = kr_fault_event_push(&g_sup.ring, &evt,
                                 meta->severity == KR_SEV_CRITICAL_LATCHED);
        kr_platform_exit_critical(cs);
        if (st != KR_OK) {
            worst = st;
        }
    }
    if (latch_evt) {
        kr_status_t st;
        uint32_t cs;
        evt.event_type = KR_FLT_EVT_LATCH;
        cs = kr_platform_enter_critical();
        st = kr_fault_event_push(&g_sup.ring, &evt, true);
        kr_platform_exit_critical(cs);
        if (st != KR_OK) {
            worst = st;
        }
    }
    if (rec_evt) {
        kr_status_t st;
        uint32_t cs;
        evt.event_type = KR_FLT_EVT_RECOVER;
        cs = kr_platform_enter_critical();
        st = kr_fault_event_push(&g_sup.ring, &evt, false);
        kr_platform_exit_critical(cs);
        if (st != KR_OK) {
            worst = st;
        }
    }
    return worst;
}

static void populate_fault_eval_rows(const kr_safety_eval_in_t *in,
                                     const kr_soa_result_t *soa,
                                     bool in_startup_grace,
                                     kr_sup_eval_row_t rows[30],
                                     uint8_t *count_out) {
    const kr_safety_cfg_t *sc = &g_sup.cfg.safety;
    uint8_t n = 0U;
    bool dm_ok = in->data_mgr_read_ok;

    /* 1. Config / auth / internal SW / external HW latch */
    rows[n++] = (kr_sup_eval_row_t){
        KR_FLT_CFG_INVALID_OR_SIM,
        g_sup.cfg_valid ? KR_COND_CLEAR : KR_COND_ASSERTED,
        0U, 0U, 0U, g_sup.cfg_valid ? 1L : 0L, KR_MEAS_VALID
    };
    rows[n++] = (kr_sup_eval_row_t){
        KR_FLT_DATA_MGR_SYNC_TIMEOUT,
        dm_ok ? KR_COND_CLEAR : KR_COND_ASSERTED,
        0U, 0U, 0U, dm_ok ? 0L : 1L, dm_ok ? KR_MEAS_VALID : KR_MEAS_INVALID
    };
    rows[n++] = (kr_sup_eval_row_t){
        KR_FLT_SYS_MON_TASK_FAULT,
        in->sys_mon_all_healthy ? KR_COND_CLEAR : KR_COND_ASSERTED,
        0U, 0U, 0U, in->sys_mon_all_healthy ? 0L : 1L, KR_MEAS_VALID
    };
    rows[n++] = (kr_sup_eval_row_t){
        KR_FLT_EXT_LATCH_ACTIVE,
        (in->ext_latch_known && in->ext_latch_active)
            ? KR_COND_ASSERTED
            : (in->ext_latch_known ? KR_COND_CLEAR : KR_COND_UNKNOWN_INVALID),
        0U, 0U, 0U, in->ext_latch_active ? 1L : 0L, KR_MEAS_VALID
    };

    /* 2. SOA domain threshold & measurement integrity evaluations (UNKNOWN during !dm_ok) */
    if (!g_sup.cfg_valid || !dm_ok) {
        *count_out = n;
        return;
    }

    {
        kr_meas_status_t cv_st = (in->cell_v != NULL) ? in->cell_v->overall_status : KR_MEAS_INVALID;
        kr_meas_status_t tm_st = (in->temp != NULL) ? in->temp->overall_status : KR_MEAS_INVALID;
        kr_meas_status_t pk_st = (in->pack != NULL) ? in->pack->curr_status : KR_MEAS_INVALID;

        /* Cell OV / UV */
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_CELL_OV,
            soa->cell_ov_asserted
                ? KR_COND_ASSERTED
                : (soa->cell_ov_within_clear ? KR_COND_CLEAR : KR_COND_UNKNOWN_INVALID),
            sc->ov_uv_oc_persist_ms, 0U, soa->ov_sg_idx, (int32_t)soa->off_cell_mv, cv_st
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_CELL_UV,
            soa->cell_uv_asserted
                ? KR_COND_ASSERTED
                : (soa->cell_uv_within_clear ? KR_COND_CLEAR : KR_COND_UNKNOWN_INVALID),
            sc->ov_uv_oc_persist_ms, 0U, soa->uv_sg_idx, (int32_t)soa->off_cell_mv, cv_st
        };

        /* Thermal protection (separate discharge & charge modes) */
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_CELL_OT_DISCH,
            soa->cell_ot_disch_asserted
                ? KR_COND_ASSERTED
                : (soa->cell_temp_within_clear ? KR_COND_CLEAR : KR_COND_UNKNOWN_INVALID),
            sc->ot_ut_persist_ms, 0U, soa->ot_sensor_idx, (int32_t)soa->off_temp_ddegc, tm_st
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_CELL_OT_CHG,
            soa->cell_ot_chg_asserted
                ? KR_COND_ASSERTED
                : (soa->cell_temp_within_clear ? KR_COND_CLEAR : KR_COND_UNKNOWN_INVALID),
            sc->ot_ut_persist_ms, 0U, soa->ot_sensor_idx, (int32_t)soa->off_temp_ddegc, tm_st
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_CELL_UT_DISCH,
            soa->cell_ut_disch_asserted
                ? KR_COND_ASSERTED
                : (soa->cell_temp_within_clear ? KR_COND_CLEAR : KR_COND_UNKNOWN_INVALID),
            sc->ot_ut_persist_ms, 0U, soa->ut_sensor_idx, (int32_t)soa->off_temp_ddegc, tm_st
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_CELL_UT_CHG,
            soa->cell_ut_chg_asserted
                ? KR_COND_ASSERTED
                : (soa->cell_temp_within_clear ? KR_COND_CLEAR : KR_COND_UNKNOWN_INVALID),
            sc->ot_ut_persist_ms, 0U, soa->ut_sensor_idx, (int32_t)soa->off_temp_ddegc, tm_st
        };

        /* Current OC discharge (+) and charge (-) separately; HW OC immediate 0 ms */
        {
            bool hw_oc = (in->pack != NULL) && in->pack->oc_hw_alert_active;
            uint16_t oc_p = hw_oc ? 0U : sc->ov_uv_oc_persist_ms;
            rows[n++] = (kr_sup_eval_row_t){
                KR_FLT_PACK_OC_DISCH,
                soa->pack_oc_disch_asserted
                    ? KR_COND_ASSERTED
                    : (soa->pack_oc_within_clear ? KR_COND_CLEAR : KR_COND_UNKNOWN_INVALID),
                oc_p, 0U, 0U, soa->off_curr_ma, pk_st
            };
            rows[n++] = (kr_sup_eval_row_t){
                KR_FLT_PACK_OC_CHG,
                soa->pack_oc_chg_asserted
                    ? KR_COND_ASSERTED
                    : (soa->pack_oc_within_clear ? KR_COND_CLEAR : KR_COND_UNKNOWN_INVALID),
                oc_p, 0U, 0U, soa->off_curr_ma, pk_st
            };
        }

        /* Open/Short sense lines */
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_OPEN_WIRE_CELL,
            soa->open_wire_cell_asserted ? KR_COND_ASSERTED : KR_COND_CLEAR,
            sc->open_wire_persist_ms, 0U, soa->ow_sg_idx, 0L, KR_MEAS_OPEN_WIRE
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_OPEN_SHORT_NTC,
            soa->open_short_ntc_asserted ? KR_COND_ASSERTED : KR_COND_CLEAR,
            sc->open_wire_persist_ms, 0U, soa->bad_ntc_sensor_idx, 0L, KR_MEAS_INVALID
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_CURR_SENSOR_LOSS,
            in_startup_grace
                ? KR_COND_UNKNOWN_INVALID
                : (soa->curr_sensor_loss_asserted ? KR_COND_ASSERTED : KR_COND_CLEAR),
            sc->open_wire_persist_ms, 0U, 0U, soa->off_curr_ma, pk_st
        };

        /* Plausibility & domain stale/invalid supervision */
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_MEAS_PLAUSIBILITY,
            soa->meas_plaus_asserted ? KR_COND_ASSERTED : KR_COND_CLEAR,
            sc->meas_invalid_persist_ms, 0U, 0U, soa->off_pack_diff_mv, pk_st
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_CELL_V_STALE_OR_INVALID,
            (in_startup_grace && !g_sup.first_valid_full_scan)
                ? KR_COND_UNKNOWN_INVALID
                : (soa->cell_v_stale_or_invalid ? KR_COND_ASSERTED : KR_COND_CLEAR),
            (soa->cell_freshness == KR_SOA_STALE_MEAS) ? 0U : sc->meas_invalid_persist_ms,
            0U, 0U, (int32_t)soa->cell_freshness, cv_st
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_TEMP_STALE_OR_INVALID,
            (in_startup_grace && !g_sup.first_valid_full_scan)
                ? KR_COND_UNKNOWN_INVALID
                : (soa->temp_stale_or_invalid ? KR_COND_ASSERTED : KR_COND_CLEAR),
            (soa->temp_freshness == KR_SOA_STALE_MEAS) ? 0U : sc->meas_invalid_persist_ms,
            0U, 0U, (int32_t)soa->temp_freshness, tm_st
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_PACK_STALE_OR_INVALID,
            (in_startup_grace && !g_sup.first_valid_full_scan)
                ? KR_COND_UNKNOWN_INVALID
                : (soa->pack_stale_or_invalid ? KR_COND_ASSERTED : KR_COND_CLEAR),
            (soa->pack_freshness == KR_SOA_STALE_MEAS) ? 0U : sc->meas_invalid_persist_ms,
            0U, 0U, (int32_t)soa->pack_freshness, pk_st
        };
    }

    /* 3. AFE communication & directional isoSPI anti-masking diagnostics */
    if (in->afe_diag != NULL) {
        const kr_afe_chain_diag_t *d = in->afe_diag;
        bool comm_lost = (d->status == KR_COMM_FAULT);
        bool break_seen = (d->broken_chain_detected || !d->port_a_ok || !d->port_b_ok);
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_AFE_COMM_LOSS,
            (in_startup_grace && (d->status == KR_COMM_UNKNOWN))
                ? KR_COND_UNKNOWN_INVALID
                : (comm_lost ? KR_COND_ASSERTED : KR_COND_CLEAR),
            sc->comm_timeout_ms, 0U, d->active_chain_bitmap, (int32_t)d->status, KR_MEAS_INVALID
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_ISOSPI_CHAIN_BREAK,
            break_seen ? KR_COND_ASSERTED : KR_COND_CLEAR,
            sc->link_break_persist_ms, 0U, d->active_chain_bitmap,
            break_seen ? 1L : 0L, KR_MEAS_INVALID
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_AFE_CFG_MISMATCH,
            d->cfg_shadow_mismatch ? KR_COND_ASSERTED : KR_COND_CLEAR,
            0U, 0U, d->active_chain_bitmap, d->cfg_shadow_mismatch ? 1L : 0L, KR_MEAS_INVALID
        };
    }

    if (in->acq_obs != NULL) {
        const kr_acq_diag_obs_t *o = in->acq_obs;
        bool pec_ccnt = ((o->pec_errors > 0UL) || (o->ccnt_errors > 0UL));
        bool dev_rst = (o->dev_resets > 0UL);
        bool dir_latch = (o->port_a_fault_latched || o->port_b_fault_latched);
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_AFE_PEC_CCNT,
            pec_ccnt ? KR_COND_ASSERTED : KR_COND_CLEAR,
            sc->comm_timeout_ms, 0U, 0U, (int32_t)(o->pec_errors + o->ccnt_errors), KR_MEAS_INVALID
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_AFE_DEV_RESET,
            dev_rst ? KR_COND_ASSERTED : KR_COND_CLEAR,
            0U, 0U, 0U, (int32_t)o->dev_resets, KR_MEAS_INVALID
        };
        if (dir_latch && (in->afe_diag == NULL)) {
            rows[n++] = (kr_sup_eval_row_t){
                KR_FLT_ISOSPI_CHAIN_BREAK, KR_COND_ASSERTED,
                sc->link_break_persist_ms, 0U, 0U, 1L, KR_MEAS_INVALID
            };
        }
    }

    /* 4. Balancing safety observation (§14) */
    if (in->bal_obs != NULL) {
        const kr_bal_safety_obs_t *b = in->bal_obs;
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_BAL_READBACK_ERR,
            (b->readback_mismatch || b->state_unverifiable) ? KR_COND_ASSERTED : KR_COND_CLEAR,
            0U, 0U, 0U, 1L, KR_MEAS_INVALID
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_BAL_UNINTENDED,
            b->unintended_active ? KR_COND_ASSERTED : KR_COND_CLEAR,
            0U, 0U, 0U, 1L, KR_MEAS_INVALID
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_BAL_CMD_REJECTED,
            (b->cmd_rejected || b->not_achieved) ? KR_COND_ASSERTED : KR_COND_CLEAR,
            0U, 0U, 0U, 1L, KR_MEAS_VALID
        };
        rows[n++] = (kr_sup_eval_row_t){
            KR_FLT_BAL_UNAVAILABLE,
            b->unavailable ? KR_COND_ASSERTED : KR_COND_CLEAR,
            0U, 0U, 0U, 1L, KR_MEAS_VALID
        };
    }

    /* 5. Non-critical warnings (CAN bus-off / EKF divergence NEVER cause SDC trip) */
    rows[n++] = (kr_sup_eval_row_t){
        KR_FLT_CAN_BUS_OFF,
        in->can_bus_off ? KR_COND_ASSERTED : KR_COND_CLEAR,
        0U, 0U, 0U, in->can_bus_off ? 1L : 0L, KR_MEAS_VALID
    };
    rows[n++] = (kr_sup_eval_row_t){
        KR_FLT_EST_DIVERGENCE,
        in->est_diverged ? KR_COND_ASSERTED : KR_COND_CLEAR,
        0U, 0U, 0U, in->est_diverged ? 1L : 0L, KR_MEAS_VALID
    };

    *count_out = n;
}

kr_status_t kr_safety_init_ext(const kr_cfg_bundle_t *cfg, const kr_safety_ext_cfg_t *ext) {
    bool is_target = (ext != NULL) ? ext->is_target_hw : true;
    bool hw_req = (ext != NULL) ? ext->hw_outputs_authorized : false;
    bool cfg_allows_outputs = false;
    kr_status_t sdc_st;

    memset(&g_sup, 0, sizeof(g_sup));
    if (ext != NULL) {
        g_sup.ext = *ext;
    } else {
        g_sup.ext.is_target_hw = true;
    }

    (void)kr_fault_mgr_init(&g_sup.fmgr);
    (void)kr_fault_event_init(&g_sup.ring);
    (void)kr_bms_sm_init(&g_sup.sm_out);

    if (cfg != NULL) {
        kr_status_t cfg_st = kr_cfg_validate_for_target(cfg, is_target, &cfg_allows_outputs);
        g_sup.cfg = *cfg;
        g_sup.cfg_valid = (cfg_st == KR_OK);
    }

    g_sup.hw_outputs_authorized = (g_sup.cfg_valid && is_target && cfg_allows_outputs && hw_req);
    g_sup.logical_auth = is_target
                             ? g_sup.hw_outputs_authorized
                             : (g_sup.cfg_valid && (ext != NULL) && ext->sim_allow_logical_auth);

    sdc_st = kr_sdc_if_init(g_sup.cfg_valid, g_sup.hw_outputs_authorized);
    if (sdc_st != KR_OK) {
        return sdc_st;
    }

    if (!g_sup.cfg_valid) {
        bool act = false;
        bool lat = false;
        (void)kr_fault_mgr_update(&g_sup.fmgr, KR_FLT_CFG_INVALID_OR_SIM, 0UL,
                                  KR_COND_ASSERTED, 0U, 0U, &act, &lat, NULL);
        {
            kr_sup_eval_row_t row = {
                KR_FLT_CFG_INVALID_OR_SIM, KR_COND_ASSERTED, 0U, 0U, 0U, 0L, KR_MEAS_INVALID
            };
            (void)record_fault_transition(0UL, &row, act, lat, false);
        }
    }

    g_sup.initialized = true;
    return KR_OK;
}

kr_status_t kr_safety_init(const kr_cfg_bundle_t *cfg, bool hw_outputs_authorized) {
    kr_safety_ext_cfg_t ext;
    memset(&ext, 0, sizeof(ext));
    ext.is_target_hw = true;
    ext.hw_outputs_authorized = hw_outputs_authorized;
    ext.sim_allow_logical_auth = false;
    return kr_safety_init_ext(cfg, &ext);
}

bool kr_safety_is_initialized(void) {
    return g_sup.initialized;
}

bool kr_safety_is_fault_latched(void) {
    if (!g_sup.initialized) {
        return kr_fault_mgr_has_critical_latch(NULL);
    }
    return kr_fault_mgr_has_critical_latch(&g_sup.fmgr) ||
           !g_sup.cfg_valid;
}

kr_status_t kr_safety_eval_ext(uint32_t now_ms,
                               const kr_safety_eval_in_t *in,
                               kr_safety_snapshot_t *safety_out) {
    kr_sup_eval_row_t rows[30];
    bool act_flags[30];
    bool lat_flags[30];
    bool rec_flags[30];
    uint8_t row_count = 0U;
    uint8_t i;
    bool in_startup_grace;
    bool crit_latched;
    bool any_buf_overflow = false;
    kr_bms_sm_input_t sm_in;

    if (safety_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }

    memset(safety_out, 0, sizeof(*safety_out));
    if (!g_sup.initialized || (in == NULL)) {
        safety_out->bms_state = (uint8_t)KR_STATE_FAULT_LATCHED;
        safety_out->logical_ams_in_ok_req = false;
        safety_out->hw_outputs_authorized = false;
        return (!g_sup.initialized) ? KR_ERR_NOT_INITIALIZED : KR_ERR_INVALID_ARG;
    }

    in_startup_grace = ((g_sup.sm_out.state == KR_STATE_BOOT) ||
                        (g_sup.sm_out.state == KR_STATE_INITIALIZATION) ||
                        (g_sup.sm_out.state == KR_STATE_SELF_TEST));

    if (g_sup.cfg_valid && in->data_mgr_read_ok) {
        bool is_charging = (g_sup.sm_out.state == KR_STATE_CHARGING);
        (void)kr_soa_evaluate(now_ms, &g_sup.cfg, in->cell_v, in->temp, in->pack,
                              is_charging, &g_sup.soa);
        if (g_sup.soa.cell_v_obs_valid && g_sup.soa.temp_obs_valid && g_sup.soa.curr_obs_valid) {
            g_sup.first_valid_full_scan = true;
        }
    } else {
        memset(&g_sup.soa, 0, sizeof(g_sup.soa));
        g_sup.soa.overall_status = KR_SOA_INVALID_MEAS;
    }

    memset(act_flags, 0, sizeof(act_flags));
    memset(lat_flags, 0, sizeof(lat_flags));
    memset(rec_flags, 0, sizeof(rec_flags));

    populate_fault_eval_rows(in, &g_sup.soa, in_startup_grace, rows, &row_count);
    for (i = 0U; i < row_count; i++) {
        (void)kr_fault_mgr_update(&g_sup.fmgr,
                                  rows[i].id,
                                  now_ms,
                                  rows[i].cond,
                                  rows[i].persist_ms,
                                  rows[i].recover_ms,
                                  &act_flags[i],
                                  &lat_flags[i],
                                  &rec_flags[i]);
    }

    crit_latched = (kr_fault_mgr_has_critical_latch(&g_sup.fmgr) ||
                    (in->ext_latch_known && in->ext_latch_active) ||
                    !g_sup.cfg_valid);

    memset(&sm_in, 0, sizeof(sm_in));
    sm_in.now_ms = now_ms;
    sm_in.cfg_struct_valid = g_sup.cfg_valid;
    sm_in.hw_outputs_authorized = g_sup.logical_auth;
    sm_in.self_test_passed = (g_sup.cfg_valid && in->self_test_passed &&
                              !in->ext_latch_active && in->sys_mon_all_healthy &&
                              in->data_mgr_read_ok);
    sm_in.first_valid_full_scan = g_sup.first_valid_full_scan;
    sm_in.critical_fault_active = crit_latched;
    sm_in.charger_present = in->charger_present;
    sm_in.shutdown_requested = in->shutdown_requested;

    (void)kr_bms_sm_step(&sm_in, &g_sup.sm_out);

    /* Mandatory SDC decision MUST execute BEFORE event logging & DM publish (Invariant 4) */
    (void)kr_sdc_if_set_ext_latch_state(in->ext_latch_known, in->ext_latch_active);
    if (crit_latched) {
        (void)kr_sdc_if_latch_sw_fault();
    }
    (void)kr_sdc_if_set_request(g_sup.sm_out.logical_ams_in_permitted, NULL);

    /* Freeze-frame capture runs strictly after shutdown decision */
    for (i = 0U; i < row_count; i++) {
        if (record_fault_transition(now_ms, &rows[i], act_flags[i], lat_flags[i], rec_flags[i]) != KR_OK) {
            any_buf_overflow = true;
        }
    }
    if (any_buf_overflow || (g_sup.ring.overflow_count > 0UL)) {
        (void)kr_fault_mgr_update(&g_sup.fmgr, KR_FLT_DIAG_BUF_OVERFLOW, now_ms,
                                  KR_COND_ASSERTED, 0U, 0U, NULL, NULL, NULL);
    }

    g_sup.generation++;
    safety_out->eval_timestamp_ms = now_ms;
    safety_out->generation = g_sup.generation;
    safety_out->bms_state = (uint8_t)g_sup.sm_out.state;
    safety_out->logical_ams_in_ok_req = g_sup.sm_out.logical_ams_in_permitted;
    safety_out->hw_outputs_authorized = g_sup.hw_outputs_authorized;
    safety_out->physical_sdc_feedback_known = in->ext_latch_known;
    safety_out->physical_sdc_closed = (in->ext_latch_known && !in->ext_latch_active);
    safety_out->active_fault_mask_lo = g_sup.fmgr.active_mask_lo;
    safety_out->active_fault_mask_hi = g_sup.fmgr.active_mask_hi;
    safety_out->latched_fault_mask_lo = g_sup.fmgr.latched_mask_lo;
    safety_out->latched_fault_mask_hi = g_sup.fmgr.latched_mask_hi;
    safety_out->historical_fault_mask_lo = g_sup.fmgr.historical_mask_lo;
    safety_out->historical_fault_mask_hi = g_sup.fmgr.historical_mask_hi;
    return KR_OK;
}

kr_status_t kr_safety_eval(uint32_t now_ms,
                           const kr_cell_v_snapshot_t *cell_v,
                           const kr_temp_snapshot_t *temp,
                           const kr_pack_snapshot_t *pack,
                           bool sys_mon_all_healthy,
                           kr_safety_snapshot_t *safety_out) {
    kr_safety_eval_in_t in;
    memset(&in, 0, sizeof(in));
    in.cell_v = cell_v;
    in.temp = temp;
    in.pack = pack;
    in.data_mgr_read_ok = ((cell_v != NULL) && (temp != NULL) && (pack != NULL));
    in.sys_mon_all_healthy = sys_mon_all_healthy;
    in.self_test_passed = true;
    return kr_safety_eval_ext(now_ms, &in, safety_out);
}

kr_status_t kr_safety_get_sm_state(uint8_t *state_out,
                                   bool *logical_ams_in_permitted_out,
                                   bool *charging_active_out) {
    if (!g_sup.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (state_out != NULL) {
        *state_out = (uint8_t)g_sup.sm_out.state;
    }
    if (logical_ams_in_permitted_out != NULL) {
        *logical_ams_in_permitted_out = g_sup.sm_out.logical_ams_in_permitted;
    }
    if (charging_active_out != NULL) {
        *charging_active_out = g_sup.sm_out.charging_active;
    }
    return KR_OK;
}

kr_status_t kr_safety_get_soa_result(kr_soa_result_t *soa_out) {
    if (soa_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_sup.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    *soa_out = g_sup.soa;
    return KR_OK;
}

const kr_fault_mgr_ctx_t *kr_safety_get_fault_mgr(void) {
    if (!g_sup.initialized) {
        return NULL;
    }
    return &g_sup.fmgr;
}

kr_status_t kr_safety_pop_event(kr_fault_event_t *evt_out) {
    uint32_t cs;
    kr_status_t st;
    if (!g_sup.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    cs = kr_platform_enter_critical();
    st = kr_fault_event_pop(&g_sup.ring, evt_out);
    kr_platform_exit_critical(cs);
    return st;
}

kr_status_t kr_safety_get_event_stats(uint16_t *pending_count_out,
                                      uint32_t *overflow_count_out,
                                      const kr_fault_event_t **first_critical_out) {
    uint32_t cs;
    if (!g_sup.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    cs = kr_platform_enter_critical();
    if (pending_count_out != NULL) {
        *pending_count_out = g_sup.ring.count;
    }
    if (overflow_count_out != NULL) {
        *overflow_count_out = g_sup.ring.overflow_count;
    }
    if (first_critical_out != NULL) {
        *first_critical_out = kr_fault_event_get_first_critical(&g_sup.ring);
    }
    kr_platform_exit_critical(cs);
    return KR_OK;
}
