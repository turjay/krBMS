// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_balancing.c
 * @brief Unit tests for passive balancing selection, HW mapping, session SM, & supervision (§24).
 */

#include "unity.h"
#include "kr_adi_chain.h"
#include "kr_balancing.h"
#include "kr_cfg_defaults.h"

#include <string.h>

static kr_cfg_bundle_t g_cfg;

void setUp(void) {
}

void tearDown(void) {
}

static void fill_bal_inputs(uint32_t now_ms,
                            kr_cell_v_snapshot_t *cv,
                            kr_temp_snapshot_t *tm,
                            kr_pack_snapshot_t *pk,
                            kr_safety_snapshot_t *saf) {
    uint16_t i;
    memset(cv, 0, sizeof(*cv));
    cv->acq_timestamp_ms = now_ms;
    cv->cfg_crc32 = g_cfg.crc32;
    cv->afe_comm_status = KR_COMM_OK;
    cv->overall_status = KR_MEAS_VALID;
    cv->complete = true;
    cv->valid_count = KR_PACK_SERIES_GROUPS;
    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        cv->cell_mv[i] = 3800U;
        cv->valid_bitmap[i >> 5U] |= (UINT32_C(1) << (i & 31U));
    }

    memset(tm, 0, sizeof(*tm));
    tm->acq_timestamp_ms = now_ms;
    tm->cfg_crc32 = g_cfg.crc32;
    tm->afe_comm_status = KR_COMM_OK;
    tm->overall_status = KR_MEAS_VALID;
    tm->active_sensor_count = 20U;
    tm->valid_count = 20U;
    tm->complete = true;
    tm->min_temp_ddegc = 250;
    tm->max_temp_ddegc = 250;
    for (i = 0U; i < 20U; i++) {
        tm->temp_ddegc[i] = 250;
        tm->valid_bitmap[i >> 5U] |= (UINT32_C(1) << (i & 31U));
    }

    memset(pk, 0, sizeof(*pk));
    pk->acq_timestamp_ms = now_ms;
    pk->curr_acq_timestamp_ms = now_ms;
    pk->cfg_crc32 = g_cfg.crc32;
    pk->pack_comm_status = KR_COMM_OK;
    pk->curr_status = KR_MEAS_VALID;
    pk->pack_curr_ma = 0L;

    memset(saf, 0, sizeof(*saf));
    saf->eval_timestamp_ms = now_ms;
    saf->bms_state = (uint8_t)KR_STATE_MONITORING;
    saf->logical_ams_in_ok_req = true;
}

void test_bal_init_target_fail_closed_and_asym_noncontiguous_mapping(void) {
    kr_bal_ext_cfg_t ext;
    kr_bal_snapshot_t bsnap;
    kr_bal_afe_req_t req;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_safety_snapshot_t saf;
    uint32_t sg_mask[KR_BITMAP_WORDS_130];
    uint16_t dev_dcc[KR_AFE_COUNT_MAX];
    bool clipped = false;
    uint8_t d;

    kr_cfg_build_target_unverified_default(&g_cfg);
    TEST_ASSERT_FALSE(kr_bal_hw_authorized());
    fill_bal_inputs(100UL, &cv, &tm, &pk, &saf);

    /* Uninitialized guard */
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED,
                          kr_bal_eval(100UL, &cv, &tm, &pk, &saf, NULL, &bsnap, &req, NULL));

    /* Target unverified init -> stays UNAVAILABLE */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_init(&g_cfg));
    TEST_ASSERT_FALSE(kr_bal_hw_authorized());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_compute(100UL, NULL, &cv, &tm, &saf, &bsnap));
    TEST_ASSERT_EQUAL_INT(KR_BAL_STATE_UNAVAILABLE, kr_bal_get_state());
    TEST_ASSERT_EQUAL_UINT16(0U, bsnap.active_channel_count);

    /* Asymmetric (14+12 per segment) & non-contiguous channel mapping + unsupported bit reject */
    kr_cfg_build_simulation_default(&g_cfg);
    for (d = 0U; d < 10U; d++) {
        uint8_t ch;
        uint8_t count = ((d % 2U) == 0U) ? 14U : 12U;
        uint16_t sg_base = (uint16_t)((d / 2U) * 26U + (((d % 2U) == 0U) ? 0U : 14U));
        g_cfg.hw.afe_map[d].active_channel_mask = 0U;
        g_cfg.hw.afe_map[d].balance_capable_mask = 0U;
        for (ch = 0U; ch < KR_AFE_CHANNELS_MAX; ch++) {
            g_cfg.hw.afe_map[d].local_to_global_sg[ch] = -1;
        }
        /* Reversed / non-contiguous placement skipping ch 0 on even ICs */
        for (ch = 0U; ch < count; ch++) {
            uint8_t phys_ch = ((d % 2U) == 0U) ? (uint8_t)(ch + 1U) : ch;
            g_cfg.hw.afe_map[d].active_channel_mask |= (uint16_t)(1U << phys_ch);
            g_cfg.hw.afe_map[d].balance_capable_mask |= (uint16_t)(1U << phys_ch);
            g_cfg.hw.afe_map[d].local_to_global_sg[phys_ch] = (int16_t)(sg_base + ch);
        }
        g_cfg.hw.afe_map[d].unused_short_expected_mask = (uint16_t)(~g_cfg.hw.afe_map[d].active_channel_mask);
    }
    /* Clear balance_capable on dev 0 phys ch 1 (SG 0) */
    g_cfg.hw.afe_map[0].balance_capable_mask &= (uint16_t)(~(1U << 1U));
    g_cfg.crc32 = kr_cfg_compute_crc32(&g_cfg);

    memset(sg_mask, 0, sizeof(sg_mask));
    sg_mask[0] = (UINT32_C(1) << 0U) | (UINT32_C(1) << 1U); /* SG 0 unsupported, SG 1 on dev 0 phys ch 2! */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_project_sg_mask_to_afe(&g_cfg.hw, sg_mask, dev_dcc, &clipped));
    TEST_ASSERT_TRUE(clipped); /* Unsupported SG 0 MUST be clipped cleanly */
    TEST_ASSERT_EQUAL_HEX16((1U << 2U), dev_dcc[0]);

    /* Config validation rejection tests */
    memset(&ext, 0, sizeof(ext));
    ext.sys_cfg = &g_cfg;
    kr_bal_build_sim_default_cfg(&ext.bal_cfg);
    ext.bal_cfg.stop_delta_mv = ext.bal_cfg.start_delta_mv; /* Invalid hysteresis */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_bal_init_ext(&ext));
}

void test_bal_selection_hysteresis_dwell_timeout_inhibition_and_fb_faults(void) {
    kr_bal_ext_cfg_t ext;
    kr_bal_snapshot_t bsnap;
    kr_bal_afe_req_t req;
    kr_bal_afe_fb_t fb;
    kr_bal_safety_obs_t obs;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_safety_snapshot_t saf;

    kr_cfg_build_simulation_default(&g_cfg);
    g_cfg.crc32 = kr_cfg_compute_crc32(&g_cfg);
    memset(&ext, 0, sizeof(ext));
    ext.sys_cfg = &g_cfg;
    kr_bal_build_sim_default_cfg(&ext.bal_cfg);
    ext.bal_cfg.max_session_ms = 500UL;
    ext.bal_cfg.cooldown_ms = 300UL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_init_ext(&ext));

    /* 1. Equal cell voltages -> IDLE / SPREAD_BELOW_THRESH */
    fill_bal_inputs(100UL, &cv, &tm, &pk, &saf);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(100UL, &cv, &tm, &pk, &saf, NULL, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_STATE_IDLE, bsnap.bal_state);
    TEST_ASSERT_EQUAL_INT(KR_BAL_REASON_SPREAD_BELOW_THRESH, bsnap.inhibit_reason);

    /* 2. Synthetic imbalance (+25 mV on SG 5, +10 mV hysteresis test on SG 6) -> Dwell pending then REQUEST_PENDING */
    cv.cell_mv[5] = 3825U;
    cv.cell_mv[6] = 3810U; /* Below 15+2 uncert = 17 mV start, above 6+2=8 mV stop */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(200UL, &cv, &tm, &pk, &saf, NULL, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_STATE_ELIGIBILITY_CHECK, bsnap.bal_state);
    TEST_ASSERT_FALSE(req.valid);

    cv.acq_timestamp_ms = 450UL; tm.acq_timestamp_ms = 450UL; pk.curr_acq_timestamp_ms = 450UL; saf.eval_timestamp_ms = 450UL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(450UL, &cv, &tm, &pk, &saf, NULL, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_STATE_REQUEST_PENDING, bsnap.bal_state);
    TEST_ASSERT_TRUE(req.valid);
    TEST_ASSERT_EQUAL_UINT16(1U, bsnap.active_channel_count); /* Only SG 5 */

    /* Hysteresis hold at +10 mV delta on SG 5 */
    cv.cell_mv[5] = 3810U;
    cv.acq_timestamp_ms = 550UL; tm.acq_timestamp_ms = 550UL; pk.curr_acq_timestamp_ms = 550UL; saf.eval_timestamp_ms = 550UL;
    memset(&fb, 0, sizeof(fb));
    fb.last_req_gen = req.generation;
    fb.obs_state_known = true;
    fb.req_accepted = true;
    fb.obs_dev_dcc_mask[0] = req.dev_dcc_mask[0];
    fb.obs_sg_mask[0] = (UINT32_C(1) << 5U);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(550UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_STATE_SIMULATED_ACTIVE, bsnap.bal_state);
    TEST_ASSERT_TRUE(bsnap.bal_active);
    TEST_ASSERT_EQUAL_UINT16(1U, bsnap.obs_channel_count);

    /* 3. Session expiration triggers cooldown & clear_all request */
    cv.acq_timestamp_ms = 1000UL; tm.acq_timestamp_ms = 1000UL; pk.curr_acq_timestamp_ms = 1000UL; saf.eval_timestamp_ms = 1000UL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(1000UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_STATE_INHIBITED, bsnap.bal_state);
    TEST_ASSERT_EQUAL_INT(KR_BAL_REASON_SESSION_TIMEOUT, bsnap.inhibit_reason);
    TEST_ASSERT_TRUE(req.clear_all);

    /* 4. Unintended feedback triggers FAULTED + clear_all + safety obs */
    memset(&fb, 0, sizeof(fb));
    fb.unintended_active = true;
    fb.readback_mismatch = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(1100UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_STATE_FAULTED, bsnap.bal_state);
    TEST_ASSERT_TRUE(obs.unintended_active);
    TEST_ASSERT_TRUE(req.clear_all);

    /* 5. High current & overtemp inhibitions */
    memset(&fb, 0, sizeof(fb));
    fill_bal_inputs(2000UL, &cv, &tm, &pk, &saf);
    cv.cell_mv[5] = 3830U;
    pk.pack_curr_ma = 25000L; /* > 5000 mA */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(2000UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_REASON_CURRENT_TOO_HIGH, bsnap.inhibit_reason);

    pk.pack_curr_ma = 0L;
    tm.max_temp_ddegc = 520; /* > 45.0 C */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(2100UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_REASON_TEMP_OUT_OF_RANGE, bsnap.inhibit_reason);
}

void test_bal_guards_inhibits_cooldown_rejects_caps_and_legacy(void) {
    kr_bal_ext_cfg_t ext;
    kr_bal_snapshot_t bsnap;
    kr_bal_afe_req_t req;
    kr_bal_afe_fb_t fb;
    kr_bal_safety_obs_t obs;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_safety_snapshot_t saf;
    uint32_t sg_mask[KR_BITMAP_WORDS_130];
    uint16_t dev_dcc[KR_AFE_COUNT_MAX];
    bool clipped = false;
    uint16_t i;

    /* 1. NULL & invalid config guards */
    kr_bal_build_target_unverified_cfg(NULL);
    kr_bal_build_sim_default_cfg(NULL);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_bal_init(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_bal_init_ext(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_bal_project_sg_mask_to_afe(NULL, sg_mask, dev_dcc, &clipped));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_bal_eval(0UL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL));

    kr_cfg_build_simulation_default(&g_cfg);
    g_cfg.hw.afe_count = 0U;
    memset(&ext, 0, sizeof(ext));
    ext.sys_cfg = &g_cfg;
    kr_bal_build_sim_default_cfg(&ext.bal_cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_bal_init_ext(&ext));

    kr_cfg_build_simulation_default(&g_cfg);
    ext.bal_cfg.is_target_hw = true;
    g_cfg.hw.bal_hw_verified = true;
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_bal_init_ext(&ext));

    /* kr_bal_init with non-target config runs sim defaults, disabled if enabled==false */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_init(&g_cfg));
    TEST_ASSERT_EQUAL_INT(KR_BAL_STATE_IDLE, kr_bal_get_state());

    kr_bal_build_sim_default_cfg(&ext.bal_cfg);
    ext.bal_cfg.enabled = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_init_ext(&ext));
    TEST_ASSERT_EQUAL_INT(KR_BAL_STATE_DISABLED, kr_bal_get_state());
    fill_bal_inputs(100UL, &cv, &tm, &pk, &saf);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(100UL, &cv, &tm, &pk, &saf, NULL, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_STATE_DISABLED, bsnap.bal_state);
    TEST_ASSERT_EQUAL_INT(KR_BAL_REASON_DISABLED_BY_CFG, bsnap.inhibit_reason);

    /* 2. Enabled controller: feedback readback mismatch & unverifiable faults */
    kr_bal_build_sim_default_cfg(&ext.bal_cfg);
    ext.bal_cfg.relax_dwell_ms = 20UL;
    ext.bal_cfg.max_session_ms = 100UL;
    ext.bal_cfg.cooldown_ms = 100UL;
    ext.bal_cfg.max_concurrent_per_ic = 2U;
    ext.bal_cfg.max_concurrent_pack = 3U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_init_ext(&ext));

    memset(&fb, 0, sizeof(fb));
    fb.readback_mismatch = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(100UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_REASON_READBACK_MISMATCH, bsnap.inhibit_reason);

    memset(&fb, 0, sizeof(fb));
    fb.state_unverifiable = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(110UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_REASON_STATE_UNVERIFIABLE, bsnap.inhibit_reason);

    /* 3. Safety fault, BMS state blocked, invalid meas, stale meas */
    memset(&fb, 0, sizeof(fb));
    saf.logical_ams_in_ok_req = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(120UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_REASON_SAFETY_FAULT, bsnap.inhibit_reason);

    saf.logical_ams_in_ok_req = true;
    saf.bms_state = (uint8_t)KR_STATE_FAULT_LATCHED;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(130UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_REASON_BMS_STATE_BLOCKED, bsnap.inhibit_reason);

    saf.bms_state = (uint8_t)KR_STATE_CHARGING;
    cv.complete = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(140UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_REASON_MEAS_INVALID, bsnap.inhibit_reason);

    fill_bal_inputs(100UL, &cv, &tm, &pk, &saf);
    saf.eval_timestamp_ms = 500UL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(500UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_REASON_MEAS_STALE, bsnap.inhibit_reason);

    /* 4. Per-IC & pack concurrent cap clipping + request rejection + cooldown active & clear */
    fill_bal_inputs(600UL, &cv, &tm, &pk, &saf);
    for (i = 0U; i < 6U; i++) {
        cv.cell_mv[i * 13U] = (uint16_t)(3850U + i * 5U);
        cv.cell_mv[i * 13U + 1U] = 3840U;
        cv.cell_mv[i * 13U + 2U] = 3840U;
    }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(600UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_STATE_ELIGIBILITY_CHECK, bsnap.bal_state);

    fill_bal_inputs(650UL, &cv, &tm, &pk, &saf);
    for (i = 0U; i < 6U; i++) {
        cv.cell_mv[i * 13U] = (uint16_t)(3850U + i * 5U);
        cv.cell_mv[i * 13U + 1U] = 3840U;
        cv.cell_mv[i * 13U + 2U] = 3840U;
    }
    fb.req_rejected = true;
    fb.reject_reason = (uint8_t)KR_BAL_REASON_CFG_MISMATCH;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(650UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_STATE_INHIBITED, bsnap.bal_state);
    TEST_ASSERT_EQUAL_UINT16(3U, bsnap.active_channel_count);

    /* Session expires at 760 ms -> enters cooldown; 800 ms stays in COOLDOWN_ACTIVE; 900 ms recovers */
    memset(&fb, 0, sizeof(fb));
    fill_bal_inputs(760UL, &cv, &tm, &pk, &saf);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(760UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_REASON_SESSION_TIMEOUT, bsnap.inhibit_reason);

    fill_bal_inputs(800UL, &cv, &tm, &pk, &saf);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(800UL, &cv, &tm, &pk, &saf, &fb, &bsnap, &req, &obs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_REASON_COOLDOWN_ACTIVE, bsnap.inhibit_reason);

    fill_bal_inputs(900UL, &cv, &tm, &pk, &saf);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_compute(900UL, NULL, &cv, &tm, &saf, &bsnap));
    TEST_ASSERT_EQUAL_INT(KR_BAL_STATE_IDLE, bsnap.bal_state);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_bal_init_target_fail_closed_and_asym_noncontiguous_mapping);
    RUN_TEST(test_bal_selection_hysteresis_dwell_timeout_inhibition_and_fb_faults);
    RUN_TEST(test_bal_guards_inhibits_cooldown_rejects_caps_and_legacy);
    return UNITY_END();
}
