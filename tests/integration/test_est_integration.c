// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_est_integration.c
 * @brief Integration tests for Data Manager snapshot coherence, fail-closed target, & safety isolation.
 */

#include "unity.h"
#include "kr_cfg_defaults.h"
#include "kr_data_mgr.h"
#include "kr_platform_host.h"
#include "kr_safety.h"
#include "kr_state_est.h"

#include <string.h>

void setUp(void) {
}

void tearDown(void) {
}

static void populate_healthy_dm_inputs(const kr_cfg_bundle_t *cfg,
                                       uint32_t now_ms,
                                       kr_cell_v_snapshot_t *cv,
                                       kr_temp_snapshot_t *tm,
                                       kr_pack_snapshot_t *pk) {
    uint16_t i;
    memset(cv, 0, sizeof(*cv));
    cv->acq_timestamp_ms = now_ms;
    cv->cfg_crc32 = cfg->crc32;
    cv->afe_comm_status = KR_COMM_OK;
    cv->overall_status = KR_MEAS_VALID;
    cv->complete = true;
    cv->valid_count = KR_PACK_SERIES_GROUPS;
    cv->pack_v_sum_mv = 484250UL;
    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        cv->cell_mv[i] = 3725U;
        cv->valid_bitmap[i >> 5U] |= (UINT32_C(1) << (i & 31U));
    }

    memset(tm, 0, sizeof(*tm));
    tm->acq_timestamp_ms = now_ms;
    tm->cfg_crc32 = cfg->crc32;
    tm->afe_comm_status = KR_COMM_OK;
    tm->overall_status = KR_MEAS_VALID;
    tm->active_sensor_count = 20U;
    tm->monitored_physical_cells = KR_MIN_MONITORED_TEMP_CELLS;
    tm->complete = true;
    tm->valid_count = 20U;
    tm->min_temp_ddegc = 250;
    tm->max_temp_ddegc = 250;
    for (i = 0U; i < 20U; i++) {
        tm->temp_ddegc[i] = 250;
        tm->valid_bitmap[i >> 5U] |= (UINT32_C(1) << (i & 31U));
    }

    memset(pk, 0, sizeof(*pk));
    pk->acq_timestamp_ms = now_ms;
    pk->curr_acq_timestamp_ms = now_ms;
    pk->cfg_crc32 = cfg->crc32;
    pk->pack_comm_status = KR_COMM_OK;
    pk->curr_status = KR_MEAS_VALID;
    pk->pack_v_hv_status = KR_MEAS_VALID;
    pk->pack_v_hv_mv = 484250L;
    pk->pack_v_sum_mv = 484250UL;
    pk->pack_v_sum_complete = true;
    pk->pack_v_plausibility_ok = true;
    pk->pack_curr_ma = 0L;
}

void test_est_snapshot_eval_rest_init_duplicate_immunity_and_target_fail_closed(void) {
    kr_cfg_bundle_t cfg;
    kr_est_ext_cfg_t ext;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_est_snapshot_t est;
    kr_est_input_t in;
    kr_est_output_t step_out;
    kr_est_diag_t diag;

    /* 0. Uninitialized & NULL pointer guards before any init */
    memset(&in, 0, sizeof(in));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_state_est_reset(0.5f));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_state_est_step(&in, &step_out));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_state_est_eval_snapshots(0UL, &cv, &tm, &pk, true, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_state_est_eval_snapshots(0UL, &cv, &tm, &pk, true, &est));
    TEST_ASSERT_EQUAL_INT(KR_EST_STATE_UNINITIALIZED, est.est_state);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_state_est_get_diag(&diag));
    TEST_ASSERT_EQUAL_INT(KR_EST_STATE_UNINITIALIZED, diag.est_state);

    /* 1. Target unverified config stays UNAVAILABLE */
    kr_cfg_build_target_unverified_default(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_init(KR_EST_MODEL_PACK_1RC_EKF, &cfg.calib));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_eval_snapshots(100UL, &cv, &tm, &pk, false, &est));
    TEST_ASSERT_EQUAL_INT(KR_EST_STATE_UNAVAILABLE, est.est_state);
    TEST_ASSERT_FALSE(est.soc_valid);
    TEST_ASSERT_FALSE(est.soh_valid);

    /* 2. Rest OCV initialization + multi-rate delta seq immunity */
    kr_host_reset_all();
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_init());
    kr_cfg_build_simulation_default(&cfg);
    cfg.safety.required_temp_sensors = 20U;
    cfg.hw.temp_sensor_count = 20U;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);

    memset(&ext, 0, sizeof(ext));
    ext.model = KR_EST_MODEL_PACK_1RC_EKF;
    kr_est_build_synthetic_p42a_params(&ext.params);
    ext.is_target_hw = false;
    ext.calib_calibrated = true;
    ext.init_soc_frac = -1.0f; /* Force rest OCV init */
    ext.max_meas_age_ms = 250U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_init_ext(&ext));

    populate_healthy_dm_inputs(&cfg, 100UL, &cv, &tm, &pk);
    pk.curr_sample_seq = 1UL;
    pk.cum_charge_ma_ms = 0LL;
    pk.valid_curr_accum_ms = 0UL;
    /* Call 1: consumer latches baseline seq=1 -> STALE until seq advances, or test direct delta */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_eval_snapshots(100UL, &cv, &tm, &pk, true, &est));

    /* Call 2 with seq=2 (dt=100ms, rest 0A @ 484.25 V -> 50.0% OCV init!) */
    populate_healthy_dm_inputs(&cfg, 200UL, &cv, &tm, &pk);
    pk.curr_sample_seq = 2UL;
    pk.cum_charge_ma_ms = 0LL;
    pk.valid_curr_accum_ms = 100UL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_eval_snapshots(200UL, &cv, &tm, &pk, true, &est));
    TEST_ASSERT_EQUAL_INT(KR_EST_STATE_VALID, est.est_state);
    TEST_ASSERT_TRUE(est.soc_valid);
    TEST_ASSERT_FLOAT_WITHIN(0.25f, 50.0f, est.soc_pct);

    /* Repeating seq=2 must return STALE without integrating duplicate charge */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_eval_snapshots(210UL, &cv, &tm, &pk, true, &est));
    TEST_ASSERT_EQUAL_INT(KR_EST_STATE_STALE, est.est_state);
}

void test_est_divergence_never_impacts_mandatory_safety_ov_trip(void) {
    kr_cfg_bundle_t cfg;
    kr_safety_ext_cfg_t saf_ext;
    kr_est_ext_cfg_t est_ext;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_afe_chain_diag_t diag;
    kr_acq_diag_obs_t obs;
    kr_safety_eval_in_t sin;
    kr_safety_snapshot_t ssnap;
    kr_est_snapshot_t est;
    uint16_t k;

    kr_host_reset_all();
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_init());
    kr_cfg_build_simulation_default(&cfg);
    cfg.safety.required_temp_sensors = 20U;
    cfg.hw.temp_sensor_count = 20U;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);

    memset(&saf_ext, 0, sizeof(saf_ext));
    saf_ext.is_target_hw = false;
    saf_ext.sim_allow_logical_auth = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_init_ext(&cfg, &saf_ext));

    memset(&est_ext, 0, sizeof(est_ext));
    est_ext.model = KR_EST_MODEL_PACK_1RC_EKF;
    kr_est_build_synthetic_p42a_params(&est_ext.params);
    est_ext.is_target_hw = false;
    est_ext.calib_calibrated = true;
    est_ext.init_soc_frac = 0.70f;
    est_ext.max_meas_age_ms = 250U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_init_ext(&est_ext));

    memset(&diag, 0, sizeof(diag));
    diag.status = KR_COMM_OK;
    diag.port_a_ok = true;
    diag.port_b_ok = true;
    memset(&obs, 0, sizeof(obs));

    /* Boot to MONITORING */
    for (k = 0U; k < 5U; k++) {
        uint32_t t = UINT32_C(10) * (uint32_t)(k + 1U);
        populate_healthy_dm_inputs(&cfg, t, &cv, &tm, &pk);
        memset(&sin, 0, sizeof(sin));
        sin.cell_v = &cv; sin.temp = &tm; sin.pack = &pk;
        sin.afe_diag = &diag; sin.acq_obs = &obs;
        sin.data_mgr_read_ok = true; sin.sys_mon_all_healthy = true; sin.self_test_passed = true;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(t, &sin, &ssnap));
    }
    TEST_ASSERT_TRUE(ssnap.logical_ams_in_ok_req);

    /* Force estimator divergence (+150 V HV outlier spikes > 5-sigma) concurrent with Cell OV 4.32 V */
    for (k = 0U; k < 4U; k++) {
        populate_healthy_dm_inputs(&cfg, UINT32_C(100) + ((uint32_t)k * UINT32_C(100)), &cv, &tm, &pk);
        pk.pack_v_hv_mv += INT32_C(150000);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_eval_snapshots(
            UINT32_C(100) + ((uint32_t)k * UINT32_C(100)), &cv, &tm, &pk, true, &est));
    }
    TEST_ASSERT_EQUAL_INT(KR_EST_STATE_DIVERGED, est.est_state);
    TEST_ASSERT_TRUE(est.numerical_fault_fallback);

    /* Inject Cell OV 4320 mV and verify Safety Supervisor trips independently on time */
    populate_healthy_dm_inputs(&cfg, 500UL, &cv, &tm, &pk);
    cv.cell_mv[0] = 4320U;
    sin.est_diverged = est.numerical_fault_fallback;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(500UL, &sin, &ssnap));
    populate_healthy_dm_inputs(&cfg, 600UL, &cv, &tm, &pk);
    cv.cell_mv[0] = 4320U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(600UL, &sin, &ssnap));
    TEST_ASSERT_FALSE(ssnap.logical_ams_in_ok_req);
    TEST_ASSERT_TRUE(kr_fault_mask_test(ssnap.latched_fault_mask_lo, 0UL, KR_FLT_CELL_OV));
}

void test_est_snapshot_fallback_stale_and_unavailable_paths(void) {
    kr_cfg_bundle_t cfg;
    kr_est_ext_cfg_t ext;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_est_snapshot_t est;

    kr_host_reset_all();
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_init());
    kr_cfg_build_simulation_default(&cfg);
    cfg.safety.required_temp_sensors = 20U;
    cfg.hw.temp_sensor_count = 20U;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);

    memset(&ext, 0, sizeof(ext));
    ext.model = KR_EST_MODEL_PACK_1RC_EKF;
    kr_est_build_synthetic_p42a_params(&ext.params);
    ext.is_target_hw = false;
    ext.calib_calibrated = true;
    ext.allow_soh_update = true;
    ext.init_soc_frac = 0.50f;
    ext.max_meas_age_ms = 250U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_init_ext(&ext));

    /* Fallback from invalid HV divider to complete 130s sum */
    populate_healthy_dm_inputs(&cfg, 100UL, &cv, &tm, &pk);
    pk.pack_v_hv_status = KR_MEAS_INVALID;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_eval_snapshots(100UL, &cv, &tm, &pk, true, &est));
    TEST_ASSERT_EQUAL_INT(KR_EST_STATE_VALID, est.est_state);
    TEST_ASSERT_TRUE(est.soc_valid);

    /* Both HV divider and cell sum unavailable -> DEGRADED */
    populate_healthy_dm_inputs(&cfg, 200UL, &cv, &tm, &pk);
    pk.pack_v_hv_status = KR_MEAS_INVALID;
    cv.complete = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_eval_snapshots(200UL, &cv, NULL, &pk, true, &est));
    TEST_ASSERT_EQUAL_INT(KR_EST_STATE_DEGRADED, est.est_state);
    TEST_ASSERT_FALSE(est.soc_valid);

    /* Stale pack current measurement -> STALE */
    populate_healthy_dm_inputs(&cfg, 200UL, &cv, &tm, &pk);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_eval_snapshots(1000UL, &cv, &tm, &pk, true, &est));
    TEST_ASSERT_EQUAL_INT(KR_EST_STATE_STALE, est.est_state);
    TEST_ASSERT_FALSE(est.soc_valid);

    /* dm_read_ok == false or NULL cell_v -> UNAVAILABLE */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_eval_snapshots(1100UL, NULL, &tm, &pk, true, &est));
    TEST_ASSERT_EQUAL_INT(KR_EST_STATE_UNAVAILABLE, est.est_state);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_est_snapshot_eval_rest_init_duplicate_immunity_and_target_fail_closed);
    RUN_TEST(test_est_divergence_never_impacts_mandatory_safety_ov_trip);
    RUN_TEST(test_est_snapshot_fallback_stale_and_unavailable_paths);
    return UNITY_END();
}
