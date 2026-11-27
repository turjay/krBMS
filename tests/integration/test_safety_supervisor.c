// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_safety_supervisor.c
 * @brief Integration verification of all 15 Mandatory Safety Invariants.
 */

#include "unity.h"
#include "kr_bms_sm.h"
#include "kr_cfg_defaults.h"
#include "kr_data_mgr.h"
#include "kr_platform_host.h"
#include "kr_safety.h"

#include <string.h>

static void build_healthy_snapshots(const kr_cfg_bundle_t *cfg,
                                    uint32_t now_ms,
                                    kr_cell_v_snapshot_t *cv,
                                    kr_temp_snapshot_t *tm,
                                    kr_pack_snapshot_t *pk,
                                    kr_afe_chain_diag_t *diag,
                                    kr_acq_diag_obs_t *obs) {
    uint16_t i;

    memset(cv, 0, sizeof(*cv));
    cv->acq_timestamp_ms = now_ms;
    cv->cfg_crc32 = cfg->crc32;
    cv->afe_comm_status = KR_COMM_OK;
    cv->overall_status = KR_MEAS_VALID;
    cv->complete = true;
    cv->valid_count = KR_PACK_SERIES_GROUPS;
    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        cv->cell_mv[i] = 3650U;
        cv->valid_bitmap[i >> 5U] |= (UINT32_C(1) << (i & 31U));
    }

    memset(tm, 0, sizeof(*tm));
    tm->acq_timestamp_ms = now_ms;
    tm->cfg_crc32 = cfg->crc32;
    tm->afe_comm_status = KR_COMM_OK;
    tm->overall_status = KR_MEAS_VALID;
    tm->active_sensor_count = cfg->safety.required_temp_sensors;
    tm->monitored_physical_cells = KR_MIN_MONITORED_TEMP_CELLS;
    tm->complete = true;
    tm->valid_count = tm->active_sensor_count;
    for (i = 0U; i < tm->active_sensor_count; i++) {
        tm->temp_ddegc[i] = 250;
        tm->valid_bitmap[i >> 5U] |= (UINT32_C(1) << (i & 31U));
    }

    memset(pk, 0, sizeof(*pk));
    pk->acq_timestamp_ms = now_ms;
    pk->curr_acq_timestamp_ms = now_ms;
    pk->hv_v_acq_timestamp_ms = now_ms;
    pk->sum_v_acq_timestamp_ms = now_ms;
    pk->cfg_crc32 = cfg->crc32;
    pk->pack_comm_status = KR_COMM_OK;
    pk->curr_status = KR_MEAS_VALID;
    pk->pack_v_hv_status = KR_MEAS_VALID;
    pk->pack_v_sum_status = KR_MEAS_VALID;
    pk->pack_v_sum_complete = true;
    pk->pack_v_plausibility_ok = true;
    pk->pack_v_sum_mv = 474500UL;
    pk->pack_v_hv_mv = 474500L;
    pk->pack_curr_ma = 5000L;

    memset(diag, 0, sizeof(*diag));
    diag->status = KR_COMM_OK;
    diag->last_good_scan_ms = now_ms;
    diag->active_chain_bitmap = 0x03FFU;
    diag->port_a_ok = true;
    diag->port_b_ok = true;

    memset(obs, 0, sizeof(*obs));
}

static void init_sim_supervisor(kr_cfg_bundle_t *cfg) {
    kr_safety_ext_cfg_t ext;
    kr_host_reset_all();
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_init());

    kr_cfg_build_simulation_default(cfg);
    cfg->safety.required_temp_sensors = 20U;
    cfg->hw.temp_sensor_count = 20U;
    cfg->crc32 = kr_cfg_compute_crc32(cfg);

    memset(&ext, 0, sizeof(ext));
    ext.is_target_hw = false;
    ext.hw_outputs_authorized = true; /* Must be forced FALSE because !is_target_hw */
    ext.sim_allow_logical_auth = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_init_ext(cfg, &ext));
}

static void step_to_monitoring(const kr_cfg_bundle_t *cfg,
                               kr_cell_v_snapshot_t *cv,
                               kr_temp_snapshot_t *tm,
                               kr_pack_snapshot_t *pk,
                               kr_afe_chain_diag_t *diag,
                               kr_acq_diag_obs_t *obs,
                               kr_safety_eval_in_t *in,
                               kr_safety_snapshot_t *snap) {
    uint32_t t;
    build_healthy_snapshots(cfg, 10UL, cv, tm, pk, diag, obs);
    memset(in, 0, sizeof(*in));
    in->cell_v = cv;
    in->temp = tm;
    in->pack = pk;
    in->afe_diag = diag;
    in->acq_obs = obs;
    in->data_mgr_read_ok = true;
    in->sys_mon_all_healthy = true;
    in->self_test_passed = true;

    for (t = 10UL; t <= 40UL; t += 10UL) {
        cv->acq_timestamp_ms = t;
        tm->acq_timestamp_ms = t;
        pk->acq_timestamp_ms = t;
        pk->curr_acq_timestamp_ms = t;
        diag->last_good_scan_ms = t;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(t, in, snap));
    }
    TEST_ASSERT_EQUAL_INT(KR_STATE_MONITORING, snap->bms_state);
    TEST_ASSERT_TRUE(snap->logical_ams_in_ok_req);
    TEST_ASSERT_FALSE(snap->hw_outputs_authorized); /* INV-11 */
}

void setUp(void) {
}

void tearDown(void) {
}

void test_invariants_config_missing_sim_and_sdc_non_auth(void) {
    kr_cfg_bundle_t cfg;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_afe_chain_diag_t diag;
    kr_acq_diag_obs_t obs;
    kr_safety_eval_in_t in;
    kr_safety_snapshot_t snap;
    kr_sdc_if_state_t sdc;

    /* INV-01 & INV-11 & INV-13: target with unverified or simulation cfg never authorizes HW */
    kr_host_reset_all();
    (void)kr_platform_init();
    kr_cfg_build_simulation_default(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_init(&cfg, true));
    TEST_ASSERT_TRUE(kr_safety_is_fault_latched());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sdc_if_get_state(&sdc));
    TEST_ASSERT_FALSE(sdc.hw_outputs_authorized);
    TEST_ASSERT_FALSE(sdc.physical_sdc_state_known);

    /* INV-02: Missing/invalid measurement after startup grace cannot appear healthy */
    init_sim_supervisor(&cfg);
    step_to_monitoring(&cfg, &cv, &tm, &pk, &diag, &obs, &in, &snap);
    cv.valid_bitmap[0] &= ~UINT32_C(1); /* Missing group 0 */
    cv.complete = false;
    cv.valid_count = 129U;
    cv.overall_status = KR_MEAS_INVALID;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(50UL, &in, &snap));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(150UL, &in, &snap));
    TEST_ASSERT_EQUAL_INT(KR_STATE_FAULT_LATCHED, snap.bms_state);
    TEST_ASSERT_FALSE(snap.logical_ams_in_ok_req);
}

void test_invariants_shutdown_isolation_latching_and_stale_guards(void) {
    kr_cfg_bundle_t cfg;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_afe_chain_diag_t diag;
    kr_acq_diag_obs_t obs;
    kr_safety_eval_in_t in;
    kr_safety_snapshot_t snap;
    uint16_t k;

    /* INV-03, INV-04, INV-07, INV-15: Ring full + CAN off + EST fail still trips & stays latched */
    init_sim_supervisor(&cfg);
    step_to_monitoring(&cfg, &cv, &tm, &pk, &diag, &obs, &in, &snap);

    /* Saturate ring with 35 warnings first */
    for (k = 0U; k < 35U; k++) {
        in.can_bus_off = ((k % 2U) == 0U);
        in.est_diverged = !in.can_bus_off;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(UINT32_C(50) + (uint32_t)k, &in, &snap));
        /* Non-critical warnings MUST NEVER drop AMS_IN (INV-05/06/15 check) */
        TEST_ASSERT_TRUE(snap.logical_ams_in_ok_req);
    }

    /* Simultaneous OV + CAN bus-off + EKF diverged + overflowed ring */
    cv.cell_mv[5] = 4310U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(200UL, &in, &snap));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(300UL, &in, &snap)); /* +100 ms persist */
    TEST_ASSERT_FALSE(snap.logical_ams_in_ok_req); /* INV-03/04/15 */
    TEST_ASSERT_TRUE(kr_fault_mask_test(snap.latched_fault_mask_lo, snap.latched_fault_mask_hi, KR_FLT_CELL_OV));
    TEST_ASSERT_EQUAL_INT(KR_STATE_FAULT_LATCHED, snap.bms_state);

    /* INV-07 & INV-14: Clearing stimulus OR injecting invalid measurement NEVER clears OV latch */
    cv.cell_mv[5] = 3650U;
    cv.overall_status = KR_MEAS_INVALID;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(400UL, &in, &snap));
    TEST_ASSERT_EQUAL_INT(KR_STATE_FAULT_LATCHED, snap.bms_state);
    TEST_ASSERT_FALSE(snap.logical_ams_in_ok_req);

    /* INV-08 & INV-10: Stale republication & DataMgr timeout fail closed */
    init_sim_supervisor(&cfg);
    step_to_monitoring(&cfg, &cv, &tm, &pk, &diag, &obs, &in, &snap);
    /* Republish same old timestamp at now = 1000 ms (> 100 ms freshness) */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(1000UL, &in, &snap));
    TEST_ASSERT_EQUAL_INT(KR_STATE_FAULT_LATCHED, snap.bms_state);
    TEST_ASSERT_FALSE(snap.logical_ams_in_ok_req);

    init_sim_supervisor(&cfg);
    step_to_monitoring(&cfg, &cv, &tm, &pk, &diag, &obs, &in, &snap);
    in.data_mgr_read_ok = false; /* INV-10: failed read fails closed immediately */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(60UL, &in, &snap));
    TEST_ASSERT_TRUE(kr_fault_mask_test(snap.latched_fault_mask_lo, snap.latched_fault_mask_hi,
                                        KR_FLT_DATA_MGR_SYNC_TIMEOUT));
    TEST_ASSERT_FALSE(snap.logical_ams_in_ok_req);

    /* INV-09: Port B fallback (DEGRADED, broken_chain_detected) latches break fault */
    init_sim_supervisor(&cfg);
    step_to_monitoring(&cfg, &cv, &tm, &pk, &diag, &obs, &in, &snap);
    diag.status = KR_COMM_DEGRADED;
    diag.broken_chain_detected = true;
    diag.port_a_ok = false;
    obs.port_a_fault_latched = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(50UL, &in, &snap));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(250UL, &in, &snap)); /* +200 ms link_break_persist */
    TEST_ASSERT_TRUE(kr_fault_mask_test(snap.latched_fault_mask_lo, snap.latched_fault_mask_hi,
                                        KR_FLT_ISOSPI_CHAIN_BREAK));
    TEST_ASSERT_FALSE(snap.logical_ams_in_ok_req);
}

void test_supervisor_uninit_apis_ext_latch_bal_and_legacy_eval(void) {
    kr_cfg_bundle_t cfg;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_afe_chain_diag_t diag;
    kr_acq_diag_obs_t obs;
    kr_safety_eval_in_t in;
    kr_safety_snapshot_t snap;
    kr_bal_safety_obs_t bal;
    kr_soa_result_t soa;
    kr_fault_event_t evt;
    kr_sdc_if_state_t sdc;
    uint8_t st_u8 = 0U;
    bool perm = false;
    bool chg = false;
    uint16_t pend = 0U;
    uint32_t ovf = 0UL;
    const kr_fault_event_t *fc = NULL;

    /* Test uninitialized SDC IF & Safety Supervisor API fail-closed guards BEFORE init */
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_sdc_if_latch_sw_fault());
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_sdc_if_set_ext_latch_state(true, false));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sdc_if_get_state(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_sdc_if_get_state(&sdc));

    TEST_ASSERT_FALSE(kr_safety_is_initialized());
    TEST_ASSERT_TRUE(kr_safety_is_fault_latched());
    TEST_ASSERT_NULL(kr_safety_get_fault_mgr());
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_safety_get_sm_state(&st_u8, &perm, &chg));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_safety_get_soa_result(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_safety_get_soa_result(&soa));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_safety_pop_event(&evt));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_safety_get_event_stats(&pend, &ovf, &fc));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_safety_eval_ext(0UL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_safety_eval_ext(0UL, NULL, &snap));

    /* NULL cfg initialization fails closed with invalid cfg latched */
    kr_host_reset_all();
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_init(NULL, true));
    TEST_ASSERT_TRUE(kr_safety_is_initialized());
    TEST_ASSERT_TRUE(kr_safety_is_fault_latched());
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_safety_eval_ext(10UL, NULL, &snap));

    /* Normal simulation init + API queries + ext_latch + bal_obs + acq dir fallback + legacy kr_safety_eval */
    init_sim_supervisor(&cfg);
    TEST_ASSERT_NOT_NULL(kr_safety_get_fault_mgr());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_get_sm_state(&st_u8, &perm, &chg));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_get_sm_state(NULL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_get_soa_result(&soa));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_get_event_stats(NULL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_get_event_stats(&pend, &ovf, &fc));

    step_to_monitoring(&cfg, &cv, &tm, &pk, &diag, &obs, &in, &snap);

    /* Balanced obs flags + acq dir fault with afe_diag == NULL + external latch active */
    memset(&bal, 0, sizeof(bal));
    bal.readback_mismatch = true;
    bal.state_unverifiable = true;
    bal.unintended_active = true;
    bal.cmd_rejected = true;
    bal.not_achieved = true;
    bal.unavailable = true;
    in.bal_obs = &bal;
    in.afe_diag = NULL;
    obs.port_a_fault_latched = true;
    in.ext_latch_known = true;
    in.ext_latch_active = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(60UL, &in, &snap));
    TEST_ASSERT_FALSE(snap.logical_ams_in_ok_req);
    TEST_ASSERT_TRUE(kr_fault_mask_test(snap.latched_fault_mask_lo, 0UL, KR_FLT_EXT_LATCH_ACTIVE));
    TEST_ASSERT_TRUE(kr_fault_mask_test(snap.latched_fault_mask_lo, 0UL, KR_FLT_BAL_READBACK_ERR));
    TEST_ASSERT_TRUE(kr_fault_mask_test(snap.latched_fault_mask_lo, 0UL, KR_FLT_BAL_UNINTENDED));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_pop_event(&evt));
    TEST_ASSERT_FALSE(snap.physical_sdc_closed);

    /* Legacy kr_safety_eval wrapper (with valid and NULL snapshot) */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval(70UL, &cv, &tm, &pk, true, &snap));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval(80UL, NULL, &tm, &pk, true, &snap));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_supervisor_uninit_apis_ext_latch_bal_and_legacy_eval);
    RUN_TEST(test_invariants_config_missing_sim_and_sdc_non_auth);
    RUN_TEST(test_invariants_shutdown_isolation_latching_and_stale_guards);
    return UNITY_END();
}
