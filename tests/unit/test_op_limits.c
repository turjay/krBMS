// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_op_limits.c
 * @brief Unit tests for DCL/CCL Operating Limits configuration, worst-case derating & bounds (§24).
 */

#include "unity.h"
#include "kr_bms_sm.h"
#include "kr_op_limits.h"

#include <math.h>
#include <string.h>

void setUp(void) {
}

void tearDown(void) {
}

static void fill_healthy_inputs(uint32_t now_ms,
                                kr_cell_v_snapshot_t *cv,
                                kr_temp_snapshot_t *tm,
                                kr_pack_snapshot_t *pk,
                                kr_safety_snapshot_t *saf,
                                kr_est_snapshot_t *est) {
    uint16_t i;
    memset(cv, 0, sizeof(*cv));
    cv->acq_timestamp_ms = now_ms;
    cv->afe_comm_status = KR_COMM_OK;
    cv->overall_status = KR_MEAS_VALID;
    cv->complete = true;
    cv->valid_count = KR_PACK_SERIES_GROUPS;
    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        cv->cell_mv[i] = 3700U;
        cv->valid_bitmap[i >> 5U] |= (UINT32_C(1) << (i & 31U));
    }

    memset(tm, 0, sizeof(*tm));
    tm->acq_timestamp_ms = now_ms;
    tm->afe_comm_status = KR_COMM_OK;
    tm->overall_status = KR_MEAS_VALID;
    tm->active_sensor_count = 20U;
    tm->valid_count = 20U;
    tm->complete = true;
    for (i = 0U; i < 20U; i++) {
        tm->temp_ddegc[i] = 250; /* 25.0 degC */
        tm->valid_bitmap[i >> 5U] |= (UINT32_C(1) << (i & 31U));
    }

    memset(pk, 0, sizeof(*pk));
    pk->acq_timestamp_ms = now_ms;
    pk->pack_comm_status = KR_COMM_OK;
    pk->curr_status = KR_MEAS_VALID;

    memset(saf, 0, sizeof(*saf));
    saf->eval_timestamp_ms = now_ms;
    saf->bms_state = (uint8_t)KR_STATE_MONITORING;
    saf->logical_ams_in_ok_req = true;

    memset(est, 0, sizeof(*est));
    est->eval_timestamp_ms = now_ms;
    est->est_state = (uint8_t)KR_EST_STATE_VALID;
    est->soc_valid = true;
    est->soc_pct = 50.0f;
    est->soh_valid = true;
    est->soh_cap_valid = true;
    est->soh_cap_pct = 100.0f;
    est->soh_res_valid = true;
    est->soh_res_pct = 100.0f;
}

void test_oplim_uninit_validation_and_target_fail_closed(void) {
    kr_op_limits_cfg_t cfg;
    kr_op_limits_out_t out;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_safety_snapshot_t saf;
    kr_est_snapshot_t est;

    fill_healthy_inputs(100UL, &cv, &tm, &pk, &saf, &est);

    /* Uninitialized guard */
    TEST_ASSERT_FALSE(kr_op_limits_is_initialized());
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_op_limits_eval(100UL, &cv, &tm, &pk, &saf, &est, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_op_limits_eval(100UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_STATE_UNINITIALIZED, out.state);

    /* NULL / invalid config guards */
    kr_op_limits_build_target_unverified_cfg(NULL);
    kr_op_limits_build_sim_default_cfg(NULL);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_op_limits_validate_cfg(NULL));

    kr_op_limits_build_sim_default_cfg(&cfg);
    cfg.dcl_v_lut.count = 1U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_op_limits_init(&cfg));
    kr_op_limits_build_sim_default_cfg(&cfg);
    cfg.dcl_v_lut.x[2] = cfg.dcl_v_lut.x[1]; /* Non-ascending axis */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_op_limits_init(&cfg));
    kr_op_limits_build_sim_default_cfg(&cfg);
    cfg.dcl_v_lut.y_ma[0] = KR_OPLIM_ABS_MAX_CURR_MA + UINT32_C(1);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_op_limits_init(&cfg));
    kr_op_limits_build_sim_default_cfg(&cfg);
    cfg.provenance = KR_CTRL_PROV_UNSPECIFIED;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_op_limits_init(&cfg));
    kr_op_limits_build_sim_default_cfg(&cfg);
    cfg.is_target_hw = true;
    cfg.target_hw_authorized = true; /* Target + SYNTHETIC_SIM must reject! */
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_op_limits_init(&cfg));
    kr_op_limits_build_sim_default_cfg(&cfg);
    cfg.dcl_soc_lut.count = 1U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_op_limits_init(&cfg));
    kr_op_limits_build_sim_default_cfg(&cfg);
    cfg.schema_major = 99U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_op_limits_init(&cfg));

    /* Unverified target hardware configuration stays UNAVAILABLE (valid=false, 0 mA) */
    kr_op_limits_build_target_unverified_cfg(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_init(&cfg));
    TEST_ASSERT_TRUE(kr_op_limits_is_initialized());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(100UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_FALSE(out.valid);
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_STATE_UNAVAILABLE, out.state);
    TEST_ASSERT_EQUAL_UINT32(0UL, out.dcl_ma);
    TEST_ASSERT_EQUAL_UINT32(0UL, out.ccl_ma);
}

void test_oplim_derating_bounds_worst_case_rate_limit_and_safety_precedence(void) {
    kr_op_limits_cfg_t cfg;
    kr_op_limits_out_t out;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_safety_snapshot_t saf;
    kr_est_snapshot_t est;

    kr_op_limits_build_sim_default_cfg(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_init(&cfg));

    /* 1. Healthy nominal: 120 A DCL / 40 A CCL */
    fill_healthy_inputs(100UL, &cv, &tm, &pk, &saf, &est);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(100UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_STATE_VALID_FULL, out.state);
    TEST_ASSERT_EQUAL_UINT32(120000UL, out.dcl_ma);
    TEST_ASSERT_EQUAL_UINT32(40000UL, out.ccl_ma);

    /* 2. Exact LUT interpolation & uncertainty margin:
     *    SG 42 = 2905 mV -> eff (2905 - 5 uncert) = 2900 mV -> DCL_V = 40,000 mA! */
    fill_healthy_inputs(200UL, &cv, &tm, &pk, &saf, &est);
    cv.cell_mv[42] = 2905U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(200UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_UINT32(40000UL, out.dcl_ma);
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_REASON_CELL_V_LOW, out.dcl_reason);
    TEST_ASSERT_EQUAL_UINT8(42U, out.dcl_limiting_ch);

    /* 3. Asymmetric relaxation rate limiting (15 A/s * 0.1 s = +1,500 mA up) while instant down! */
    fill_healthy_inputs(300UL, &cv, &tm, &pk, &saf, &est); /* Back to 3700 mV -> wants 120 A */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(300UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_UINT32(41500UL, out.dcl_ma);
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_REASON_RATE_LIMIT_RELAX, out.dcl_reason);

    /* Duplicate timestamp step holds previous without stepping upward */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(300UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_UINT32(41500UL, out.dcl_ma);

    /* 4. Worst-case high cell + cold/hot temp simultaneous constraints */
    fill_healthy_inputs(400UL, &cv, &tm, &pk, &saf, &est);
    cv.cell_mv[109] = 4175U; /* eff 4180 mV -> CCL_V = 10,000 mA */
    tm.temp_ddegc[7] = 540;  /* 54.0 + 1.0 uncert = 55.0 C -> DCL_T = 40,000 mA; CCL_T = 0 mA */
    tm.temp_ddegc[2] = -10;  /* -1.0 - 1.0 = -2.0 C -> CCL_T = 0 mA */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(400UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_UINT32(40000UL, out.dcl_ma);
    TEST_ASSERT_EQUAL_UINT32(0UL, out.ccl_ma);
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_REASON_TEMP_LOW, out.ccl_reason);

    /* 5. Qualified SOC/SOH tighten cleanly; stale/NaN estimator NEVER relaxes */
    cfg.max_relax_ma_per_s = 0UL; /* Disable rate limiter to inspect steady points directly */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_init(&cfg));
    fill_healthy_inputs(500UL, &cv, &tm, &pk, &saf, &est);
    est.soc_pct = 10.0f;    /* dcl_soc_lut(100) = 40 A */
    est.soh_cap_pct = 80.0f; /* 0.8 * 40 A = 32 A */
    est.soh_res_pct = 60.0f; /* 0.6 * 120 A = 72 A; 0.6 * 40 A = 24 A */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(500UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_UINT32(40000UL, out.dcl_ma);
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_REASON_SOC_LOW, out.dcl_reason);
    TEST_ASSERT_EQUAL_UINT32(24000UL, out.ccl_ma);
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_REASON_SOH_RES, out.ccl_reason);
    TEST_ASSERT_TRUE(out.est_used);
    TEST_ASSERT_TRUE(out.soh_used);

    /* Diverged / NaN estimator -> VALID_DEGRADED_EST keeping direct HW/meas limits */
    est.soc_pct = NAN;
    est.numerical_fault_fallback = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(600UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_STATE_VALID_DEGRADED_EST, out.state);
    TEST_ASSERT_FALSE(out.est_used);

    /* 6. Safety inhibition -> INHIBITED (valid=true, 0 mA) vs Stale/Invalid -> 0 mA (valid=false) */
    saf.logical_ams_in_ok_req = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(700UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_TRUE(out.dcl_inhibited);
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_STATE_INHIBITED, out.state);
    TEST_ASSERT_EQUAL_UINT32(0UL, out.dcl_ma);

    saf.logical_ams_in_ok_req = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(1500UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_FALSE(out.valid);
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_STATE_STALE_INPUT, out.state);
    TEST_ASSERT_EQUAL_UINT32(0UL, out.dcl_ma);

    cv.valid_count = 129U; /* Incomplete mandatory channel MUST fail invalid! */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(700UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_FALSE(out.valid);
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_STATE_INVALID_INPUT, out.state);
    TEST_ASSERT_EQUAL_UINT32(0UL, out.dcl_ma);
}

void test_oplim_edge_clamping_bitmap_temp_and_passthrough(void) {
    kr_op_limits_cfg_t cfg;
    kr_op_limits_out_t out;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_safety_snapshot_t saf;
    kr_est_snapshot_t est;

    kr_op_limits_build_sim_default_cfg(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_init(&cfg));

    /* 1. Cell below LUT lower axis -> clamps at 0 mA */
    fill_healthy_inputs(100UL, &cv, &tm, &pk, &saf, &est);
    cv.cell_mv[3] = 2600U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(100UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_UINT32(0UL, out.dcl_ma);

    /* 2. Large dt_ms rate-limit pass-through when target <= max_allowed */
    fill_healthy_inputs(12000UL, &cv, &tm, &pk, &saf, &est);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(12000UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_UINT32(120000UL, out.dcl_ma);
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_REASON_HW_CAP, out.dcl_reason);

    /* 3. Hot-temp CCL limit, high-SOC CCL limit, and SOH resistance DCL limit */
    cfg.max_relax_ma_per_s = 0UL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_init(&cfg));
    fill_healthy_inputs(12100UL, &cv, &tm, &pk, &saf, &est);
    tm.temp_ddegc[10] = 460; /* 46.0 + 1.0 = 47.0 C -> CCL_T = 9000 mA */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(12100UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_UINT32(9000UL, out.ccl_ma);
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_REASON_TEMP_HIGH, out.ccl_reason);

    fill_healthy_inputs(12200UL, &cv, &tm, &pk, &saf, &est);
    est.soc_pct = 97.0f; /* CCL_SOC = 7200 mA */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(12200UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_UINT32(7200UL, out.ccl_ma);
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_REASON_SOC_HIGH, out.ccl_reason);

    fill_healthy_inputs(12300UL, &cv, &tm, &pk, &saf, &est);
    est.soc_pct = 50.0f;
    est.soh_res_pct = 75.0f; /* DCL = 90,000 mA */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(12300UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_UINT32(90000UL, out.dcl_ma);
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_REASON_SOH_RES, out.dcl_reason);

    /* 4. Bitmap bit cleared and invalid/incomplete temp fail closed */
    cv.valid_bitmap[0] &= ~(UINT32_C(1) << 0U);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(12400UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_STATE_INVALID_INPUT, out.state);

    fill_healthy_inputs(12500UL, &cv, &tm, &pk, &saf, &est);
    tm.valid_bitmap[0] &= ~(UINT32_C(1) << 0U);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(12500UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_STATE_INVALID_INPUT, out.state);

    tm.active_sensor_count = 0U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(12600UL, &cv, &tm, &pk, &saf, &est, &out));
    TEST_ASSERT_EQUAL_INT(KR_OPLIM_STATE_INVALID_INPUT, out.state);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_oplim_uninit_validation_and_target_fail_closed);
    RUN_TEST(test_oplim_derating_bounds_worst_case_rate_limit_and_safety_precedence);
    RUN_TEST(test_oplim_edge_clamping_bitmap_temp_and_passthrough);
    return UNITY_END();
}
