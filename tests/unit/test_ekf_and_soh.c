// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_ekf_and_soh.c
 * @brief Unity tests for 1RC/2RC float32 EKF golden parity, numerical guards, and SOH tracking.
 */

#include "unity.h"
#include "kr_ekf_golden_vectors.h"
#include "kr_state_est.h"

#include <math.h>
#include <string.h>

void setUp(void) {
}

void tearDown(void) {
}

void test_ekf_1rc_matches_matlab_float64_and_single_golden_vectors(void) {
    kr_est_ext_cfg_t cfg;
    kr_est_input_t in;
    kr_est_output_t out;
    kr_est_diag_t diag;
    float32_t max_dsoc_vs_f64 = 0.0f;
    float32_t max_dsoc_vs_f32 = 0.0f;
    float32_t max_dvpred_vs_f64 = 0.0f;
    uint16_t k;

    memset(&cfg, 0, sizeof(cfg));
    cfg.model = KR_EST_MODEL_PACK_1RC_EKF;
    kr_est_build_synthetic_p42a_params(&cfg.params);
    cfg.is_target_hw = false;
    cfg.calib_calibrated = true;
    cfg.allow_soh_update = false;
    cfg.init_soc_frac = KR_EKF_GV_SOC0;
    cfg.max_meas_age_ms = 250U;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_init_ext(&cfg));

    for (k = 1U; k < KR_EKF_GV_LEN; k++) {
        float32_t ds64;
        float32_t ds32;
        float32_t dv;

        memset(&in, 0, sizeof(in));
        in.now_ms = (uint32_t)k * UINT32_C(100);
        in.dt_s = 0.1f;
        in.pack_curr_a = k_gv_i_a[k];
        in.pack_v_v = k_gv_v_meas_v[k];
        in.cell_avg_temp_c = 25.0f;
        in.inputs_valid = true;

        TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_step(&in, &out));
        TEST_ASSERT_TRUE(out.soc_valid);
        TEST_ASSERT_FALSE(out.numerical_fallback_active);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_get_diag(&diag));

        ds64 = fabsf(diag.soc_frac - k_gv_soc_f64[k]) * 100.0f;
        ds32 = fabsf(diag.soc_frac - k_gv_soc_f32_mat[k]) * 100.0f;
        dv   = fabsf(diag.v_pred_v - k_gv_vpred_f64[k]) * 1000.0f;

        if (ds64 > max_dsoc_vs_f64) { max_dsoc_vs_f64 = ds64; }
        if (ds32 > max_dsoc_vs_f32) { max_dsoc_vs_f32 = ds32; }
        if (dv > max_dvpred_vs_f64) { max_dvpred_vs_f64 = dv; }
    }

    /* Strict float64-vs-float32 parity bounds: < 0.02% SOC and < 10 mV pack voltage */
    TEST_ASSERT_TRUE(max_dsoc_vs_f64 < 0.02f);
    TEST_ASSERT_TRUE(max_dsoc_vs_f32 < 0.005f);
    TEST_ASSERT_TRUE(max_dvpred_vs_f64 < 10.0f);
}

void test_ekf_2rc_stability_nan_outlier_divergence_and_recovery(void) {
    kr_est_ext_cfg_t cfg;
    kr_est_input_t in;
    kr_est_output_t out;
    kr_est_diag_t diag;
    uint16_t k;

    /* Invalid parameter guard */
    memset(&cfg, 0, sizeof(cfg));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_state_est_init_ext(&cfg));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_state_est_init_ext(NULL));

    /* Test 2RC EKF with +15% initial SOC mismatch converging smoothly */
    cfg.model = KR_EST_MODEL_PACK_2RC_EKF;
    kr_est_build_synthetic_p42a_params(&cfg.params);
    cfg.is_target_hw = false;
    cfg.calib_calibrated = true;
    cfg.allow_soh_update = false;
    cfg.init_soc_frac = 0.85f;
    cfg.max_meas_age_ms = 250U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_init_ext(&cfg));

    for (k = 1U; k <= 120U; k++) {
        memset(&in, 0, sizeof(in));
        in.now_ms = (uint32_t)k * UINT32_C(100);
        in.dt_s = 0.1f;
        in.pack_curr_a = (k < 60U) ? 40.0f : -20.0f;
        /* True cell at ~70% (~492 V) */
        in.pack_v_v = 500.5f - (cfg.params.rc2_r0_ohm * in.pack_curr_a);
        in.cell_avg_temp_c = 25.0f;
        in.inputs_valid = true;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_step(&in, &out));
        TEST_ASSERT_TRUE(out.soc_valid);
    }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_get_diag(&diag));
    TEST_ASSERT_TRUE(diag.soc_frac < 0.78f);

    /* 3 consecutive +80 V outlier spikes trigger divergence cleanly & fallback */
    for (k = 121U; k <= 123U; k++) {
        in.now_ms = (uint32_t)k * UINT32_C(100);
        in.pack_v_v += 80.0f;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_step(&in, &out));
        in.pack_v_v -= 80.0f;
    }
    TEST_ASSERT_TRUE(out.numerical_fallback_active);
    TEST_ASSERT_FALSE(out.soc_valid);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_get_diag(&diag));
    TEST_ASSERT_EQUAL_INT(KR_EST_STATE_DIVERGED, diag.est_state);
    TEST_ASSERT_TRUE(diag.divergence_count >= 1UL);

    /* Explicit reset & NaN rejection */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_reset(0.60f));
    in.now_ms = 12400UL;
    in.pack_curr_a = NAN;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_state_est_step(&in, &out));
    TEST_ASSERT_FALSE(out.soc_valid);
}

void test_soh_qualification_gates_capacity_degradation_and_resistance_growth(void) {
    kr_soh_ctx_t soh;
    uint16_t k;

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_soh_init(NULL, 16.8f, 390.0f, true));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_soh_init(&soh, -1.0f, 390.0f, true));

    /* Uncalibrated baseline NEVER sets cap_valid or res_valid */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_init(&soh, 16.8f, 390.0f, false));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_update(&soh, 100UL, 50.0f, 5.0f, 460.0f, 25.0f, 0.30f, true, false));
    TEST_ASSERT_FALSE(soh.cap_valid);
    TEST_ASSERT_FALSE(soh.res_valid);

    /* Calibrated baseline: short dSOC < 25% must remain unqualified */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_init(&soh, 16.8f, 390.0f, true));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_update(&soh, 100UL, 0.0f, 0.0f, 510.0f, 25.0f, 0.80f, true, false));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_update(&soh, 200UL, 40.0f, 1.5f, 494.4f, 25.0f, 0.70f, true, false));
    TEST_ASSERT_FALSE(soh.cap_valid); /* |dSOC| = 0.10 < 0.25 */
    TEST_ASSERT_TRUE(soh.res_valid);  /* dI = +40 A >= 30 A, dV = -15.6 V -> R0 = 390 mOhm */
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 390.0f, soh.r0_est_mohm);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 100.0f, soh.soh_res_pct);

    /* Aged pack capacity (80% of 16.8 Ah = 13.44 Ah): discharge dSOC = 0.30 -> dQ = 4.032 Ah */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_init(&soh, 16.8f, 390.0f, true));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_update(&soh, 100UL, 20.0f, 0.0f, 495.0f, 25.0f, 0.80f, true, false));
    for (k = 1U; k <= 10U; k++) {
        float32_t s = 0.80f - (0.03f * (float32_t)k);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_update(
            &soh, UINT32_C(100) + (uint32_t)k * UINT32_C(100), 20.0f, 0.4032f, 480.0f, 25.0f, s, true, false));
    }
    TEST_ASSERT_TRUE(soh.cap_valid);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 80.0f, soh.soh_cap_pct);

    /* Resistance step growth (1.6x = 624 mOhm on 50 A step) */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_init(&soh, 16.8f, 390.0f, true));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_update(&soh, 100UL, 0.0f, 0.0f, 485.0f, 25.0f, 0.50f, true, false));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_update(&soh, 200UL, 50.0f, 0.0f, 485.0f - (50.0f * 0.624f), 25.0f, 0.50f, true, false));
    TEST_ASSERT_TRUE(soh.res_valid);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 624.0f, soh.r0_est_mohm);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 62.5f, soh.soh_res_pct);
}

void test_ekf_coulomb_mode_guards_and_soh_median_branches(void) {
    kr_est_ext_cfg_t cfg;
    kr_est_input_t in;
    kr_est_output_t out;
    kr_est_diag_t diag;
    kr_soh_ctx_t soh;
    uint16_t k;

    /* 1. Uninitialized state_est API guards */
    /* Fresh init with invalid model / OCV / scalar parameters */
    memset(&cfg, 0, sizeof(cfg));
    cfg.model = (kr_est_model_t)99;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_state_est_init_ext(&cfg));
    cfg.model = KR_EST_MODEL_PACK_1RC_EKF;
    kr_est_build_synthetic_p42a_params(&cfg.params);
    cfg.params.ocv.count = 1U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_state_est_init_ext(&cfg));
    kr_est_build_synthetic_p42a_params(&cfg.params);
    cfg.params.q_nom_ah = -5.0f;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_state_est_init_ext(&cfg));

    /* 2. Pure Coulomb Counting mode + allow_soh_update + confidence bounds + duplicate/bad dt */
    kr_est_build_synthetic_p42a_params(&cfg.params);
    cfg.model = KR_EST_MODEL_COULOMB_COUNT;
    cfg.params.p0_soc = 0.002f; /* sigma=4.47% -> score 80 -> exercises 55% CC confidence cap */
    cfg.is_target_hw = false;
    cfg.calib_calibrated = true;
    cfg.allow_soh_update = false;
    cfg.init_soc_frac = -1.0f; /* Require rest OCV init */
    cfg.max_meas_age_ms = 250U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_init_ext(&cfg));

    /* While unrelaxed (+20 A), stays INITIALIZING */
    memset(&in, 0, sizeof(in));
    in.now_ms = 100UL;
    in.dt_s = 0.1f;
    in.pack_curr_a = 20.0f;
    in.pack_v_v = 480.0f;
    in.cell_avg_temp_c = 25.0f;
    in.inputs_valid = true;
    in.pack_relaxed_for_ocv = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_step(&in, &out));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_get_diag(&diag));
    TEST_ASSERT_EQUAL_INT(KR_EST_STATE_INITIALIZING, diag.est_state);

    /* Now rest (0 A, relaxed) -> initializes from OCV, then CC step + duplicate ts + bad dt */
    in.now_ms = 200UL;
    in.pack_curr_a = 0.0f;
    in.pack_v_v = 484.25f;
    in.pack_relaxed_for_ocv = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_step(&in, &out));
    TEST_ASSERT_TRUE(out.soc_valid);
    TEST_ASSERT_TRUE(out.soc_confidence_pct <= 55U);

    /* Duplicate timestamp step */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_step(&in, &out));
    TEST_ASSERT_TRUE(out.soc_valid);

    /* Out-of-range dt_s <= 0 and dt_s > 1.0 */
    in.now_ms = 300UL;
    in.dt_s = 0.0f;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_step(&in, &out));
    TEST_ASSERT_FALSE(out.soc_valid);
    in.now_ms = 400UL;
    in.dt_s = 2.0f;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_step(&in, &out));
    TEST_ASSERT_FALSE(out.soc_valid);

    /* High covariance p0_soc >= 0.04 (sigma >= 20%) with high r_meas lowers confidence floor to 15% */
    cfg.model = KR_EST_MODEL_PACK_1RC_EKF;
    cfg.init_soc_frac = 0.50f;
    cfg.params.p0_soc = 0.05f;
    cfg.params.r_meas_v2 = 1.0e6f;
    cfg.allow_soh_update = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_init_ext(&cfg));
    in.now_ms = 100UL;
    in.dt_s = 0.1f;
    in.pack_curr_a = 0.0f;
    in.pack_v_v = 484.25f;
    in.inputs_valid = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_step(&in, &out));
    TEST_ASSERT_EQUAL_UINT8(15U, out.soc_confidence_pct);

    /* SOC 0% floor and 100% ceiling clamping + kr_state_est_step UNAVAILABLE path */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_reset(0.0f));
    in.now_ms = 200UL;
    in.dt_s = 0.1f;
    in.pack_curr_a = 100.0f;
    in.pack_v_v = 325.0f;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_step(&in, &out));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, out.soc_pct);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_reset(1.0f));
    in.now_ms = 300UL;
    in.pack_curr_a = -100.0f;
    in.pack_v_v = 546.0f;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_step(&in, &out));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 100.0f, out.soc_pct);

    cfg.is_target_hw = true;
    cfg.calib_calibrated = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_init_ext(&cfg));
    in.now_ms = 400UL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_step(&in, &out));
    TEST_ASSERT_FALSE(out.soc_valid);

    /* Pointer & reset range guards */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_state_est_step(NULL, &out));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_state_est_get_diag(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_state_est_reset(-0.1f));

    /* 3. SOH: uninit guard, NaN + gap reset, temp reset, >100% clamp, even/odd median sort */
    memset(&soh, 0, sizeof(soh));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED,
                          kr_soh_update(&soh, 100UL, 0.0f, 0.0f, 480.0f, 25.0f, 0.5f, true, false));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_soh_update(NULL, 100UL, 0.0f, 0.0f, 480.0f, 25.0f, 0.5f, true, false));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_init(&soh, 16.8f, 390.0f, true));
    /* Invalid inputs + gap resets anchor cleanly */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_update(&soh, 100UL, 0.0f, 0.0f, 480.0f, 25.0f, 0.5f, false, true));
    /* Cold temp < 10C clears capacity anchor cleanly */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_update(&soh, 200UL, 10.0f, 1.0f, 480.0f, 5.0f, 0.6f, true, false));
    TEST_ASSERT_FALSE(soh.has_anchor);

    /* Slightly over-nominal Q & lower-than-ref R0 clamp both percentages to 100.0% + fill median buffer (even+odd) */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_update(&soh, 300UL, 0.0f, 0.0f, 500.0f, 25.0f, 0.80f, true, false));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_update(&soh, 400UL, 10.0f, 5.5f, 496.5f, 25.0f, 0.50f, true, false));
    TEST_ASSERT_TRUE(soh.cap_valid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, soh.soh_cap_pct);

    /* Alternating high/low current steps > 30 A spanning 10 samples exercises insertion sort + even/odd counts */
    for (k = 0U; k < 10U; k++) {
        float32_t i_now = ((k % 2U) == 0U) ? 50.0f : 10.0f;
        float32_t r_step = 0.250f + (float32_t)(k % 4U) * 0.030f; /* Lower than 390 mOhm ref on initial steps -> >100% clamp */
        float32_t v_now = 500.0f - (i_now * r_step);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_soh_update(&soh, UINT32_C(500) + ((uint32_t)k * UINT32_C(100)),
                                                   i_now, 0.0f, v_now, 25.0f, 0.50f, true, false));
    }
    TEST_ASSERT_TRUE(soh.res_valid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, soh.soh_res_pct);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_ekf_1rc_matches_matlab_float64_and_single_golden_vectors);
    RUN_TEST(test_ekf_2rc_stability_nan_outlier_divergence_and_recovery);
    RUN_TEST(test_soh_qualification_gates_capacity_degradation_and_resistance_growth);
    RUN_TEST(test_ekf_coulomb_mode_guards_and_soh_median_branches);
    return UNITY_END();
}
