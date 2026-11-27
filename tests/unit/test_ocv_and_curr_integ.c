// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_ocv_and_curr_integ.c
 * @brief Unity tests for OCV-SOC lookup/derivative/inverse & multi-rate Coulomb integration.
 */

#include "unity.h"
#include "kr_curr_integ.h"
#include "kr_est_model.h"

#include <math.h>
#include <string.h>

void setUp(void) {
}

void tearDown(void) {
}

void test_ocv_validation_eval_derivative_inverse_and_guards(void) {
    kr_est_model_params_t mp;
    kr_ocv_table_t bad;
    float32_t v = 0.0f;
    float32_t dv = 0.0f;
    float32_t soc = 0.0f;

    kr_est_build_synthetic_p42a_params(&mp);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_ocv_validate_table(&mp.ocv));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 16.8f, mp.q_nom_ah);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.3900f, mp.rc1_r0_ohm);

    /* Exact endpoint clamping */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_ocv_eval(&mp.ocv, -0.25f, &v, &dv));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 325.0f, v);
    TEST_ASSERT_TRUE(dv > 0.0f);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_ocv_eval(&mp.ocv, 1.30f, &v, &dv));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 546.0f, v);

    /* Midpoint interpolation & derivative consistency (50% SOC = 3.725 * 130 = 484.25 V) */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_ocv_eval(&mp.ocv, 0.50f, &v, &dv));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 484.25f, v);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_ocv_deriv(&mp.ocv, 0.525f, &dv));
    /* Segment 50..55%: (3.775 - 3.725)*130 / 0.05 = 130.0 V */
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 130.0f, dv);

    /* Inverse OCV lookup & clamping */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_ocv_inv_lookup(&mp.ocv, 200.0f, &soc));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, soc);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_ocv_inv_lookup(&mp.ocv, 600.0f, &soc));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, soc);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_ocv_inv_lookup(&mp.ocv, 484.25f, &soc));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.50f, soc);

    /* Null, NaN, and non-monotonic OCV table rejection */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_ocv_eval(NULL, 0.5f, &v, &dv));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_ocv_deriv(&mp.ocv, 0.5f, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_ocv_inv_lookup(&mp.ocv, 480.0f, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_ocv_eval(&mp.ocv, NAN, &v, &dv));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_ocv_inv_lookup(&mp.ocv, INFINITY, &soc));

    bad = mp.ocv;
    bad.count = 1U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_ocv_validate_table(&bad));
    bad = mp.ocv;
    bad.soc_bp[3] = bad.soc_bp[2]; /* Non-increasing SOC breakpoint */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_ocv_validate_table(&bad));
    bad = mp.ocv;
    bad.pack_v[4] = bad.pack_v[3] - 1.0f; /* Non-monotonic OCV */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_ocv_validate_table(&bad));
}

void test_coulomb_counting_sign_efficiency_and_multirate_trapezoidal_rollover(void) {
    float32_t s_next = 0.0f;
    kr_curr_accum_t acc;
    kr_curr_consumer_t cons;
    float32_t dq_ah = 0.0f;
    float32_t dt_s = 0.0f;
    bool gap = false;
    bool fresh = false;
    uint32_t t;
    uint16_t k;

    /* +16.8 A for 36 s on 16.8 Ah pack = 0.168 Ah = -1.0% (-0.01 SOC) */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_coulomb_count_step(0.80f, 16.8f, 1.0f, 16.8f, 1.0f, true, &s_next));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.80f - (1.0f / 3600.0f), s_next);

    /* Charge current (negative) increases SOC with eta_chg scaling */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_coulomb_count_step(0.50f, -33.6f, 1.0f, 16.8f, 0.99f, true, &s_next));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.50f + (2.0f * 0.99f / 3600.0f), s_next);

    /* Invalid / NaN / oversized dt handling */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_coulomb_count_step(-0.1f, 10.0f, 0.1f, 16.8f, 1.0f, true, &s_next));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_coulomb_count_step(0.5f, 10.0f, 0.1f, 16.8f, 1.0f, false, &s_next));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_coulomb_count_step(0.5f, NAN, 0.1f, 16.8f, 1.0f, true, &s_next));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_coulomb_count_step(0.5f, 10.0f, 5.0f, 16.8f, 1.0f, true, &s_next));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.50f, s_next);

    /* Multi-rate 10 ms trapezoidal accumulation across 32-bit tick rollover */
    memset(&acc, 0, sizeof(acc));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_curr_accum_init(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_curr_accum_update(&acc, 0UL, 0L, KR_MEAS_VALID));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_init(&acc));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_consumer_init(&cons));

    t = 0xFFFFFFB0UL; /* Starts 80 ms before 32-bit wrap */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, t, 50000L, KR_MEAS_VALID));
    /* First consumer read latches baseline cleanly without spurious delta */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_consumer_read_delta(
                                      &cons, acc.sample_seq, acc.cum_charge_ma_ms,
                                      acc.valid_accum_ms, acc.gap_count,
                                      &dq_ah, &dt_s, &gap, &fresh));
    TEST_ASSERT_FALSE(fresh);

    /* Repeat exact same seq: must NOT double integrate */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_consumer_read_delta(
                                      &cons, acc.sample_seq, acc.cum_charge_ma_ms,
                                      acc.valid_accum_ms, acc.gap_count,
                                      &dq_ah, &dt_s, &gap, &fresh));
    TEST_ASSERT_FALSE(fresh);
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, 0.0f, dq_ah);

    /* Duplicate timestamp update is a clean no-op */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, t, 50000L, KR_MEAS_VALID));

    /* 10 steps x 10 ms = 100 ms total across rollover with linear ramp +50 A -> -50 A (average 0 A) */
    for (k = 1U; k <= 10U; k++) {
        int32_t curr = (k <= 5U) ? 50000L : -50000L;
        if (k == 5U) { curr = 0L; }
        t += 10UL;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, t, curr, KR_MEAS_VALID));
    }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_consumer_read_delta(
                                      &cons, acc.sample_seq, acc.cum_charge_ma_ms,
                                      acc.valid_accum_ms, acc.gap_count,
                                      &dq_ah, &dt_s, &gap, &fresh));
    TEST_ASSERT_TRUE(fresh);
    TEST_ASSERT_FALSE(gap);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.100f, dt_s);
    /* Ramp 50*4 + (50+0)/2 + (0-50)/2 - 50*4 -> net trapezoid integral == 0 Ah */
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, dq_ah);

    /* Invalid sample and excessive gap (> 250 ms) increment gap_count without integrating */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, t + UINT32_C(10), 0L, KR_MEAS_INVALID));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, t + UINT32_C(20), 40000L, KR_MEAS_VALID));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, t + UINT32_C(500), 40000L, KR_MEAS_VALID));
    TEST_ASSERT_TRUE(acc.gap_count >= 2UL);
}

void test_curr_integ_and_ocv_defensive_branches(void) {
    kr_est_model_params_t mp;
    kr_ocv_table_t tbl;
    kr_curr_accum_t acc;
    kr_curr_consumer_t cons;
    float32_t v = 0.0f;
    float32_t s = 0.0f;
    float32_t dq = 0.0f;
    float32_t dt = 0.0f;
    bool gap = false;
    bool fresh = false;

    /* NULL and invalid table/bounds checks */
    kr_est_build_synthetic_p42a_params(NULL);
    kr_est_build_synthetic_p42a_params(&mp);
    tbl = mp.ocv;
    tbl.pack_v[0] = -1.0f;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_ocv_validate_table(&tbl));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_ocv_eval(&tbl, 0.5f, &v, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_ocv_inv_lookup(&tbl, 480.0f, &s));

    /* Near-flat segment (dv = 5e-7 <= 1e-6) exercises zero-slope inverse guard cleanly */
    tbl = mp.ocv;
    tbl.pack_v[11] = tbl.pack_v[10] + 5.0e-7f;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_ocv_inv_lookup(&tbl, tbl.pack_v[10] + 2.5e-7f, &s));

    /* SOC clamping in Coulomb counting (0% floor & 100% ceiling) */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_coulomb_count_step(0.0f, 100.0f, 0.5f, 16.8f, 1.0f, true, &s));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, s);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_coulomb_count_step(1.0f, -100.0f, 0.5f, 16.8f, 1.0f, true, &s));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, s);

    /* Guard checks for accum & consumer & coulomb_count_step */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_coulomb_count_step(0.5f, 0.0f, 0.1f, 16.8f, 1.0f, true, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_curr_accum_update(NULL, 10UL, 0L, KR_MEAS_VALID));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_curr_consumer_init(NULL));
    memset(&cons, 0, sizeof(cons));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED,
                          kr_curr_consumer_read_delta(&cons, 1UL, 0LL, 0UL, 0UL, &dq, &dt, &gap, &fresh));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_init(&acc));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_consumer_init(&cons));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_curr_consumer_read_delta(NULL, 1UL, 0LL, 0UL, 0UL, &dq, &dt, &gap, &fresh));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_curr_consumer_read_delta(&cons, 1UL, 0LL, 0UL, 0UL, NULL, &dt, &gap, &fresh));

    /* Sequence advances with valid_accum_ms unchanged -> fresh == false */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_consumer_read_delta(&cons, 1UL, 0LL, 100UL, 0UL, &dq, &dt, &gap, &fresh));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_consumer_read_delta(&cons, 2UL, 0LL, 100UL, 1UL, &dq, &dt, &gap, &fresh));
    TEST_ASSERT_TRUE(gap);
    TEST_ASSERT_FALSE(fresh);

    /* Unsigned absolute throughput differs strictly from zero net signed charge under +/- pulses */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_init(&acc));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_consumer_init(&cons));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 10UL, 36000L, KR_MEAS_VALID));
    {
        float32_t d_abs = 0.0f;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_consumer_read_delta_ext(
            &cons, acc.sample_seq, acc.cum_charge_ma_ms, acc.cum_abs_charge_ma_ms,
            acc.valid_accum_ms, acc.gap_count, &dq, &d_abs, &dt, &gap, &fresh));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 20UL, 36000L, KR_MEAS_VALID));  /* +0.0001 Ah */
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 30UL, -36000L, KR_MEAS_VALID)); /* trap 0 */
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 40UL, -36000L, KR_MEAS_VALID)); /* -0.0001 Ah */
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_consumer_read_delta_ext(
            &cons, acc.sample_seq, acc.cum_charge_ma_ms, acc.cum_abs_charge_ma_ms,
            acc.valid_accum_ms, acc.gap_count, &dq, &d_abs, &dt, &gap, &fresh));
        TEST_ASSERT_TRUE(fresh);
        TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0f, dq);
        TEST_ASSERT_TRUE(d_abs > 0.00025f);
    }

    /* Wrap-safe valid_accum_ms rollover across UINT32_MAX */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_init(&acc));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_consumer_init(&cons));
    acc.valid_accum_ms = UINT32_MAX - UINT32_C(15);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 10UL, 10000L, KR_MEAS_VALID));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_consumer_read_delta_ext(
        &cons, acc.sample_seq, acc.cum_charge_ma_ms, acc.cum_abs_charge_ma_ms,
        acc.valid_accum_ms, acc.gap_count, &dq, NULL, &dt, &gap, &fresh));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 35UL, 10000L, KR_MEAS_VALID));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_consumer_read_delta_ext(
        &cons, acc.sample_seq, acc.cum_charge_ma_ms, acc.cum_abs_charge_ma_ms,
        acc.valid_accum_ms, acc.gap_count, &dq, NULL, &dt, &gap, &fresh));
    TEST_ASSERT_TRUE(fresh);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.025f, dt);

    /* Duplicate timestamp (dt == 0) must NOT double-integrate or advance seq */
    {
        uint32_t seq_before = acc.sample_seq;
        int64_t q_before = acc.cum_charge_ma_ms;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 35UL, 50000L, KR_MEAS_VALID));
        TEST_ASSERT_EQUAL_UINT32(seq_before, acc.sample_seq);
        TEST_ASSERT_EQUAL_INT64(q_before, acc.cum_charge_ma_ms);
    }

    /* Sample_seq UINT32_MAX rollover & consumer reset consistency */
    acc.sample_seq = UINT32_MAX - UINT32_C(1);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 45UL, 10000L, KR_MEAS_VALID));
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, acc.sample_seq);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 55UL, 10000L, KR_MEAS_VALID));
    TEST_ASSERT_EQUAL_UINT32(1UL, acc.sample_seq);

    /* Explicit signed INT64_MAX / INT64_MIN and unsigned UINT64_MAX saturation */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_init(&acc));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 10UL, 100000L, KR_MEAS_VALID));
    acc.cum_charge_ma_ms = INT64_MAX - 100LL;
    acc.cum_abs_charge_ma_ms = UINT64_MAX - 100ULL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 20UL, 100000L, KR_MEAS_VALID));
    TEST_ASSERT_TRUE(acc.cum_charge_ma_ms == INT64_MAX);
    TEST_ASSERT_TRUE(acc.cum_abs_charge_ma_ms == UINT64_MAX);

    acc.cum_charge_ma_ms = INT64_MIN + 100LL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 30UL, -100000L, KR_MEAS_VALID));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 40UL, -100000L, KR_MEAS_VALID));
    TEST_ASSERT_TRUE(acc.cum_charge_ma_ms == INT64_MIN);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_ocv_validation_eval_derivative_inverse_and_guards);
    RUN_TEST(test_coulomb_counting_sign_efficiency_and_multirate_trapezoidal_rollover);
    RUN_TEST(test_curr_integ_and_ocv_defensive_branches);
    return UNITY_END();
}
