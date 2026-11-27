// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_adbms2950.c
 * @brief Unity tests for ADBMS2950-family variant gating & preliminary raw-only separation.
 */

#include "unity.h"
#include "kr_adbms2950.h"

#include <string.h>

void setUp(void) {
}

void tearDown(void) {
}

void test_2950_variant_gating_and_uncalibrated_blocking(void) {
    kr_2950_ctx_t ctx;
    kr_2950_raw_meas_t raw;
    kr_2950_phys_meas_t phys;
    uint8_t rdiacc[6] = { 0x10U, 0x27U, 0x00U, 0xF0U, 0xD8U, 0xFFU }; /* +10000, -10000 */
    uint8_t rdivb1[6] = { 0x40U, 0x42U, 0x0FU, 0xFFU, 0x20U, 0x4EU }; /* +1,000,000, 0xFF, +20000 */

    /* Unresolved non-B variant must be strictly rejected */
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED,
                          kr_2950_init(&ctx, KR_ADI_DEV_ADBMS2950_UNRESOLVED, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_2950_init(&ctx, KR_ADI_DEV_ADBMS6830B, NULL));

    /* Preliminary B variant succeeds in raw-only mode without fabricated calibration */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_2950_init(&ctx, KR_ADI_DEV_ADBMS2950B_CANDIDATE, NULL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_2950_decode_rdiacc(&ctx, rdiacc, &raw));
    TEST_ASSERT_EQUAL_INT32(10000L, raw.i1_raw);
    TEST_ASSERT_EQUAL_INT32(-10000L, raw.ch2_raw);
    TEST_ASSERT_EQUAL_INT(KR_ADI_EV_PRELIMINARY, raw.evidence);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_2950_decode_rdivb1(&ctx, rdivb1, &raw));
    TEST_ASSERT_EQUAL_INT32(1000000L, raw.i1_raw);
    TEST_ASSERT_EQUAL_INT16(20000, raw.vb1_raw);

    /* Physical conversion MUST stay blocked until explicit confirmed calibration exists */
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_2950_convert_physical(&ctx, &raw, &phys));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, phys.curr_status);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, phys.v_status);

    /* Reject bad padding byte on RDIVB1 */
    rdivb1[3] = 0x00U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_2950_decode_rdivb1(&ctx, rdivb1, &raw));
}

void test_2950_explicit_test_calibration_path(void) {
    kr_2950_ctx_t ctx;
    kr_2950_cal_t cal = { true, 100UL, 2500L, 1L, 1 };
    kr_2950_raw_meas_t raw;
    kr_2950_phys_meas_t phys;
    uint8_t rdivb1[6] = { 0x10U, 0x27U, 0x00U, 0xFFU, 0x20U, 0x4EU }; /* I1=10000 uV, VB1=20000 (2.0V) */

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_2950_init(&ctx, KR_ADI_DEV_ADBMS2950B_CANDIDATE, &cal));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_2950_decode_rdivb1(&ctx, rdivb1, &raw));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_2950_convert_physical(&ctx, &raw, &phys));
    /* 10000 uV / 100 uOhm = 100 A = 100,000 mA */
    TEST_ASSERT_EQUAL_INT32(100000L, phys.current_ma);
    /* 20000 * 100 uV * 2500 / 1000 = 5,000,000 mV (test scale sanity) */
    TEST_ASSERT_EQUAL_INT32(5000000L, phys.pack_v_mv);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_2950_variant_gating_and_uncalibrated_blocking);
    RUN_TEST(test_2950_explicit_test_calibration_path);
    return UNITY_END();
}
