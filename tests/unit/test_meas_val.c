// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_meas_val.c
 * @brief Unity tests for cell conversion rounding, 130s/26s statistics, plausibility & freshness.
 */

#include "unity.h"
#include "kr_meas_val.h"

#include <string.h>

void setUp(void) {
}

void tearDown(void) {
}

void test_meas_val_cell_rounding_bounds_and_redundancy(void) {
    uint16_t mv = 0U;
    kr_meas_status_t st = KR_MEAS_INVALID;
    bool consistent = false;

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_meas_uv_to_mv_rounded(3600000L, KR_MEAS_VALID, NULL, &st));

    /* Half-up rounding (+/- 0.5 mV) */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_uv_to_mv_rounded(3649500L, KR_MEAS_VALID, &mv, &st));
    TEST_ASSERT_EQUAL_UINT16(3650U, mv);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, st);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_uv_to_mv_rounded(3649499L, KR_MEAS_VALID, &mv, &st));
    TEST_ASSERT_EQUAL_UINT16(3649U, mv);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, st);

    /* Valid EXTREME overvoltage/undervoltage MUST remain KR_MEAS_VALID for SOA evaluation */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_uv_to_mv_rounded(4350000L, KR_MEAS_VALID, &mv, &st));
    TEST_ASSERT_EQUAL_UINT16(4350U, mv);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, st);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_uv_to_mv_rounded(2100000L, KR_MEAS_VALID, &mv, &st));
    TEST_ASSERT_EQUAL_UINT16(2100U, mv);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, st);

    /* Out of hardware plausible envelope or upstream fault */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_uv_to_mv_rounded(-100L, KR_MEAS_VALID, &mv, &st));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_OUT_OF_RANGE, st);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_uv_to_mv_rounded(5600000L, KR_MEAS_VALID, &mv, &st));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_OUT_OF_RANGE, st);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_uv_to_mv_rounded(3600000L, KR_MEAS_OPEN_WIRE, &mv, &st));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_OPEN_WIRE, st);

    /* C/S-ADC redundancy */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_val_cell_redundancy(3650000L, 3665000L, 20000L, &consistent));
    TEST_ASSERT_TRUE(consistent);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_val_cell_redundancy(3650000L, 3675000L, 20000L, &consistent));
    TEST_ASSERT_FALSE(consistent);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_meas_val_cell_redundancy(0L, 0L, -1L, &consistent));
}

void test_meas_val_wide_cell_stats_segment_overflow_fix_and_partial(void) {
    uint16_t cell_mv[KR_PACK_SERIES_GROUPS];
    kr_meas_status_t st[KR_PACK_SERIES_GROUPS];
    bool ow[KR_PACK_SERIES_GROUPS];
    kr_cell_v_snapshot_t snap;
    uint16_t i;

    memset(&snap, 0, sizeof(snap));
    memset(ow, 0, sizeof(ow));
    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        cell_mv[i] = 4200U; /* Max charge V -> seg_sum = 109,200 mV > uint16_t max! */
        st[i] = KR_MEAS_VALID;
    }
    /* Duplicate min at index 3 and 70 -> deterministic lowest-index (3) wins */
    cell_mv[3] = 4100U;
    cell_mv[70] = 4100U;
    /* Duplicate max at index 10 and 100 -> index 10 wins (all others 4200 -> index 0!) */
    cell_mv[55] = 4250U;
    cell_mv[120] = 4250U;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_compute_cell_stats(cell_mv, st, ow, &snap));
    TEST_ASSERT_TRUE(snap.complete);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, snap.overall_status);
    TEST_ASSERT_EQUAL_UINT16(130U, snap.valid_count);
    TEST_ASSERT_EQUAL_UINT16(0U, snap.invalid_count);
    TEST_ASSERT_EQUAL_UINT16(4100U, snap.min_cell_mv);
    TEST_ASSERT_EQUAL_UINT8(3U, snap.min_cell_sg_idx);
    TEST_ASSERT_EQUAL_UINT16(4250U, snap.max_cell_mv);
    TEST_ASSERT_EQUAL_UINT8(55U, snap.max_cell_sg_idx);
    TEST_ASSERT_EQUAL_UINT16(150U, snap.spread_mv);
    TEST_ASSERT_EQUAL_UINT32(109100UL, snap.seg_sum_mv[0]); /* > 65,535 mV proof! */
    TEST_ASSERT_EQUAL_UINT32(545900UL, snap.pack_v_sum_mv);

    /* Partial invalid -> incomplete snapshot, invalid group not counted in sum */
    st[12] = KR_MEAS_INVALID;
    ow[12] = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_compute_cell_stats(cell_mv, st, ow, &snap));
    TEST_ASSERT_FALSE(snap.complete);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, snap.overall_status);
    TEST_ASSERT_EQUAL_UINT16(129U, snap.valid_count);
    TEST_ASSERT_EQUAL_UINT16(1U, snap.invalid_count);
    TEST_ASSERT_EQUAL_UINT16(0U, snap.cell_mv[12]);

    /* Stale only -> KR_MEAS_STALE overall */
    st[12] = KR_MEAS_STALE;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_compute_cell_stats(cell_mv, st, NULL, &snap));
    TEST_ASSERT_FALSE(snap.complete);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_STALE, snap.overall_status);
}

void test_meas_val_temp_stats_plausibility_and_freshness(void) {
    int16_t t_ddegc[KR_MAX_TEMP_SENSORS];
    kr_meas_status_t t_st[KR_MAX_TEMP_SENSORS];
    uint8_t seg[KR_MAX_TEMP_SENSORS];
    kr_temp_snapshot_t tsnap;
    bool plaus = false;
    int32_t diff = 0L;
    kr_meas_status_t f_st = KR_MEAS_INVALID;
    uint16_t i;

    memset(&tsnap, 0, sizeof(tsnap));
    for (i = 0U; i < 10U; i++) {
        t_ddegc[i] = (int16_t)(250 + (int16_t)(i * 10U));
        t_st[i] = KR_MEAS_VALID;
        seg[i] = (uint8_t)(i / 2U);
    }
    t_st[4] = KR_MEAS_SHORT_CIRCUIT;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_compute_temp_stats(10U, t_ddegc, t_st, seg, &tsnap));
    TEST_ASSERT_FALSE(tsnap.complete);
    TEST_ASSERT_EQUAL_UINT16(9U, tsnap.valid_count);
    TEST_ASSERT_EQUAL_INT16(250, tsnap.min_temp_ddegc);
    TEST_ASSERT_EQUAL_INT16(340, tsnap.max_temp_ddegc);

    /* Plausibility & skew checks */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_val_pack_v_plausibility(
        474500UL, true, 1000UL, 474800L, KR_MEAS_VALID, 1010UL, 20UL, 2000L, &plaus, &diff));
    TEST_ASSERT_TRUE(plaus);
    TEST_ASSERT_EQUAL_INT32(300L, diff);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_val_pack_v_plausibility(
        474500UL, true, 1000UL, 474800L, KR_MEAS_VALID, 1050UL, 20UL, 2000L, &plaus, &diff));
    TEST_ASSERT_FALSE(plaus); /* skew = 50 ms > 20 ms */

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_val_pack_v_plausibility(
        474500UL, false, 1000UL, 474800L, KR_MEAS_VALID, 1005UL, 20UL, 2000L, &plaus, &diff));
    TEST_ASSERT_FALSE(plaus); /* partial sum rejected */

    /* Freshness wraparound & future-timestamp guard */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_eval_freshness_ms(10UL, 0xFFFFFFFCUL, 20UL, true, &f_st));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, f_st); /* 14 ms elapsed across rollover */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_eval_freshness_ms(30UL, 0xFFFFFFFCUL, 20UL, true, &f_st));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_STALE, f_st);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA,
                          kr_meas_eval_freshness_ms(100UL, 500UL, 50UL, true, &f_st));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, f_st);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_eval_freshness_ms(100UL, 100UL, 50UL, false, &f_st));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, f_st);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_meas_eval_freshness_ms(0UL, 0UL, 10UL, true, NULL));

    /* Negative temperatures (decreasing min + negative rounded avg + stale/masked/bad-seg) */
    memset(t_ddegc, 0, sizeof(t_ddegc));
    t_ddegc[0] = -50; t_st[0] = KR_MEAS_VALID; seg[0] = 0U;
    t_ddegc[1] = -255; t_st[1] = KR_MEAS_VALID; seg[1] = 0U;
    t_ddegc[2] = -100; t_st[2] = KR_MEAS_MASKED; seg[2] = 0U;
    t_ddegc[3] = 0; t_st[3] = KR_MEAS_STALE; seg[3] = 10U; /* out of bounds seg */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_compute_temp_stats(4U, t_ddegc, t_st, seg, &tsnap));
    TEST_ASSERT_EQUAL_INT16(-255, tsnap.min_temp_ddegc);
    TEST_ASSERT_EQUAL_INT16(-153, tsnap.avg_temp_ddegc); /* (-50 + -255) = -305 -> -152.5 -> -153 */
    TEST_ASSERT_EQUAL_INT16(-255, tsnap.seg_min_ddegc[0]);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, tsnap.overall_status);

    t_st[0] = KR_MEAS_STALE; t_st[1] = KR_MEAS_STALE;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_compute_temp_stats(2U, t_ddegc, t_st, seg, &tsnap));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_STALE, tsnap.overall_status);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_meas_compute_temp_stats(KR_MAX_TEMP_SENSORS + 1U, t_ddegc, t_st, seg, &tsnap));

    /* Additional NULL / zero-valid / negative boundary branch checks */
    {
        uint16_t mv = 0U;
        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_meas_uv_to_mv_rounded(0L, KR_MEAS_VALID, &mv, NULL));
        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_meas_val_cell_redundancy(0L, 0L, 100L, NULL));
    }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_val_pack_v_plausibility(
        474500UL, true, 1050UL, 474500L, KR_MEAS_VALID, 1000UL, 20UL, 2000L, &plaus, &diff));
    TEST_ASSERT_FALSE(plaus);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_val_pack_v_plausibility(
        474500UL, true, 1000UL, 474500L, KR_MEAS_INVALID, 1005UL, 20UL, 2000L, &plaus, &diff));
    TEST_ASSERT_FALSE(plaus);
    {
        uint16_t c_mv[KR_PACK_SERIES_GROUPS];
        kr_meas_status_t c_st[KR_PACK_SERIES_GROUPS];
        kr_cell_v_snapshot_t c_snap;
        memset(c_mv, 0, sizeof(c_mv));
        for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
            c_st[i] = KR_MEAS_INVALID;
        }
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_compute_cell_stats(c_mv, c_st, NULL, &c_snap));
        TEST_ASSERT_EQUAL_UINT16(0U, c_snap.valid_count);
        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_meas_compute_cell_stats(c_mv, NULL, NULL, &c_snap));
        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_meas_compute_cell_stats(c_mv, c_st, NULL, NULL));
    }
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_meas_compute_temp_stats(1U, NULL, t_st, seg, &tsnap));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_meas_compute_temp_stats(1U, t_ddegc, NULL, seg, &tsnap));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_meas_compute_temp_stats(1U, t_ddegc, t_st, seg, NULL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_compute_temp_stats(0U, t_ddegc, t_st, NULL, &tsnap));
    TEST_ASSERT_FALSE(tsnap.complete);
    t_st[0] = KR_MEAS_OPEN_WIRE;
    t_st[1] = KR_MEAS_STALE;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_compute_temp_stats(2U, t_ddegc, t_st, NULL, &tsnap));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, tsnap.overall_status);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_meas_val_pack_v_plausibility(
        0UL, true, 0UL, 0L, KR_MEAS_VALID, 0UL, 10UL, -1L, &plaus, NULL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_val_pack_v_plausibility(
        474500UL, true, 1000UL, 474500L, KR_MEAS_VALID, 1005UL, 20UL, 2000L, &plaus, NULL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_meas_val_pack_v_plausibility(
        474500UL, true, 1000UL, 470000L, KR_MEAS_VALID, 1005UL, 20UL, 2000L, &plaus, NULL));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_meas_val_cell_rounding_bounds_and_redundancy);
    RUN_TEST(test_meas_val_wide_cell_stats_segment_overflow_fix_and_partial);
    RUN_TEST(test_meas_val_temp_stats_plausibility_and_freshness);
    return UNITY_END();
}
