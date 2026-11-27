// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_timebase.c
 * @brief Unity tests for wrap-safe timebase, rollover, deadline boundaries, and tick conversion.
 */

#include "unity.h"
#include "kr_timebase.h"
#include "kr_platform_host.h"

void setUp(void) {
    kr_host_reset_all();
}

void tearDown(void) {
}

void test_timebase_normal_elapsed_and_zero_interval(void) {
    TEST_ASSERT_EQUAL_UINT32(0U, kr_time_elapsed_ms(1000U, 1000U));
    TEST_ASSERT_EQUAL_UINT32(250U, kr_time_elapsed_ms(1250U, 1000U));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_time_validate_interval_ms(0U));
    TEST_ASSERT_TRUE(kr_time_is_fresh(500U, 500U, 0U));
    TEST_ASSERT_FALSE(kr_time_is_fresh(501U, 500U, 0U));
}

void test_timebase_deadline_boundaries(void) {
    const uint32_t deadline = 2000U;

    TEST_ASSERT_FALSE(kr_time_is_deadline_reached(1999U, deadline));
    TEST_ASSERT_EQUAL_UINT32(1U, kr_time_remaining_ms(1999U, deadline));

    TEST_ASSERT_TRUE(kr_time_is_deadline_reached(2000U, deadline));
    TEST_ASSERT_EQUAL_UINT32(0U, kr_time_remaining_ms(2000U, deadline));

    TEST_ASSERT_TRUE(kr_time_is_deadline_reached(2001U, deadline));
    TEST_ASSERT_EQUAL_UINT32(0U, kr_time_remaining_ms(2001U, deadline));
}

void test_timebase_32bit_rollover(void) {
    uint32_t start = 0xFFFFFFF0UL;
    uint32_t next_dl = 0U;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_time_next_periodic_deadline(start, 32U, &next_dl));
    TEST_ASSERT_EQUAL_UINT32(0x00000010UL, next_dl);

    TEST_ASSERT_EQUAL_UINT32(32U, kr_time_elapsed_ms(0x00000010UL, start));
    TEST_ASSERT_FALSE(kr_time_is_deadline_reached(0x0000000FUL, next_dl));
    TEST_ASSERT_EQUAL_UINT32(1U, kr_time_remaining_ms(0x0000000FUL, next_dl));
    TEST_ASSERT_TRUE(kr_time_is_deadline_reached(0x00000010UL, next_dl));
    TEST_ASSERT_TRUE(kr_time_is_fresh(0x00000005UL, 0xFFFFFFF5UL, 16U));
    TEST_ASSERT_EQUAL_UINT32(3U, kr_time_gen_delta(1UL, 0xFFFFFFFEUL));
}

void test_timebase_max_permitted_interval(void) {
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_time_validate_interval_ms(KR_TIMEBASE_MAX_INTERVAL_MS));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_time_validate_interval_ms(0x80000000UL));

    TEST_ASSERT_TRUE(kr_time_is_deadline_reached(0x7FFFFFFFUL, 0U));
    TEST_ASSERT_FALSE(kr_time_is_deadline_reached(0U, 0x7FFFFFFFUL));
    TEST_ASSERT_EQUAL_UINT32(0x7FFFFFFFUL, kr_time_remaining_ms(0U, 0x7FFFFFFFUL));
    TEST_ASSERT_FALSE(kr_time_is_fresh(100U, 0U, 0x80000000UL));
}

void test_timebase_ms_to_ticks_never_rounds_nonzero_to_zero(void) {
    uint32_t ticks = 999U;

    /* 0 ms -> 0 ticks */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_time_ms_to_ticks(0U, 1000U, &ticks));
    TEST_ASSERT_EQUAL_UINT32(0U, ticks);

    /* Nonzero 1 ms at coarse 100 Hz tick must NOT round down to 0 */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_time_ms_to_ticks(1U, 100U, &ticks));
    TEST_ASSERT_EQUAL_UINT32(1U, ticks);

    /* 11 ms at 100 Hz -> ceil(1.1) = 2 ticks */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_time_ms_to_ticks(11U, 100U, &ticks));
    TEST_ASSERT_EQUAL_UINT32(2U, ticks);

    /* Saturation below UINT32_MAX (portMAX_DELAY sentinel) */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_time_ms_to_ticks(0xFFFFFFFFUL, 1000U, &ticks));
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX - 1U, ticks);

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_time_ms_to_ticks(10U, 0U, &ticks));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_timebase_normal_elapsed_and_zero_interval);
    RUN_TEST(test_timebase_deadline_boundaries);
    RUN_TEST(test_timebase_32bit_rollover);
    RUN_TEST(test_timebase_max_permitted_interval);
    RUN_TEST(test_timebase_ms_to_ticks_never_rounds_nonzero_to_zero);
    return UNITY_END();
}
