// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_hr_time.c
 * @brief Unity tests for high-resolution microsecond timebase arithmetic, rollover & clock bounds.
 */

#include "unity.h"
#include "kr_hr_time.h"
#include "kr_platform_host.h"

void setUp(void) {
    kr_host_reset_all();
    (void)kr_platform_init();
}

void tearDown(void) {
}

void test_hr_time_rollover_and_deadlines(void) {
    uint32_t t0 = 0xFFFFFF00UL;
    uint32_t t1 = 0x00000100UL;
    uint32_t deadline = (uint32_t)(t0 + UINT32_C(600));

    TEST_ASSERT_EQUAL_UINT32(512UL, kr_hr_time_elapsed_us(t1, t0));
    TEST_ASSERT_FALSE(kr_hr_time_is_deadline_reached_us(t1, deadline));
    TEST_ASSERT_EQUAL_UINT32(88UL, kr_hr_time_remaining_us(t1, deadline));

    TEST_ASSERT_TRUE(kr_hr_time_is_deadline_reached_us(deadline, deadline));
    TEST_ASSERT_EQUAL_UINT32(0UL, kr_hr_time_remaining_us(deadline, deadline));
    TEST_ASSERT_TRUE(kr_hr_time_is_fresh_us(t1, t0, 512UL));
    TEST_ASSERT_FALSE(kr_hr_time_is_fresh_us(t1, t0, 511UL));
    TEST_ASSERT_FALSE(kr_hr_time_is_fresh_us(t1, t0, KR_HR_TIME_MAX_INTERVAL_US + UINT32_C(1)));
}

void test_hr_time_interval_clock_and_conversions(void) {
    uint16_t psc = 0U;
    uint32_t ms = 0UL;
    uint32_t us = 0UL;

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_hr_time_validate_interval_us(0UL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_hr_time_validate_interval_us(KR_HR_TIME_MAX_INTERVAL_US + UINT32_C(1)));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_hr_time_validate_interval_us(KR_HR_TIME_MAX_INTERVAL_US));

    /* 16 MHz HSI reference -> PSC=15; 170 MHz -> PSC=169 */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_hr_time_compute_prescaler(16000000UL, &psc));
    TEST_ASSERT_EQUAL_UINT16(15U, psc);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_hr_time_compute_prescaler(170000000UL, &psc));
    TEST_ASSERT_EQUAL_UINT16(169U, psc);

    /* Invalid clocks & NULL ptr */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_hr_time_compute_prescaler(16000000UL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_hr_time_compute_prescaler(500000UL, &psc));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_hr_time_compute_prescaler(16500000UL, &psc));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_hr_time_validate_clock_hz(0xFFFFFFFFUL));

    /* APB Timer Kernel Clock calculation (RM0440 §7.2.15) */
    {
        uint32_t tim_clk = 0UL;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_hr_time_compute_apb_timer_clk_hz(16000000UL, 1U, &tim_clk));
        TEST_ASSERT_EQUAL_UINT32(16000000UL, tim_clk);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_hr_time_compute_apb_timer_clk_hz(85000000UL, 2U, &tim_clk));
        TEST_ASSERT_EQUAL_UINT32(170000000UL, tim_clk);
        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_hr_time_compute_apb_timer_clk_hz(0UL, 1U, &tim_clk));
        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_hr_time_compute_apb_timer_clk_hz(16000000UL, 3U, &tim_clk));
        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_hr_time_compute_apb_timer_clk_hz(16000000UL, 1U, NULL));
        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_hr_time_compute_apb_timer_clk_hz(0x90000000UL, 2U, &tim_clk));
    }

    /* Rounding & overflow checks */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_hr_time_us_to_ms_ceil(0UL, &ms));
    TEST_ASSERT_EQUAL_UINT32(0UL, ms);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_hr_time_us_to_ms_ceil(1UL, &ms));
    TEST_ASSERT_EQUAL_UINT32(1UL, ms);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_hr_time_us_to_ms_ceil(1001UL, &ms));
    TEST_ASSERT_EQUAL_UINT32(2UL, ms);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_hr_time_us_to_ms_ceil(10UL, NULL));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_hr_time_ms_to_us(123UL, &us));
    TEST_ASSERT_EQUAL_UINT32(123000UL, us);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_hr_time_ms_to_us(5000000UL, &us));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_hr_time_ms_to_us(10UL, NULL));
}

void test_hr_time_platform_mock_and_unavailable_gates(void) {
    uint32_t now_us = 0UL;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_hr_time_init());
    TEST_ASSERT_TRUE(kr_platform_hr_time_is_available());
    kr_host_set_time_us(0xFFFFFC00UL);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_hr_delay_us(500UL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_hr_time_get_us(&now_us));
    TEST_ASSERT_EQUAL_UINT32(0xFFFFFDF4UL, now_us);

    /* Delay > 10000 us ceiling or 0 rejected */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_platform_hr_delay_us(0UL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_platform_hr_delay_us(KR_HR_TIME_MAX_BUSY_DELAY_US + UINT32_C(1)));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_platform_hr_time_get_us(NULL));

    /* Unavailable HR timer must return NOT_SUPPORTED cleanly (never synthesize from 1 ms tick) */
    kr_host_set_hr_time_available(false);
    TEST_ASSERT_FALSE(kr_platform_hr_time_is_available());
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_platform_hr_time_init());
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_platform_hr_time_get_us(&now_us));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_platform_hr_delay_us(10UL));

    kr_host_set_initialized(false);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_platform_hr_time_init());
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_platform_hr_time_get_us(&now_us));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_platform_hr_delay_us(10UL));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_hr_time_rollover_and_deadlines);
    RUN_TEST(test_hr_time_interval_clock_and_conversions);
    RUN_TEST(test_hr_time_platform_mock_and_unavailable_gates);
    return UNITY_END();
}
