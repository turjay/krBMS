// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_hr_time.c
 * @brief Portable wrap-safe 32-bit microsecond timebase arithmetic and validation helpers.
 */

#include "kr_hr_time.h"

uint32_t kr_hr_time_elapsed_us(uint32_t now_us, uint32_t start_us) {
    return (uint32_t)(now_us - start_us);
}

bool kr_hr_time_is_deadline_reached_us(uint32_t now_us, uint32_t deadline_us) {
    uint32_t diff = (uint32_t)(now_us - deadline_us);
    return (diff <= KR_HR_TIME_MAX_INTERVAL_US);
}

uint32_t kr_hr_time_remaining_us(uint32_t now_us, uint32_t deadline_us) {
    if (kr_hr_time_is_deadline_reached_us(now_us, deadline_us)) {
        return 0UL;
    }
    return (uint32_t)(deadline_us - now_us);
}

bool kr_hr_time_is_fresh_us(uint32_t now_us, uint32_t sample_us, uint32_t max_age_us) {
    if (max_age_us > KR_HR_TIME_MAX_INTERVAL_US) {
        return false;
    }
    return (kr_hr_time_elapsed_us(now_us, sample_us) <= max_age_us);
}

kr_status_t kr_hr_time_validate_interval_us(uint32_t interval_us) {
    if ((interval_us == 0UL) || (interval_us > KR_HR_TIME_MAX_INTERVAL_US)) {
        return KR_ERR_INVALID_ARG;
    }
    return KR_OK;
}

kr_status_t kr_hr_time_validate_clock_hz(uint32_t timer_clk_hz) {
    uint32_t div_mhz;
    if ((timer_clk_hz < KR_HR_TIME_TARGET_TICK_HZ) ||
        ((timer_clk_hz % KR_HR_TIME_TARGET_TICK_HZ) != 0UL)) {
        return KR_ERR_INVALID_ARG;
    }
    div_mhz = timer_clk_hz / KR_HR_TIME_TARGET_TICK_HZ;
    if (div_mhz > 65536UL) {
        return KR_ERR_INVALID_ARG;
    }
    return KR_OK;
}

kr_status_t kr_hr_time_compute_apb_timer_clk_hz(uint32_t pclk_hz,
                                                uint8_t apb_prescaler,
                                                uint32_t *tim_clk_hz_out) {
    if ((tim_clk_hz_out == NULL) || (pclk_hz == 0UL)) {
        return KR_ERR_INVALID_ARG;
    }

    if (apb_prescaler == 1U) {
        *tim_clk_hz_out = pclk_hz;
        return KR_OK;
    }

    if ((apb_prescaler == 2U) || (apb_prescaler == 4U) ||
        (apb_prescaler == 8U) || (apb_prescaler == 16U)) {
        uint64_t scaled = (uint64_t)pclk_hz * 2ULL;
        if (scaled > (uint64_t)UINT32_MAX) {
            return KR_ERR_INVALID_ARG;
        }
        *tim_clk_hz_out = (uint32_t)scaled;
        return KR_OK;
    }

    return KR_ERR_INVALID_ARG;
}

kr_status_t kr_hr_time_compute_prescaler(uint32_t timer_clk_hz, uint16_t *psc_out) {
    kr_status_t st;
    if (psc_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    st = kr_hr_time_validate_clock_hz(timer_clk_hz);
    if (st != KR_OK) {
        return st;
    }
    *psc_out = (uint16_t)((timer_clk_hz / KR_HR_TIME_TARGET_TICK_HZ) - 1UL);
    return KR_OK;
}

kr_status_t kr_hr_time_us_to_ms_ceil(uint32_t us, uint32_t *ms_out) {
    uint64_t num;
    if (ms_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (us == 0UL) {
        *ms_out = 0UL;
        return KR_OK;
    }
    num = (uint64_t)us + 999ULL;
    *ms_out = (uint32_t)(num / 1000ULL);
    return KR_OK;
}

kr_status_t kr_hr_time_ms_to_us(uint32_t ms, uint32_t *us_out) {
    uint64_t prod;
    if (us_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    prod = (uint64_t)ms * 1000ULL;
    if (prod > (uint64_t)UINT32_MAX) {
        return KR_ERR_INVALID_ARG;
    }
    *us_out = (uint32_t)prod;
    return KR_OK;
}
