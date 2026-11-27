// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_timebase.c
 * @brief Wrap-safe unsigned 32-bit monotonic timebase, deadline, and tick conversion utilities.
 */

#include "kr_timebase.h"

uint32_t kr_time_elapsed_ms(uint32_t now_ms, uint32_t start_ms) {
    return (uint32_t)(now_ms - start_ms);
}

bool kr_time_is_deadline_reached(uint32_t now_ms, uint32_t deadline_ms) {
    /*
     * Half-range modular comparison modulo 2^32:
     * If `now_ms - deadline_ms` falls in [0, 0x7FFFFFFF], `now_ms` is at or past
     * `deadline_ms` (valid when deadline is scheduled <= 2^31 - 1 ms ahead).
     */
    return ((uint32_t)(now_ms - deadline_ms)) <= KR_TIMEBASE_MAX_INTERVAL_MS;
}

uint32_t kr_time_remaining_ms(uint32_t now_ms, uint32_t deadline_ms) {
    if (kr_time_is_deadline_reached(now_ms, deadline_ms)) {
        return 0U;
    }
    return (uint32_t)(deadline_ms - now_ms);
}

bool kr_time_is_fresh(uint32_t now_ms, uint32_t sample_timestamp_ms, uint32_t max_age_ms) {
    uint32_t age_ms;
    if (max_age_ms > KR_TIMEBASE_MAX_INTERVAL_MS) {
        return false;
    }
    age_ms = kr_time_elapsed_ms(now_ms, sample_timestamp_ms);
    if (age_ms > KR_TIMEBASE_MAX_INTERVAL_MS) {
        return false;
    }
    return (age_ms <= max_age_ms);
}

kr_status_t kr_time_next_periodic_deadline(uint32_t prev_deadline_ms,
                                           uint32_t period_ms,
                                           uint32_t *next_deadline_out) {
    if ((next_deadline_out == NULL) || (kr_time_validate_interval_ms(period_ms) != KR_OK)) {
        return KR_ERR_INVALID_ARG;
    }
    *next_deadline_out = (uint32_t)(prev_deadline_ms + period_ms);
    return KR_OK;
}

uint32_t kr_time_gen_delta(uint32_t newer_gen, uint32_t older_gen) {
    return (uint32_t)(newer_gen - older_gen);
}

kr_status_t kr_time_validate_interval_ms(uint32_t interval_ms) {
    if ((interval_ms == 0U) || (interval_ms > KR_TIMEBASE_MAX_INTERVAL_MS)) {
        return KR_ERR_INVALID_ARG;
    }
    return KR_OK;
}

kr_status_t kr_time_ms_to_ticks(uint32_t timeout_ms, uint32_t tick_rate_hz, uint32_t *ticks_out) {
    uint64_t num;
    uint64_t ticks64;
    const uint64_t max_bounded_ticks = (uint64_t)(UINT32_MAX - 1U);

    if ((ticks_out == NULL) || (tick_rate_hz == 0U)) {
        return KR_ERR_INVALID_ARG;
    }

    if (timeout_ms == 0U) {
        *ticks_out = 0U;
        return KR_OK;
    }

    /*
     * Ceiling division: ceil(timeout_ms * tick_rate_hz / 1000)
     * Guarantees any non-zero timeout_ms produces >= 1 tick and saturates below
     * UINT32_MAX (portMAX_DELAY) to preserve bounded waiting semantics.
     */
    num = ((uint64_t)timeout_ms * (uint64_t)tick_rate_hz) + 999ULL;
    ticks64 = num / 1000ULL;
    if (ticks64 == 0ULL) {
        ticks64 = 1ULL;
    }
    if (ticks64 > max_bounded_ticks) {
        ticks64 = max_bounded_ticks;
    }

    *ticks_out = (uint32_t)ticks64;
    return KR_OK;
}
