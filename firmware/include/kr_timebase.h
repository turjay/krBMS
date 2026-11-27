// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_timebase.h
 * @brief Wrap-safe unsigned 32-bit monotonic timebase, deadline, and tick conversion APIs.
 *
 * Modular Arithmetic Domain Rule:
 *   All intervals, elapsed deltas, ages, and forward deadlines assume unsigned
 *   32-bit arithmetic with valid intervals strictly bounded by
 *   `KR_TIMEBASE_MAX_INTERVAL_MS` (`0x7FFFFFFFUL` = 2,147,483,647 ms ~= 24.85 days).
 *   Zero signed integer overflow or undefined behavior is permitted.
 */

#ifndef KR_TIMEBASE_H
#define KR_TIMEBASE_H

#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Maximum valid interval supported by half-range 32-bit modular comparison (< 2^31). */
#define KR_TIMEBASE_MAX_INTERVAL_MS (0x7FFFFFFFUL)

/**
 * @brief Compute elapsed milliseconds safely across 32-bit rollover.
 * @param now_ms Current monotonic time (ms).
 * @param start_ms Reference start time (ms).
 * @return `(uint32_t)(now_ms - start_ms)`.
 */
uint32_t kr_time_elapsed_ms(uint32_t now_ms, uint32_t start_ms);

/**
 * @brief Determine whether monotonic time `now_ms` has reached/passed `deadline_ms`.
 * @note Valid when `deadline_ms` was scheduled <= `KR_TIMEBASE_MAX_INTERVAL_MS` ahead.
 */
bool kr_time_is_deadline_reached(uint32_t now_ms, uint32_t deadline_ms);

/**
 * @brief Compute remaining milliseconds until `deadline_ms` (0U if reached/expired).
 */
uint32_t kr_time_remaining_ms(uint32_t now_ms, uint32_t deadline_ms);

/**
 * @brief Determine whether a timestamped sample is fresh within `max_age_ms`.
 * @note Returns false if `max_age_ms > KR_TIMEBASE_MAX_INTERVAL_MS` or if elapsed > max_age_ms.
 */
bool kr_time_is_fresh(uint32_t now_ms, uint32_t sample_timestamp_ms, uint32_t max_age_ms);

/**
 * @brief Compute next deterministic periodic deadline modulo 2^32.
 * @param prev_deadline_ms Previous nominal wake deadline.
 * @param period_ms Period (> 0U and <= KR_TIMEBASE_MAX_INTERVAL_MS).
 * @param next_deadline_out Non-null output pointer.
 * @return KR_OK or KR_ERR_INVALID_ARG if bounds violated.
 */
kr_status_t kr_time_next_periodic_deadline(uint32_t prev_deadline_ms,
                                           uint32_t period_ms,
                                           uint32_t *next_deadline_out);

/**
 * @brief Compute unsigned 32-bit snapshot generation progression delta.
 */
uint32_t kr_time_gen_delta(uint32_t newer_gen, uint32_t older_gen);

/**
 * @brief Validate a configured software interval against modular arithmetic & zero constraints.
 */
kr_status_t kr_time_validate_interval_ms(uint32_t interval_ms);

/**
 * @brief Convert timeout in milliseconds to RTOS ticks using safe ceiling rounding.
 *
 * Guarantees that any non-zero `timeout_ms` NEVER silently rounds down to `0` ticks
 * when `tick_rate_hz > 0U`, preventing accidental zero-wait timeouts.
 * Saturates safely at `UINT32_MAX - 1U` to avoid overflowing into special wait-forever sentinels.
 */
kr_status_t kr_time_ms_to_ticks(uint32_t timeout_ms, uint32_t tick_rate_hz, uint32_t *ticks_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_TIMEBASE_H */
