// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_hr_time.h
 * @brief High-resolution monotonic microsecond timebase abstraction & wrap-safe arithmetic.
 *
 * Notice on Resolution & Target Clocking:
 *  - FreeRTOS 1 ms tick (`kr_timebase.h`) MUST NOT be treated as sub-millisecond timing.
 *  - Analog Devices isoSPI wake/idle/turnaround windows require microsecond resolution.
 * - Target STM32G4 hardware timer activation remains gated until PCB clock tree
 *    is finalized; current STM32 reference platform runs on internal 16 MHz HSI rather
 * than the 170 MHz target assumption.
 */

#ifndef KR_HR_TIME_H
#define KR_HR_TIME_H

#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Maximum half-range interval safely comparable in unsigned 32-bit us (< 2^31 us ~= 35.79 min). */
#define KR_HR_TIME_MAX_INTERVAL_US (0x7FFFFFFFUL)

/** @brief Bounded synchronous microsecond delay ceiling preventing watchdog starvation (10 ms). */
#define KR_HR_TIME_MAX_BUSY_DELAY_US (10000UL)

/** @brief Target tick frequency for the monotonic microsecond timer (1 MHz = 1 us per tick). */
#define KR_HR_TIME_TARGET_TICK_HZ (1000000UL)

/**
 * @brief Compute elapsed microseconds safely across 32-bit unsigned rollover.
 */
uint32_t kr_hr_time_elapsed_us(uint32_t now_us, uint32_t start_us);

/**
 * @brief Return true when monotonic `now_us` has reached or passed `deadline_us`.
 */
bool kr_hr_time_is_deadline_reached_us(uint32_t now_us, uint32_t deadline_us);

/**
 * @brief Return remaining microseconds until `deadline_us` (0U if reached/expired).
 */
uint32_t kr_hr_time_remaining_us(uint32_t now_us, uint32_t deadline_us);

/**
 * @brief Determine whether a microsecond timestamp is fresh within `max_age_us`.
 */
bool kr_hr_time_is_fresh_us(uint32_t now_us, uint32_t sample_us, uint32_t max_age_us);

/**
 * @brief Validate a configured microsecond interval (`> 0U` and `<= KR_HR_TIME_MAX_INTERVAL_US`).
 */
kr_status_t kr_hr_time_validate_interval_us(uint32_t interval_us);

/**
 * @brief Validate whether an input timer peripheral clock can cleanly generate a 1 MHz timebase.
 *
 * Requires an exact integer MHz frequency between 1 MHz and 65,536 MHz so a 16-bit
 * STM32 timer prescaler (`PSC = clk_mhz - 1`) produces an exact 1 us tick without drift.
 */
kr_status_t kr_hr_time_validate_clock_hz(uint32_t timer_clk_hz);

/**
 * @brief Compute STM32G4 APB timer kernel clock from PCLK and APB prescaler (RM0440 §7.2.15).
 *
 * When APB prescaler == 1, timer kernel clock equals `pclk_hz`; when prescaler is 2, 4, 8, or 16,
 * hardware multiplies timer clock to `2 * pclk_hz`. Prevents assuming timer_clk == SYSCLK.
 */
kr_status_t kr_hr_time_compute_apb_timer_clk_hz(uint32_t pclk_hz,
                                                uint8_t apb_prescaler,
                                                uint32_t *tim_clk_hz_out);

/**
 * @brief Compute the 16-bit timer prescaler (`PSC`) for an exact 1 MHz (1 us) counter clock.
 */
kr_status_t kr_hr_time_compute_prescaler(uint32_t timer_clk_hz, uint16_t *psc_out);

/**
 * @brief Convert microseconds to milliseconds with safe ceiling rounding (0 us -> 0 ms).
 */
kr_status_t kr_hr_time_us_to_ms_ceil(uint32_t us, uint32_t *ms_out);

/**
 * @brief Convert milliseconds to microseconds with 32-bit overflow protection.
 */
kr_status_t kr_hr_time_ms_to_us(uint32_t ms, uint32_t *us_out);

/**
 * @brief Initialize platform microsecond timebase hardware/mock.
 * @return KR_OK on host virtual clock or enabled HW timer; KR_ERR_NOT_SUPPORTED when gated.
 */
kr_status_t kr_platform_hr_time_init(void);

/**
 * @brief Return true iff a calibrated microsecond counter is available.
 */
bool kr_platform_hr_time_is_available(void);

/**
 * @brief Read current monotonic microsecond counter (`KR_ERR_NOT_SUPPORTED` if gated).
 */
kr_status_t kr_platform_hr_time_get_us(uint32_t *now_us_out);

/**
 * @brief Execute a bounded microsecond delay (`<= KR_HR_TIME_MAX_BUSY_DELAY_US`).
 * @note Never falls back to 1 ms FreeRTOS ticks for sub-millisecond waits.
 */
kr_status_t kr_platform_hr_delay_us(uint32_t delay_us);

#ifdef __cplusplus
}
#endif

#endif /* KR_HR_TIME_H */
