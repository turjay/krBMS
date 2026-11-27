// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_hr_time_stm32.c
 * @brief STM32G473RET6 high-resolution microsecond timebase boundary.
 *
 * Architecture & Errata Basis:
 *  - Candidate timers per RM0440 Rev 9: TIM2 or TIM5 (true 32-bit up-counting general-purpose
 *    timers on APB1, avoiding SysTick interference with FreeRTOS and avoiding 16-bit rollover).
 *  - Current platform clock baseline in `kr_platform_stm32.c` is internal 16 MHz HSI (`PSC = 15`
 * for 1 MHz / 1 us tick), NOT the 170 MHz PLL assumption (`PSC = 169`), pending Master PCB
 * clock tree confirmation.
 *  - Because Master PCB crystal/clock selection and timer allocation remain unresolved, physical
 *    timer initialization remains gated (`KR_ERR_NOT_SUPPORTED`) and NEVER synthesizes sub-ms
 *    precision from the 1 ms RTOS/HAL tick.
 */

#include "kr_hr_time.h"
#include "kr_platform.h"

kr_status_t kr_platform_hr_time_init(void) {
    if (!kr_platform_is_initialized()) {
        return KR_ERR_NOT_INITIALIZED;
    }
    /* Gated until Master PCB clock configuration & TIM2/TIM5 allocation */
    return KR_ERR_NOT_SUPPORTED;
}

bool kr_platform_hr_time_is_available(void) {
    return false;
}

kr_status_t kr_platform_hr_time_get_us(uint32_t *now_us_out) {
    if (now_us_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!kr_platform_is_initialized()) {
        return KR_ERR_NOT_INITIALIZED;
    }
    *now_us_out = 0UL;
    return KR_ERR_NOT_SUPPORTED;
}

kr_status_t kr_platform_hr_delay_us(uint32_t delay_us) {
    if ((delay_us == 0UL) || (delay_us > KR_HR_TIME_MAX_BUSY_DELAY_US)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!kr_platform_is_initialized()) {
        return KR_ERR_NOT_INITIALIZED;
    }
    return KR_ERR_NOT_SUPPORTED;
}
