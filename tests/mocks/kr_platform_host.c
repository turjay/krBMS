// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_platform_host.c
 * @brief Deterministic Host platform & pthread synchronization mock for unit tests and SIL.
 *
 * Notice:
 *  - Strictly excluded from STM32G4 ARM builds by CMake target separation.
 *  - Host pthread mutexes verify serialization logic and API error handling, NOT
 *    FreeRTOS priority-inheritance timing on STM32G473RET6 hardware.
 */

#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "kr_platform_host.h"
#include "kr_can.h"
#include "kr_hr_time.h"
#include "kr_timebase.h"

#include <pthread.h>
#include <string.h>

static pthread_mutex_t g_host_crit_mtx;
static pthread_once_t g_host_crit_once = PTHREAD_ONCE_INIT;
static pthread_mutex_t g_host_meta_mtx = PTHREAD_MUTEX_INITIALIZER;

static void init_host_crit_mtx(void) {
    pthread_mutexattr_t attr;
    (void)pthread_mutexattr_init(&attr);
    (void)pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);
    (void)pthread_mutex_init(&g_host_crit_mtx, &attr);
    (void)pthread_mutexattr_destroy(&attr);
}

typedef struct {
    pthread_mutex_t mtx;
} kr_host_mutex_ctrl_t;

_Static_assert(sizeof(((kr_platform_sync_t *)0)->opaque_storage) >= sizeof(kr_host_mutex_ctrl_t),
               "kr_platform_sync_t opaque_storage too small for pthread_mutex_t");

static struct {
    bool initialized;
    bool in_isr;
    uint32_t time_ms;
    uint32_t time_us;
    bool hr_time_available;
    kr_reset_cause_t reset_cause;
    uint32_t last_fault_code;
    uint32_t last_fault_detail;
    uint32_t assert_count;
    uint32_t wdg_kick_count;
    bool wdg_hw_supported;
    uint32_t mutex_lock_calls;
    uint32_t fail_mutex_on_call;
    uint32_t mutex_lock_cost_ms;
    bool has_spi_backend;
    kr_host_spi_backend_t spi_backend;
    bool has_can_backend;
    kr_host_can_backend_t can_backend;
} g_host;

void kr_host_reset_all(void) {
    memset(&g_host, 0, sizeof(g_host));
    g_host.reset_cause = KR_RESET_POR_BOR;
    g_host.hr_time_available = true;
}

void kr_host_set_time_ms(uint32_t now_ms) {
    g_host.time_ms = now_ms;
}

void kr_host_advance_time_ms(uint32_t delta_ms) {
    g_host.time_ms = (uint32_t)(g_host.time_ms + delta_ms);
    g_host.time_us = (uint32_t)(g_host.time_us + (delta_ms * 1000UL));
}

void kr_host_set_time_us(uint32_t now_us) {
    g_host.time_us = now_us;
}

void kr_host_advance_time_us(uint32_t delta_us) {
    uint32_t prev_ms_step = g_host.time_us / 1000UL;
    uint32_t next_us = (uint32_t)(g_host.time_us + delta_us);
    g_host.time_us = next_us;
    if (delta_us >= 1000UL) {
        g_host.time_ms = (uint32_t)(g_host.time_ms + (delta_us / 1000UL));
    } else if ((next_us / 1000UL) != prev_ms_step) {
        g_host.time_ms = (uint32_t)(g_host.time_ms + 1UL);
    }
}

void kr_host_set_hr_time_available(bool available) {
    g_host.hr_time_available = available;
}

void kr_host_set_spi_backend(const kr_host_spi_backend_t *backend) {
    if (backend == NULL) {
        memset(&g_host.spi_backend, 0, sizeof(g_host.spi_backend));
        g_host.has_spi_backend = false;
    } else {
        g_host.spi_backend = *backend;
        g_host.has_spi_backend = true;
    }
}

void kr_host_set_can_backend(const kr_host_can_backend_t *backend) {
    if (backend == NULL) {
        memset(&g_host.can_backend, 0, sizeof(g_host.can_backend));
        g_host.has_can_backend = false;
    } else {
        g_host.can_backend = *backend;
        g_host.has_can_backend = true;
    }
}

void kr_host_set_initialized(bool init) {
    g_host.initialized = init;
}

void kr_host_set_in_isr(bool in_isr) {
    g_host.in_isr = in_isr;
}

void kr_host_set_reset_cause(kr_reset_cause_t cause) {
    g_host.reset_cause = cause;
}

void kr_host_inject_mutex_timeout(uint32_t fail_on_call_number) {
    (void)pthread_mutex_lock(&g_host_meta_mtx);
    g_host.mutex_lock_calls = 0U;
    g_host.fail_mutex_on_call = fail_on_call_number;
    (void)pthread_mutex_unlock(&g_host_meta_mtx);
}

void kr_host_set_mutex_lock_cost_ms(uint32_t cost_ms) {
    g_host.mutex_lock_cost_ms = cost_ms;
}

void kr_host_set_wdg_hw_supported(bool supported) {
    g_host.wdg_hw_supported = supported;
}

uint32_t kr_host_get_wdg_kick_count(void) {
    return g_host.wdg_kick_count;
}

uint32_t kr_host_get_assert_count(void) {
    return g_host.assert_count;
}

kr_status_t kr_platform_init(void) {
    g_host.initialized = true;
    return KR_OK;
}

bool kr_platform_is_initialized(void) {
    return g_host.initialized;
}

uint32_t kr_platform_get_time_ms(void) {
    return g_host.time_ms;
}

kr_status_t kr_platform_delay_ms(uint32_t delay_ms) {
    if (!g_host.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (g_host.in_isr) {
        return KR_ERR_NOT_SUPPORTED;
    }
    kr_host_advance_time_ms(delay_ms);
    return KR_OK;
}

kr_status_t kr_platform_delay_until_ms(uint32_t *prev_wake_ms, uint32_t period_ms) {
    uint32_t next_ms = 0U;
    kr_status_t st;
    if ((prev_wake_ms == NULL) || (!g_host.initialized)) {
        return (prev_wake_ms == NULL) ? KR_ERR_INVALID_ARG : KR_ERR_NOT_INITIALIZED;
    }
    if (g_host.in_isr) {
        return KR_ERR_NOT_SUPPORTED;
    }
    st = kr_time_next_periodic_deadline(*prev_wake_ms, period_ms, &next_ms);
    if (st != KR_OK) {
        return st;
    }
    *prev_wake_ms = next_ms;
    if (!kr_time_is_deadline_reached(g_host.time_ms, next_ms)) {
        g_host.time_ms = next_ms;
    }
    return KR_OK;
}

bool kr_platform_in_isr(void) {
    return g_host.in_isr;
}

uint32_t kr_platform_enter_critical(void) {
    (void)pthread_once(&g_host_crit_once, init_host_crit_mtx);
    (void)pthread_mutex_lock(&g_host_crit_mtx);
    return UINT32_C(1);
}

void kr_platform_exit_critical(uint32_t saved_state) {
    if (saved_state != 0U) {
        (void)pthread_mutex_unlock(&g_host_crit_mtx);
    }
}

kr_status_t kr_platform_mutex_init(kr_platform_sync_t *mtx) {
    kr_host_mutex_ctrl_t *ctrl;
    if (mtx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (g_host.in_isr) {
        return KR_ERR_NOT_SUPPORTED;
    }
    memset(mtx, 0, sizeof(*mtx));
    ctrl = (kr_host_mutex_ctrl_t *)(void *)mtx->opaque_storage;
    if (pthread_mutex_init(&ctrl->mtx, NULL) != 0) {
        return KR_ERR_HW_FAULT;
    }
    mtx->initialized = true;
    return KR_OK;
}

kr_status_t kr_platform_mutex_lock(kr_platform_sync_t *mtx, uint32_t timeout_ms) {
    kr_host_mutex_ctrl_t *ctrl;
    (void)timeout_ms;

    if (mtx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (g_host.in_isr) {
        return KR_ERR_NOT_SUPPORTED;
    }
    if (!mtx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    {
        bool inject_fail = false;
        (void)pthread_mutex_lock(&g_host_meta_mtx);
        g_host.mutex_lock_calls++;
        if ((g_host.fail_mutex_on_call != 0U) && (g_host.mutex_lock_calls == g_host.fail_mutex_on_call)) {
            inject_fail = true;
        }
        (void)pthread_mutex_unlock(&g_host_meta_mtx);
        if (inject_fail) {
            return KR_ERR_TIMEOUT;
        }
    }

    ctrl = (kr_host_mutex_ctrl_t *)(void *)mtx->opaque_storage;
    if (pthread_mutex_lock(&ctrl->mtx) != 0) {
        return KR_ERR_TIMEOUT;
    }

    if (g_host.mutex_lock_cost_ms > 0U) {
        kr_host_advance_time_ms(g_host.mutex_lock_cost_ms);
    }

    return KR_OK;
}

kr_status_t kr_platform_mutex_unlock(kr_platform_sync_t *mtx) {
    kr_host_mutex_ctrl_t *ctrl;
    if (mtx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (g_host.in_isr) {
        return KR_ERR_NOT_SUPPORTED;
    }
    if (!mtx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    ctrl = (kr_host_mutex_ctrl_t *)(void *)mtx->opaque_storage;
    if (pthread_mutex_unlock(&ctrl->mtx) != 0) {
        return KR_ERR_INVALID_DATA;
    }
    return KR_OK;
}

kr_reset_cause_t kr_platform_get_reset_cause(void) {
    return g_host.reset_cause;
}

void kr_platform_assert_failed(const char *file, uint32_t line) {
    (void)file;
    g_host.assert_count++;
    g_host.last_fault_code = 0xA55E0001UL;
    g_host.last_fault_detail = line;
}

void kr_platform_report_fault(uint32_t fault_code, uint32_t detail) {
    g_host.last_fault_code = fault_code;
    g_host.last_fault_detail = detail;
}

uint32_t kr_platform_get_last_fault_code(void) {
    return g_host.last_fault_code;
}

kr_status_t kr_platform_wdg_service(void) {
    if (!g_host.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (!g_host.wdg_hw_supported) {
        return KR_ERR_NOT_SUPPORTED;
    }
    g_host.wdg_kick_count++;
    return KR_OK;
}

kr_status_t kr_platform_hr_time_init(void) {
    if (!g_host.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    return g_host.hr_time_available ? KR_OK : KR_ERR_NOT_SUPPORTED;
}

bool kr_platform_hr_time_is_available(void) {
    return (g_host.initialized && g_host.hr_time_available);
}

kr_status_t kr_platform_hr_time_get_us(uint32_t *now_us_out) {
    if (now_us_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_host.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (!g_host.hr_time_available) {
        *now_us_out = 0UL;
        return KR_ERR_NOT_SUPPORTED;
    }
    *now_us_out = g_host.time_us;
    return KR_OK;
}

kr_status_t kr_platform_hr_delay_us(uint32_t delay_us) {
    if ((delay_us == 0UL) || (delay_us > KR_HR_TIME_MAX_BUSY_DELAY_US)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_host.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (!g_host.hr_time_available) {
        return KR_ERR_NOT_SUPPORTED;
    }
    kr_host_advance_time_us(delay_us);
    return KR_OK;
}

kr_status_t kr_platform_spi_init(kr_spi_bus_id_t bus) {
    if (bus >= KR_SPI_BUS_COUNT) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_host.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (g_host.has_spi_backend && (g_host.spi_backend.on_init != NULL)) {
        return g_host.spi_backend.on_init(bus, g_host.spi_backend.user_ctx);
    }
    return KR_ERR_NOT_SUPPORTED;
}

kr_status_t kr_platform_spi_transfer(kr_spi_bus_id_t bus, const kr_spi_xfer_t *xfer) {
    if ((bus >= KR_SPI_BUS_COUNT) || (xfer == NULL) ||
        (xfer->len == 0U) || (xfer->len > KR_SPI_MAX_XFER_BYTES)) {
        return KR_ERR_INVALID_ARG;
    }
    if ((xfer->tx_buf == NULL) && (xfer->rx_buf == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_host.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (g_host.has_spi_backend && (g_host.spi_backend.on_xfer != NULL)) {
        return g_host.spi_backend.on_xfer(bus, xfer, g_host.spi_backend.user_ctx);
    }
    return KR_ERR_NOT_SUPPORTED;
}

kr_status_t kr_platform_spi_abort(kr_spi_bus_id_t bus) {
    if (bus >= KR_SPI_BUS_COUNT) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_host.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (g_host.has_spi_backend && (g_host.spi_backend.on_abort != NULL)) {
        return g_host.spi_backend.on_abort(bus, g_host.spi_backend.user_ctx);
    }
    return KR_ERR_NOT_SUPPORTED;
}

kr_status_t kr_platform_spi_get_status(kr_spi_bus_id_t bus, kr_spi_bus_status_t *status_out) {
    if ((bus >= KR_SPI_BUS_COUNT) || (status_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    memset(status_out, 0, sizeof(*status_out));
    if (g_host.has_spi_backend && (g_host.spi_backend.on_status != NULL)) {
        return g_host.spi_backend.on_status(bus, status_out, g_host.spi_backend.user_ctx);
    }
    status_out->state = g_host.initialized ? KR_PERIPH_UNSUPPORTED_HW : KR_PERIPH_UNINIT;
    return KR_OK;
}

kr_status_t kr_platform_can_init(uint32_t bitrate_bps) {
    if (bitrate_bps != 500000UL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_host.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (g_host.has_can_backend && (g_host.can_backend.on_init != NULL)) {
        return g_host.can_backend.on_init(bitrate_bps, g_host.can_backend.user_ctx);
    }
    return KR_ERR_NOT_SUPPORTED;
}

kr_status_t kr_platform_can_tx(uint16_t std_id,
                               const uint8_t *data,
                               uint8_t dlc,
                               uint32_t timeout_ms) {
    if ((std_id > KR_CAN_STD_ID_MAX) || (dlc > KR_CAN_MAX_DLC)) {
        return KR_ERR_INVALID_ARG;
    }
    if ((dlc > 0U) && (data == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_host.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (g_host.has_can_backend && (g_host.can_backend.on_tx != NULL)) {
        return g_host.can_backend.on_tx(std_id, data, dlc, timeout_ms, g_host.can_backend.user_ctx);
    }
    return KR_ERR_NOT_SUPPORTED;
}

kr_status_t kr_platform_can_rx(uint16_t *std_id_out, uint8_t *data_out, uint8_t *dlc_out) {
    if ((std_id_out == NULL) || (data_out == NULL) || (dlc_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_host.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (g_host.has_can_backend && (g_host.can_backend.on_rx != NULL)) {
        return g_host.can_backend.on_rx(std_id_out, data_out, dlc_out, g_host.can_backend.user_ctx);
    }
    return KR_ERR_NOT_SUPPORTED;
}

kr_status_t kr_platform_can_get_status(kr_can_bus_status_t *status_out) {
    if (status_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(status_out, 0, sizeof(*status_out));
    if (g_host.has_can_backend && (g_host.can_backend.on_status != NULL)) {
        return g_host.can_backend.on_status(status_out, g_host.can_backend.user_ctx);
    }
    status_out->state = g_host.initialized ? KR_PERIPH_UNSUPPORTED_HW : KR_PERIPH_UNINIT;
    return KR_OK;
}

kr_status_t kr_platform_can_recover(void) {
    if (!g_host.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (g_host.has_can_backend && (g_host.can_backend.on_recover != NULL)) {
        return g_host.can_backend.on_recover(g_host.can_backend.user_ctx);
    }
    return KR_ERR_NOT_SUPPORTED;
}
