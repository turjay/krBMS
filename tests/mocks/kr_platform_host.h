// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_platform_host.h
 * @brief Host-only test & simulation platform controls (STRICTLY EXCLUDED from ARM builds).
 */

#ifndef KR_PLATFORM_HOST_H
#define KR_PLATFORM_HOST_H

#include "kr_platform.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Reset all host mock clocks, fault injections, reset causes, and counters. */
void kr_host_reset_all(void);

/** @brief Explicitly control virtual monotonic time (ms). */
void kr_host_set_time_ms(uint32_t now_ms);

/** @brief Advance virtual monotonic time by `delta_ms` modulo 2^32. */
void kr_host_advance_time_ms(uint32_t delta_ms);

/** @brief Explicitly control virtual monotonic time (us). */
void kr_host_set_time_us(uint32_t now_us);

/** @brief Advance virtual monotonic time by `delta_us` modulo 2^32 (and sync ms baseline). */
void kr_host_advance_time_us(uint32_t delta_us);

/** @brief Enable/disable host microsecond timebase availability (default: true). */
void kr_host_set_hr_time_available(bool available);

/** @brief Host-only SPI backend callback interface used by virtual ADI emulator. */
typedef kr_status_t (*kr_host_spi_init_fn)(kr_spi_bus_id_t bus, void *user_ctx);
typedef kr_status_t (*kr_host_spi_xfer_fn)(kr_spi_bus_id_t bus, const kr_spi_xfer_t *xfer, void *user_ctx);
typedef kr_status_t (*kr_host_spi_abort_fn)(kr_spi_bus_id_t bus, void *user_ctx);
typedef kr_status_t (*kr_host_spi_status_fn)(kr_spi_bus_id_t bus, kr_spi_bus_status_t *status_out, void *user_ctx);

typedef struct {
    kr_host_spi_init_fn on_init;
    kr_host_spi_xfer_fn on_xfer;
    kr_host_spi_abort_fn on_abort;
    kr_host_spi_status_fn on_status;
    void *user_ctx;
} kr_host_spi_backend_t;

/** @brief Attach or clear (pass NULL) a deterministic virtual SPI backend on HOST. */
void kr_host_set_spi_backend(const kr_host_spi_backend_t *backend);

/** @brief Host-only Classical CAN 2.0A backend callback interface for testing & SIL. */
typedef kr_status_t (*kr_host_can_init_fn)(uint32_t bitrate_bps, void *user_ctx);
typedef kr_status_t (*kr_host_can_tx_fn)(uint16_t std_id, const uint8_t *data, uint8_t dlc,
                                         uint32_t timeout_ms, void *user_ctx);
typedef kr_status_t (*kr_host_can_rx_fn)(uint16_t *std_id_out, uint8_t *data_out, uint8_t *dlc_out,
                                         void *user_ctx);
typedef kr_status_t (*kr_host_can_status_fn)(kr_can_bus_status_t *status_out, void *user_ctx);
typedef kr_status_t (*kr_host_can_recover_fn)(void *user_ctx);

typedef struct {
    kr_host_can_init_fn on_init;
    kr_host_can_tx_fn on_tx;
    kr_host_can_rx_fn on_rx;
    kr_host_can_status_fn on_status;
    kr_host_can_recover_fn on_recover;
    void *user_ctx;
} kr_host_can_backend_t;

/** @brief Attach or clear (pass NULL) a deterministic virtual Classical CAN backend on HOST. */
void kr_host_set_can_backend(const kr_host_can_backend_t *backend);

/** @brief Inject/clear simulated uninitialized platform state. */
void kr_host_set_initialized(bool init);

/** @brief Inject/clear simulated interrupt-context execution flag. */
void kr_host_set_in_isr(bool in_isr);

/** @brief Inject simulated reset cause returned by `kr_platform_get_reset_cause()`. */
void kr_host_set_reset_cause(kr_reset_cause_t cause);

/** @brief Force the next mutex lock call (1-based countdown) to fail with KR_ERR_TIMEOUT. */
void kr_host_inject_mutex_timeout(uint32_t fail_on_call_number);

/** @brief Auto-advance virtual clock by `ms` on every successful mutex lock (for budget tests). */
void kr_host_set_mutex_lock_cost_ms(uint32_t cost_ms);

/** @brief Configure whether mock HW watchdog reports KR_OK or KR_ERR_NOT_SUPPORTED. */
void kr_host_set_wdg_hw_supported(bool supported);

/** @brief Return total watchdog service calls accepted by host platform mock. */
uint32_t kr_host_get_wdg_kick_count(void);

/** @brief Return total assertion failures trapped by host assert mock. */
uint32_t kr_host_get_assert_count(void);

#ifdef __cplusplus
}
#endif

#endif /* KR_PLATFORM_HOST_H */
