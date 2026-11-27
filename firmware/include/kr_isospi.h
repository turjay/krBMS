// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_isospi.h
 * @brief Hardware-independent isoSPI transport state machine, wake control & non-masking diagnostics.
 *
 * Design Guarantees:
 *  - Single explicit bus owner (`owner_id`) enforced on every transceive/wake/cancel call.
 *  - Bounded frame size (`<= KR_SPI_MAX_XFER_BYTES`), bounded retries, bounded microsecond timeout.
 *  - Never uses 1 ms RTOS ticks for sub-millisecond isoSPI timing (`kr_hr_time.h` required).
 *  - Reversible ring direction (`PORT_A` / `PORT_B`) NEVER masks a directional break (`FSG26 #90`).
 */

#ifndef KR_ISOSPI_H
#define KR_ISOSPI_H

#include "kr_adbms6822.h"
#include "kr_adi_types.h"
#include "kr_platform.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KR_ISOSPI_MAX_RETRIES_LIMIT (5U)
#define KR_ISOSPI_DEFAULT_TREADY_US (10UL)
#define KR_ISOSPI_DEFAULT_TIDLE_US  (4300UL)
#define KR_ISOSPI_DEFAULT_TWAKE_US  (400UL)
#define KR_ISOSPI_DEFAULT_XFER_TO_US (2000UL)

/** @brief Explicit isoSPI transport lifecycle states. */
typedef enum {
    KR_ISOSPI_STATE_UNINIT = 0U,
    KR_ISOSPI_STATE_IDLE = 1U,
    KR_ISOSPI_STATE_WAKE_REQUIRED = 2U,
    KR_ISOSPI_STATE_IN_PROGRESS = 3U,
    KR_ISOSPI_STATE_COMPLETE = 4U,
    KR_ISOSPI_STATE_TIMEOUT = 5U,
    KR_ISOSPI_STATE_CANCELLED = 6U,
    KR_ISOSPI_STATE_ERROR = 7U,
    KR_ISOSPI_STATE_HW_UNAVAILABLE = 8U
} kr_isospi_state_t;

/** @brief isoSPI transport configuration parameters. */
typedef struct {
    kr_spi_bus_id_t port_a_bus;
    kr_spi_bus_id_t port_b_bus;
    bool reversible_enabled;
    uint8_t owner_id;              /**< Non-zero ID of sole authorized caller task. */
    uint8_t max_retries;           /**< Bounded per-transaction retry count (0..5). */
    uint32_t default_timeout_us;
    uint32_t t_ready_us;           /**< Per-device/bus idle->ready turnaround wait (us). */
    uint32_t t_idle_us;            /**< Inactivity threshold triggering wake check (us). */
    uint32_t t_wake_us;            /**< Per-device sleep->standby wake allowance (us). */
    kr_adbms6822_cfg_t xcvr_cfg;
} kr_isospi_cfg_t;

/** @brief Persistent isoSPI transport & directional link health diagnostics. */
typedef struct {
    kr_isospi_state_t state;
    kr_isospi_dir_t active_dir;
    uint32_t tx_count;
    uint32_t retry_count;
    uint32_t timeout_count;
    uint32_t dma_error_count;
    uint32_t late_completion_count;
    uint32_t cancel_count;
    uint32_t wake_count;
    uint32_t rejected_late_id_count;
    bool port_a_healthy;
    bool port_b_healthy;
    bool port_a_fault_latched;     /**< Remains true until explicit fault clear (FSG26 #90). */
    bool port_b_fault_latched;
    bool broken_ring_detected;     /**< True whenever either port fault is latched. */
} kr_isospi_diag_t;

/** @brief Static isoSPI transport context (zero heap allocation). */
typedef struct {
    kr_isospi_cfg_t cfg;
    kr_isospi_diag_t diag;
    kr_status_t last_status;
    uint32_t last_activity_us;
    uint32_t active_xfer_id;       /**< Monotonic non-zero token isolating active/expired xfers. */
    bool has_activity;
} kr_isospi_ctx_t;

/** @brief Fill conservative default isoSPI configuration parameters. */
void kr_isospi_get_default_cfg(kr_isospi_cfg_t *cfg_out, uint8_t owner_id);

/**
 * @brief Initialize isoSPI transport context and probe underlying SPI platform boundaries.
 * @return KR_OK on ready platform/mock; KR_ERR_NOT_SUPPORTED when SPI/HR timebase HW is gated.
 */
kr_status_t kr_isospi_init(kr_isospi_ctx_t *ctx, const kr_isospi_cfg_t *cfg);

/**
 * @brief Issue bounded wake sequence for a daisy chain of `device_count` ICs via `kr_hr_time`.
 */
kr_status_t kr_isospi_wake_chain(kr_isospi_ctx_t *ctx,
                                 uint8_t caller_id,
                                 kr_isospi_dir_t dir,
                                 uint8_t device_count,
                                 bool from_sleep);

/**
 * @brief Execute a bounded, single-owner, synchronous full-duplex isoSPI transfer.
 */
kr_status_t kr_isospi_transceive(kr_isospi_ctx_t *ctx,
                                 uint8_t caller_id,
                                 kr_isospi_dir_t dir,
                                 const uint8_t *tx_buf,
                                 uint8_t *rx_buf,
                                 uint16_t len,
                                 uint32_t timeout_us);

/**
 * @brief Cancel/abort any active SPI/isoSPI transaction cleanly.
 */
kr_status_t kr_isospi_cancel(kr_isospi_ctx_t *ctx, uint8_t caller_id);

/**
 * @brief Handle a late DMA/SPI completion callback after timeout or cancellation safely.
 */
kr_status_t kr_isospi_notify_late_completion(kr_isospi_ctx_t *ctx);

/**
 * @brief Reject any late completion tagged with an expired/mismatched transaction sequence ID.
 * @return KR_ERR_INVALID_DATA when `expired_xfer_id` is stale/mismatched or state is timed-out/cancelled.
 */
kr_status_t kr_isospi_notify_late_completion_id(kr_isospi_ctx_t *ctx, uint32_t expired_xfer_id);

/**
 * @brief Latch a directional link fault (e.g., detected by chain PEC/missing-device analysis).
 *
 * Enforces FSG26 #90 so reversible fallback to the opposite port remains explicitly visible.
 */
kr_status_t kr_isospi_record_dir_fault(kr_isospi_ctx_t *ctx, kr_isospi_dir_t dir);

/**
 * @brief Clear latched port fault flags intentionally after operator/maintenance recovery check.
 */
kr_status_t kr_isospi_clear_fault_latches(kr_isospi_ctx_t *ctx, uint8_t caller_id);

/** @brief Copy out current isoSPI diagnostic snapshot safely. */
kr_status_t kr_isospi_get_diag(const kr_isospi_ctx_t *ctx, kr_isospi_diag_t *diag_out);

/** @brief Return true iff transport is ready and NEITHER port has a latched link fault. */
bool kr_isospi_is_redundant_ring_intact(const kr_isospi_ctx_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* KR_ISOSPI_H */
