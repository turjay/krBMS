// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_diag_log.h
 * @brief Bounded Task_DiagLog event consumer, retention buffer & non-blocking CAN forwarder.
 */

#ifndef KR_DIAG_LOG_H
#define KR_DIAG_LOG_H

#include "kr_fault_event.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KR_DIAG_LOG_MAX_DRAIN_PER_STEP (8U)
#define KR_DIAG_LOG_RING_CAP           (32U)

/** @brief Honest storage readiness status until external NVM HW closes. */
typedef enum {
    KR_DIAG_NVM_UNAVAILABLE = 0U
} kr_diag_nvm_status_t;

/** @brief Diagnostic logger status counters. */
typedef struct {
    bool initialized;
    bool has_first_critical;
    uint16_t ring_count;
    uint32_t step_count;
    uint32_t drained_count;
    uint32_t can_forwarded_count;
    uint32_t can_dropped_count;
    uint32_t ring_overflow_count;
    uint32_t safety_ring_overflow_count;
    uint32_t last_step_ms;
    kr_diag_nvm_status_t nvm_storage_status;
} kr_diag_log_stats_t;

/** @brief Initialize bounded diagnostic log context. */
kr_status_t kr_diag_log_init(void);

/**
 * @brief Drain up to KR_DIAG_LOG_MAX_DRAIN_PER_STEP fault events, store in bounded ring,
 *        preserve first critical freeze-frame, and forward non-blocking to CAN if enabled.
 */
kr_status_t kr_diag_log_step(uint32_t now_ms, bool forward_to_can, kr_diag_log_stats_t *stats_out);

/** @brief Inspect bounded diagnostic log statistics cleanly. */
kr_status_t kr_diag_log_get_stats(kr_diag_log_stats_t *stats_out);

/** @brief Pop earliest stored diagnostic event cleanly for inspection/tests. */
kr_status_t kr_diag_log_pop_entry(kr_fault_event_t *evt_out);

/** @brief Inspect preserved first-critical freeze-frame event (KR_ERR_QUEUE_EMPTY if none). */
kr_status_t kr_diag_log_get_first_critical(kr_fault_event_t *evt_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_DIAG_LOG_H */
