// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_diag_log.c
 * @brief Bounded non-blocking diagnostic logging integration (`Task_DiagLog`,).
 */

#include "kr_diag_log.h"
#include "kr_can.h"
#include "kr_platform.h"
#include "kr_safety.h"

#include <string.h>

static struct {
    bool initialized;
    kr_fault_event_t ring[KR_DIAG_LOG_RING_CAP];
    uint16_t head;
    uint16_t tail;
    uint16_t count;
    bool has_first_critical;
    kr_fault_event_t first_critical;
    uint32_t step_count;
    uint32_t drained_count;
    uint32_t can_forwarded_count;
    uint32_t can_dropped_count;
    uint32_t ring_overflow_count;
    uint32_t safety_ring_overflow_count;
    uint32_t last_step_ms;
} g_diag_log;

kr_status_t kr_diag_log_init(void) {
    uint32_t cs = kr_platform_enter_critical();
    memset(&g_diag_log, 0, sizeof(g_diag_log));
    g_diag_log.initialized = true;
    kr_platform_exit_critical(cs);
    return KR_OK;
}

static void populate_stats_locked(kr_diag_log_stats_t *out) {
    out->initialized = g_diag_log.initialized;
    out->has_first_critical = g_diag_log.has_first_critical;
    out->ring_count = g_diag_log.count;
    out->step_count = g_diag_log.step_count;
    out->drained_count = g_diag_log.drained_count;
    out->can_forwarded_count = g_diag_log.can_forwarded_count;
    out->can_dropped_count = g_diag_log.can_dropped_count;
    out->ring_overflow_count = g_diag_log.ring_overflow_count;
    out->safety_ring_overflow_count = g_diag_log.safety_ring_overflow_count;
    out->last_step_ms = g_diag_log.last_step_ms;
    out->nvm_storage_status = KR_DIAG_NVM_UNAVAILABLE;
}

kr_status_t kr_diag_log_step(uint32_t now_ms, bool forward_to_can, kr_diag_log_stats_t *stats_out) {
    uint8_t n;
    uint32_t sup_ovf = 0UL;
    const kr_fault_event_t *sup_first = NULL;
    uint32_t cs;

    if (!g_diag_log.initialized) {
        if (stats_out != NULL) {
            memset(stats_out, 0, sizeof(*stats_out));
        }
        return KR_ERR_NOT_INITIALIZED;
    }

    for (n = 0U; n < KR_DIAG_LOG_MAX_DRAIN_PER_STEP; n++) {
        kr_fault_event_t evt;
        const kr_fault_meta_t *meta;
        bool is_crit;

        if (kr_safety_pop_event(&evt) != KR_OK) {
            break;
        }

        meta = kr_fault_get_meta(evt.fault_id);
        is_crit = (meta != NULL) && (meta->severity == KR_SEV_CRITICAL_LATCHED);

        cs = kr_platform_enter_critical();
        g_diag_log.drained_count++;
        if (is_crit && !g_diag_log.has_first_critical) {
            g_diag_log.first_critical = evt;
            g_diag_log.has_first_critical = true;
        }
        if (g_diag_log.count >= KR_DIAG_LOG_RING_CAP) {
            /* Bound memory cleanly by overwriting oldest entry while incrementing overflow */
            g_diag_log.tail = (uint16_t)((g_diag_log.tail + 1U) % KR_DIAG_LOG_RING_CAP);
            g_diag_log.count--;
            if (g_diag_log.ring_overflow_count < UINT32_MAX) {
                g_diag_log.ring_overflow_count++;
            }
        }
        g_diag_log.ring[g_diag_log.head] = evt;
        g_diag_log.head = (uint16_t)((g_diag_log.head + 1U) % KR_DIAG_LOG_RING_CAP);
        g_diag_log.count++;
        kr_platform_exit_critical(cs);

        if (forward_to_can) {
            if (kr_can_submit_fault_event(&evt) == KR_OK) {
                cs = kr_platform_enter_critical();
                g_diag_log.can_forwarded_count++;
                kr_platform_exit_critical(cs);
            } else {
                cs = kr_platform_enter_critical();
                g_diag_log.can_dropped_count++;
                kr_platform_exit_critical(cs);
            }
        }
    }

    if (kr_safety_get_event_stats(NULL, &sup_ovf, &sup_first) == KR_OK) {
        cs = kr_platform_enter_critical();
        g_diag_log.safety_ring_overflow_count = sup_ovf;
        if ((sup_first != NULL) && !g_diag_log.has_first_critical) {
            g_diag_log.first_critical = *sup_first;
            g_diag_log.has_first_critical = true;
        }
        kr_platform_exit_critical(cs);
    }

    cs = kr_platform_enter_critical();
    g_diag_log.step_count++;
    g_diag_log.last_step_ms = now_ms;
    if (stats_out != NULL) {
        populate_stats_locked(stats_out);
    }
    kr_platform_exit_critical(cs);
    return KR_OK;
}

kr_status_t kr_diag_log_get_stats(kr_diag_log_stats_t *stats_out) {
    uint32_t cs;
    if (stats_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    cs = kr_platform_enter_critical();
    if (!g_diag_log.initialized) {
        memset(stats_out, 0, sizeof(*stats_out));
        kr_platform_exit_critical(cs);
        return KR_ERR_NOT_INITIALIZED;
    }
    populate_stats_locked(stats_out);
    kr_platform_exit_critical(cs);
    return KR_OK;
}

kr_status_t kr_diag_log_pop_entry(kr_fault_event_t *evt_out) {
    uint32_t cs;
    if (evt_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    cs = kr_platform_enter_critical();
    if (!g_diag_log.initialized) {
        memset(evt_out, 0, sizeof(*evt_out));
        kr_platform_exit_critical(cs);
        return KR_ERR_NOT_INITIALIZED;
    }
    if (g_diag_log.count == 0U) {
        memset(evt_out, 0, sizeof(*evt_out));
        kr_platform_exit_critical(cs);
        return KR_ERR_QUEUE_EMPTY;
    }
    *evt_out = g_diag_log.ring[g_diag_log.tail];
    g_diag_log.tail = (uint16_t)((g_diag_log.tail + 1U) % KR_DIAG_LOG_RING_CAP);
    g_diag_log.count--;
    kr_platform_exit_critical(cs);
    return KR_OK;
}

kr_status_t kr_diag_log_get_first_critical(kr_fault_event_t *evt_out) {
    uint32_t cs;
    if (evt_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    cs = kr_platform_enter_critical();
    if (!g_diag_log.initialized) {
        memset(evt_out, 0, sizeof(*evt_out));
        kr_platform_exit_critical(cs);
        return KR_ERR_NOT_INITIALIZED;
    }
    if (!g_diag_log.has_first_critical) {
        memset(evt_out, 0, sizeof(*evt_out));
        kr_platform_exit_critical(cs);
        return KR_ERR_QUEUE_EMPTY;
    }
    *evt_out = g_diag_log.first_critical;
    kr_platform_exit_critical(cs);
    return KR_OK;
}
