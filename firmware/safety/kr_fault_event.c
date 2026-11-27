// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_fault_event.c
 * @brief Static bounded fault freeze-frame ring buffer.
 */

#include "kr_fault_event.h"

#include <string.h>

kr_status_t kr_fault_event_init(kr_fault_event_ring_t *ring) {
    if (ring == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(ring, 0, sizeof(*ring));
    ring->initialized = true;
    return KR_OK;
}

kr_status_t kr_fault_event_push(kr_fault_event_ring_t *ring,
                                const kr_fault_event_t *evt,
                                bool is_critical) {
    if ((ring == NULL) || (evt == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ring->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    /* Always preserve the very first critical freeze-frame regardless of later saturation */
    if (is_critical && !ring->has_first_critical) {
        ring->first_critical_freeze = *evt;
        ring->has_first_critical = true;
    }

    if (ring->count >= KR_FAULT_EVENT_RING_CAP) {
        if (ring->overflow_count < UINT32_MAX) {
            ring->overflow_count++;
        }
        return KR_ERR_QUEUE_FULL;
    }

    ring->entries[ring->head] = *evt;
    ring->head = (uint16_t)((ring->head + 1U) % KR_FAULT_EVENT_RING_CAP);
    ring->count++;
    return KR_OK;
}

kr_status_t kr_fault_event_pop(kr_fault_event_ring_t *ring, kr_fault_event_t *evt_out) {
    if ((ring == NULL) || (evt_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ring->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (ring->count == 0U) {
        memset(evt_out, 0, sizeof(*evt_out));
        return KR_ERR_QUEUE_EMPTY;
    }

    *evt_out = ring->entries[ring->tail];
    ring->tail = (uint16_t)((ring->tail + 1U) % KR_FAULT_EVENT_RING_CAP);
    ring->count--;
    return KR_OK;
}

const kr_fault_event_t *kr_fault_event_get_first_critical(const kr_fault_event_ring_t *ring) {
    if ((ring == NULL) || (!ring->initialized) || (!ring->has_first_critical)) {
        return NULL;
    }
    return &ring->first_critical_freeze;
}
