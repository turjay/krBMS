// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_can_queue.c
 * @brief Static bounded priority TX & RX ring buffers (`0` heap, priority-aware TX dequeue).
 */

#include "kr_can_queue.h"

#include <string.h>

kr_status_t kr_can_queues_init(kr_can_queues_t *q) {
    if (q == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(q, 0, sizeof(*q));
    q->initialized = true;
    return KR_OK;
}

kr_status_t kr_can_queue_push_hp(kr_can_queues_t *q, const kr_can_frame_t *frame) {
    if ((q == NULL) || (frame == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!q->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (q->hp_tx.count >= KR_CAN_HP_TX_CAP) {
        if (q->hp_tx.overflow_count < UINT32_MAX) {
            q->hp_tx.overflow_count++;
        }
        return KR_ERR_QUEUE_FULL;
    }
    q->hp_tx.slots[q->hp_tx.tail] = *frame;
    q->hp_tx.tail = (uint16_t)((q->hp_tx.tail + 1U) % KR_CAN_HP_TX_CAP);
    q->hp_tx.count++;
    if (q->hp_tx.count > q->hp_tx.high_water_mark) {
        q->hp_tx.high_water_mark = q->hp_tx.count;
    }
    return KR_OK;
}

kr_status_t kr_can_queue_push_bulk(kr_can_queues_t *q, const kr_can_frame_t *frame) {
    if ((q == NULL) || (frame == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!q->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (q->bulk_tx.count >= KR_CAN_BULK_TX_CAP) {
        if (q->bulk_tx.overflow_count < UINT32_MAX) {
            q->bulk_tx.overflow_count++;
        }
        return KR_ERR_QUEUE_FULL;
    }
    q->bulk_tx.slots[q->bulk_tx.tail] = *frame;
    q->bulk_tx.tail = (uint16_t)((q->bulk_tx.tail + 1U) % KR_CAN_BULK_TX_CAP);
    q->bulk_tx.count++;
    if (q->bulk_tx.count > q->bulk_tx.high_water_mark) {
        q->bulk_tx.high_water_mark = q->bulk_tx.count;
    }
    return KR_OK;
}

kr_status_t kr_can_queue_pop_tx_priority(kr_can_queues_t *q, bool allow_bulk,
                                         kr_can_frame_t *out, bool *was_hp_out) {
    if ((q == NULL) || (out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!q->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (was_hp_out != NULL) {
        *was_hp_out = false;
    }
    if (q->hp_tx.count > 0U) {
        *out = q->hp_tx.slots[q->hp_tx.head];
        q->hp_tx.head = (uint16_t)((q->hp_tx.head + 1U) % KR_CAN_HP_TX_CAP);
        q->hp_tx.count--;
        if (was_hp_out != NULL) {
            *was_hp_out = true;
        }
        return KR_OK;
    }
    if (allow_bulk && (q->bulk_tx.count > 0U)) {
        *out = q->bulk_tx.slots[q->bulk_tx.head];
        q->bulk_tx.head = (uint16_t)((q->bulk_tx.head + 1U) % KR_CAN_BULK_TX_CAP);
        q->bulk_tx.count--;
        return KR_OK;
    }
    return KR_ERR_QUEUE_EMPTY;
}

kr_status_t kr_can_queue_push_rx(kr_can_queues_t *q, const kr_can_frame_t *frame) {
    if ((q == NULL) || (frame == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!q->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (q->rx.count >= KR_CAN_RX_CAP) {
        if (q->rx.overflow_count < UINT32_MAX) {
            q->rx.overflow_count++;
        }
        return KR_ERR_QUEUE_FULL;
    }
    q->rx.slots[q->rx.tail] = *frame;
    q->rx.tail = (uint16_t)((q->rx.tail + 1U) % KR_CAN_RX_CAP);
    q->rx.count++;
    if (q->rx.count > q->rx.high_water_mark) {
        q->rx.high_water_mark = q->rx.count;
    }
    return KR_OK;
}

kr_status_t kr_can_queue_pop_rx(kr_can_queues_t *q, kr_can_frame_t *out) {
    if ((q == NULL) || (out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!q->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (q->rx.count == 0U) {
        return KR_ERR_QUEUE_EMPTY;
    }
    *out = q->rx.slots[q->rx.head];
    q->rx.head = (uint16_t)((q->rx.head + 1U) % KR_CAN_RX_CAP);
    q->rx.count--;
    return KR_OK;
}

void kr_can_queue_clear_bulk(kr_can_queues_t *q) {
    if ((q != NULL) && q->initialized) {
        q->bulk_tx.head = 0U;
        q->bulk_tx.tail = 0U;
        q->bulk_tx.count = 0U;
    }
}
