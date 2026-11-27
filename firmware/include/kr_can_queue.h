// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_can_queue.h
 * @brief Bounded Static Priority TX & RX Classical CAN Ring Buffers (`0` dynamic memory).
 */

#ifndef KR_CAN_QUEUE_H
#define KR_CAN_QUEUE_H

#include "kr_can.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KR_CAN_HP_TX_CAP   (16U)
#define KR_CAN_BULK_TX_CAP (64U)
#define KR_CAN_RX_CAP      (16U)

typedef struct {
    kr_can_frame_t slots[KR_CAN_HP_TX_CAP];
    uint16_t head;
    uint16_t tail;
    uint16_t count;
    uint16_t high_water_mark;
    uint32_t overflow_count;
} kr_can_hp_ring_t;

typedef struct {
    kr_can_frame_t slots[KR_CAN_BULK_TX_CAP];
    uint16_t head;
    uint16_t tail;
    uint16_t count;
    uint16_t high_water_mark;
    uint32_t overflow_count;
} kr_can_bulk_ring_t;

typedef struct {
    kr_can_frame_t slots[KR_CAN_RX_CAP];
    uint16_t head;
    uint16_t tail;
    uint16_t count;
    uint16_t high_water_mark;
    uint32_t overflow_count;
} kr_can_rx_ring_t;

typedef struct {
    bool initialized;
    kr_can_hp_ring_t hp_tx;
    kr_can_bulk_ring_t bulk_tx;
    kr_can_rx_ring_t rx;
} kr_can_queues_t;

kr_status_t kr_can_queues_init(kr_can_queues_t *q);
kr_status_t kr_can_queue_push_hp(kr_can_queues_t *q, const kr_can_frame_t *frame);
kr_status_t kr_can_queue_push_bulk(kr_can_queues_t *q, const kr_can_frame_t *frame);
kr_status_t kr_can_queue_pop_tx_priority(kr_can_queues_t *q, bool allow_bulk,
                                         kr_can_frame_t *out, bool *was_hp_out);
kr_status_t kr_can_queue_push_rx(kr_can_queues_t *q, const kr_can_frame_t *frame);
kr_status_t kr_can_queue_pop_rx(kr_can_queues_t *q, kr_can_frame_t *out);
void kr_can_queue_clear_bulk(kr_can_queues_t *q);

#ifdef __cplusplus
}
#endif

#endif /* KR_CAN_QUEUE_H */
