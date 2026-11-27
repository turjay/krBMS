// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_fault_event.h
 * @brief Static bounded fault freeze-frame ring buffer.
 *
 * Guarantees critical first-fault freeze-frame preservation and bounded overflow behavior
 * without dynamic memory allocation. Event storage failures never inhibit SDC shutdown.
 */

#ifndef KR_FAULT_EVENT_H
#define KR_FAULT_EVENT_H

#include "kr_fault_types.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KR_FAULT_EVENT_RING_CAP (32U)

/** @brief Event lifecycle transition kind recorded in freeze-frames. */
typedef enum {
    KR_FLT_EVT_ACTIVATE = 1U,
    KR_FLT_EVT_LATCH = 2U,
    KR_FLT_EVT_RECOVER = 3U
} kr_fault_event_type_t;

/** @brief Compact deterministic fault freeze-frame record. */
typedef struct {
    uint32_t timestamp_ms;
    uint32_t cfg_crc32;
    uint32_t occurrence_count;
    kr_fault_id_t fault_id;
    kr_fault_event_type_t event_type;
    uint16_t channel_or_dev;          /**< Global SG idx, sensor idx, or device bitmap. */
    int32_t meas_value;               /**< Measured mV / mA / ddegC / error code. */
    kr_meas_status_t meas_validity;
    uint8_t bms_state;
} kr_fault_event_t;

/** @brief Fixed-capacity ring buffer preserving critical first freeze-frame on overflow. */
typedef struct {
    bool initialized;
    kr_fault_event_t entries[KR_FAULT_EVENT_RING_CAP];
    uint16_t head;
    uint16_t tail;
    uint16_t count;
    uint32_t overflow_count;
    bool has_first_critical;
    kr_fault_event_t first_critical_freeze;
} kr_fault_event_ring_t;

kr_status_t kr_fault_event_init(kr_fault_event_ring_t *ring);

kr_status_t kr_fault_event_push(kr_fault_event_ring_t *ring,
                                const kr_fault_event_t *evt,
                                bool is_critical);

kr_status_t kr_fault_event_pop(kr_fault_event_ring_t *ring, kr_fault_event_t *evt_out);

const kr_fault_event_t *kr_fault_event_get_first_critical(const kr_fault_event_ring_t *ring);

#ifdef __cplusplus
}
#endif

#endif /* KR_FAULT_EVENT_H */
