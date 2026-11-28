// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_fault_mgr_and_events.c
 * @brief Unity tests for fault catalog metadata, persistence, latching & event ring buffer.
 */

#include "unity.h"
#include "kr_fault_event.h"
#include "kr_fault_mgr.h"

#include <string.h>

void setUp(void) {
}

void tearDown(void) {
}

void test_fault_catalog_qualification_rollover_invalid_immunity_and_latching(void) {
    kr_fault_mgr_ctx_t ctx;
    bool act = false;
    bool lat = false;
    bool rec = false;
    uint16_t id;

    memset(&ctx, 0, sizeof(ctx));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_fault_mgr_init(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED,
                          kr_fault_mgr_update(&ctx, KR_FLT_CELL_OV, 0UL, KR_COND_CLEAR, 10U, 0U, NULL, NULL, NULL));
    TEST_ASSERT_TRUE(kr_fault_mgr_has_critical_latch(NULL));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_init(&ctx));
    TEST_ASSERT_FALSE(kr_fault_mgr_has_critical_latch(&ctx));

    /* All 32 fault catalog entries valid */
    for (id = 0U; id < (uint16_t)KR_FLT_COUNT; id++) {
        const kr_fault_meta_t *m = kr_fault_get_meta((kr_fault_id_t)id);
        TEST_ASSERT_EQUAL_INT(id, m->id);
        TEST_ASSERT_NOT_NULL(m->name);
    }
    TEST_ASSERT_EQUAL_INT(KR_FLT_NONE, kr_fault_get_meta((kr_fault_id_t)99U)->id);

    /* Brief glitch < 100 ms resets without latching */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_update(&ctx, KR_FLT_CELL_OV, 100UL,
                                                     KR_COND_ASSERTED, 100U, 0U, &act, &lat, &rec));
    TEST_ASSERT_EQUAL_INT(KR_FLT_STATE_DETECTED, ctx.records[KR_FLT_CELL_OV].state);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_update(&ctx, KR_FLT_CELL_OV, 199UL,
                                                     KR_COND_ASSERTED, 100U, 0U, &act, &lat, &rec));
    TEST_ASSERT_FALSE(lat);
    TEST_ASSERT_EQUAL_INT(KR_FLT_STATE_QUAL_PENDING, ctx.records[KR_FLT_CELL_OV].state);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_update(&ctx, KR_FLT_CELL_OV, 200UL,
                                                     KR_COND_CLEAR, 100U, 0U, &act, &lat, &rec));
    TEST_ASSERT_EQUAL_INT(KR_FLT_STATE_INACTIVE, ctx.records[KR_FLT_CELL_OV].state);
    TEST_ASSERT_FALSE(kr_fault_mgr_has_critical_latch(&ctx));

    /* Exact timestamp rollover (0xFFFFFFDC + 100 ms = 0x40 = 64UL) + UNKNOWN_INVALID immunity */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_update(&ctx, KR_FLT_CELL_OV, 0xFFFFFFDCUL,
                                                     KR_COND_ASSERTED, 100U, 0U, &act, &lat, &rec));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_update(&ctx, KR_FLT_CELL_OV, 0xFFFFFFECUL,
                                                     KR_COND_UNKNOWN_INVALID, 100U, 0U, &act, &lat, &rec));
    TEST_ASSERT_TRUE(ctx.records[KR_FLT_CELL_OV].onset_valid); /* UNKNOWN did NOT clear timer */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_update(&ctx, KR_FLT_CELL_OV, 63UL,
                                                     KR_COND_ASSERTED, 100U, 0U, &act, &lat, &rec));
    TEST_ASSERT_FALSE(lat); /* 99 ms < 100 ms */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_update(&ctx, KR_FLT_CELL_OV, 64UL,
                                                     KR_COND_ASSERTED, 100U, 0U, &act, &lat, &rec));
    TEST_ASSERT_TRUE(act);
    TEST_ASSERT_TRUE(lat); /* Exact 100 ms across rollover */
    TEST_ASSERT_TRUE(kr_fault_mask_test(ctx.latched_mask_lo, ctx.latched_mask_hi, KR_FLT_CELL_OV));

    /* Clearing fault stimulus MUST keep critical latch set (EV 6.1.6) */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_update(&ctx, KR_FLT_CELL_OV, 200UL,
                                                     KR_COND_CLEAR, 100U, 0U, &act, &lat, &rec));
    TEST_ASSERT_FALSE(ctx.records[KR_FLT_CELL_OV].active);
    TEST_ASSERT_TRUE(ctx.records[KR_FLT_CELL_OV].latched);
    TEST_ASSERT_TRUE(kr_fault_mgr_has_critical_latch(&ctx));

    /* Non-critical warning qualifies, ignores UNKNOWN recovery, recovers cleanly after recover_ms */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_update(&ctx, KR_FLT_CAN_BUS_OFF, 300UL,
                                                     KR_COND_ASSERTED, 0U, 50U, &act, &lat, &rec));
    TEST_ASSERT_TRUE(act);
    TEST_ASSERT_FALSE(lat);
    TEST_ASSERT_EQUAL_INT(KR_FLT_STATE_ACTIVE, ctx.records[KR_FLT_CAN_BUS_OFF].state);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_update(&ctx, KR_FLT_CAN_BUS_OFF, 310UL,
                                                     KR_COND_CLEAR, 0U, 50U, &act, &lat, &rec));
    TEST_ASSERT_EQUAL_INT(KR_FLT_STATE_RECOVERY_PENDING, ctx.records[KR_FLT_CAN_BUS_OFF].state);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_update(&ctx, KR_FLT_CAN_BUS_OFF, 340UL,
                                                     KR_COND_UNKNOWN_INVALID, 0U, 50U, &act, &lat, &rec));
    TEST_ASSERT_TRUE(ctx.records[KR_FLT_CAN_BUS_OFF].active); /* UNKNOWN blocks recovery */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_update(&ctx, KR_FLT_CAN_BUS_OFF, 350UL,
                                                     KR_COND_CLEAR, 0U, 50U, &act, &lat, &rec));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_update(&ctx, KR_FLT_CAN_BUS_OFF, 400UL,
                                                     KR_COND_CLEAR, 0U, 50U, &act, &lat, &rec));
    TEST_ASSERT_TRUE(rec);
    TEST_ASSERT_FALSE(ctx.records[KR_FLT_CAN_BUS_OFF].active);
    TEST_ASSERT_EQUAL_INT(KR_FLT_STATE_HISTORICAL, ctx.records[KR_FLT_CAN_BUS_OFF].state);

    /* Bal unintended/readback MUST be mandatory latch; fault count saturates at UINT32_MAX */
    TEST_ASSERT_TRUE(kr_fault_get_meta(KR_FLT_BAL_READBACK_ERR)->mandatory_latch);
    TEST_ASSERT_TRUE(kr_fault_get_meta(KR_FLT_BAL_UNINTENDED)->mandatory_latch);
    ctx.records[KR_FLT_PACK_OC_DISCH].occurrence_count = UINT32_MAX;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_mgr_update(&ctx, KR_FLT_PACK_OC_DISCH, 500UL,
                                                     KR_COND_ASSERTED, 0U, 0U, &act, &lat, &rec));
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, ctx.records[KR_FLT_PACK_OC_DISCH].occurrence_count);

    /* Guard & boundary branches */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_fault_mgr_update(NULL, KR_FLT_CELL_OV, 500UL,
                                                                  KR_COND_CLEAR, 0U, 0U, &act, &lat, &rec));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_fault_mgr_update(&ctx, KR_FLT_NONE, 500UL,
                                                                  KR_COND_CLEAR, 0U, 0U, NULL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_fault_mgr_update(&ctx, KR_FLT_COUNT, 500UL,
                                                                  KR_COND_CLEAR, 0U, 0U, NULL, NULL, NULL));
    TEST_ASSERT_FALSE(kr_fault_mask_test(0xFFFFFFFFUL, 0UL, KR_FLT_NONE));
    TEST_ASSERT_FALSE(kr_fault_mask_test(0xFFFFFFFFUL, 0UL, KR_FLT_COUNT));
}

void test_fault_event_ring_overflow_and_first_critical_freeze_frame(void) {
    kr_fault_event_ring_t ring;
    kr_fault_event_t evt;
    kr_fault_event_t popped;
    const kr_fault_event_t *first_crit = NULL;
    uint16_t k;

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_fault_event_init(NULL));
    TEST_ASSERT_NULL(kr_fault_event_get_first_critical(NULL));
    memset(&ring, 0, sizeof(ring));
    TEST_ASSERT_NULL(kr_fault_event_get_first_critical(&ring));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_fault_event_pop(&ring, &popped));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_fault_event_push(NULL, &evt, false));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_fault_event_push(&ring, NULL, false));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_fault_event_push(&ring, &evt, false));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_fault_event_pop(NULL, &popped));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_fault_event_pop(&ring, NULL));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_event_init(&ring));
    TEST_ASSERT_EQUAL_INT(KR_ERR_QUEUE_EMPTY, kr_fault_event_pop(&ring, &popped));
    TEST_ASSERT_NULL(kr_fault_event_get_first_critical(&ring));

    /* Fill 32 slots starting with critical event on k=3 */
    for (k = 0U; k < KR_FAULT_EVENT_RING_CAP; k++) {
        memset(&evt, 0, sizeof(evt));
        evt.timestamp_ms = UINT32_C(100) + (uint32_t)k;
        evt.fault_id = (k == 3U) ? KR_FLT_CELL_OV : KR_FLT_CAN_BUS_OFF;
        evt.event_type = (k == 3U) ? KR_FLT_EVT_LATCH : KR_FLT_EVT_ACTIVATE;
        evt.channel_or_dev = k;
        evt.meas_value = (k == 3U) ? 4280L : 0L;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_event_push(&ring, &evt, (k == 3U)));
    }

    /* 33rd push returns KR_ERR_QUEUE_FULL cleanly and preserves first_critical_freeze */
    evt.fault_id = KR_FLT_CELL_OT_DISCH;
    evt.timestamp_ms = 999UL;
    TEST_ASSERT_EQUAL_INT(KR_ERR_QUEUE_FULL, kr_fault_event_push(&ring, &evt, true));
    TEST_ASSERT_EQUAL_UINT32(1UL, ring.overflow_count);

    first_crit = kr_fault_event_get_first_critical(&ring);
    TEST_ASSERT_NOT_NULL(first_crit);
    TEST_ASSERT_EQUAL_INT(KR_FLT_CELL_OV, first_crit->fault_id);
    TEST_ASSERT_EQUAL_INT32(4280L, first_crit->meas_value);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_fault_event_pop(&ring, &popped));
    TEST_ASSERT_EQUAL_UINT16(0U, popped.channel_or_dev);

    /* Exhaustive catalog audit of KR_FLT_NON_CRITICAL_WARN_MASK_LO */
    for (k = 1U; k < (uint16_t)KR_FLT_COUNT; k++) {
        const kr_fault_meta_t *meta = kr_fault_get_meta((kr_fault_id_t)k);
        bool in_noncrit = ((KR_FLT_NON_CRITICAL_WARN_MASK_LO & (UINT32_C(1) << k)) != 0UL);
        if (meta->mandatory_latch || (meta->severity == KR_SEV_CRITICAL_LATCHED)) {
            TEST_ASSERT_FALSE(in_noncrit);
        } else if (k != (uint16_t)KR_FLT_NONE) {
            TEST_ASSERT_TRUE(in_noncrit);
        }
    }
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_fault_catalog_qualification_rollover_invalid_immunity_and_latching);
    RUN_TEST(test_fault_event_ring_overflow_and_first_critical_freeze_frame);
    return UNITY_END();
}
