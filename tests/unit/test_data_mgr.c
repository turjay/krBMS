// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_data_mgr.c
 * @brief Unity & pthread stress tests for 6-domain Data Manager.
 */

#include "unity.h"
#include "kr_data_mgr.h"
#include "kr_platform_host.h"
#include "kr_timebase.h"

#include <pthread.h>
#include <string.h>

void setUp(void) {
    kr_host_reset_all();
    (void)kr_platform_init();
}

void tearDown(void) {
}

void test_data_mgr_initializes_invalid_and_fail_closed(void) {
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_safety_snapshot_t sf;
    bool init_flag = false;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_is_initialized(&init_flag));
    TEST_ASSERT_TRUE(init_flag);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_cell_v(&cv, 5U));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, cv.overall_status);
    TEST_ASSERT_EQUAL_INT(KR_COMM_UNKNOWN, cv.afe_comm_status);
    TEST_ASSERT_EQUAL_UINT32(0U, cv.generation);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_temp(&tm, 5U));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, tm.overall_status);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_pack(&pk, 5U));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, pk.curr_status);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&sf, 5U));
    TEST_ASSERT_FALSE(sf.logical_ams_in_ok_req);
    TEST_ASSERT_FALSE(sf.hw_outputs_authorized);
    TEST_ASSERT_FALSE(sf.physical_sdc_feedback_known);
}

void test_data_mgr_publish_copy_out_preserves_timestamps_and_generation(void) {
    kr_cell_v_snapshot_t src;
    kr_cell_v_snapshot_t dst;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_init());
    memset(&src, 0, sizeof(src));
    src.acq_timestamp_ms = 120U;
    src.afe_comm_status = KR_COMM_OK;
    src.overall_status = KR_MEAS_VALID;
    src.cell_mv[0] = 3650U;
    src.cell_mv[129] = 3655U;

    kr_host_set_time_ms(125U);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_publish_cell_v(&src, 5U));

    kr_host_set_time_ms(130U);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_cell_v(&dst, 5U));
    TEST_ASSERT_EQUAL_UINT32(120U, dst.acq_timestamp_ms);
    TEST_ASSERT_EQUAL_UINT32(125U, dst.pub_timestamp_ms);
    TEST_ASSERT_EQUAL_UINT32(1U, dst.generation);
    TEST_ASSERT_EQUAL_UINT16(3650U, dst.cell_mv[0]);
    TEST_ASSERT_EQUAL_UINT16(3655U, dst.cell_mv[129]);

    /* Mutating caller private copy must not mutate internal store */
    dst.cell_mv[0] = 9999U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_cell_v(&dst, 5U));
    TEST_ASSERT_EQUAL_UINT16(3650U, dst.cell_mv[0]);

    /* Repeated publication advances monotonic generation */
    src.acq_timestamp_ms = 135U;
    kr_host_set_time_ms(138U);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_publish_cell_v(&src, 5U));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_cell_v(&dst, 5U));
    TEST_ASSERT_EQUAL_UINT32(2U, dst.generation);
    TEST_ASSERT_EQUAL_UINT32(138U, dst.pub_timestamp_ms);
}

void test_data_mgr_lock_timeout_and_isr_rejection(void) {
    kr_pack_snapshot_t pk_in;
    kr_pack_snapshot_t pk_out;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_init());
    memset(&pk_in, 0, sizeof(pk_in));
    pk_in.pack_curr_ma = 42000L;
    pk_in.curr_status = KR_MEAS_VALID;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_publish_pack(&pk_in, 5U));

    /* Simulate mutex lock timeout without corrupting caller buffer */
    memset(&pk_out, 0xA5, sizeof(pk_out));
    kr_host_inject_mutex_timeout(1U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_TIMEOUT, kr_data_read_pack(&pk_out, 2U));

    /* ISR context must be rejected cleanly */
    kr_host_set_in_isr(true);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_data_read_pack(&pk_out, 2U));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_data_publish_pack(&pk_in, 2U));
    kr_host_set_in_isr(false);
}

void test_data_mgr_stale_detection_and_cumulative_budget(void) {
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    uint32_t elapsed = 0U;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_init());
    memset(&cv, 0, sizeof(cv));
    cv.acq_timestamp_ms = 1000U;
    cv.overall_status = KR_MEAS_VALID;
    kr_host_set_time_ms(1002U);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_publish_cell_v(&cv, 5U));

    /* Stale after 100 ms freshness window */
    TEST_ASSERT_TRUE(kr_time_is_fresh(1100U, cv.acq_timestamp_ms, 100U));
    TEST_ASSERT_FALSE(kr_time_is_fresh(1101U, cv.acq_timestamp_ms, 100U));

    /* Cumulative multi-domain budget:
     * 3 sequential locks costing 12 ms each exceed 20 ms cumulative budget after 2nd read. */
    kr_host_set_time_ms(2000U);
    kr_host_set_mutex_lock_cost_ms(12U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_TIMEOUT,
                          kr_data_read_safety_inputs(&cv, &tm, &pk, 20U, &elapsed));
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(20U, elapsed);

    /* Sufficient budget succeeds cleanly across all 3 domains */
    kr_host_set_time_ms(3000U);
    kr_host_set_mutex_lock_cost_ms(4U);
    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_data_read_safety_inputs(&cv, &tm, &pk, 20U, &elapsed));
    TEST_ASSERT_EQUAL_UINT32(12U, elapsed);
}

typedef struct {
    volatile int stop_flag;
    int mismatch_count;
} stress_ctx_t;

static void *writer_thread(void *arg) {
    stress_ctx_t *ctx = (stress_ctx_t *)arg;
    uint32_t iter;
    kr_cell_v_snapshot_t snap;

    memset(&snap, 0, sizeof(snap));
    for (iter = 1U; iter <= 500U; iter++) {
        uint16_t fill = (uint16_t)(3000U + (iter % 1000U));
        uint16_t i;
        snap.acq_timestamp_ms = iter * 10U;
        snap.overall_status = KR_MEAS_VALID;
        snap.min_cell_mv = fill;
        snap.max_cell_mv = (uint16_t)(fill + 129U);
        for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
            snap.cell_mv[i] = (uint16_t)(fill + i);
        }
        (void)kr_data_publish_cell_v(&snap, 10U);
    }
    ctx->stop_flag = 1;
    return NULL;
}

static void *reader_thread(void *arg) {
    stress_ctx_t *ctx = (stress_ctx_t *)arg;
    kr_cell_v_snapshot_t snap;

    while (!ctx->stop_flag) {
        if (kr_data_read_cell_v(&snap, 10U) == KR_OK) {
            if (snap.generation > 0U) {
                uint16_t base = snap.min_cell_mv;
                if ((snap.max_cell_mv != (uint16_t)(base + 129U)) ||
                    (snap.cell_mv[0] != base) ||
                    (snap.cell_mv[64] != (uint16_t)(base + 64U)) ||
                    (snap.cell_mv[129] != (uint16_t)(base + 129U))) {
                    ctx->mismatch_count++;
                }
            }
        }
    }
    return NULL;
}

void test_data_mgr_pthread_concurrent_integrity(void) {
    pthread_t wr;
    pthread_t rd1;
    pthread_t rd2;
    stress_ctx_t ctx;
    kr_cell_v_snapshot_t final_snap;

    memset(&ctx, 0, sizeof(ctx));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_init());

    TEST_ASSERT_EQUAL_INT(0, pthread_create(&wr, NULL, writer_thread, &ctx));
    TEST_ASSERT_EQUAL_INT(0, pthread_create(&rd1, NULL, reader_thread, &ctx));
    TEST_ASSERT_EQUAL_INT(0, pthread_create(&rd2, NULL, reader_thread, &ctx));

    pthread_join(wr, NULL);
    pthread_join(rd1, NULL);
    pthread_join(rd2, NULL);

    TEST_ASSERT_EQUAL_INT(0, ctx.mismatch_count);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_cell_v(&final_snap, 10U));
    TEST_ASSERT_EQUAL_UINT32(500U, final_snap.generation);
}

void test_data_mgr_uninitialized_rejections(void) {
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    bool init_flag = true;
    uint32_t elapsed = 0UL;

    /* Must execute before kr_data_mgr_init() is called in this process */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_data_mgr_is_initialized(NULL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_is_initialized(&init_flag));
    TEST_ASSERT_FALSE(init_flag);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_data_read_cell_v(&cv, 5U));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_data_publish_cell_v(&cv, 5U));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED,
                          kr_data_read_safety_inputs(&cv, &tm, &pk, 20U, &elapsed));
    {
        kr_data_domain_stats_t ds;
        TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_data_mgr_get_domain_stats(KR_DOM_CELL_V, &ds));
        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_data_mgr_get_domain_stats(KR_DOM_COUNT, &ds));
        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_data_mgr_get_domain_stats(KR_DOM_CELL_V, NULL));
    }
}

void test_data_mgr_failure_paths_and_boundaries(void) {
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_safety_snapshot_t sf;
    kr_est_snapshot_t es;
    kr_bal_snapshot_t bl;
    uint32_t elapsed = 0UL;

    /* ISR rejection on init & safety inputs */
    kr_host_set_in_isr(true);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_data_mgr_init());
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_data_read_safety_inputs(&cv, &tm, &pk, 20U, NULL));
    kr_host_set_in_isr(false);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_init());
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_data_publish_cell_v(NULL, 5U));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_data_read_safety_inputs(NULL, &tm, &pk, 20U, &elapsed));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_data_read_safety_inputs(&cv, &tm, &pk, 0U, &elapsed));

    /* Exercise EST, BAL, SAFETY publish/read plus lock timeout on step 1, 2, 3 */
    memset(&cv, 0, sizeof(cv));
    memset(&tm, 0, sizeof(tm));
    memset(&pk, 0, sizeof(pk));
    memset(&sf, 0, sizeof(sf));
    memset(&es, 0, sizeof(es));
    memset(&bl, 0, sizeof(bl));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_publish_temp(&tm, 5U));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_publish_safety(&sf, 5U));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_publish_est(&es, 5U));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_publish_bal(&bl, 5U));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_est(&es, 5U));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_bal(&bl, 5U));

    kr_host_inject_mutex_timeout(1U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_TIMEOUT, kr_data_read_safety_inputs(&cv, &tm, &pk, 20U, &elapsed));

    kr_host_inject_mutex_timeout(2U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_TIMEOUT, kr_data_read_safety_inputs(&cv, &tm, &pk, 20U, &elapsed));

    /* Verify single-writer balancing request & feedback domains isolate independently */
    {
        kr_bal_afe_req_t req;
        kr_bal_afe_req_t req_out;
        kr_bal_afe_fb_t fb;
        kr_bal_afe_fb_t fb_out;
        memset(&req, 0, sizeof(req));
        memset(&fb, 0, sizeof(fb));
        req.valid = true;
        req.generation = 77UL;
        fb.req_accepted = true;
        fb.obs_dev_dcc_mask[0] = 0x0015U;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_publish_bal_req(&req, 5U));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_publish_bal_fb(&fb, 5U));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_bal_req(&req_out, 5U));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_bal_fb(&fb_out, 5U));
        TEST_ASSERT_TRUE(req_out.valid);
        TEST_ASSERT_EQUAL_HEX16(0x0015U, fb_out.obs_dev_dcc_mask[0]);
    }

    /* Timeout right after cell_v when mutex lock consumed whole budget */
    kr_host_set_mutex_lock_cost_ms(20U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_TIMEOUT, kr_data_read_safety_inputs(&cv, &tm, &pk, 20U, NULL));

    {
        kr_data_domain_stats_t ds;
        TEST_ASSERT_EQUAL_UINT8(8U, (uint8_t)KR_DOM_COUNT);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_get_domain_stats(KR_DOM_BAL_REQ, &ds));
        TEST_ASSERT_TRUE(ds.publish_count >= 1UL);
        TEST_ASSERT_TRUE(ds.read_count >= 1UL);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_get_domain_stats(KR_DOM_BAL_FB, &ds));
        TEST_ASSERT_TRUE(ds.publish_count >= 1UL);
        TEST_ASSERT_TRUE(ds.read_count >= 1UL);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_get_domain_stats(KR_DOM_CELL_V, &ds));
        TEST_ASSERT_TRUE(ds.timeout_count >= 1UL);
    }
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_data_mgr_uninitialized_rejections);
    RUN_TEST(test_data_mgr_initializes_invalid_and_fail_closed);
    RUN_TEST(test_data_mgr_publish_copy_out_preserves_timestamps_and_generation);
    RUN_TEST(test_data_mgr_lock_timeout_and_isr_rejection);
    RUN_TEST(test_data_mgr_stale_detection_and_cumulative_budget);
    RUN_TEST(test_data_mgr_pthread_concurrent_integrity);
    RUN_TEST(test_data_mgr_failure_paths_and_boundaries);
    return UNITY_END();
}
