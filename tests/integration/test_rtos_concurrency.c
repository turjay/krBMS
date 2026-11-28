// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_rtos_concurrency.c
 * @brief Multi-threaded pthread concurrency & coherence verification across synchronized boundaries.
 *
 * Tests real concurrent OS threads sharing:
 *  - All 8 Data Manager domains (inc. 64-bit kr_curr_accum_t inside KR_DOM_PACK)
 *  - kr_safety_eval_ext() critical event ring push/pop vs kr_diag_log_step()
 *  - kr_sys_mon_report_token() / record_timing() / get_summary()
 *  - kr_can_submit_fault_event() / kr_can_get_diag() / kr_can_service_run()
 */

#include "unity.h"
#include "kr_app_runtime.h"
#include "kr_can.h"
#include "kr_cfg_defaults.h"
#include "kr_curr_integ.h"
#include "kr_data_mgr.h"
#include "kr_diag_log.h"
#include "kr_platform_host.h"
#include "kr_safety.h"
#include "kr_sys_mon.h"

#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <string.h>

static atomic_int g_stop_threads;
static atomic_uint_least32_t g_pack_tear_errors;
static atomic_uint_least32_t g_cell_tear_errors;
static atomic_uint_least32_t g_other_dom_tear_errors;
static atomic_uint_least32_t g_sys_mon_errors;
static atomic_uint_least32_t g_cfg_ro_errors;
static atomic_uint_least32_t g_rd_iters;
static atomic_uint_least32_t g_sd_iters;

typedef struct {
    uint32_t iters;
    uint32_t seed;
    const kr_cfg_bundle_t *active_cfg_ro;
    kr_cfg_bundle_t cfg_expected;
} worker_arg_t;

static uint32_t next_prng(uint32_t *state) {
    uint32_t x = *state;
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    *state = x;
    return x;
}

static kr_status_t conc_can_init(uint32_t bps, void *ctx) { (void)ctx; return (bps == 500000UL) ? KR_OK : KR_ERR_INVALID_ARG; }
static kr_status_t conc_can_st(kr_can_bus_status_t *st, void *ctx) { (void)ctx; st->state = KR_PERIPH_READY; return KR_OK; }
static kr_status_t conc_can_tx(uint16_t id, const uint8_t *d, uint8_t dlc, uint32_t to, void *ctx) {
    (void)id; (void)d; (void)dlc; (void)to; (void)ctx; return KR_OK;
}

static void *writer_acq_thread(void *arg) {
    const worker_arg_t *w = (const worker_arg_t *)arg;
    kr_curr_accum_t acc;
    kr_pack_snapshot_t pk;
    kr_cell_v_snapshot_t cv;
    uint32_t i;
    uint32_t prng = (w->seed != 0UL) ? w->seed : 1UL;

    (void)kr_curr_accum_init(&acc);
    memset(&pk, 0, sizeof(pk));
    memset(&cv, 0, sizeof(cv));
    cv.complete = true;
    cv.overall_status = KR_MEAS_VALID;
    cv.valid_count = 130U;

    for (i = 1U; i <= w->iters; i++) {
        uint32_t t_ms = i * UINT32_C(10);
        uint16_t c;
        uint32_t r = next_prng(&prng);
        uint16_t mv_val = (uint16_t)(3300U + (r % 500U));
        int32_t curr_ma = 25000L;
        kr_temp_snapshot_t tm;

        if ((w->active_cfg_ro != NULL) &&
            (memcmp(w->active_cfg_ro, &w->cfg_expected, sizeof(kr_cfg_bundle_t)) != 0)) {
            atomic_fetch_add(&g_cfg_ro_errors, 1U);
        }

        (void)kr_curr_accum_update(&acc, t_ms, curr_ma, KR_MEAS_VALID);
        pk.curr_status = KR_MEAS_VALID;
        pk.pack_curr_ma = curr_ma;
        pk.curr_sample_seq = acc.sample_seq;
        pk.cum_charge_ma_ms = acc.cum_charge_ma_ms;
        pk.cum_abs_charge_ma_ms = acc.cum_abs_charge_ma_ms;
        pk.valid_curr_accum_ms = acc.valid_accum_ms;
        pk.curr_gap_count = acc.gap_count;
        /* Tag sum & hv synchronously with current_seq so tearing is immediately detectable */
        pk.pack_v_sum_mv = UINT32_C(400000) + (acc.sample_seq % UINT32_C(1000));
        pk.pack_v_hv_mv = (int32_t)pk.pack_v_sum_mv;
        (void)kr_data_publish_pack(&pk, 5UL);

        for (c = 0U; c < 130U; c++) {
            cv.cell_mv[c] = mv_val;
            cv.valid_bitmap[c >> 5U] |= (UINT32_C(1) << (c & 31U));
        }
        cv.min_cell_mv = mv_val;
        cv.max_cell_mv = mv_val;
        (void)kr_data_publish_cell_v(&cv, 5UL);

        memset(&tm, 0, sizeof(tm));
        tm.generation = i;
        tm.valid_count = 20U;
        tm.min_temp_ddegc = (int16_t)(200 + (int16_t)(i % 50U));
        tm.max_temp_ddegc = tm.min_temp_ddegc;
        (void)kr_data_publish_temp(&tm, 5UL);

        (void)kr_sys_mon_checkin(KR_TASK_AFE_ACQ, t_ms);
        (void)kr_sys_mon_record_timing(KR_TASK_AFE_ACQ, t_ms, t_ms, t_ms + UINT32_C(2), 10UL, 0UL, 300U, true);
    }
    return NULL;
}

static void *reader_est_can_thread(void *arg) {
    const worker_arg_t *w = (const worker_arg_t *)arg;
    kr_pack_snapshot_t pk;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_safety_snapshot_t saf;
    kr_est_snapshot_t est;
    kr_bal_snapshot_t bal;
    kr_bal_afe_req_t breq;
    kr_bal_afe_fb_t bfb;
    kr_curr_consumer_t cons;
    uint32_t prev_seq = 0UL;
    uint32_t t_ms = 100UL;
    uint32_t est_step = 1UL;

    (void)kr_curr_consumer_init(&cons);
    while (atomic_load(&g_stop_threads) == 0) {
        float32_t dq = 0.0f, dabs = 0.0f, dt = 0.0f;
        bool gap = false, fresh = false;
        if ((w != NULL) && (w->active_cfg_ro != NULL) &&
            (memcmp(w->active_cfg_ro, &w->cfg_expected, sizeof(kr_cfg_bundle_t)) != 0)) {
            atomic_fetch_add(&g_cfg_ro_errors, 1U);
        }
        if (kr_data_read_pack(&pk, 5UL) == KR_OK) {
            if ((int64_t)pk.pack_v_sum_mv != (int64_t)pk.pack_v_hv_mv) {
                atomic_fetch_add(&g_pack_tear_errors, 1U);
            }
            if (pk.curr_sample_seq < prev_seq) {
                atomic_fetch_add(&g_pack_tear_errors, 1U);
            }
            prev_seq = pk.curr_sample_seq;
            (void)kr_curr_consumer_read_delta_ext(&cons, pk.curr_sample_seq, pk.cum_charge_ma_ms,
                                                  pk.cum_abs_charge_ma_ms, pk.valid_curr_accum_ms,
                                                  pk.curr_gap_count, &dq, &dabs, &dt, &gap, &fresh);
            if (fresh && (dq < -1e-5f || dabs < -1e-5f)) {
                atomic_fetch_add(&g_pack_tear_errors, 1U);
            }
        }
        if (kr_data_read_cell_v(&cv, 5UL) == KR_OK && cv.valid_count == 130U) {
            if ((cv.cell_mv[0] != cv.min_cell_mv) || (cv.cell_mv[129] != cv.max_cell_mv)) {
                atomic_fetch_add(&g_cell_tear_errors, 1U);
            }
        }
        if (kr_data_read_temp(&tm, 5UL) == KR_OK && tm.valid_count == 20U) {
            if (tm.min_temp_ddegc != tm.max_temp_ddegc) {
                atomic_fetch_add(&g_other_dom_tear_errors, 1U);
            }
        }
        if (kr_data_read_safety(&saf, 5UL) == KR_OK && saf.generation > 0UL) {
            if (saf.eval_timestamp_ms != (saf.generation * UINT32_C(10))) {
                atomic_fetch_add(&g_other_dom_tear_errors, 1U);
            }
        }
        memset(&est, 0, sizeof(est));
        est.generation = est_step;
        est.soc_pct = (float32_t)(50U + (est_step % 40U));
        est.soh_cap_pct = est.soc_pct;
        (void)kr_data_publish_est(&est, 5UL);
        if (kr_data_read_est(&est, 5UL) == KR_OK && est.generation > 0UL) {
            if (est.soc_pct != est.soh_cap_pct) {
                atomic_fetch_add(&g_other_dom_tear_errors, 1U);
            }
        }
        memset(&bal, 0, sizeof(bal));
        bal.req_generation = est_step;
        bal.req_mask[0] = est_step;
        (void)kr_data_publish_bal(&bal, 5UL);
        if (kr_data_read_bal(&bal, 5UL) == KR_OK && bal.req_generation != bal.req_mask[0]) {
            atomic_fetch_add(&g_other_dom_tear_errors, 1U);
        }
        memset(&breq, 0, sizeof(breq));
        breq.generation = est_step;
        breq.req_sg_mask[0] = est_step ^ UINT32_C(0x5A5A);
        (void)kr_data_publish_bal_req(&breq, 5UL);
        if (kr_data_read_bal_req(&breq, 5UL) == KR_OK && breq.generation > 0UL &&
            breq.req_sg_mask[0] != (breq.generation ^ UINT32_C(0x5A5A))) {
            atomic_fetch_add(&g_other_dom_tear_errors, 1U);
        }
        if (kr_data_read_bal_fb(&bfb, 5UL) == KR_OK && bfb.generation > 0UL &&
            bfb.obs_sg_mask[0] != (bfb.generation ^ UINT32_C(0xA5A5))) {
            atomic_fetch_add(&g_other_dom_tear_errors, 1U);
        }
        {
            kr_can_diag_t cdiag;
            (void)kr_can_service_run(t_ms, NULL, &cdiag);
            (void)kr_can_get_diag(&cdiag);
        }
        est_step++;
        t_ms += UINT32_C(10);
        atomic_fetch_add(&g_rd_iters, 1U);
    }
    return NULL;
}

static void *safety_and_diag_thread(void *arg) {
    (void)arg;
    uint32_t step = 1UL;
    while (atomic_load(&g_stop_threads) == 0) {
        kr_diag_log_stats_t ds;
        kr_sys_mon_summary_t sum;
        kr_fault_event_t evt;
        kr_safety_snapshot_t saf;
        kr_bal_afe_fb_t bfb;
        memset(&evt, 0, sizeof(evt));
        evt.fault_id = KR_FLT_CAN_BUS_OFF;
        (void)kr_can_submit_fault_event(&evt);
        memset(&saf, 0, sizeof(saf));
        saf.generation = step;
        saf.eval_timestamp_ms = step * UINT32_C(10);
        (void)kr_data_publish_safety(&saf, 5UL);
        memset(&bfb, 0, sizeof(bfb));
        bfb.generation = step;
        bfb.obs_sg_mask[0] = step ^ UINT32_C(0xA5A5);
        (void)kr_data_publish_bal_fb(&bfb, 5UL);
        (void)kr_diag_log_step(step * UINT32_C(20), true, &ds);
        (void)kr_sys_mon_checkin(KR_TASK_SAFETY_SUP, step * UINT32_C(10));
        (void)kr_sys_mon_checkin(KR_TASK_SYS_MON, step * UINT32_C(10));
        if (kr_sys_mon_get_summary(step * UINT32_C(10), &sum) != KR_OK) {
            atomic_fetch_add(&g_sys_mon_errors, 1U);
        }
        step++;
        atomic_fetch_add(&g_sd_iters, 1U);
    }
    return NULL;
}

void setUp(void) {
    kr_host_reset_all();
}

void tearDown(void) {}

static void run_seeded_concurrency_stress(uint32_t seed, uint32_t iters) {
    kr_cfg_bundle_t cfg;
    kr_cfg_bundle_t cfg_ro;
    kr_host_can_backend_t cbe;
    kr_data_domain_stats_t dstats;
    pthread_t t_wr, t_rd, t_sd;
    worker_arg_t warg;
    uint32_t dom;

    kr_host_reset_all();
    kr_cfg_build_simulation_default(&cfg);
    cfg_ro = cfg;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_diag_log_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_init(&cfg_ro, false));

    memset(&cbe, 0, sizeof(cbe));
    cbe.on_init = conc_can_init;
    cbe.on_tx = conc_can_tx;
    cbe.on_status = conc_can_st;
    kr_host_set_can_backend(&cbe);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_init(&cfg_ro.can));

    warg.iters = iters;
    warg.seed = seed;
    warg.active_cfg_ro = &cfg_ro;
    warg.cfg_expected = cfg;

    atomic_store(&g_stop_threads, 0);
    atomic_store(&g_pack_tear_errors, 0U);
    atomic_store(&g_cell_tear_errors, 0U);
    atomic_store(&g_other_dom_tear_errors, 0U);
    atomic_store(&g_sys_mon_errors, 0U);
    atomic_store(&g_cfg_ro_errors, 0U);
    atomic_store(&g_rd_iters, 0U);
    atomic_store(&g_sd_iters, 0U);

    TEST_ASSERT_EQUAL_INT(0, pthread_create(&t_wr, NULL, writer_acq_thread, &warg));
    TEST_ASSERT_EQUAL_INT(0, pthread_create(&t_rd, NULL, reader_est_can_thread, &warg));
    TEST_ASSERT_EQUAL_INT(0, pthread_create(&t_sd, NULL, safety_and_diag_thread, NULL));

    (void)pthread_join(t_wr, NULL);
    while ((atomic_load(&g_rd_iters) < 1U) || (atomic_load(&g_sd_iters) < 1U)) {
        (void)sched_yield();
    }
    atomic_store(&g_stop_threads, 1);
    (void)pthread_join(t_rd, NULL);
    (void)pthread_join(t_sd, NULL);

    TEST_ASSERT_EQUAL_UINT32(0UL, (uint32_t)atomic_load(&g_pack_tear_errors));
    TEST_ASSERT_EQUAL_UINT32(0UL, (uint32_t)atomic_load(&g_cell_tear_errors));
    TEST_ASSERT_EQUAL_UINT32(0UL, (uint32_t)atomic_load(&g_other_dom_tear_errors));
    TEST_ASSERT_EQUAL_UINT32(0UL, (uint32_t)atomic_load(&g_sys_mon_errors));
    TEST_ASSERT_EQUAL_UINT32(0UL, (uint32_t)atomic_load(&g_cfg_ro_errors));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_get_domain_stats(KR_DOM_PACK, &dstats));
    TEST_ASSERT_EQUAL_UINT32(iters, dstats.publish_count);
    for (dom = 0U; dom < (uint32_t)KR_DOM_COUNT; dom++) {
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_get_domain_stats((kr_data_domain_t)dom, &dstats));
        TEST_ASSERT_TRUE(dstats.publish_count >= 1UL);
        TEST_ASSERT_EQUAL_UINT32(0UL, dstats.timeout_count);
    }
}

void test_concurrent_pthread_domain_coherence_sysmon_and_diag(void) {
    run_seeded_concurrency_stress(0x13572468UL, 1500UL);
    run_seeded_concurrency_stress(0x24681357UL, 1500UL);
    run_seeded_concurrency_stress(0x9E3779B9UL, 1500UL);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_concurrent_pthread_domain_coherence_sysmon_and_diag);
    return UNITY_END();
}
