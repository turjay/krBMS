// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_data_mgr.c
 * @brief Eight-domain bounded static-mutex copy-out Data Manager.
 *
 * Deadlock Prevention Analysis:
 *  - Every publish/read API acquires exactly ONE domain mutex at a time (`0` nested locks).
 *  - No mutex is held across external callbacks or secondary domain accesses.
 *  - Calls from ISR context are explicitly rejected (`KR_ERR_NOT_SUPPORTED`).
 *  - Multi-domain readers (`kr_data_read_safety_inputs`) use sequential acquire-copy-release
 *    governed by a single cumulative task deadline (`kr_time_remaining_ms()`).
 */

#include "kr_data_mgr.h"
#include "kr_bms_sm.h"
#include "kr_platform.h"
#include "kr_timebase.h"

#include <string.h>

typedef struct {
    bool initialized;
    kr_platform_sync_t mutex[KR_DOM_COUNT];
    kr_data_domain_stats_t stats[KR_DOM_COUNT];
    kr_cell_v_snapshot_t cell_v;
    kr_temp_snapshot_t temp;
    kr_pack_snapshot_t pack;
    kr_safety_snapshot_t safety;
    kr_est_snapshot_t est;
    kr_bal_snapshot_t bal;
    kr_bal_afe_req_t bal_req;
    kr_bal_afe_fb_t bal_fb;
} kr_data_store_t;

static kr_data_store_t g_store;

static void init_invalid_snapshots(void) {
    memset(&g_store.cell_v, 0, sizeof(g_store.cell_v));
    g_store.cell_v.afe_comm_status = KR_COMM_UNKNOWN;
    g_store.cell_v.overall_status = KR_MEAS_INVALID;

    memset(&g_store.temp, 0, sizeof(g_store.temp));
    g_store.temp.afe_comm_status = KR_COMM_UNKNOWN;
    g_store.temp.overall_status = KR_MEAS_INVALID;

    memset(&g_store.pack, 0, sizeof(g_store.pack));
    g_store.pack.pack_comm_status = KR_COMM_UNKNOWN;
    g_store.pack.curr_status = KR_MEAS_INVALID;
    g_store.pack.pack_v_hv_status = KR_MEAS_INVALID;
    g_store.pack.pack_v_sum_status = KR_MEAS_INVALID;

    memset(&g_store.safety, 0, sizeof(g_store.safety));
    g_store.safety.bms_state = (uint8_t)KR_STATE_BOOT;
    g_store.safety.logical_ams_in_ok_req = false;
    g_store.safety.hw_outputs_authorized = false;
    g_store.safety.physical_sdc_feedback_known = false;
    g_store.safety.physical_sdc_closed = false;

    memset(&g_store.est, 0, sizeof(g_store.est));
    g_store.est.soc_valid = false;
    g_store.est.soh_valid = false;
    g_store.est.ccl_limit_ma = 0L;
    g_store.est.dcl_limit_ma = 0L;

    memset(&g_store.bal, 0, sizeof(g_store.bal));
    g_store.bal.bal_hw_authorized = false;
    g_store.bal.bal_active = false;
    memset(&g_store.bal_req, 0, sizeof(g_store.bal_req));
    memset(&g_store.bal_fb, 0, sizeof(g_store.bal_fb));
    g_store.bal_fb.unavailable = true;
}

kr_status_t kr_data_mgr_init(void) {
    uint8_t i;

    if (kr_platform_in_isr()) {
        return KR_ERR_NOT_SUPPORTED;
    }

    g_store.initialized = false;
    memset(g_store.stats, 0, sizeof(g_store.stats));
    init_invalid_snapshots();

    for (i = 0U; i < (uint8_t)KR_DOM_COUNT; i++) {
        kr_status_t st = kr_platform_mutex_init(&g_store.mutex[i]);
        if (st != KR_OK) {
            return st;
        }
    }

    g_store.initialized = true;
    return KR_OK;
}

kr_status_t kr_data_mgr_is_initialized(bool *initialized_out) {
    if (initialized_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    *initialized_out = g_store.initialized;
    return KR_OK;
}

static kr_status_t validate_access(const void *ptr) {
    if (ptr == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (kr_platform_in_isr()) {
        return KR_ERR_NOT_SUPPORTED;
    }
    if (!g_store.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    return KR_OK;
}

#define KR_IMPL_PUBLISH_READ(NAME, DOM_ID, TYPE, FIELD, PUB_TS_ASSIGN)             \
    kr_status_t kr_data_publish_##NAME(const TYPE *src, uint32_t timeout_ms) {     \
        kr_status_t st = validate_access(src);                                     \
        if (st != KR_OK) {                                                         \
            return st;                                                             \
        }                                                                          \
        st = kr_platform_mutex_lock(&g_store.mutex[DOM_ID], timeout_ms);           \
        if (st != KR_OK) {                                                         \
            if (st == KR_ERR_TIMEOUT) {                                            \
                uint32_t cs = kr_platform_enter_critical();                        \
                g_store.stats[DOM_ID].timeout_count++;                             \
                kr_platform_exit_critical(cs);                                     \
            }                                                                      \
            return st;                                                             \
        }                                                                          \
        {                                                                          \
            uint32_t next_gen = (uint32_t)(g_store.FIELD.generation + 1UL);        \
            uint32_t now_ts = kr_platform_get_time_ms();                           \
            g_store.FIELD = *src;                                                  \
            g_store.FIELD.generation = next_gen;                                   \
            PUB_TS_ASSIGN;                                                         \
            (void)now_ts;                                                          \
            g_store.stats[DOM_ID].publish_count++;                                 \
            g_store.stats[DOM_ID].last_generation = next_gen;                      \
            g_store.stats[DOM_ID].last_pub_ms = now_ts;                            \
        }                                                                          \
        return kr_platform_mutex_unlock(&g_store.mutex[DOM_ID]);                   \
    }                                                                              \
    kr_status_t kr_data_read_##NAME(TYPE *dst, uint32_t timeout_ms) {              \
        kr_status_t st = validate_access(dst);                                     \
        if (st != KR_OK) {                                                         \
            return st;                                                             \
        }                                                                          \
        st = kr_platform_mutex_lock(&g_store.mutex[DOM_ID], timeout_ms);           \
        if (st != KR_OK) {                                                         \
            if (st == KR_ERR_TIMEOUT) {                                            \
                uint32_t cs = kr_platform_enter_critical();                        \
                g_store.stats[DOM_ID].timeout_count++;                             \
                kr_platform_exit_critical(cs);                                     \
            }                                                                      \
            return st;                                                             \
        }                                                                          \
        *dst = g_store.FIELD;                                                      \
        g_store.stats[DOM_ID].read_count++;                                        \
        return kr_platform_mutex_unlock(&g_store.mutex[DOM_ID]);                   \
    }

KR_IMPL_PUBLISH_READ(
    cell_v, KR_DOM_CELL_V, kr_cell_v_snapshot_t, cell_v,
    g_store.cell_v.pub_timestamp_ms = kr_platform_get_time_ms()
)

KR_IMPL_PUBLISH_READ(
    temp, KR_DOM_TEMP, kr_temp_snapshot_t, temp,
    g_store.temp.pub_timestamp_ms = kr_platform_get_time_ms()
)

KR_IMPL_PUBLISH_READ(
    pack, KR_DOM_PACK, kr_pack_snapshot_t, pack,
    g_store.pack.pub_timestamp_ms = kr_platform_get_time_ms()
)

KR_IMPL_PUBLISH_READ(
    safety, KR_DOM_SAFETY, kr_safety_snapshot_t, safety,
    g_store.safety.pub_timestamp_ms = kr_platform_get_time_ms()
)

KR_IMPL_PUBLISH_READ(
    est, KR_DOM_EST, kr_est_snapshot_t, est,
    g_store.est.pub_timestamp_ms = kr_platform_get_time_ms()
)

KR_IMPL_PUBLISH_READ(
    bal, KR_DOM_BAL, kr_bal_snapshot_t, bal,
    g_store.bal.pub_timestamp_ms = kr_platform_get_time_ms()
)

KR_IMPL_PUBLISH_READ(
    bal_req, KR_DOM_BAL_REQ, kr_bal_afe_req_t, bal_req,
    (void)next_gen
)

KR_IMPL_PUBLISH_READ(
    bal_fb, KR_DOM_BAL_FB, kr_bal_afe_fb_t, bal_fb,
    g_store.bal_fb.acq_timestamp_ms = kr_platform_get_time_ms()
)

kr_status_t kr_data_read_safety_inputs(kr_cell_v_snapshot_t *cell_v,
                                       kr_temp_snapshot_t *temp,
                                       kr_pack_snapshot_t *pack,
                                       uint32_t total_budget_ms,
                                       uint32_t *elapsed_ms_out) {
    uint32_t start_ms;
    uint32_t deadline_ms;
    uint32_t now_ms;
    uint32_t rem_ms;
    kr_status_t st;

    if ((cell_v == NULL) || (temp == NULL) || (pack == NULL) ||
        (kr_time_validate_interval_ms(total_budget_ms) != KR_OK)) {
        return KR_ERR_INVALID_ARG;
    }
    if (kr_platform_in_isr()) {
        return KR_ERR_NOT_SUPPORTED;
    }
    if (!g_store.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    start_ms = kr_platform_get_time_ms();
    deadline_ms = (uint32_t)(start_ms + total_budget_ms);

    st = kr_data_read_cell_v(cell_v, total_budget_ms);
    if (st != KR_OK) {
        if (elapsed_ms_out != NULL) {
            *elapsed_ms_out = kr_time_elapsed_ms(kr_platform_get_time_ms(), start_ms);
        }
        return st;
    }

    now_ms = kr_platform_get_time_ms();
    rem_ms = kr_time_remaining_ms(now_ms, deadline_ms);
    if (rem_ms == 0U) {
        if (elapsed_ms_out != NULL) {
            *elapsed_ms_out = kr_time_elapsed_ms(now_ms, start_ms);
        }
        return KR_ERR_TIMEOUT;
    }

    st = kr_data_read_temp(temp, rem_ms);
    if (st != KR_OK) {
        if (elapsed_ms_out != NULL) {
            *elapsed_ms_out = kr_time_elapsed_ms(kr_platform_get_time_ms(), start_ms);
        }
        return st;
    }

    now_ms = kr_platform_get_time_ms();
    rem_ms = kr_time_remaining_ms(now_ms, deadline_ms);
    if (rem_ms == 0U) {
        if (elapsed_ms_out != NULL) {
            *elapsed_ms_out = kr_time_elapsed_ms(now_ms, start_ms);
        }
        return KR_ERR_TIMEOUT;
    }

    st = kr_data_read_pack(pack, rem_ms);
    if (elapsed_ms_out != NULL) {
        *elapsed_ms_out = kr_time_elapsed_ms(kr_platform_get_time_ms(), start_ms);
    }
    return st;
}

kr_status_t kr_data_mgr_get_domain_stats(kr_data_domain_t domain, kr_data_domain_stats_t *stats_out) {
    uint32_t cs;
    if ((domain >= KR_DOM_COUNT) || (stats_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_store.initialized) {
        memset(stats_out, 0, sizeof(*stats_out));
        return KR_ERR_NOT_INITIALIZED;
    }
    cs = kr_platform_enter_critical();
    *stats_out = g_store.stats[domain];
    kr_platform_exit_critical(cs);
    return KR_OK;
}
