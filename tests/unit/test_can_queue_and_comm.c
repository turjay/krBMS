// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_can_queue_and_comm.c
 * @brief Unit tests for CAN priority queues, scheduler, token bucket, bus-off & STM32 bit timing.
 */

#include "unity.h"
#include "kr_can.h"
#include "kr_can_codec.h"
#include "kr_can_queue.h"
#include "kr_cfg_defaults.h"
#include "kr_platform_host.h"

#include <string.h>

typedef struct {
    bool bus_off;
    bool err_passive;
    bool err_warning;
    bool rx_fifo_ovf;
    bool tx_fifo_ovf;
    bool recover_should_succeed;
    bool recover_timeout;
    bool tx_not_supported;
    uint32_t tx_cnt;
    uint16_t tx_ids[128];
    uint8_t rx_pend_cnt;
    kr_can_frame_t rx_pend[4];
} mock_can_t;

static mock_can_t g_mcan;

static kr_status_t cb_init(uint32_t bitrate_bps, void *ctx) {
    (void)ctx;
    return (bitrate_bps == 500000UL) ? KR_OK : KR_ERR_INVALID_ARG;
}
static kr_status_t cb_tx(uint16_t id, const uint8_t *d, uint8_t dlc, uint32_t to, void *ctx) {
    mock_can_t *m = (mock_can_t *)ctx;
    (void)d; (void)dlc; (void)to;
    if (m->tx_not_supported) {
        return KR_ERR_NOT_SUPPORTED;
    }
    if (m->tx_cnt < 128U) {
        m->tx_ids[m->tx_cnt] = id;
    }
    m->tx_cnt++;
    return KR_OK;
}
static kr_status_t cb_rx(uint16_t *id, uint8_t *d, uint8_t *dlc, void *ctx) {
    mock_can_t *m = (mock_can_t *)ctx;
    uint8_t idx;
    if (m->rx_pend_cnt == 0U) { return KR_ERR_QUEUE_EMPTY; }
    idx = (uint8_t)(m->rx_pend_cnt - 1U);
    *id = m->rx_pend[idx].std_id;
    *dlc = m->rx_pend[idx].dlc;
    memcpy(d, m->rx_pend[idx].data, 8U);
    m->rx_pend_cnt--;
    return KR_OK;
}
static kr_status_t cb_status(kr_can_bus_status_t *st, void *ctx) {
    const mock_can_t *m = (const mock_can_t *)ctx;
    st->state = m->bus_off ? KR_PERIPH_FAULT : KR_PERIPH_READY;
    st->bus_off = m->bus_off;
    st->err_passive = m->err_passive;
    st->err_warning = m->err_warning;
    st->rx_fifo_overflow = m->rx_fifo_ovf;
    st->tx_fifo_overflow = m->tx_fifo_ovf;
    st->tec = m->bus_off ? 255U : 12U;
    st->rec = 4U;
    return KR_OK;
}
static kr_status_t cb_recover(void *ctx) {
    mock_can_t *m = (mock_can_t *)ctx;
    if (m->recover_timeout) {
        return KR_ERR_TIMEOUT;
    }
    if (m->recover_should_succeed) {
        m->bus_off = false;
        return KR_OK;
    }
    return KR_ERR_HW_FAULT;
}

void setUp(void) {
    kr_host_can_backend_t be;
    kr_host_reset_all();
    (void)kr_platform_init();
    memset(&g_mcan, 0, sizeof(g_mcan));
    memset(&be, 0, sizeof(be));
    be.on_init = cb_init;
    be.on_tx = cb_tx;
    be.on_rx = cb_rx;
    be.on_status = cb_status;
    be.on_recover = cb_recover;
    be.user_ctx = &g_mcan;
    kr_host_set_can_backend(&be);
}

void tearDown(void) {}

void test_can_priority_queues_overflow_hwm_and_clear(void) {
    kr_can_queues_t q;
    kr_can_frame_t f;
    kr_can_frame_t out;
    bool was_hp = false;
    uint16_t i;

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_queues_init(NULL));
    memset(&q, 0, sizeof(q));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_can_queue_push_hp(&q, &f));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_can_queue_push_bulk(&q, &f));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_can_queue_pop_tx_priority(&q, true, &out, &was_hp));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_can_queue_push_rx(&q, &f));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_can_queue_pop_rx(&q, &out));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_queues_init(&q));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_queue_push_hp(&q, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_queue_push_bulk(&q, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_queue_pop_tx_priority(&q, true, NULL, &was_hp));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_queue_push_rx(&q, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_queue_pop_rx(&q, NULL));
    memset(&f, 0, sizeof(f));
    f.dlc = 8U;

    for (i = 0U; i < KR_CAN_BULK_TX_CAP; i++) {
        f.std_id = 0x201U;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_queue_push_bulk(&q, &f));
    }
    TEST_ASSERT_EQUAL_INT(KR_ERR_QUEUE_FULL, kr_can_queue_push_bulk(&q, &f));
    TEST_ASSERT_EQUAL_UINT32(1UL, q.bulk_tx.overflow_count);
    TEST_ASSERT_EQUAL_UINT16(KR_CAN_BULK_TX_CAP, q.bulk_tx.high_water_mark);

    /* Enqueue HP frame AFTER 64 bulk frames -> MUST pop FIRST */
    f.std_id = 0x101U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_queue_push_hp(&q, &f));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_queue_pop_tx_priority(&q, true, &out, &was_hp));
    TEST_ASSERT_TRUE(was_hp);
    TEST_ASSERT_EQUAL_HEX16(0x101U, out.std_id);

    for (i = 0U; i < KR_CAN_HP_TX_CAP; i++) {
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_queue_push_hp(&q, &f));
    }
    TEST_ASSERT_EQUAL_INT(KR_ERR_QUEUE_FULL, kr_can_queue_push_hp(&q, &f));
    TEST_ASSERT_EQUAL_UINT32(1UL, q.hp_tx.overflow_count);

    for (i = 0U; i < KR_CAN_RX_CAP; i++) {
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_queue_push_rx(&q, &f));
    }
    TEST_ASSERT_EQUAL_INT(KR_ERR_QUEUE_FULL, kr_can_queue_push_rx(&q, &f));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_queue_pop_rx(&q, &out));

    kr_can_queue_clear_bulk(&q);
    TEST_ASSERT_EQUAL_UINT16(0U, q.bulk_tx.count);
}

void test_can_comm_scheduling_token_bucket_busoff_and_bit_timing(void) {
    kr_cfg_bundle_t cfg;
    kr_can_diag_t diag;
    kr_safety_snapshot_t saf;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_est_snapshot_t est;
    kr_bal_snapshot_t bal;
    kr_fault_event_t evt;
    kr_can_timing_t tim;
    uint16_t k;

    kr_cfg_build_simulation_default(&cfg);
    /* Uninitialized and NULL guard checks before first kr_can_init */
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_can_submit_fault_event(&evt));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_can_submit_rx_frame(&g_mcan.rx_pend[0]));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_can_service_run(0UL, NULL, &diag));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_can_service_run(0UL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_can_trigger_recovery(0UL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_can_get_diag(&diag));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_get_diag(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_submit_fault_event(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_submit_rx_frame(NULL));

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_init(NULL));
    cfg.can.fd_frames_enabled = true;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_can_init(&cfg.can));
    kr_cfg_build_simulation_default(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_init(&cfg.can));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_submit_fault_event(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_get_diag(NULL));

    memset(&saf, 0, sizeof(saf));
    memset(&cv, 0, sizeof(cv));
    memset(&tm, 0, sizeof(tm));
    memset(&est, 0, sizeof(est));
    memset(&bal, 0, sizeof(bal));
    tm.active_sensor_count = 20U;

    /* Burst fault events capped deterministically at ring cap 8 */
    memset(&evt, 0, sizeof(evt));
    evt.fault_id = KR_FLT_CELL_OV;
    for (k = 0U; k < 10U; k++) {
        (void)kr_can_submit_fault_event(&evt);
    }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_get_diag(&diag));
    TEST_ASSERT_EQUAL_UINT32(2UL, diag.fault_evt_dropped_count);

    /* Inject 1 unsupported ID and 1 corrupted-CRC heartbeat RX frame */
    g_mcan.rx_pend_cnt = 2U;
    g_mcan.rx_pend[0].std_id = 0x555U;
    g_mcan.rx_pend[0].dlc = 8U;
    g_mcan.rx_pend[1].std_id = KR_CAN_ID_KR_HEARTBEAT;
    g_mcan.rx_pend[1].dlc = 8U;
    g_mcan.rx_pend[1].data[0] = KR_CAN_PROTO_MAJOR;
    g_mcan.rx_pend[1].data[7] = 0xFFU; /* Bad CRC */
    saf.active_fault_mask_lo = 2UL;

    /* Run 25 cycles (250 ms -> completes full 44-frame cell + 7-frame temp + 6-frame bal sweeps) */
    for (k = 0U; k < 25U; k++) {
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_service_step((uint32_t)(k * UINT32_C(10)),
                                                          &saf, NULL, &cv, &tm, &est, &bal, &diag));
    }
    TEST_ASSERT_TRUE(diag.tx_ok_count > 50UL);
    TEST_ASSERT_EQUAL_UINT32(2UL, diag.rx_rejected_count);
    TEST_ASSERT_EQUAL_UINT32(1UL, diag.rx_crc_or_alive_err_count);

    /* Hardware TX NOT_SUPPORTED disables HW TX cleanly */
    g_mcan.tx_not_supported = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_service_step(260UL, &saf, NULL, &cv, &tm, &est, &bal, &diag));
    TEST_ASSERT_FALSE(diag.hw_ready);
    TEST_ASSERT_TRUE(diag.tx_fail_count >= 1UL);
    g_mcan.tx_not_supported = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_init(&cfg.can));

    /* Bus-off halts TX and exhausts recovery retries -> KR_ERR_TIMEOUT */
    g_mcan.bus_off = true;
    g_mcan.recover_should_succeed = false;
    g_mcan.rx_fifo_ovf = true;
    g_mcan.tx_fifo_ovf = true;
    for (k = 0U; k < 6U; k++) {
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_service_step((uint32_t)(UINT32_C(1000) + k * UINT32_C(600)),
                                                          &saf, NULL, &cv, &tm, &est, &bal, &diag));
    }
    TEST_ASSERT_TRUE(diag.bus_off_active);
    TEST_ASSERT_TRUE(diag.recovery_failed);
    TEST_ASSERT_EQUAL_INT(KR_ERR_TIMEOUT, kr_can_trigger_recovery(5000UL));

    /* Real HW recovery succeeds after re-init once recover_should_succeed == true */
    kr_cfg_build_simulation_default(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_init(&cfg.can));
    g_mcan.bus_off = true;
    g_mcan.recover_should_succeed = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_trigger_recovery(100UL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_get_diag(&diag));
    TEST_ASSERT_FALSE(diag.bus_off_active);
    TEST_ASSERT_EQUAL_UINT32(1UL, diag.bus_off_recovery_count);

    /* STM32G473 FDCAN Nominal Bit Timing calculator (decoupled ker_clk_hz) */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_can_calc_timing(16000000UL, 500000UL, &tim));
    TEST_ASSERT_EQUAL_UINT16(2U, tim.prescaler);
    TEST_ASSERT_EQUAL_UINT16(875U, tim.sample_point_pmille);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_can_calc_timing(80000000UL, 500000UL, &tim));
    TEST_ASSERT_EQUAL_UINT16(10U, tim.prescaler);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_platform_can_calc_timing(16000000UL, 250000UL, &tim));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_platform_can_calc_timing(1234567UL, 500000UL, &tim));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_can_priority_queues_overflow_hwm_and_clear);
    RUN_TEST(test_can_comm_scheduling_token_bucket_busoff_and_bit_timing);
    return UNITY_END();
}
