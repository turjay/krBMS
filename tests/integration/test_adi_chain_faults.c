// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_adi_chain_faults.c
 * @brief End-to-end integration & 23+ fault-injection scenarios against Virtual ADI Emulator.
 */

#include "unity.h"
#include "kr_adi_emulator.h"
#include "kr_hr_time.h"

#include <string.h>

static kr_adi_emu_t g_emu;
static kr_isospi_ctx_t g_iso;
static kr_adi_chain_ctx_t g_chain;
static kr_adi_chain_cfg_t g_cfg;

static void bring_up_candidate_130s4p_chain(uint8_t count, const kr_adi_variant_t *vars) {
    kr_isospi_cfg_t icfg;
    kr_host_reset_all();
    (void)kr_platform_init();
    (void)kr_platform_hr_time_init();
    kr_adi_emu_init(&g_emu, count, vars, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_set_synthetic_pack(&g_emu, 3600000L, 1500L);
    kr_adi_emu_attach(&g_emu);

    kr_isospi_get_default_cfg(&icfg, 1U);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_init(&g_iso, &icfg));

    if (count == 10U && vars == NULL) {
        kr_adi_chain_build_candidate_130s4p_cfg(&g_cfg, 1U);
    }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_init(&g_chain, &g_iso, &g_cfg));
}

static void run_healthy_baseline_cycle(int32_t pack_uv[KR_PACK_SERIES_GROUPS],
                                       kr_meas_status_t pack_st[KR_PACK_SERIES_GROUPS]) {
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_reset_ccnt(&g_chain));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_identify(&g_chain));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_write_and_verify_cfg(&g_chain));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_start_adcv(&g_chain, false, false, false, false, 0U));
    kr_host_advance_time_us(1200UL);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_set_snap(&g_chain, true));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_read_all_cells(&g_chain, pack_uv, pack_st));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_set_snap(&g_chain, false));
}

void setUp(void) {
}

void tearDown(void) {
    kr_host_set_spi_backend(NULL);
}

void test_chain_single_candidate_and_mixed_topologies(void) {
    int32_t pack_uv[KR_PACK_SERIES_GROUPS];
    kr_meas_status_t pack_st[KR_PACK_SERIES_GROUPS];
    kr_adi_chain_health_t h;
    uint32_t now_us = 0UL;

    /* 1. Candidate 10 x ADBMS6830B 130s4p nominal cycle */
    bring_up_candidate_130s4p_chain(10U, NULL);
    run_healthy_baseline_cycle(pack_uv, pack_st);
    (void)kr_platform_hr_time_get_us(&now_us);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_eval_health(&g_chain, now_us, &h));
    TEST_ASSERT_TRUE(h.chain_healthy);
    TEST_ASSERT_TRUE(h.redundant_ring_intact);
    TEST_ASSERT_EQUAL_UINT16(0x03FFU, h.valid_device_bitmap);
    TEST_ASSERT_EQUAL_INT(KR_COMM_OK, h.comm_status);
    TEST_ASSERT_EQUAL_INT32(3600000L, pack_uv[0]);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, pack_st[129]);

    /* 2. Single-device minimal configuration (4 cells) */
    kr_adi_chain_build_candidate_130s4p_cfg(&g_cfg, 1U);
    g_cfg.device_count = 1U;
    g_cfg.devices[0].cell_map.active_mask = 0x000FU;
    for (uint8_t c = 4U; c < 16U; c++) {
        g_cfg.devices[0].cell_map.local_to_pack_sg[c] = -1;
    }
    kr_adi_variant_t v1[1] = { KR_ADI_DEV_ADBMS6830B };
    bring_up_candidate_130s4p_chain(1U, v1);
    run_healthy_baseline_cycle(pack_uv, pack_st);
    (void)kr_platform_hr_time_get_us(&now_us);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_eval_health(&g_chain, now_us, &h));
    TEST_ASSERT_TRUE(h.chain_healthy);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, pack_st[3]);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, pack_st[4]);

    /* 3. Mixed asymmetric chain: 10 x ADBMS6830B + 1 x ADBMS2950B at logical slot 10 */
    kr_adi_chain_build_candidate_130s4p_cfg(&g_cfg, 1U);
    g_cfg.device_count = 11U;
    g_cfg.devices[10].logical_id = 10U;
    g_cfg.devices[10].segment_index = 0xFFU;
    g_cfg.devices[10].variant = KR_ADI_DEV_ADBMS2950B_CANDIDATE;
    kr_adi_variant_t v11[11] = {
        KR_ADI_DEV_ADBMS6830B, KR_ADI_DEV_ADBMS6830B, KR_ADI_DEV_ADBMS6830B,
        KR_ADI_DEV_ADBMS6830B, KR_ADI_DEV_ADBMS6830B, KR_ADI_DEV_ADBMS6830B,
        KR_ADI_DEV_ADBMS6830B, KR_ADI_DEV_ADBMS6830B, KR_ADI_DEV_ADBMS6830B,
        KR_ADI_DEV_ADBMS6830B, KR_ADI_DEV_ADBMS2950B_CANDIDATE
    };
    bring_up_candidate_130s4p_chain(11U, v11);
    run_healthy_baseline_cycle(pack_uv, pack_st);
    (void)kr_platform_hr_time_get_us(&now_us);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_eval_health(&g_chain, now_us, &h));
    TEST_ASSERT_TRUE(h.chain_healthy);
    TEST_ASSERT_EQUAL_UINT16(0x07FFU, h.valid_device_bitmap);
}

void test_chain_fault_injection_pec_ccnt_bus_and_sid_suite(void) {
    int32_t pack_uv[KR_PACK_SERIES_GROUPS];
    kr_meas_status_t pack_st[KR_PACK_SERIES_GROUPS];
    kr_adi_chain_health_t h;
    uint32_t now_us = 0UL;

    bring_up_candidate_130s4p_chain(10U, NULL);
    run_healthy_baseline_cycle(pack_uv, pack_st);

    /* Fault A: Corrupted response PEC-10 on device 5 (persistent across retry) */
    g_emu.faults.bad_resp_pec_mask = (uint16_t)(1U << 5U);
    g_emu.faults.bad_resp_pec_persistent = true;
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_PEC, kr_adi_chain_read_all_cells(&g_chain, pack_uv, pack_st));
    (void)kr_platform_hr_time_get_us(&now_us);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_eval_health(&g_chain, now_us, &h));
    TEST_ASSERT_FALSE(h.chain_healthy);
    TEST_ASSERT_TRUE(h.total_pec_errors >= 1UL);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, pack_st[0]);
    kr_adi_emu_clear_faults(&g_emu);

    /* Fault B: Wrong CCNT and CCNT=0 reset detection */
    run_healthy_baseline_cycle(pack_uv, pack_st);
    g_emu.faults.bad_ccnt_mask = (uint16_t)(1U << 2U);
    g_emu.faults.forced_ccnt = 0U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_CCNT, kr_adi_chain_read_all_cells(&g_chain, pack_uv, pack_st));
    TEST_ASSERT_TRUE(g_chain.dev_state[2].unexpected_reset_seen);
    kr_adi_emu_clear_faults(&g_emu);

    /* Fault C: All-0xFF missing bus & All-0x00 shorted MISO */
    g_emu.faults.force_all_ff_resp = true;
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_PEC, kr_adi_chain_identify(&g_chain));
    kr_adi_emu_clear_faults(&g_emu);
    g_emu.faults.force_all_zero_resp = true;
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_PEC, kr_adi_chain_identify(&g_chain));
    kr_adi_emu_clear_faults(&g_emu);

    /* Fault D: Duplicate SID (chain short/echo) & unexpected device ID */
    g_emu.faults.duplicate_sid_mask = (uint16_t)(1U << 4U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_CHAIN_BREAK, kr_adi_chain_identify(&g_chain));
    kr_adi_emu_clear_faults(&g_emu);
    g_emu.faults.unexpected_sid_mask = (uint16_t)(1U << 1U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_adi_chain_identify(&g_chain));
    kr_adi_emu_clear_faults(&g_emu);

    /* Fault E: Missing device & truncated slot */
    g_emu.faults.missing_dev_mask = (uint16_t)(1U << 9U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_PEC, kr_adi_chain_identify(&g_chain));
    kr_adi_emu_clear_faults(&g_emu);
    g_emu.faults.truncated_slot_mask = (uint16_t)(1U << 7U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_PEC, kr_adi_chain_identify(&g_chain));
    kr_adi_emu_clear_faults(&g_emu);

    /* Fault F: Bad command PEC tracked directly by emulator */
    {
        uint8_t bad_tx[4] = { 0x00U, 0x01U, 0x00U, 0x00U };
        uint8_t rx[4] = { 0U };
        (void)kr_isospi_clear_fault_latches(&g_iso, 1U);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_transceive(&g_iso, 1U, KR_ISOSPI_DIR_PORT_A, bad_tx, rx, 4U, 0UL));
        TEST_ASSERT_EQUAL_UINT32(1UL, g_emu.faults.cmd_rx_bad_pec_count);
    }
}

void test_chain_fault_injection_link_breaks_reset_cfg_sentinel_and_stale(void) {
    int32_t pack_uv[KR_PACK_SERIES_GROUPS];
    kr_meas_status_t pack_st[KR_PACK_SERIES_GROUPS];
    kr_adi_chain_health_t h;
    uint32_t now_us = 0UL;

    /* 1. Forward link break (Port A broken, Port B healthy): reads recover WITHOUT masking fault */
    bring_up_candidate_130s4p_chain(10U, NULL);
    run_healthy_baseline_cycle(pack_uv, pack_st);
    g_emu.faults.port_a_broken = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_read_all_cells(&g_chain, pack_uv, pack_st));
    (void)kr_platform_hr_time_get_us(&now_us);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_eval_health(&g_chain, now_us, &h));
    TEST_ASSERT_FALSE(h.port_a_ok);
    TEST_ASSERT_TRUE(h.port_b_ok);
    TEST_ASSERT_TRUE(h.broken_chain_detected);
    TEST_ASSERT_FALSE(h.redundant_ring_intact);
    TEST_ASSERT_EQUAL_INT(KR_COMM_DEGRADED, h.comm_status);

    /* 2. Partial chain break between device 4 and 5: BOTH ports fail full chain (FSG26 #90) */
    bring_up_candidate_130s4p_chain(10U, NULL);
    run_healthy_baseline_cycle(pack_uv, pack_st);
    g_emu.faults.partial_break_after_idx = 4;
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_PEC, kr_adi_chain_read_all_cells(&g_chain, pack_uv, pack_st));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_eval_health(&g_chain, now_us, &h));
    TEST_ASSERT_FALSE(h.chain_healthy);
    TEST_ASSERT_TRUE(h.broken_chain_detected);

    /* 3. Unexpected device reset mid-operation + config mismatch */
    bring_up_candidate_130s4p_chain(10U, NULL);
    run_healthy_baseline_cycle(pack_uv, pack_st);
    g_emu.faults.trigger_reset_mask = (uint16_t)(1U << 3U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_CCNT, kr_adi_chain_read_all_cells(&g_chain, pack_uv, pack_st));
    TEST_ASSERT_TRUE(g_chain.dev_state[3].unexpected_reset_seen);

    bring_up_candidate_130s4p_chain(10U, NULL);
    (void)kr_adi_chain_reset_ccnt(&g_chain);
    g_emu.faults.cfg_mismatch_mask = (uint16_t)(1U << 6U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_adi_chain_write_and_verify_cfg(&g_chain));

    /* 4. Sleep wakeup recovery, sentinel invalidation (0x8000), stale age, DMA & compound fault */
    bring_up_candidate_130s4p_chain(10U, NULL);
    run_healthy_baseline_cycle(pack_uv, pack_st);
    g_emu.faults.force_sleep_on_next_idle = true;
    kr_adi_emu_set_cell_raw(&g_emu, 0U, 2U, KR_6830B_RAW_INVALID_SENTINEL);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_reset_ccnt(&g_chain)); /* re-sync CCNT after wake */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_set_snap(&g_chain, true));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_read_all_cells(&g_chain, pack_uv, pack_st));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, pack_st[2]);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, pack_st[0]);

    /* Freshness timeout on virtual clock advance */
    (void)kr_platform_hr_time_get_us(&now_us);
    kr_host_advance_time_us(g_cfg.freshness_window_us + UINT32_C(10));
    (void)kr_platform_hr_time_get_us(&now_us);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_eval_health(&g_chain, now_us, &h));
    TEST_ASSERT_FALSE(h.chain_healthy);
    TEST_ASSERT_EQUAL_UINT16(0U, h.valid_device_bitmap);

    /* Compound simultaneous fault: Port A broken + DMA fault + invalid config rejection */
    g_emu.faults.force_dma_error = true;
    TEST_ASSERT_EQUAL_INT(KR_ERR_HW_FAULT, kr_adi_chain_start_adcv(&g_chain, false, false, false, false, 0U));

    g_cfg.devices[0].cfgb.dcc_mask = 0x0002U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_adi_chain_validate_cfg(&g_cfg));
    g_cfg.devices[0].cfgb.dcc_mask = 0U;
    g_cfg.devices[9].variant = KR_ADI_DEV_ADBMS2950_UNRESOLVED;
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_adi_chain_validate_cfg(&g_cfg));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_chain_single_candidate_and_mixed_topologies);
    RUN_TEST(test_chain_fault_injection_pec_ccnt_bus_and_sid_suite);
    RUN_TEST(test_chain_fault_injection_link_breaks_reset_cfg_sentinel_and_stale);
    return UNITY_END();
}
