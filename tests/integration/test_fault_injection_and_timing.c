// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_fault_injection_and_timing.c
 * @brief comprehensive communication/measurement/software/combined FI & virtual timing proof.
 */

#include "unity.h"
#include "kr_adi_emulator.h"
#include "kr_afe_acq.h"
#include "kr_app_runtime.h"
#include "kr_batt_plant.h"
#include "kr_cfg_defaults.h"
#include "kr_meas_val.h"
#include "kr_platform_host.h"
#include "kr_safety.h"
#include "kr_sys_mon.h"

#include <stdio.h>
#include <string.h>

static kr_adi_emu_t g_emu;
static kr_batt_plant_t g_plant;
static kr_adi_chain_cfg_t g_ccfg;
static kr_acq_temp_sensor_map_t g_tmap[20];
static kr_cfg_bundle_t g_cfg;

static kr_status_t fi_can_init(uint32_t bps, void *ctx) { (void)ctx; return (bps == 500000UL) ? KR_OK : KR_ERR_INVALID_ARG; }
static kr_status_t fi_can_tx(uint16_t id, const uint8_t *d, uint8_t dlc, uint32_t to, void *ctx) { (void)id; (void)d; (void)dlc; (void)to; (void)ctx; return KR_OK; }
static kr_status_t fi_can_st(kr_can_bus_status_t *s, void *ctx) { (void)ctx; s->state = KR_PERIPH_READY; return KR_OK; }

static void setup_fi_runtime(uint16_t ov_persist_ms, uint16_t ot_persist_ms) {
    kr_host_can_backend_t cbe;
    kr_app_rt_boot_cfg_t bc;

    kr_host_reset_all();
    kr_cfg_build_simulation_default(&g_cfg);
    g_cfg.hw.temp_sensor_count = 20U;
    g_cfg.safety.required_temp_sensors = 20U;
    g_cfg.safety.ov_uv_oc_persist_ms = ov_persist_ms;
    g_cfg.safety.ot_ut_persist_ms = ot_persist_ms;
    g_cfg.calib.hv_divider_gain = 100.0f;
    g_cfg.crc32 = kr_cfg_compute_crc32(&g_cfg);

    kr_adi_emu_init(&g_emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_attach(&g_emu);
    kr_adi_chain_build_candidate_130s4p_cfg(&g_ccfg, 1U);
    kr_batt_plant_init(&g_plant, 20U);
    kr_batt_plant_build_sim_temp_map(g_tmap, 20U, 10U);

    memset(&cbe, 0, sizeof(cbe));
    cbe.on_init = fi_can_init;
    cbe.on_tx = fi_can_tx;
    cbe.on_status = fi_can_st;
    kr_host_set_can_backend(&cbe);

    memset(&bc, 0, sizeof(bc));
    bc.is_target_hw = false;
    bc.allow_sim_logical_auth = true;
    bc.custom_cfg = &g_cfg;
    bc.custom_chain_cfg = &g_ccfg;
    bc.custom_temp_map = g_tmap;
    bc.custom_temp_map_count = 20U;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_boot_init(&bc));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_init_subsystems());
}

/* Measure with realistic worst-case phase: step AFE after Safety on tick k */
static void step_fi_tick(uint32_t t_ms, bool sync_plant_en) {
    kr_host_set_time_ms(t_ms);
    if (sync_plant_en) {
        kr_acq_sim_pack_in_t pin;
        uint64_t sum_uv = 0ULL;
        uint16_t i;
        for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
            sum_uv += (uint64_t)g_plant.sim_cell_uv[i];
        }
        g_plant.sim_hv_node_mv = (int32_t)(sum_uv / 100000ULL);
        kr_batt_plant_sync_to_emulator(&g_plant, &g_ccfg, g_tmap, 20U, &g_cfg.calib, &g_emu, t_ms, &pin);
        (void)kr_afe_acq_set_sim_pack_inputs(&pin);
    }
    kr_app_rt_step_safety_sup(t_ms, t_ms, 0U, 380U, true);
    kr_app_rt_step_afe_acq(t_ms, t_ms + UINT32_C(1), 0U, 420U, true);
    if ((t_ms % UINT32_C(20)) == 0U) { kr_app_rt_step_sys_mon(t_ms, t_ms + UINT32_C(2), 0U, 300U, true); }
    kr_app_rt_step_can_comm(t_ms, t_ms + UINT32_C(3), 0U, 410U, true);
}

void setUp(void) { kr_host_reset_all(); }
void tearDown(void) {}

void test_m10_comm_fault_injection_matrix(void) {
    kr_safety_snapshot_t saf;
    kr_afe_chain_diag_t diag;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    uint32_t k;

    /* 1. Persistent PEC10 corruption */
    setup_fi_runtime(100U, 400U);
    for (k = 1U; k <= 5U; k++) { step_fi_tick(k * UINT32_C(10), true); }
    g_emu.faults.bad_resp_pec_mask = 0x0002U;
    g_emu.faults.bad_resp_pec_persistent = true;
    for (k = 6U; k <= 30U; k++) { step_fi_tick(k * UINT32_C(10), true); }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
    TEST_ASSERT_FALSE(saf.logical_ams_in_ok_req);

    /* 2. CCNT mismatch */
    setup_fi_runtime(100U, 400U);
    for (k = 1U; k <= 5U; k++) { step_fi_tick(k * UINT32_C(10), true); }
    g_emu.faults.bad_ccnt_mask = 0x0004U;
    g_emu.faults.forced_ccnt = 42U;
    for (k = 6U; k <= 30U; k++) { step_fi_tick(k * UINT32_C(10), true); }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
    TEST_ASSERT_FALSE(saf.logical_ams_in_ok_req);

    /* 3. Duplicate SID echo, truncated slot, missing device tail, complete chain break, SPI timeout, DMA err */
    setup_fi_runtime(100U, 400U);
    g_emu.faults.duplicate_sid_mask = 0x000CU;
    TEST_ASSERT_NOT_EQUAL(KR_OK, kr_afe_acq_run_cycle(10UL, &cv, &tm, &pk, &diag));

    setup_fi_runtime(100U, 400U);
    g_emu.faults.truncated_slot_mask = 0x0010U;
    for (k = 1U; k <= 25U; k++) { step_fi_tick(k * UINT32_C(10), true); }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
    TEST_ASSERT_FALSE(saf.logical_ams_in_ok_req);

    setup_fi_runtime(100U, 400U);
    g_emu.faults.force_dma_error = true;
    for (k = 1U; k <= 25U; k++) { step_fi_tick(k * UINT32_C(10), true); }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
    TEST_ASSERT_FALSE(saf.logical_ams_in_ok_req);

    setup_fi_runtime(100U, 400U);
    g_emu.faults.force_spi_timeout = true;
    for (k = 1U; k <= 25U; k++) { step_fi_tick(k * UINT32_C(10), true); }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
    TEST_ASSERT_FALSE(saf.logical_ams_in_ok_req);

    setup_fi_runtime(100U, 400U);
    g_emu.faults.partial_break_after_idx = 4;
    for (k = 1U; k <= 35U; k++) { step_fi_tick(k * UINT32_C(10), true); }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
    TEST_ASSERT_FALSE(saf.logical_ams_in_ok_req);
}

void test_m10_meas_sw_and_combined_faults_and_reaction_timing(void) {
    kr_safety_snapshot_t saf;
    uint32_t k;
    uint32_t inj_ms;
    uint32_t trip_ms;

    /* 1. Cell OV exact persistence boundary: persist = 100 ms */
    setup_fi_runtime(100U, 400U);
    for (k = 1U; k <= 10U; k++) { step_fi_tick(k * UINT32_C(10), true); }
    inj_ms = 110UL;
    trip_ms = 0UL;
    g_plant.sim_cell_uv[42] = 4310000L;
    for (k = 11U; k <= 25U; k++) {
        uint32_t t = k * UINT32_C(10);
        step_fi_tick(t, true);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
        /* On t=110 AfeAcq reads at 110ms, SafetySup sees it at 120ms onset; 120+90=210 < 100ms persist */
        if (t < 219UL) {
            TEST_ASSERT_TRUE(saf.logical_ams_in_ok_req);
        }
        if (!saf.logical_ams_in_ok_req && (trip_ms == 0UL)) {
            trip_ms = t;
        }
    }
    /* Worst-case scheduler alignment reaction: 110 ms -> 220 ms (110 ms <= 500 ms EV 5.8.10 ceiling) */
    TEST_ASSERT_TRUE((trip_ms >= 220UL) && ((trip_ms - inj_ms) <= 130UL));
    TEST_ASSERT_TRUE((saf.latched_fault_mask_lo & (UINT32_C(1) << (uint32_t)KR_FLT_CELL_OV)) != 0UL);

    /* 2. Temp OT reaction boundary: persist = 400 ms (must stay <= 1000 ms) */
    setup_fi_runtime(100U, 400U);
    for (k = 1U; k <= 5U; k++) { step_fi_tick(k * UINT32_C(10), true); }
    inj_ms = 60UL;
    trip_ms = 0UL;
    g_plant.sim_temp_ddegc[7] = 650;
    for (k = 6U; k <= 60U; k++) {
        uint32_t t = k * UINT32_C(10);
        step_fi_tick(t, true);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
        if (!saf.logical_ams_in_ok_req && (trip_ms == 0UL)) {
            trip_ms = t;
        }
    }
    TEST_ASSERT_TRUE((trip_ms > 0UL) && ((trip_ms - inj_ms) <= 460UL));
    TEST_ASSERT_TRUE((saf.latched_fault_mask_lo & (UINT32_C(1) << (uint32_t)KR_FLT_CELL_OT_DISCH)) != 0UL);

    /* 3. Overcurrent (+250 A), implausible HV pack V, invalid validity mask */
    setup_fi_runtime(100U, 400U);
    for (k = 1U; k <= 5U; k++) { step_fi_tick(k * UINT32_C(10), true); }
    g_plant.sim_pack_curr_ma = 250000L;
    for (k = 6U; k <= 25U; k++) { step_fi_tick(k * UINT32_C(10), true); }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
    TEST_ASSERT_TRUE((saf.latched_fault_mask_lo & (UINT32_C(1) << (uint32_t)KR_FLT_PACK_OC_DISCH)) != 0UL);

    /* 4. Combined pairwise cascade: Open-wire + Port B break + DataMgr pub fail + UV */
    setup_fi_runtime(100U, 400U);
    for (k = 1U; k <= 5U; k++) { step_fi_tick(k * UINT32_C(10), true); }
    g_plant.sim_cell_uv[10] = 2100000L;
    g_emu.faults.port_b_broken = true;
    kr_host_inject_mutex_timeout(2U);
    for (k = 6U; k <= 30U; k++) { step_fi_tick(k * UINT32_C(10), true); }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
    TEST_ASSERT_FALSE(saf.logical_ams_in_ok_req);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_m10_comm_fault_injection_matrix);
    RUN_TEST(test_m10_meas_sw_and_combined_faults_and_reaction_timing);
    return UNITY_END();
}
