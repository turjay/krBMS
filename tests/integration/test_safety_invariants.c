// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_safety_invariants.c
 * @brief executable verification of all 15 safety invariants & kr_app_runtime branch closure.
 */

#include "unity.h"
#include "kr_adi_emulator.h"
#include "kr_afe_acq.h"
#include "kr_app_runtime.h"
#include "kr_balancing.h"
#include "kr_batt_plant.h"
#include "kr_cfg.h"
#include "kr_cfg_defaults.h"
#include "kr_diag_log.h"
#include "kr_platform_host.h"
#include "kr_safety.h"
#include "kr_soa.h"
#include "kr_sys_mon.h"

#include <string.h>

static bool g_inv_can_bus_off;
static bool g_inv_can_init_fail;

static kr_status_t inv_can_init(uint32_t bps, void *ctx) {
    (void)ctx;
    if (g_inv_can_init_fail) {
        return KR_ERR_HW_FAULT;
    }
    return (bps == 500000UL) ? KR_OK : KR_ERR_INVALID_ARG;
}
static kr_status_t inv_can_tx(uint16_t id, const uint8_t *d, uint8_t dlc, uint32_t to, void *ctx) {
    (void)id; (void)d; (void)dlc; (void)to; (void)ctx;
    return KR_OK;
}
static kr_status_t inv_can_st(kr_can_bus_status_t *st_out, void *ctx) {
    (void)ctx;
    st_out->state = g_inv_can_bus_off ? KR_PERIPH_FAULT : KR_PERIPH_READY;
    st_out->bus_off = g_inv_can_bus_off;
    return KR_OK;
}

static kr_adi_emu_t g_emu;
static kr_batt_plant_t g_plant;
static kr_adi_chain_cfg_t g_ccfg;
static kr_acq_temp_sensor_map_t g_tmap[20];
static kr_cfg_bundle_t g_cfg;

static void boot_sim(bool allow_auth) {
    kr_host_can_backend_t cbe;
    kr_app_rt_boot_cfg_t bcfg;

    kr_host_reset_all();
    g_inv_can_bus_off = false;
    g_inv_can_init_fail = false;

    kr_cfg_build_simulation_default(&g_cfg);
    g_cfg.hw.temp_sensor_count = 20U;
    g_cfg.safety.required_temp_sensors = 20U;
    g_cfg.calib.hv_divider_gain = 100.0f;
    g_cfg.crc32 = kr_cfg_compute_crc32(&g_cfg);

    kr_adi_emu_init(&g_emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_attach(&g_emu);
    kr_adi_chain_build_candidate_130s4p_cfg(&g_ccfg, 1U);
    kr_batt_plant_init(&g_plant, 20U);
    kr_batt_plant_build_sim_temp_map(g_tmap, 20U, 10U);

    memset(&cbe, 0, sizeof(cbe));
    cbe.on_init = inv_can_init;
    cbe.on_tx = inv_can_tx;
    cbe.on_status = inv_can_st;
    kr_host_set_can_backend(&cbe);

    memset(&bcfg, 0, sizeof(bcfg));
    bcfg.is_target_hw = false;
    bcfg.allow_sim_logical_auth = allow_auth;
    bcfg.custom_cfg = &g_cfg;
    bcfg.custom_chain_cfg = &g_ccfg;
    bcfg.custom_temp_map = g_tmap;
    bcfg.custom_temp_map_count = 20U;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_boot_init(&bcfg));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_init_subsystems());
}

static void step_all(uint32_t t_ms, bool sync_p) {
    kr_host_set_time_ms(t_ms);
    if (sync_p) {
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
    if ((t_ms % UINT32_C(20)) == 0U) {
        kr_app_rt_step_sys_mon(t_ms, t_ms + UINT32_C(2), 0U, 300U, true);
    }
    kr_app_rt_step_can_comm(t_ms, t_ms + UINT32_C(3), 0U, 410U, true);
    if ((t_ms % UINT32_C(100)) == 0U) {
        kr_app_rt_step_app_est(t_ms, t_ms + UINT32_C(4), 0U, 520U, true);
    }
    if ((t_ms % UINT32_C(200)) == 0U) {
        kr_app_rt_step_diag_log(t_ms, t_ms + UINT32_C(5), 0U, 300U, true);
    }
}

void setUp(void) {
    kr_host_reset_all();
}

void tearDown(void) {}

void test_m10_invariants_1_to_5_target_auth_stale_and_comm_recovery(void) {
    kr_cfg_bundle_t tcfg;
    bool allow_phys = true;
    kr_app_rt_boot_cfg_t bc;
    kr_app_rt_state_t st;
    kr_safety_snapshot_t saf;
    uint32_t k;

    /* Inv 1 & 2: Target config & verified/unverified/sim cannot gain physical output auth cleanly unless verified */
    kr_cfg_build_target_unverified_default(&tcfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_cfg_validate_for_target(&tcfg, true, &allow_phys));
    TEST_ASSERT_FALSE(allow_phys);

    tcfg.hw.origin = KR_CFG_ORIGIN_TARGET_HW_VERIFIED;
    tcfg.calib.calibrated = true;
    tcfg.calib.temp_method = KR_TEMP_CONV_BETA;
    tcfg.calib.ntc_r25_ohm = 10000UL;
    tcfg.calib.ntc_pullup_rp_ohm = 10000UL;
    tcfg.calib.hv_divider_gain = 100.0f;
    tcfg.calib.shunt_resistance_uohm = 500UL;
    tcfg.safety.limits_verified_for_target_hw = true;
    tcfg.safety.limits_source_synthetic = false;
    tcfg.safety.required_temp_sensors = 20U;
    tcfg.hw.temp_monitored_cell_count = 156U;
    tcfg.hw.sdc_hw_buffer_verified = true;
    tcfg.crc32 = kr_cfg_compute_crc32(&tcfg);

    /* Even if custom target cfg asserts allow_phys=true, /runtime rejects physical outputs */
    memset(&bc, 0, sizeof(bc));
    bc.is_target_hw = true;
    bc.custom_cfg = &tcfg;
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_app_rt_boot_init(&bc));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_get_state(&st));
    TEST_ASSERT_FALSE(st.allow_physical_outputs);

    /* Sim config on target is rejected with KR_ERR_NOT_AUTHORIZED */
    kr_cfg_build_simulation_default(&tcfg);
    bc.custom_cfg = &tcfg;
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_app_rt_boot_init(&bc));

    /* Inv 3 & 4: Stale mandatory data cannot preserve authorization & fault drops AMS permission */
    boot_sim(true);
    for (k = 1U; k <= 10U; k++) {
        step_all(k * UINT32_C(10), true);
    }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
    TEST_ASSERT_TRUE(saf.logical_ams_in_ok_req);
    {
        kr_sdc_if_state_t sdc_st;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sdc_if_get_state(&sdc_st));
        TEST_ASSERT_TRUE(sdc_st.logical_ams_in_ok_req);
    }

    /* Freeze acquisition -> stale meas must revoke AMS permission */
    for (k = 11U; k <= 35U; k++) {
        kr_host_set_time_ms(k * UINT32_C(10));
        kr_app_rt_step_safety_sup(k * UINT32_C(10), k * UINT32_C(10), 0U, 380U, true);
    }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
    TEST_ASSERT_FALSE(saf.logical_ams_in_ok_req);

    /* Inv 5: Communication recovery (Port A broken then repaired) cannot conceal latched fault */
    boot_sim(true);
    for (k = 1U; k <= 10U; k++) {
        step_all(k * UINT32_C(10), true);
    }
    g_emu.faults.port_a_broken = true;
    for (k = 11U; k <= 45U; k++) {
        step_all(k * UINT32_C(10), true);
    }
    g_emu.faults.port_a_broken = false;
    for (k = 46U; k <= 60U; k++) {
        step_all(k * UINT32_C(10), true);
    }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
    TEST_ASSERT_FALSE(saf.logical_ams_in_ok_req);
    TEST_ASSERT_TRUE((saf.latched_fault_mask_lo & (UINT32_C(1) << (uint32_t)KR_FLT_ISOSPI_CHAIN_BREAK)) != 0UL);
}

void test_m10_invariants_6_to_15_cascade_can_bal_afe_diag_and_wdg(void) {
    kr_safety_snapshot_t saf;
    kr_can_frame_t rx;
    kr_bal_afe_req_t malicious_req;
    kr_bal_afe_fb_t fb;
    kr_sys_mon_summary_t sum;
    kr_diag_log_stats_t dstats;
    uint32_t k;
    bool wdg_serviced = false;

    /* Inv 6, 7, 8: Estimator fail + CAN bus-off + Inspector/RX fault clear injection cannot bypass safety */
    boot_sim(true);
    for (k = 1U; k <= 10U; k++) {
        step_all(k * UINT32_C(10), true);
    }
    g_inv_can_bus_off = true;
    memset(&rx, 0, sizeof(rx));
    rx.std_id = 0x700U;
    rx.dlc = 8U;
    (void)kr_can_submit_rx_frame(&rx);

    /* Inject OV simultaneously with CAN bus-off and failed diag enqueue */
    g_plant.sim_cell_uv[3] = 4310000L;
    for (k = 11U; k <= 30U; k++) {
        step_all(k * UINT32_C(10), true);
    }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
    TEST_ASSERT_FALSE(saf.logical_ams_in_ok_req);
    TEST_ASSERT_EQUAL_UINT8(7U, saf.bms_state);

    /* Inv 9 & 10: Bal requests cannot bypass HW auth & observed vs requested remain distinct */
    TEST_ASSERT_FALSE(kr_bal_hw_authorized());
    memset(&malicious_req, 0, sizeof(malicious_req));
    malicious_req.valid = true;
    malicious_req.safety_ok_at_gen = true;
    malicious_req.cfg_crc32 = g_cfg.crc32;
    malicious_req.expiry_ms = 5000UL;
    malicious_req.req_sg_mask[0] = 0xFFUL;
    malicious_req.dev_dcc_mask[0] = 0x00FFU;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_process_bal_req(310UL, false, &malicious_req, &fb));
    TEST_ASSERT_TRUE(fb.req_rejected);
    TEST_ASSERT_EQUAL_UINT32(0UL, fb.obs_sg_mask[0]);
    TEST_ASSERT_EQUAL_UINT16(0U, fb.obs_dev_dcc_mask[0]);

    /* Inv 11: AFE reset during run cannot silently restore unsafe unverified config */
    g_emu.faults.trigger_reset_mask = 0x0001U;
    g_emu.faults.cfg_mismatch_mask = 0x0001U;
    for (k = 31U; k <= 50U; k++) {
        step_all(k * UINT32_C(10), true);
    }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety(&saf, 1UL));
    TEST_ASSERT_FALSE(saf.logical_ams_in_ok_req);

    /* Inv 12, 13, 14, 15: WDG distinguishes handled battery fault from hang & diag failure cannot hide shutdown */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_get_summary(505UL, &sum));
    TEST_ASSERT_TRUE(sum.controlled_shutdown_active);
    TEST_ASSERT_TRUE(sum.wdg_kick_permitted);
    /* Stall SafetySup -> expired token blocks WDG */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_get_summary(900UL, &sum));
    TEST_ASSERT_FALSE(sum.wdg_kick_permitted);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_sys_mon_service_watchdog_if_permitted(900UL, &wdg_serviced));
    TEST_ASSERT_FALSE(wdg_serviced);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_diag_log_get_stats(&dstats));
    TEST_ASSERT_EQUAL_INT(KR_DIAG_NVM_UNAVAILABLE, dstats.nvm_storage_status);
}

void test_m10_runtime_branch_closure_and_target_wdg_no_reset_loop(void) {
    kr_app_rt_boot_cfg_t bc;
    kr_app_rt_state_t st;
    kr_sys_mon_summary_t sum;
    bool wdg_serviced = false;
    const kr_cfg_bundle_t *pcfg;

    /* Exercise permanently unavailable target peripherals: NO spurious WDG reset loop */
    kr_host_reset_all();
    kr_host_set_wdg_hw_supported(false);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_boot_init(NULL));
    (void)kr_app_rt_init_subsystems();
    pcfg = kr_app_rt_get_active_cfg();
    TEST_ASSERT_NOT_NULL(pcfg);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)KR_CFG_ORIGIN_TARGET_HW_UNVERIFIED, (uint8_t)pcfg->hw.origin);

    for (uint32_t k = 1U; k <= 115U; k++) {
        uint32_t t = k * UINT32_C(10);
        kr_host_set_time_ms(t);
        kr_app_rt_step_safety_sup(t, t, 0U, 350U, false);
        kr_app_rt_step_afe_acq(t, t + UINT32_C(1), 0U, 360U, false);
        kr_app_rt_step_sys_mon(t, t + UINT32_C(2), 0U, 300U, false);
        kr_app_rt_step_can_comm(t, t + UINT32_C(3), 0U, 340U, false);
        kr_app_rt_step_app_est(t, t + UINT32_C(4), 0U, 400U, false);
        kr_app_rt_step_diag_log(t, t + UINT32_C(5), 0U, 300U, false);
    }

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_get_summary(1155UL, &sum));
    TEST_ASSERT_FALSE(sum.all_mandatory_subsys_ready);
    TEST_ASSERT_TRUE(sum.controlled_shutdown_active);
    TEST_ASSERT_TRUE(sum.wdg_kick_permitted);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_sys_mon_service_watchdog_if_permitted(1155UL, &wdg_serviced));
    TEST_ASSERT_FALSE(wdg_serviced);

    /* Partial failure + all step hooks uninitialized / disabled paths */
    kr_host_reset_all();
    memset(&bc, 0, sizeof(bc));
    bc.is_target_hw = false;
    bc.inject_afe_init_fail = true;
    bc.inject_can_init_fail = true;
    bc.inject_est_init_fail = true;
    bc.inject_bal_init_fail = true;
    bc.self_test_fault_inject = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_boot_init(&bc));
    TEST_ASSERT_NOT_EQUAL(KR_OK, kr_app_rt_init_subsystems());
    kr_app_rt_step_afe_acq(10UL, 10UL, 0UL, 250U, true);
    kr_app_rt_step_can_comm(10UL, 11UL, 0UL, 250U, true);
    kr_app_rt_step_app_est(10UL, 12UL, 0UL, 250U, true);
    kr_app_rt_step_safety_sup(10UL, 13UL, 0UL, 250U, true);
    kr_app_rt_step_diag_log(10UL, 14UL, 0UL, 250U, true);
    kr_app_rt_step_sys_mon(10UL, 15UL, 0UL, 250U, true);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_get_state(&st));
    TEST_ASSERT_EQUAL_INT(KR_BOOT_FAULTED_UNAVAILABLE, st.boot_stage);
    TEST_ASSERT_FALSE(st.allow_physical_outputs);
}

void test_m10_mutation_closure_guards(void) {
    /* 1. Kill MUT-02: incomplete cell_v scan MUST keep cell_v_obs_valid == false */
    {
        kr_cfg_bundle_t scfg;
        kr_cell_v_snapshot_t cv;
        kr_soa_result_t soa;
        kr_cfg_build_simulation_default(&scfg);
        memset(&cv, 0, sizeof(cv));
        cv.acq_timestamp_ms = 100UL;
        cv.cfg_crc32 = scfg.crc32;
        cv.afe_comm_status = KR_COMM_OK;
        cv.overall_status = KR_MEAS_INVALID;
        cv.complete = false;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_soa_evaluate(100UL, &scfg, &cv, NULL, NULL, false, &soa));
        TEST_ASSERT_FALSE(soa.cell_v_obs_valid);
    }

    /* 2. Kill MUT-14: SDC software fault latch MUST block logical_ams_in_ok_req even if cfg valid */
    {
        kr_sdc_auth_state_t auth;
        kr_host_reset_all();
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sdc_if_init(true, false));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sdc_if_latch_sw_fault());
        (void)kr_sdc_if_set_request(true, &auth);
        TEST_ASSERT_FALSE(auth.logical_ams_in_ok_req);
    }

    /* 3. Kill MUT-15: per-IC balancing cap >= stops cleanly at max_concurrent_per_ic */
    {
        kr_bal_ext_cfg_t bext;
        kr_cell_v_snapshot_t bal_cv;
        kr_temp_snapshot_t bal_tm;
        kr_pack_snapshot_t bal_pk;
        kr_safety_snapshot_t bal_saf;
        kr_bal_snapshot_t bal_out;
        kr_bal_afe_req_t bal_req;
        kr_bal_safety_obs_t bal_obs;
        uint16_t m;

        kr_cfg_build_simulation_default(&g_cfg);
        memset(&bext, 0, sizeof(bext));
        bext.sys_cfg = &g_cfg;
        kr_bal_build_sim_default_cfg(&bext.bal_cfg);
        bext.bal_cfg.max_concurrent_per_ic = 2U;
        bext.bal_cfg.max_concurrent_pack = 10U;
        bext.bal_cfg.relax_dwell_ms = 0UL;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_init_ext(&bext));

        memset(&bal_cv, 0, sizeof(bal_cv));
        bal_cv.complete = true;
        bal_cv.overall_status = KR_MEAS_VALID;
        bal_cv.afe_comm_status = KR_COMM_OK;
        bal_cv.valid_count = KR_PACK_SERIES_GROUPS;
        bal_cv.acq_timestamp_ms = 100UL;
        bal_cv.cfg_crc32 = g_cfg.crc32;
        for (m = 0U; m < KR_PACK_SERIES_GROUPS; m++) {
            bal_cv.valid_bitmap[m >> 5U] |= (UINT32_C(1) << (m & 31U));
            bal_cv.cell_mv[m] = (m < 6U) ? 3900U : 3600U;
        }
        bal_cv.min_cell_mv = 3600U;
        bal_cv.max_cell_mv = 3900U;

        memset(&bal_tm, 0, sizeof(bal_tm));
        bal_tm.complete = true;
        bal_tm.overall_status = KR_MEAS_VALID;
        bal_tm.active_sensor_count = 20U;
        bal_tm.valid_count = 20U;
        bal_tm.min_temp_ddegc = 250;
        bal_tm.max_temp_ddegc = 250;
        bal_tm.acq_timestamp_ms = 100UL;

        memset(&bal_pk, 0, sizeof(bal_pk));
        bal_pk.curr_status = KR_MEAS_VALID;
        bal_pk.pack_curr_ma = 0L;
        bal_pk.acq_timestamp_ms = 100UL;

        memset(&bal_saf, 0, sizeof(bal_saf));
        bal_saf.bms_state = (uint8_t)KR_STATE_MONITORING;
        bal_saf.logical_ams_in_ok_req = true;

        TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(100UL, &bal_cv, &bal_tm, &bal_pk, &bal_saf,
                                                 NULL, &bal_out, &bal_req, &bal_obs));
        TEST_ASSERT_EQUAL_UINT16(2U, bal_out.active_channel_count);
    }

    /* 4. Kill MUT-18: kr_afe_acq_process_bal_req rejects when !sim_allow_emulated_bal even with safety_ok=true */
    {
        kr_acq_ext_cfg_t aext;
        kr_bal_afe_req_t req;
        kr_bal_afe_fb_t fb;

        kr_host_reset_all();
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());
        kr_adi_emu_init(&g_emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
        kr_adi_emu_attach(&g_emu);
        kr_adi_chain_build_candidate_130s4p_cfg(&g_ccfg, 1U);
        kr_batt_plant_build_sim_temp_map(g_tmap, 20U, 10U);
        kr_cfg_build_simulation_default(&g_cfg);

        memset(&aext, 0, sizeof(aext));
        aext.chain_cfg = &g_ccfg;
        aext.temp_map = g_tmap;
        aext.temp_map_count = 20U;
        aext.is_target_hw = false;
        aext.sim_allow_emulated_bal = false;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_init_ext(&g_cfg, &aext));

        memset(&req, 0, sizeof(req));
        req.valid = true;
        req.safety_ok_at_gen = true;
        req.cfg_crc32 = g_cfg.crc32;
        req.req_timestamp_ms = 100UL;
        req.expiry_ms = 5000UL;
        req.req_sg_mask[0] = 0xFFUL;
        req.dev_dcc_mask[0] = 0x00FFU;

        TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_process_bal_req(200UL, true, &req, &fb));
        TEST_ASSERT_TRUE(fb.req_rejected);
        TEST_ASSERT_EQUAL_UINT8(1U, fb.reject_reason);
    }
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_m10_invariants_1_to_5_target_auth_stale_and_comm_recovery);
    RUN_TEST(test_m10_invariants_6_to_15_cascade_can_bal_afe_diag_and_wdg);
    RUN_TEST(test_m10_runtime_branch_closure_and_target_wdg_no_reset_loop);
    RUN_TEST(test_m10_mutation_closure_guards);
    return UNITY_END();
}
