// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_afe_acq_pipeline.c
 * @brief End-to-end integration & fault propagation tests from Emulator -> Drivers -> Data Manager.
 */

#include "unity.h"
#include "kr_batt_plant.h"
#include "kr_cfg_defaults.h"
#include "kr_data_mgr.h"
#include "kr_hr_time.h"

#include <string.h>

static kr_adi_emu_t g_emu;
static kr_batt_plant_t g_plant;
static kr_cfg_bundle_t g_cfg;
static kr_adi_chain_cfg_t g_chain_cfg;
static kr_acq_temp_sensor_map_t g_tmap[20];
static kr_acq_ext_cfg_t g_ext;

static void init_sim_pipeline(bool with_s_adc) {
    kr_host_reset_all();
    (void)kr_platform_init();
    (void)kr_platform_hr_time_init();
    (void)kr_data_mgr_init();

    kr_cfg_build_simulation_default(&g_cfg);
    g_cfg.hw.temp_sensor_count = 20U;
    g_cfg.calib.hv_divider_gain = 100.0f;
    g_cfg.crc32 = kr_cfg_compute_crc32(&g_cfg);

    kr_adi_emu_init(&g_emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_attach(&g_emu);

    kr_adi_chain_build_candidate_130s4p_cfg(&g_chain_cfg, 1U);
    kr_batt_plant_init(&g_plant, 20U);
    kr_batt_plant_build_sim_temp_map(g_tmap, 20U, 10U);

    memset(&g_ext, 0, sizeof(g_ext));
    g_ext.chain_cfg = &g_chain_cfg;
    g_ext.temp_map = g_tmap;
    g_ext.temp_map_count = 20U;
    g_ext.use_redundant_s_adc = with_s_adc;
    g_ext.is_target_hw = false;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_init_ext(&g_cfg, &g_ext));
}

void setUp(void) {
}

void tearDown(void) {
    kr_host_set_spi_backend(NULL);
}

void test_acq_target_hw_unavailable_and_sim_origin_rejection(void) {
    kr_cfg_bundle_t target_cfg;
    kr_cfg_bundle_t sim_cfg;
    kr_afe_chain_diag_t diag;
    kr_cell_v_snapshot_t cv;
    bool ready = true;

    kr_host_reset_all();
    (void)kr_platform_init();
    (void)kr_data_mgr_init();

    /* Simulation config on target HW must be rejected (NOT_AUTHORIZED) */
    kr_cfg_build_simulation_default(&sim_cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_afe_acq_init(&sim_cfg));

    /* Unverified target config initializes into UNAVAILABLE because STM32 SPI gated */
    kr_cfg_build_target_unverified_default(&target_cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_afe_acq_init(&target_cfg));
    TEST_ASSERT_EQUAL_INT(KR_ACQ_STATE_UNAVAILABLE, kr_afe_acq_get_state(&ready));
    TEST_ASSERT_FALSE(ready);

    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_afe_acq_run_cycle(100U, &cv, NULL, NULL, &diag));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, cv.overall_status);
    TEST_ASSERT_FALSE(cv.complete);
}

void test_acq_full_healthy_130s4p_s_adc_temp_pack_and_dm_publish(void) {
    kr_acq_sim_pack_in_t pin;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_afe_chain_diag_t diag;
    kr_cell_v_snapshot_t dm_cv;
    kr_temp_snapshot_t dm_tm;
    kr_pack_snapshot_t dm_pk;

    init_sim_pipeline(true);
    kr_batt_plant_apply_profile(&g_plant, KR_PLANT_PROF_DISCHARGE);
    kr_batt_plant_sync_to_emulator(&g_plant, &g_chain_cfg, g_tmap, 20U, &g_cfg.calib,
                                   &g_emu, 100U, &pin);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_set_sim_pack_inputs(&pin));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_run_cycle(100U, &cv, &tm, &pk, &diag));
    TEST_ASSERT_TRUE(cv.complete);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, cv.overall_status);
    TEST_ASSERT_EQUAL_UINT32(474500UL, cv.pack_v_sum_mv);
    TEST_ASSERT_EQUAL_UINT32(94900UL, cv.seg_sum_mv[0]);

    TEST_ASSERT_TRUE(tm.complete);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, tm.overall_status);
    TEST_ASSERT_EQUAL_UINT16(20U, tm.valid_count);
    TEST_ASSERT_INT16_WITHIN(2, 250, tm.avg_temp_ddegc);

    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, pk.curr_status);
    TEST_ASSERT_EQUAL_INT32(125000L, pk.pack_curr_ma);
    TEST_ASSERT_TRUE(pk.pack_v_plausibility_ok);

    /* Verify clean Data Manager copy-out */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_cell_v(&dm_cv, 5U));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_temp(&dm_tm, 5U));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_pack(&dm_pk, 5U));
    TEST_ASSERT_EQUAL_UINT32(100U, dm_cv.acq_timestamp_ms);
    TEST_ASSERT_EQUAL_UINT32(474500UL, dm_pk.pack_v_sum_mv);
}

void test_acq_fault_propagation_open_wire_s_adc_break_and_pub_timeout(void) {
    kr_acq_sim_pack_in_t pin;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_afe_chain_diag_t diag;
    kr_acq_diag_obs_t obs;

    init_sim_pipeline(true);
    kr_batt_plant_sync_to_emulator(&g_plant, &g_chain_cfg, g_tmap, 20U, &g_cfg.calib,
                                   &g_emu, 200U, &pin);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_set_sim_pack_inputs(&pin));

    /* Inject: cell 12 S-ADC mismatch + cell 5 open wire (ADOW) + Port A broken + DataMgr timeout on CELL_V pub */
    g_emu.devs[0].s_cell_raw[12] += 300; /* +45 mV C vs S discrepancy > 20 mV */
    g_emu.devs[0].ow_pup_delta_raw[5] = 2000; /* +300 mV open wire delta */
    g_emu.faults.port_a_broken = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_trigger_open_wire());

    kr_host_inject_mutex_timeout(1U); /* Fail first DM publish */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_run_cycle(200U, &cv, &tm, &pk, &diag));

    /* Reversible fallback recovered 128 cells while preserving Port A fault, S-ADC mismatch, OW & pub fail! */
    TEST_ASSERT_FALSE(cv.complete);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, cv.overall_status);
    TEST_ASSERT_TRUE(diag.broken_chain_detected);
    TEST_ASSERT_FALSE(diag.port_a_ok);
    TEST_ASSERT_EQUAL_INT(KR_COMM_DEGRADED, diag.status);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_get_diag_obs(&obs));
    TEST_ASSERT_EQUAL_UINT32(1UL, obs.redundancy_mismatches);
    TEST_ASSERT_EQUAL_UINT32(1UL, obs.open_wire_count);
    TEST_ASSERT_EQUAL_UINT32(1UL, obs.pub_fail_count);
    TEST_ASSERT_TRUE(obs.port_a_fault_latched);

    /* Next cycle: PEC corruption + clock advance beyond freshness window -> failure & STALE */
    g_emu.faults.bad_resp_pec_mask = 0x0008U;
    g_emu.faults.bad_resp_pec_persistent = true;
    kr_host_set_time_ms(5000U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_PEC, kr_afe_acq_run_cycle(5000U, &cv, &tm, &pk, &diag));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_STALE, pk.curr_status);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_STALE, tm.overall_status);
    TEST_ASSERT_EQUAL_INT(KR_COMM_FAULT, diag.status);
    /* Exhaust retry budget -> KR_ACQ_STATE_DEGRADED */
    (void)kr_afe_acq_run_cycle(5010U, &cv, &tm, &pk, &diag);
    (void)kr_afe_acq_run_cycle(5020U, &cv, &tm, &pk, &diag);
    (void)kr_afe_acq_run_cycle(5030U, &cv, &tm, &pk, &diag);
    TEST_ASSERT_EQUAL_INT(KR_ACQ_STATE_DEGRADED, kr_afe_acq_get_state(NULL));
}

void test_acq_guard_paths_2950b_pack_mon_and_plausibility_mismatch(void) {
    kr_afe_chain_diag_t diag;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_acq_diag_obs_t obs;
    kr_adi_variant_t vars[11];
    kr_isospi_ctx_t ext_iso;
    kr_isospi_cfg_t ext_iso_cfg;
    kr_batt_plant_t p2950;
    kr_acq_sim_pack_in_t pin;
    uint8_t d;

    /* Invalid / uninit guards */
    kr_host_reset_all();
    (void)kr_platform_init();
    (void)kr_platform_hr_time_init();
    (void)kr_data_mgr_init();
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_afe_acq_init(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_afe_acq_run_cycle(0U, NULL, NULL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_afe_acq_run_cycle(0U, &cv, &tm, &pk, &diag));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_afe_acq_trigger_open_wire());
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_afe_acq_get_diag_obs(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_afe_acq_set_sim_pack_inputs(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_afe_acq_set_sim_pack_inputs(&pin));

    kr_cfg_build_simulation_default(&g_cfg);
    g_cfg.hw.pack_monitor_fitted = true;
    g_cfg.hw.curr_backend = KR_CURR_BACKEND_ADBMS2950;
    g_cfg.calib.hv_divider_gain = 100.0f;
    g_cfg.crc32 = 0xDEADBEEFUL;
    TEST_ASSERT_EQUAL_INT(KR_ERR_CFG_CRC, kr_afe_acq_init_ext(&g_cfg, NULL));

    /* Test unresolved 0x2950U variant gating branch in project_cfg_afe_map_to_chain */
    memset(&g_ext, 0, sizeof(g_ext));
    g_ext.is_target_hw = false;
    g_cfg.hw.pack_monitor_variant_id = 0x2950U;
    g_cfg.crc32 = kr_cfg_compute_crc32(&g_cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_afe_acq_init_ext(&g_cfg, &g_ext));

    g_cfg.hw.pack_monitor_variant_id = 0x2951U;
    g_cfg.calib.shunt_resistance_uohm = 100UL;
    g_cfg.crc32 = kr_cfg_compute_crc32(&g_cfg);
    for (d = 0U; d < 10U; d++) {
        vars[d] = KR_ADI_DEV_ADBMS6830B;
    }
    vars[10] = KR_ADI_DEV_ADBMS2950B_CANDIDATE;
    kr_adi_emu_init(&g_emu, 11U, vars, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_attach(&g_emu);

    kr_batt_plant_init(&p2950, 20U);
    kr_batt_plant_apply_profile(&p2950, KR_PLANT_PROF_PACK_V_DISAGREE);
    kr_adi_chain_build_candidate_130s4p_cfg(&g_chain_cfg, 1U);
    kr_batt_plant_sync_to_emulator(&p2950, &g_chain_cfg, g_tmap, 20U, &g_cfg.calib, &g_emu, 100U, &pin);
    /* Populate ADBMS2950B emulator readings: 10000 uV (100 A @ 100 uOhm), VB1 = 30000 (3000 mV divider -> 300,000 mV vs 474,500 mV sum) */
    g_emu.devs[10].i1_2950_raw = 10000L;
    g_emu.devs[10].vb1_2950_raw = 30000;

    /* Test ext.isospi_cfg and temp_map edge cases (inactive + mux_present + overflow map count) */
    kr_isospi_get_default_cfg(&ext_iso_cfg, 1U);
    kr_batt_plant_build_sim_temp_map(g_tmap, 20U, 10U);
    g_tmap[1].active = false;
    g_tmap[2].mux_present = true;
    memset(&g_ext, 0, sizeof(g_ext));
    g_ext.isospi_cfg = &ext_iso_cfg;
    g_ext.temp_map = g_tmap;
    g_ext.temp_map_count = KR_MAX_TEMP_SENSORS + 1U;
    g_ext.is_target_hw = false;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_afe_acq_init_ext(&g_cfg, &g_ext));

    g_ext.temp_map_count = 20U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_init_ext(&g_cfg, &g_ext));
    /* Target/ext.isospi_cfg uses project_cfg_afe_map_to_chain -> 11 devices incl 2950B */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_run_cycle(100U, &cv, &tm, &pk, &diag));
    TEST_ASSERT_TRUE(cv.complete);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, pk.curr_status);
    TEST_ASSERT_EQUAL_INT32(100000L, pk.pack_curr_ma);
    TEST_ASSERT_FALSE(pk.pack_v_plausibility_ok);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_get_diag_obs(&obs));
    TEST_ASSERT_EQUAL_UINT32(1UL, obs.pack_plaus_fail_count);

    /* External pre-initialized isospi handle & zero-map valid test */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_init(&ext_iso, &ext_iso_cfg));
    g_ext.isospi = &ext_iso;
    g_ext.temp_map = NULL;
    g_ext.temp_map_count = 0U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_init_ext(&g_cfg, &g_ext));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_run_cycle(110U, &cv, &tm, &pk, &diag));
}

void test_acq_remaining_branches_and_diag_coverage(void) {
    kr_acq_sim_pack_in_t pin;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_afe_chain_diag_t diag;
    kr_acq_diag_obs_t obs;
    uint32_t step;

    /* 1. Target sim-input rejection check */
    kr_host_reset_all();
    (void)kr_platform_init();
    kr_cfg_build_target_unverified_default(&g_cfg);
    (void)kr_afe_acq_init(&g_cfg);
    memset(&pin, 0, sizeof(pin));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_afe_acq_set_sim_pack_inputs(&pin));

    /* 2. Init WITHOUT Data Manager + custom tolerances + bad sensor map + OW phase 5 */
    kr_host_reset_all();
    (void)kr_platform_init();
    (void)kr_platform_hr_time_init();
    kr_cfg_build_simulation_default(&g_cfg);
    g_cfg.hw.temp_sensor_count = 20U;
    g_cfg.calib.hv_divider_gain = 0.0f; /* Cover missing HV divider branch on sim pack */
    g_cfg.crc32 = kr_cfg_compute_crc32(&g_cfg);

    kr_adi_emu_init(&g_emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_attach(&g_emu);
    kr_adi_chain_build_candidate_130s4p_cfg(&g_chain_cfg, 1U);
    kr_batt_plant_init(&g_plant, 20U);
    kr_batt_plant_build_sim_temp_map(g_tmap, 20U, 10U);
    g_tmap[3].dev_idx = 20U; /* out of bounds dev_idx */
    g_tmap[4].aux_ch = 15U; /* out of bounds aux_ch */

    memset(&g_ext, 0, sizeof(g_ext));
    g_ext.chain_cfg = &g_chain_cfg;
    g_ext.temp_map = g_tmap;
    g_ext.temp_map_count = 20U;
    g_ext.use_redundant_s_adc = true;
    g_ext.redundancy_max_delta_uv = 5000L;
    g_ext.open_wire_delta_uv = 50000L;
    g_ext.pack_v_plaus_tol_mv = 1000L;
    g_ext.pack_v_max_skew_ms = 5UL;
    g_ext.is_target_hw = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_init_ext(&g_cfg, &g_ext));

    kr_batt_plant_sync_to_emulator(&g_plant, &g_chain_cfg, g_tmap, 20U, &g_cfg.calib,
                                   &g_emu, 100U, &pin);
    pin.valid = false; /* Exercise !sim_pack_in.valid branch */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_set_sim_pack_inputs(&pin));
    g_emu.devs[0].gpio_raw[5] = KR_6830B_RAW_INVALID_SENTINEL;
    g_emu.devs[1].s_cell_raw[0] = KR_6830B_RAW_INVALID_SENTINEL; /* s_st != VALID branch */

    /* Run cycles 0..5 with DM uninit -> covers cycle_count % 10 == 5 OW pass + publish_if_dm_ready(!dm_init) */
    for (step = 0UL; step <= 5UL; step++) {
        (void)kr_afe_acq_run_cycle((uint32_t)(UINT32_C(100) + (step * UINT32_C(10))), NULL, NULL, NULL, &diag);
    }

    /* Now init Data Manager and exercise TEMP & PACK publish timeouts */
    (void)kr_data_mgr_init();
    pin.valid = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_set_sim_pack_inputs(&pin));
    kr_host_inject_mutex_timeout(2U);
    (void)kr_afe_acq_run_cycle(200U, &cv, &tm, &pk, &diag);
    kr_host_inject_mutex_timeout(3U);
    (void)kr_afe_acq_run_cycle(210U, &cv, &tm, &pk, &diag);

    /* 3. Fault diag coverage: duplicate SID, cfg mismatch, reset seen, bad CCNT, timeout */
    g_emu.faults.bad_ccnt_mask = 0x0001U;
    g_emu.faults.forced_ccnt = 50U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_CCNT, kr_afe_acq_run_cycle(215U, NULL, NULL, NULL, &diag));
    g_emu.faults.bad_ccnt_mask = 0U;

    g_emu.faults.duplicate_sid_mask = 0x0002U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_CHAIN_BREAK, kr_afe_acq_run_cycle(220U, &cv, &tm, &pk, &diag));
    g_emu.faults.duplicate_sid_mask = 0U;

    g_emu.faults.cfg_mismatch_mask = 0x0001U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_afe_acq_run_cycle(225U, &cv, &tm, &pk, &diag));
    g_emu.faults.cfg_mismatch_mask = 0U;

    g_emu.faults.trigger_reset_mask = 0x0001U;
    TEST_ASSERT_NOT_EQUAL_INT(KR_OK, kr_afe_acq_run_cycle(230U, &cv, &tm, &pk, &diag));
    g_emu.faults.trigger_reset_mask = 0U;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_trigger_open_wire());
    g_emu.faults.force_spi_timeout = true;
    TEST_ASSERT_EQUAL_INT(KR_ERR_TIMEOUT, kr_afe_acq_run_cycle(235U, &cv, &tm, &pk, &diag));
    g_emu.faults.force_spi_timeout = false;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_get_diag_obs(&obs));
    TEST_ASSERT_TRUE(obs.ccnt_errors >= 1UL);
    TEST_ASSERT_TRUE(obs.partial_chain_events >= 1UL);
    TEST_ASSERT_TRUE(obs.cfg_mismatches >= 1UL);
    TEST_ASSERT_TRUE(obs.timeouts >= 1UL);

    /* 4. Plausibility config hardening: negative tolerance rejected; 0L falls back to cfg->safety */
    g_ext.pack_v_plaus_tol_mv = -100L;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_afe_acq_init_ext(&g_cfg, &g_ext));

    g_ext.pack_v_plaus_tol_mv = 0L;
    g_cfg.safety.pack_v_plaus_tol_mv = 2500U;
    g_cfg.calib.hv_divider_gain = 100.0f;
    g_cfg.crc32 = kr_cfg_compute_crc32(&g_cfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_init_ext(&g_cfg, &g_ext));
    g_plant.sim_hv_node_mv = 4745L; /* 474,500 mV vs 130 * 3650 = 474,500 mV */
    kr_batt_plant_sync_to_emulator(&g_plant, &g_chain_cfg, g_tmap, 20U, &g_cfg.calib,
                                   &g_emu, 300U, &pin);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_set_sim_pack_inputs(&pin));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_run_cycle(300U, &cv, &tm, &pk, &diag));
    TEST_ASSERT_TRUE(pk.pack_v_plausibility_ok);

    /* Inject 3.0 V mismatch (> cfg->safety 2500 mV, < 5000 mV default) -> MUST fail plausibility! */
    g_plant.sim_hv_node_mv = 4715L; /* 471,500 mV -> -3,000 mV diff */
    kr_batt_plant_sync_to_emulator(&g_plant, &g_chain_cfg, g_tmap, 20U, &g_cfg.calib,
                                   &g_emu, 310U, &pin);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_set_sim_pack_inputs(&pin));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_run_cycle(310U, &cv, &tm, &pk, &diag));
    TEST_ASSERT_FALSE(pk.pack_v_plausibility_ok);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_acq_target_hw_unavailable_and_sim_origin_rejection);
    RUN_TEST(test_acq_full_healthy_130s4p_s_adc_temp_pack_and_dm_publish);
    RUN_TEST(test_acq_fault_propagation_open_wire_s_adc_break_and_pub_timeout);
    RUN_TEST(test_acq_guard_paths_2950b_pack_mon_and_plausibility_mismatch);
    RUN_TEST(test_acq_remaining_branches_and_diag_coverage);
    return UNITY_END();
}
