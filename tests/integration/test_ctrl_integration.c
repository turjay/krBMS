// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_ctrl_integration.c
 * @brief Integration Tests: Acquisition -> Estimator -> OpLimits/Bal -> AFE Handoff -> Safety (§24).
 */

#include "unity.h"
#include "kr_adi_emulator.h"
#include "kr_afe_acq.h"
#include "kr_balancing.h"
#include "kr_batt_plant.h"
#include "kr_cfg_defaults.h"
#include "kr_data_mgr.h"
#include "kr_hr_time.h"
#include "kr_op_limits.h"
#include "kr_platform_host.h"
#include "kr_safety.h"
#include "kr_state_est.h"

#include <string.h>

static struct {
    kr_adi_emu_t emu;
    kr_batt_plant_t plant;
    kr_cfg_bundle_t cfg;
    kr_adi_chain_cfg_t chain_cfg;
    kr_acq_temp_sensor_map_t tmap[20];
    kr_acq_ext_cfg_t acq_ext;
    kr_op_limits_cfg_t lim_cfg;
    kr_bal_ext_cfg_t bal_ext;
} g_int;

void setUp(void) {
}

void tearDown(void) {
}

static void init_sim_system(bool sim_bal_emu) {
    kr_safety_ext_cfg_t saf_ext;
    kr_est_ext_cfg_t est_ext;

    kr_host_reset_all();
    (void)kr_platform_init();
    (void)kr_platform_hr_time_init();
    (void)kr_data_mgr_init();

    kr_cfg_build_simulation_default(&g_int.cfg);
    g_int.cfg.hw.temp_sensor_count = 20U;
    g_int.cfg.safety.required_temp_sensors = 20U;
    g_int.cfg.calib.hv_divider_gain = 100.0f;
    g_int.cfg.crc32 = kr_cfg_compute_crc32(&g_int.cfg);

    kr_adi_emu_init(&g_int.emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_attach(&g_int.emu);
    kr_adi_chain_build_candidate_130s4p_cfg(&g_int.chain_cfg, 1U);
    kr_batt_plant_init(&g_int.plant, 20U);
    kr_batt_plant_build_sim_temp_map(g_int.tmap, 20U, 10U);

    memset(&g_int.acq_ext, 0, sizeof(g_int.acq_ext));
    g_int.acq_ext.chain_cfg = &g_int.chain_cfg;
    g_int.acq_ext.temp_map = g_int.tmap;
    g_int.acq_ext.temp_map_count = 20U;
    g_int.acq_ext.use_redundant_s_adc = true;
    g_int.acq_ext.is_target_hw = false;
    g_int.acq_ext.sim_allow_emulated_bal = sim_bal_emu;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_init_ext(&g_int.cfg, &g_int.acq_ext));

    memset(&saf_ext, 0, sizeof(saf_ext));
    saf_ext.is_target_hw = false;
    saf_ext.sim_allow_logical_auth = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_init_ext(&g_int.cfg, &saf_ext));

    memset(&est_ext, 0, sizeof(est_ext));
    est_ext.model = KR_EST_MODEL_PACK_1RC_EKF;
    kr_est_build_synthetic_p42a_params(&est_ext.params);
    est_ext.is_target_hw = false;
    est_ext.calib_calibrated = true;
    est_ext.init_soc_frac = 0.65f;
    est_ext.max_meas_age_ms = 250U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_init_ext(&est_ext));

    kr_op_limits_build_sim_default_cfg(&g_int.lim_cfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_init(&g_int.lim_cfg));

    memset(&g_int.bal_ext, 0, sizeof(g_int.bal_ext));
    g_int.bal_ext.sys_cfg = &g_int.cfg;
    kr_bal_build_sim_default_cfg(&g_int.bal_ext.bal_cfg);
    g_int.bal_ext.bal_cfg.relax_dwell_ms = 20UL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_init_ext(&g_int.bal_ext));
}

void test_ctrl_data_flow_oplim_bal_handoff_mute_and_readback(void) {
    kr_acq_sim_pack_in_t pin;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_afe_chain_diag_t diag;
    kr_acq_diag_obs_t aobs;
    kr_safety_eval_in_t sin;
    kr_safety_snapshot_t ssnap;
    kr_est_snapshot_t esnap;
    kr_op_limits_out_t lim;
    kr_bal_snapshot_t bsnap;
    kr_bal_afe_req_t req;
    kr_bal_afe_fb_t fb;
    kr_bal_safety_obs_t bobs;
    uint32_t t;

    init_sim_system(true);
    g_int.plant.sim_cell_uv[5] = 3700000L; /* +50 mV imbalance vs 3650 mV */
    g_int.plant.sim_hv_node_mv = 4745L;

    memset(&fb, 0, sizeof(fb));
    for (t = 10UL; t <= 100UL; t += 10UL) {
        kr_host_set_time_ms(t);
        kr_batt_plant_sync_to_emulator(&g_int.plant, &g_int.chain_cfg, g_int.tmap, 20U,
                                       &g_int.cfg.calib, &g_int.emu, t, &pin);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_set_sim_pack_inputs(&pin));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_run_cycle(t, &cv, &tm, &pk, &diag));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_get_diag_obs(&aobs));

        memset(&sin, 0, sizeof(sin));
        sin.cell_v = &cv; sin.temp = &tm; sin.pack = &pk;
        sin.afe_diag = &diag; sin.acq_obs = &aobs;
        sin.data_mgr_read_ok = true; sin.sys_mon_all_healthy = true; sin.self_test_passed = true;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_eval_ext(t, &sin, &ssnap));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_publish_safety(&ssnap, 2UL));
    }

    /* Run estimator, op_limits, and bal after 100 ms */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_safety_inputs(&cv, &tm, &pk, 5UL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_eval_snapshots(100UL, &cv, &tm, &pk, true, &esnap));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_op_limits_eval(100UL, &cv, &tm, &pk, &ssnap, &esnap, &lim));
    TEST_ASSERT_TRUE(lim.valid);
    TEST_ASSERT_EQUAL_UINT32(120000UL, lim.dcl_ma);

    /* Dwell start at 100 ms, expires >= 120 ms */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(100UL, &cv, &tm, &pk, &ssnap, &fb, &bsnap, &req, &bobs));
    TEST_ASSERT_EQUAL_INT(KR_BAL_STATE_ELIGIBILITY_CHECK, bsnap.bal_state);

    kr_host_set_time_ms(130UL);
    kr_batt_plant_sync_to_emulator(&g_int.plant, &g_int.chain_cfg, g_int.tmap, 20U,
                                   &g_int.cfg.calib, &g_int.emu, 130UL, &pin);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_set_sim_pack_inputs(&pin));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_run_cycle(130UL, &cv, &tm, &pk, &diag));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bal_eval(130UL, &cv, &tm, &pk, &ssnap, &fb, &bsnap, &req, &bobs));
    TEST_ASSERT_TRUE(req.valid);
    TEST_ASSERT_EQUAL_HEX16((1U << 5U), req.dev_dcc_mask[0]);

    /* Publish via Data Manager BAL domain and process inside Task_AfeAcq sole SPI owner */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_publish_bal_req(&req, 2UL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_bal_req(&req, 2UL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_process_bal_req(130UL, ssnap.logical_ams_in_ok_req, &req, &fb));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_publish_bal_fb(&fb, 2UL));
    TEST_ASSERT_TRUE(fb.req_accepted);
    TEST_ASSERT_TRUE(fb.obs_state_known);
    TEST_ASSERT_EQUAL_HEX16((1U << 5U), fb.obs_dev_dcc_mask[0]);
    TEST_ASSERT_FALSE(fb.readback_mismatch);

    /* Next cycle exercises MUTE before ADCV and UNMUTE after reads cleanly */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_run_cycle(140UL, &cv, &tm, &pk, &diag));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_get_bal_fb(&fb));
    TEST_ASSERT_FALSE(fb.mute_active);
}

void test_ctrl_supervision_rejects_expired_badcrc_and_catches_stuck_unintended_dcc(void) {
    kr_acq_sim_pack_in_t pin;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_afe_chain_diag_t diag;
    kr_bal_afe_req_t req;
    kr_bal_afe_fb_t fb;

    init_sim_system(true);
    kr_host_set_time_ms(100UL);
    kr_batt_plant_sync_to_emulator(&g_int.plant, &g_int.chain_cfg, g_int.tmap, 20U,
                                   &g_int.cfg.calib, &g_int.emu, 100UL, &pin);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_set_sim_pack_inputs(&pin));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_run_cycle(100UL, &cv, &tm, &pk, &diag));

    /* 1. Expired request rejected cleanly */
    memset(&req, 0, sizeof(req));
    req.valid = true;
    req.safety_ok_at_gen = true;
    req.req_timestamp_ms = 100UL;
    req.expiry_ms = 200UL;
    req.cfg_crc32 = g_int.cfg.crc32;
    req.dev_dcc_mask[0] = 0x0002U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_process_bal_req(250UL, true, &req, &fb));
    TEST_ASSERT_TRUE(fb.req_rejected);
    TEST_ASSERT_EQUAL_UINT8(14U, fb.reject_reason);

    /* 2. Config CRC mismatch rejected cleanly */
    req.expiry_ms = 500UL;
    req.cfg_crc32 ^= 0x1234UL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_process_bal_req(250UL, true, &req, &fb));
    TEST_ASSERT_TRUE(fb.req_rejected);
    TEST_ASSERT_EQUAL_UINT8(15U, fb.reject_reason);

    /* 3. Unexpected stuck DCC bit triggers unintended_active + readback_mismatch */
    req.cfg_crc32 = g_int.cfg.crc32;
    g_int.emu.faults.stuck_dcc_mask[2] = 0x0004U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_process_bal_req(260UL, true, &req, &fb));
    TEST_ASSERT_TRUE(fb.unintended_active);
    TEST_ASSERT_TRUE(fb.readback_mismatch);
    g_int.emu.faults.stuck_dcc_mask[2] = 0U;

    /* 4. Unverified target hardware NEVER authorizes physical DCC (req_rejected = HW_UNVERIFIED) */
    g_int.acq_ext.is_target_hw = true;
    g_int.acq_ext.sim_allow_emulated_bal = false;
    kr_cfg_build_target_unverified_default(&g_int.cfg);
    (void)kr_afe_acq_init_ext(&g_int.cfg, &g_int.acq_ext);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_process_bal_req(300UL, true, &req, &fb));
    TEST_ASSERT_TRUE(fb.unavailable);
    TEST_ASSERT_TRUE(fb.req_rejected);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_ctrl_data_flow_oplim_bal_handoff_mute_and_readback);
    RUN_TEST(test_ctrl_supervision_rejects_expired_badcrc_and_catches_stuck_unintended_dcc);
    return UNITY_END();
}
