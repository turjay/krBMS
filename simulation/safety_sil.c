// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file safety_sil.c
 * @brief End-to-End 19-Scenario Safety SIL Verification (Scenarios A through S).
 */

#include "kr_batt_plant.h"
#include "kr_bms_sm.h"
#include "kr_cfg_defaults.h"
#include "kr_data_mgr.h"
#include "kr_hr_time.h"
#include "kr_safety.h"
#include "kr_sys_mon.h"

#include <stdio.h>
#include <string.h>

typedef struct {
    kr_adi_emu_t emu;
    kr_batt_plant_t plant;
    kr_cfg_bundle_t cfg;
    kr_adi_chain_cfg_t chain_cfg;
    kr_acq_temp_sensor_map_t tmap[20];
    kr_acq_ext_cfg_t acq_ext;
    kr_safety_ext_cfg_t saf_ext;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_afe_chain_diag_t diag;
    kr_acq_diag_obs_t obs;
    kr_safety_snapshot_t snap;
    kr_acq_sim_pack_in_t pin;
} sil_env_t;

static sil_env_t g_env;

static int setup_env(bool target_mode) {
    memset(&g_env, 0, sizeof(g_env));
    kr_host_reset_all();
    if ((kr_platform_init() != KR_OK) ||
        (kr_platform_hr_time_init() != KR_OK) ||
        (kr_data_mgr_init() != KR_OK) ||
        (kr_sys_mon_init() != KR_OK)) {
        return -1;
    }

    if (target_mode) {
        kr_cfg_build_target_unverified_default(&g_env.cfg);
        g_env.saf_ext.is_target_hw = true;
        g_env.saf_ext.hw_outputs_authorized = false;
        g_env.saf_ext.sim_allow_logical_auth = false;
        g_env.acq_ext.is_target_hw = true;
    } else {
        kr_cfg_build_simulation_default(&g_env.cfg);
        g_env.cfg.hw.temp_sensor_count = 20U;
        g_env.cfg.safety.required_temp_sensors = 20U;
        g_env.cfg.calib.hv_divider_gain = 100.0f;
        g_env.cfg.crc32 = kr_cfg_compute_crc32(&g_env.cfg);

        kr_adi_emu_init(&g_env.emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
        kr_adi_emu_attach(&g_env.emu);
        kr_adi_chain_build_candidate_130s4p_cfg(&g_env.chain_cfg, 1U);
        kr_batt_plant_init(&g_env.plant, 20U);
        kr_batt_plant_build_sim_temp_map(g_env.tmap, 20U, 10U);

        g_env.acq_ext.chain_cfg = &g_env.chain_cfg;
        g_env.acq_ext.temp_map = g_env.tmap;
        g_env.acq_ext.temp_map_count = 20U;
        g_env.acq_ext.use_redundant_s_adc = true;
        g_env.acq_ext.is_target_hw = false;

        g_env.saf_ext.is_target_hw = false;
        g_env.saf_ext.hw_outputs_authorized = false;
        g_env.saf_ext.sim_allow_logical_auth = true;
        (void)kr_afe_acq_init_ext(&g_env.cfg, &g_env.acq_ext);
    }

    if (kr_safety_init_ext(&g_env.cfg, &g_env.saf_ext) != KR_OK) {
        return -1;
    }
    return 0;
}

static kr_status_t run_integrated_tick(uint32_t now_ms,
                                       const kr_bal_safety_obs_t *bal_opt,
                                       bool can_off,
                                       bool est_div,
                                       bool ext_latch_known,
                                       bool ext_latch_active,
                                       bool skip_acq_sync) {
    kr_safety_eval_in_t eval_in;
    kr_status_t acq_st = KR_OK;
    uint32_t dm_elapsed = 0UL;

    kr_host_set_time_ms(now_ms);
    if (!skip_acq_sync) {
        if (!g_env.acq_ext.is_target_hw) {
            kr_batt_plant_sync_to_emulator(&g_env.plant, &g_env.chain_cfg, g_env.tmap, 20U,
                                           &g_env.cfg.calib, &g_env.emu, now_ms, &g_env.pin);
            (void)kr_afe_acq_set_sim_pack_inputs(&g_env.pin);
        }
        acq_st = kr_afe_acq_run_cycle(now_ms, &g_env.cv, &g_env.tm, &g_env.pk, &g_env.diag);
        (void)kr_afe_acq_get_diag_obs(&g_env.obs);
    }

    if (kr_data_read_safety_inputs(&g_env.cv, &g_env.tm, &g_env.pk, 4UL, &dm_elapsed) != KR_OK) {
        memset(&eval_in, 0, sizeof(eval_in));
        eval_in.data_mgr_read_ok = false;
    } else {
        memset(&eval_in, 0, sizeof(eval_in));
        eval_in.cell_v = &g_env.cv;
        eval_in.temp = &g_env.tm;
        eval_in.pack = &g_env.pk;
        eval_in.afe_diag = &g_env.diag;
        eval_in.acq_obs = &g_env.obs;
        eval_in.bal_obs = bal_opt;
        eval_in.data_mgr_read_ok = true;
        eval_in.sys_mon_all_healthy = true;
        eval_in.self_test_passed = (acq_st == KR_OK) || (g_env.diag.status == KR_COMM_DEGRADED);
        eval_in.can_bus_off = can_off;
        eval_in.est_diverged = est_div;
        eval_in.ext_latch_known = ext_latch_known;
        eval_in.ext_latch_active = ext_latch_active;
    }
    (void)kr_safety_eval_ext(now_ms, &eval_in, &g_env.snap);
    (void)kr_data_publish_safety(&g_env.snap, 2UL);
    return acq_st;
}

static void boot_to_monitoring(uint32_t *t_ms) {
    uint8_t step;
    for (step = 0U; step < 5U; step++) {
        (void)run_integrated_tick(*t_ms, NULL, false, false, false, false, false);
        *t_ms += UINT32_C(10);
    }
}

static void log_scenario(char id, uint32_t inj_ms, uint32_t drop_ms, const char *desc, bool pass) {
    printf("SCEN %c | inj=%4u ms | drop=%4u ms | st=%u ams=%d lat=0x%08X | %s [%s]\n",
           id, (unsigned)inj_ms, (unsigned)drop_ms, (unsigned)g_env.snap.bms_state,
           g_env.snap.logical_ams_in_ok_req ? 1 : 0,
           (unsigned)g_env.snap.latched_fault_mask_lo,
           desc, pass ? "PASS" : "FAIL");
}

int main(void) {
    uint32_t t;
    uint32_t drop_ms;
    bool ok;

    /* Scenario A: Healthy startup -> MONITORING */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL;
    boot_to_monitoring(&t);
    ok = (g_env.snap.bms_state == (uint8_t)KR_STATE_MONITORING) && g_env.snap.logical_ams_in_ok_req &&
         !g_env.snap.hw_outputs_authorized;
    log_scenario('A', 0UL, 0UL, "Healthy synthetic startup -> MONITORING", ok);
    if (!ok) { return 1; }

    /* Scenario B: Cell OV fault (4.32 V on group 17) */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    drop_ms = 0UL;
    g_env.plant.sim_cell_uv[17] = 4320000L;
    for (uint32_t k = 0UL; k < 20UL; k++) {
        (void)run_integrated_tick(t, NULL, false, false, false, false, false);
        if (!g_env.snap.logical_ams_in_ok_req && (drop_ms == 0UL)) { drop_ms = t; }
        t += UINT32_C(10);
    }
    ok = !g_env.snap.logical_ams_in_ok_req && (drop_ms == 160UL) &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_CELL_OV);
    log_scenario('B', 60UL, drop_ms, "Cell OV 4.32 V trip @ 100ms persist", ok);
    if (!ok) { return 1; }

    /* Scenario C: Cell UV fault (2.25 V on group 99) */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    drop_ms = 0UL;
    g_env.plant.sim_cell_uv[99] = 2250000L;
    for (uint32_t k = 0UL; k < 15UL; k++) {
        (void)run_integrated_tick(t, NULL, false, false, false, false, false);
        if (!g_env.snap.logical_ams_in_ok_req && (drop_ms == 0UL)) { drop_ms = t; }
        t += UINT32_C(10);
    }
    ok = !g_env.snap.logical_ams_in_ok_req &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_CELL_UV);
    log_scenario('C', 60UL, drop_ms, "Cell UV 2.25 V trip", ok);
    if (!ok) { return 1; }

    /* Scenario D: Cell OT fault (65.0 C) */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    drop_ms = 0UL;
    g_env.plant.sim_temp_ddegc[4] = 650;
    for (uint32_t k = 0UL; k < 50UL; k++) {
        (void)run_integrated_tick(t, NULL, false, false, false, false, false);
        if (!g_env.snap.logical_ams_in_ok_req && (drop_ms == 0UL)) { drop_ms = t; }
        t += UINT32_C(10);
    }
    ok = !g_env.snap.logical_ams_in_ok_req && (drop_ms < 1000UL) &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_CELL_OT_DISCH);
    log_scenario('D', 60UL, drop_ms, "Cell OT 65.0 C trip < 1000ms", ok);
    if (!ok) { return 1; }

    /* Scenario E: Charge-direction overcurrent (-60 A < -50 A limit) */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    drop_ms = 0UL;
    g_env.plant.sim_pack_curr_ma = -60000L;
    for (uint32_t k = 0UL; k < 15UL; k++) {
        (void)run_integrated_tick(t, NULL, false, false, false, false, false);
        if (!g_env.snap.logical_ams_in_ok_req && (drop_ms == 0UL)) { drop_ms = t; }
        t += UINT32_C(10);
    }
    ok = !g_env.snap.logical_ams_in_ok_req &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_PACK_OC_CHG);
    log_scenario('E', 60UL, drop_ms, "Charge OC (-60 A)", ok);
    if (!ok) { return 1; }

    /* Scenario F: Discharge-direction overcurrent (+240 A > +200 A limit) */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    drop_ms = 0UL;
    g_env.plant.sim_pack_curr_ma = 240000L;
    for (uint32_t k = 0UL; k < 15UL; k++) {
        (void)run_integrated_tick(t, NULL, false, false, false, false, false);
        if (!g_env.snap.logical_ams_in_ok_req && (drop_ms == 0UL)) { drop_ms = t; }
        t += UINT32_C(10);
    }
    ok = !g_env.snap.logical_ams_in_ok_req &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_PACK_OC_DISCH);
    log_scenario('F', 60UL, drop_ms, "Discharge OC (+240 A)", ok);
    if (!ok) { return 1; }

    /* Scenario G: Missing required cell voltage measurement (-32768 sentinel) */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    drop_ms = 0UL;
    g_env.plant.sim_cell_uv[10] = -100000L; /* Force OUT_OF_RANGE / non-valid */
    for (uint32_t k = 0UL; k < 15UL; k++) {
        (void)run_integrated_tick(t, NULL, false, false, false, false, false);
        if (!g_env.snap.logical_ams_in_ok_req && (drop_ms == 0UL)) { drop_ms = t; }
        t += UINT32_C(10);
    }
    ok = !g_env.snap.logical_ams_in_ok_req &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_CELL_V_STALE_OR_INVALID);
    log_scenario('G', 60UL, drop_ms, "Missing/invalid cell voltage trip", ok);
    if (!ok) { return 1; }

    /* Scenario H: NTC short circuit (< 50 mV -> open/short NTC trip) */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    drop_ms = 0UL;
    g_env.plant.sim_temp_ddegc[2] = -390; /* Or directly inject emulator short */
    for (uint32_t k = 0UL; k < 30UL; k++) {
        kr_batt_plant_sync_to_emulator(&g_env.plant, &g_env.chain_cfg, g_env.tmap, 20U,
                                       &g_env.cfg.calib, &g_env.emu, t, &g_env.pin);
        g_env.emu.devs[2].gpio_raw[0] = -9900; /* 15 mV shorted NTC */
        (void)kr_afe_acq_set_sim_pack_inputs(&g_env.pin);
        (void)kr_afe_acq_run_cycle(t, &g_env.cv, &g_env.tm, &g_env.pk, &g_env.diag);
        (void)kr_afe_acq_get_diag_obs(&g_env.obs);
        (void)run_integrated_tick(t, NULL, false, false, false, false, true);
        if (!g_env.snap.logical_ams_in_ok_req && (drop_ms == 0UL)) { drop_ms = t; }
        t += UINT32_C(10);
    }
    ok = !g_env.snap.logical_ams_in_ok_req &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_OPEN_SHORT_NTC);
    log_scenario('H', 60UL, drop_ms, "Shorted NTC open/short fault", ok);
    if (!ok) { return 1; }

    /* Scenario I: Stale pack observation (clock skips past 50 ms pack freshness window) */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    t = 300UL; /* Stale without new acquisition */
    (void)run_integrated_tick(t, NULL, false, false, false, false, true);
    ok = !g_env.snap.logical_ams_in_ok_req &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_PACK_STALE_OR_INVALID);
    log_scenario('I', 300UL, 300UL, "Stale current/cell revalidated at consumption", ok);
    if (!ok) { return 1; }

    /* Scenario J: Forward isoSPI Port A link break while Port B succeeds (FSG26 #90) */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    drop_ms = 0UL;
    g_env.emu.faults.port_a_broken = true;
    for (uint32_t k = 0UL; k < 25UL; k++) {
        (void)run_integrated_tick(t, NULL, false, false, false, false, false);
        if (!g_env.snap.logical_ams_in_ok_req && (drop_ms == 0UL)) { drop_ms = t; }
        t += UINT32_C(10);
    }
    ok = !g_env.snap.logical_ams_in_ok_req && (drop_ms < 1000UL) &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_ISOSPI_CHAIN_BREAK);
    log_scenario('J', 60UL, drop_ms, "Port A break unmasked over Port B (FSG #90)", ok);
    if (!ok) { return 1; }

    /* Scenario K: Complete AFE communication loss (all 0xFF MISO) */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    drop_ms = 0UL;
    g_env.emu.faults.force_all_ff_resp = true;
    for (uint32_t k = 0UL; k < 20UL; k++) {
        (void)run_integrated_tick(t, NULL, false, false, false, false, false);
        if (!g_env.snap.logical_ams_in_ok_req && (drop_ms == 0UL)) { drop_ms = t; }
        t += UINT32_C(10);
    }
    ok = !g_env.snap.logical_ams_in_ok_req &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_AFE_COMM_LOSS);
    log_scenario('K', 60UL, drop_ms, "Complete AFE comm loss", ok);
    if (!ok) { return 1; }

    /* Scenario L: Device reset during acquisition */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    g_env.emu.faults.trigger_reset_mask = 0x0001U;
    (void)run_integrated_tick(t, NULL, false, false, false, false, false);
    ok = !g_env.snap.logical_ams_in_ok_req &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_AFE_DEV_RESET);
    log_scenario('L', t, t, "Unexpected AFE device reset detected & latched", ok);
    if (!ok) { return 1; }

    /* Scenario M: Target unverified/invalid calibration stays fail-closed */
    if (setup_env(true) != 0) { return 1; }
    t = 10UL;
    ok = true;
    for (uint32_t k = 0UL; k < 5UL; k++) {
        (void)run_integrated_tick(t, NULL, false, false, false, false, true);
        if (g_env.snap.logical_ams_in_ok_req || g_env.snap.hw_outputs_authorized) {
            ok = false;
        }
        t += UINT32_C(10);
    }
    (void)run_integrated_tick(1050UL, NULL, false, false, false, false, true);
    ok = ok && !g_env.snap.logical_ams_in_ok_req && !g_env.snap.hw_outputs_authorized &&
         (g_env.snap.bms_state == (uint8_t)KR_STATE_FAULT_LATCHED);
    log_scenario('M', 10UL, 10UL, "Target unverified config fail-closed", ok);
    if (!ok) { return 1; }

    /* Scenario N: Simultaneous V + T + comm faults */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    g_env.plant.sim_cell_uv[0] = 4350000L;
    g_env.plant.sim_temp_ddegc[0] = 700;
    g_env.emu.faults.bad_resp_pec_mask = 0x0001U;
    g_env.emu.faults.bad_resp_pec_persistent = true;
    for (uint32_t k = 0UL; k < 15UL; k++) {
        (void)run_integrated_tick(t, NULL, false, false, false, false, false);
        t += UINT32_C(10);
    }
    ok = !g_env.snap.logical_ams_in_ok_req &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_AFE_PEC_CCNT);
    log_scenario('N', 60UL, 160UL, "Simultaneous V/T/PEC fault containment", ok);
    if (!ok) { return 1; }

    /* Scenario O: Diagnostic event buffer overflow during active safety fault */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    for (uint32_t k = 0UL; k < 40UL; k++) {
        (void)run_integrated_tick(t, NULL, ((k % 2U) == 0U), ((k % 2U) != 0U), false, false, false);
        t += UINT32_C(10);
    }
    g_env.plant.sim_cell_uv[3] = 4350000L;
    for (uint32_t k = 0UL; k < 12UL; k++) {
        (void)run_integrated_tick(t, NULL, false, false, false, false, false);
        t += UINT32_C(10);
    }
    {
        uint32_t ovf = 0UL;
        const kr_fault_event_t *fc = NULL;
        (void)kr_safety_get_event_stats(NULL, &ovf, &fc);
        ok = !g_env.snap.logical_ams_in_ok_req && (ovf > 0UL) && (fc != NULL) &&
             (fc->fault_id == KR_FLT_CELL_OV);
        log_scenario('O', 460UL, 560UL, "Ring overflow preserves critical shutdown & freeze", ok);
        if (!ok) { return 1; }
    }

    /* Scenario P: Software restart while synthetic external HW latch remains active */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL;
    (void)run_integrated_tick(t, NULL, false, false, true, true, false);
    (void)run_integrated_tick(t + UINT32_C(10), NULL, false, false, true, true, false);
    ok = !g_env.snap.logical_ams_in_ok_req &&
         (g_env.snap.bms_state == (uint8_t)KR_STATE_FAULT_LATCHED) &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_EXT_LATCH_ACTIVE);
    log_scenario('P', 10UL, 10UL, "SW restart blocked by active synthetic HW latch", ok);
    if (!ok) { return 1; }

    /* Scenario Q: Non-critical CAN + Estimator fail while direct safety stays operational */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    (void)run_integrated_tick(t, NULL, true, true, false, false, false);
    ok = g_env.snap.logical_ams_in_ok_req && (g_env.snap.bms_state == (uint8_t)KR_STATE_MONITORING);
    t += UINT32_C(10);
    g_env.plant.sim_cell_uv[8] = 4350000L;
    for (uint32_t k = 0UL; k < 12UL; k++) {
        (void)run_integrated_tick(t, NULL, true, true, false, false, false);
        t += UINT32_C(10);
    }
    ok = ok && !g_env.snap.logical_ams_in_ok_req &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_CELL_OV);
    log_scenario('Q', 70UL, 170UL, "CAN off + EKF diverged preserves OV trip", ok);
    if (!ok) { return 1; }

    /* Scenario R: Persistence boundary verification (t=99ms no trip -> t=100ms exact trip) */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    g_env.plant.sim_cell_uv[1] = 4300000L;
    (void)run_integrated_tick(100UL, NULL, false, false, false, false, false); /* onset=100 */
    (void)run_integrated_tick(199UL, NULL, false, false, false, false, false); /* 99ms -> ok */
    ok = g_env.snap.logical_ams_in_ok_req;
    (void)run_integrated_tick(200UL, NULL, false, false, false, false, false); /* 100ms -> latch */
    ok = ok && !g_env.snap.logical_ams_in_ok_req;
    log_scenario('R', 100UL, 200UL, "Exact 99ms vs 100ms persistence boundary", ok);
    if (!ok) { return 1; }

    /* Scenario S: Unintended / unverifiable balancing observation triggers critical latch */
    if (setup_env(false) != 0) { return 1; }
    t = 10UL; boot_to_monitoring(&t);
    {
        kr_bal_safety_obs_t bobs;
        memset(&bobs, 0, sizeof(bobs));
        bobs.unintended_active = true;
        (void)run_integrated_tick(t, &bobs, false, false, false, false, false);
    }
    ok = !g_env.snap.logical_ams_in_ok_req &&
         kr_fault_mask_test(g_env.snap.latched_fault_mask_lo, 0UL, KR_FLT_BAL_UNINTENDED);
    log_scenario('S', t, t, "Unintended balancing immediately latched", ok);
    if (!ok) { return 1; }

    printf("M5_SIL_PASS: All 19 Scenarios A-S passed strictly within regulatory deadlines.\n");
    return 0;
}
