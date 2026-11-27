// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file control_sil.c
 * @brief Deterministic Host-Only Operating Limits & Passive Balancing SIL Suite (Scenarios A..P).
 *
 * All limit curves & bleed simulation rates represent synthetic reference simulation parameters.
 * Verifies Control Invariants INV-01..INV-15 across all 16 deterministic scenarios.
 */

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

#include <stdio.h>
#include <string.h>

static struct {
    kr_adi_emu_t emu;
    kr_batt_plant_t plant;
    kr_cfg_bundle_t cfg;
    kr_adi_chain_cfg_t chain_cfg;
    kr_acq_temp_sensor_map_t tmap[20];
    kr_acq_ext_cfg_t acq_ext;
    kr_safety_ext_cfg_t saf_ext;
    kr_est_ext_cfg_t est_ext;
    kr_op_limits_cfg_t lim_cfg;
    kr_bal_ext_cfg_t bal_ext;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_afe_chain_diag_t diag;
    kr_acq_diag_obs_t aobs;
    kr_acq_sim_pack_in_t pin;
    kr_safety_snapshot_t ssnap;
    kr_est_snapshot_t esnap;
    kr_op_limits_out_t lim;
    kr_bal_snapshot_t bsnap;
    kr_bal_afe_req_t req;
    kr_bal_afe_fb_t fb;
    kr_bal_safety_obs_t bobs;
} g_sil;

static int setup_sil(bool target_mode, uint32_t max_bal_sess_ms) {
    kr_host_reset_all();
    if ((kr_platform_init() != KR_OK) ||
        (kr_platform_hr_time_init() != KR_OK) ||
        (kr_data_mgr_init() != KR_OK)) {
        return -1;
    }

    if (target_mode) {
        kr_cfg_build_target_unverified_default(&g_sil.cfg);
        memset(&g_sil.acq_ext, 0, sizeof(g_sil.acq_ext));
        g_sil.acq_ext.is_target_hw = true;
        (void)kr_afe_acq_init_ext(&g_sil.cfg, &g_sil.acq_ext);
        memset(&g_sil.saf_ext, 0, sizeof(g_sil.saf_ext));
        g_sil.saf_ext.is_target_hw = true;
        (void)kr_safety_init_ext(&g_sil.cfg, &g_sil.saf_ext);
        (void)kr_state_est_init(KR_EST_MODEL_PACK_1RC_EKF, &g_sil.cfg.calib);
        kr_op_limits_build_target_unverified_cfg(&g_sil.lim_cfg);
        (void)kr_op_limits_init(&g_sil.lim_cfg);
        (void)kr_bal_init(&g_sil.cfg);
    } else {
        kr_cfg_build_simulation_default(&g_sil.cfg);
        g_sil.cfg.hw.temp_sensor_count = 20U;
        g_sil.cfg.safety.required_temp_sensors = 20U;
        g_sil.cfg.calib.hv_divider_gain = 100.0f;
        g_sil.cfg.crc32 = kr_cfg_compute_crc32(&g_sil.cfg);

        kr_adi_emu_init(&g_sil.emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
        kr_adi_emu_attach(&g_sil.emu);
        kr_adi_chain_build_candidate_130s4p_cfg(&g_sil.chain_cfg, 1U);
        kr_batt_plant_init(&g_sil.plant, 20U);
        kr_batt_plant_build_sim_temp_map(g_sil.tmap, 20U, 10U);

        memset(&g_sil.acq_ext, 0, sizeof(g_sil.acq_ext));
        g_sil.acq_ext.chain_cfg = &g_sil.chain_cfg;
        g_sil.acq_ext.temp_map = g_sil.tmap;
        g_sil.acq_ext.temp_map_count = 20U;
        g_sil.acq_ext.use_redundant_s_adc = true;
        g_sil.acq_ext.is_target_hw = false;
        g_sil.acq_ext.sim_allow_emulated_bal = true;
        (void)kr_afe_acq_init_ext(&g_sil.cfg, &g_sil.acq_ext);

        memset(&g_sil.saf_ext, 0, sizeof(g_sil.saf_ext));
        g_sil.saf_ext.is_target_hw = false;
        g_sil.saf_ext.sim_allow_logical_auth = true;
        (void)kr_safety_init_ext(&g_sil.cfg, &g_sil.saf_ext);

        memset(&g_sil.est_ext, 0, sizeof(g_sil.est_ext));
        g_sil.est_ext.model = KR_EST_MODEL_PACK_2RC_EKF; /* 2RC EKF reference model */
        kr_est_build_synthetic_p42a_params(&g_sil.est_ext.params);
        g_sil.est_ext.is_target_hw = false;
        g_sil.est_ext.calib_calibrated = true;
        g_sil.est_ext.init_soc_frac = 0.55f;
        g_sil.est_ext.max_meas_age_ms = 250U;
        (void)kr_state_est_init_ext(&g_sil.est_ext);

        kr_op_limits_build_sim_default_cfg(&g_sil.lim_cfg);
        g_sil.lim_cfg.max_relax_ma_per_s = 0UL;
        (void)kr_op_limits_init(&g_sil.lim_cfg);

        memset(&g_sil.bal_ext, 0, sizeof(g_sil.bal_ext));
        g_sil.bal_ext.sys_cfg = &g_sil.cfg;
        kr_bal_build_sim_default_cfg(&g_sil.bal_ext.bal_cfg);
        g_sil.bal_ext.bal_cfg.relax_dwell_ms = 30UL;
        g_sil.bal_ext.bal_cfg.max_session_ms = max_bal_sess_ms;
        g_sil.bal_ext.bal_cfg.cooldown_ms = 200UL;
        (void)kr_bal_init_ext(&g_sil.bal_ext);
    }
    memset(&g_sil.fb, 0, sizeof(g_sil.fb));
    memset(&g_sil.bobs, 0, sizeof(g_sil.bobs));
    return 0;
}

static void sync_plant_hv(void) {
    uint64_t sum_uv = 0ULL;
    uint16_t i;
    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        sum_uv += (uint64_t)g_sil.plant.sim_cell_uv[i];
    }
    g_sil.plant.sim_hv_node_mv = (int32_t)(sum_uv / 100000ULL);
}

static void step_pipeline(uint32_t now_ms, bool sync_emu, bool process_bal) {
    kr_safety_eval_in_t sin;
    kr_status_t acq_st = KR_OK;
    kr_status_t dm_st;

    kr_host_set_time_ms(now_ms);
    if (sync_emu && !g_sil.acq_ext.is_target_hw) {
        sync_plant_hv();
        kr_batt_plant_sync_to_emulator(&g_sil.plant, &g_sil.chain_cfg, g_sil.tmap, 20U,
                                       &g_sil.cfg.calib, &g_sil.emu, now_ms, &g_sil.pin);
        (void)kr_afe_acq_set_sim_pack_inputs(&g_sil.pin);
    }
    acq_st = kr_afe_acq_run_cycle(now_ms, &g_sil.cv, &g_sil.tm, &g_sil.pk, &g_sil.diag);
    (void)kr_afe_acq_get_diag_obs(&g_sil.aobs);
    dm_st = kr_data_read_safety_inputs(&g_sil.cv, &g_sil.tm, &g_sil.pk, 4UL, NULL);

    if (g_sil.fb.obs_state_known) {
        g_sil.bobs.unavailable = g_sil.fb.unavailable;
        g_sil.bobs.cmd_rejected = g_sil.fb.req_rejected;
        g_sil.bobs.not_achieved = g_sil.fb.not_achieved;
        g_sil.bobs.unintended_active = g_sil.fb.unintended_active;
        g_sil.bobs.state_unverifiable = g_sil.fb.state_unverifiable;
        g_sil.bobs.readback_mismatch = g_sil.fb.readback_mismatch;
    }

    memset(&sin, 0, sizeof(sin));
    sin.cell_v = &g_sil.cv;
    sin.temp = &g_sil.tm;
    sin.pack = &g_sil.pk;
    sin.afe_diag = &g_sil.diag;
    sin.acq_obs = &g_sil.aobs;
    sin.bal_obs = &g_sil.bobs;
    sin.data_mgr_read_ok = (dm_st == KR_OK);
    sin.sys_mon_all_healthy = true;
    sin.self_test_passed = (acq_st == KR_OK) || (g_sil.diag.status == KR_COMM_DEGRADED);
    sin.est_diverged = g_sil.esnap.numerical_fault_fallback;
    (void)kr_safety_eval_ext(now_ms, &sin, &g_sil.ssnap);
    (void)kr_data_publish_safety(&g_sil.ssnap, 2UL);

    (void)kr_state_est_eval_snapshots(now_ms, &g_sil.cv, &g_sil.tm, &g_sil.pk,
                                      (dm_st == KR_OK), &g_sil.esnap);
    (void)kr_op_limits_eval(now_ms, &g_sil.cv, &g_sil.tm, &g_sil.pk, &g_sil.ssnap,
                             &g_sil.esnap, &g_sil.lim);
    (void)kr_bal_eval(now_ms, &g_sil.cv, &g_sil.tm, &g_sil.pk, &g_sil.ssnap,
                      &g_sil.fb, &g_sil.bsnap, &g_sil.req, &g_sil.bobs);

    if (process_bal) {
        (void)kr_afe_acq_process_bal_req(now_ms, g_sil.ssnap.logical_ams_in_ok_req,
                                         &g_sil.req, &g_sil.fb);
    }
}

static void boot_healthy_monitoring(void) {
    uint32_t t;
    for (t = 10UL; t <= 60UL; t += 10UL) {
        step_pipeline(t, true, false);
    }
}

static int report_scen(char id, const char *desc, bool ok) {
    printf("CTRL SIL %c | st=%u ams=%d lim_v=%d DCL=%6lu CCL=%5lu | bal_st=%u req=%u obs=%u | %-38s [%s]\n",
           id, (unsigned)g_sil.ssnap.bms_state, g_sil.ssnap.logical_ams_in_ok_req ? 1 : 0,
           g_sil.lim.valid ? 1 : 0, (unsigned long)g_sil.lim.dcl_ma, (unsigned long)g_sil.lim.ccl_ma,
           (unsigned)g_sil.bsnap.bal_state, (unsigned)g_sil.bsnap.active_channel_count,
           (unsigned)g_sil.bsnap.obs_channel_count, desc, ok ? "PASS" : "FAIL");
    if (!ok) {
        printf("  diag: lim_st=%u dcl_r=%u ccl_r=%u bal_r=%u flt_act=0x%08lX flt_lat=0x%08lX est_st=%u div=%d\n",
               (unsigned)g_sil.lim.state, (unsigned)g_sil.lim.dcl_reason, (unsigned)g_sil.lim.ccl_reason,
               (unsigned)g_sil.bsnap.inhibit_reason,
               (unsigned long)g_sil.ssnap.active_fault_mask_lo,
               (unsigned long)g_sil.ssnap.latched_fault_mask_lo,
               (unsigned)g_sil.esnap.est_state, g_sil.esnap.numerical_fault_fallback ? 1 : 0);
    }
    return ok ? 0 : 1;
}

int main(void) {
    uint32_t t;
    bool ok;

    /* A: Healthy synthetic battery with valid current recommendations */
    setup_sil(false, 60000UL);
    boot_healthy_monitoring();
    ok = g_sil.lim.valid && (g_sil.lim.dcl_ma == 120000UL) && (g_sil.lim.ccl_ma == 40000UL) &&
         g_sil.ssnap.logical_ams_in_ok_req;
    if (report_scen('A', "Healthy synthetic limits (120A/40A)", ok) != 0) { return 1; }

    /* B: High-temperature derating (54.0 C + 1 C uncert = 55 C -> DCL=40 A, CCL=0 A) */
    g_sil.plant.sim_temp_ddegc[4] = 540;
    for (t = 70UL; t <= 110UL; t += 10UL) {
        step_pipeline(t, true, false);
    }
    ok = g_sil.lim.valid && (g_sil.lim.dcl_ma == 40000UL) && (g_sil.lim.ccl_ma == 0UL) &&
         (g_sil.lim.dcl_reason == KR_OPLIM_REASON_TEMP_HIGH);
    if (report_scen('B', "High-temp derating (54C -> 40A/0A)", ok) != 0) { return 1; }

    /* C: Low-temperature charge restriction (-1.0 C - 1 C uncert = -2 C -> CCL=0 A, DCL=102 A) */
    g_sil.plant.sim_temp_ddegc[4] = 250;
    g_sil.plant.sim_temp_ddegc[9] = -10;
    for (t = 120UL; t <= 160UL; t += 10UL) {
        step_pipeline(t, true, false);
    }
    ok = g_sil.lim.valid && (g_sil.lim.ccl_ma == 0UL) && (g_sil.lim.dcl_ma == 102000UL) &&
         (g_sil.lim.ccl_reason == KR_OPLIM_REASON_TEMP_LOW);
    if (report_scen('C', "Low-temp charge restrict (-1C -> 102A/0A)", ok) != 0) { return 1; }

    /* D: High-cell-voltage charge restriction (4175 mV + 5 uncert = 4180 -> CCL=10 A) */
    g_sil.plant.sim_temp_ddegc[9] = 250;
    g_sil.plant.sim_cell_uv[15] = 4175000L;
    for (t = 170UL; t <= 210UL; t += 10UL) {
        step_pipeline(t, true, false);
    }
    ok = g_sil.lim.valid && (g_sil.lim.ccl_ma == 10000UL) &&
         (g_sil.lim.ccl_reason == KR_OPLIM_REASON_CELL_V_HIGH) && (g_sil.lim.ccl_limiting_ch == 15U);
    if (report_scen('D', "High-cell-V CCL derating (SG 15 -> 10A)", ok) != 0) { return 1; }

    /* E: Low-cell-voltage discharge restriction (2905 mV - 5 uncert = 2900 -> DCL=40 A) */
    g_sil.plant.sim_cell_uv[15] = 3650000L;
    g_sil.plant.sim_cell_uv[88] = 2905000L;
    step_pipeline(250UL, true, false);
    ok = g_sil.lim.valid && (g_sil.lim.dcl_ma == 40000UL) &&
         (g_sil.lim.dcl_reason == KR_OPLIM_REASON_CELL_V_LOW) && (g_sil.lim.dcl_limiting_ch == 88U);
    if (report_scen('E', "Low-cell-V DCL derating (SG 88 -> 40A)", ok) != 0) { return 1; }

    /* F: Multiple simultaneous limit constraints */
    g_sil.plant.sim_cell_uv[88] = 3650000L;
    g_sil.plant.sim_cell_uv[15] = 4175000L; /* CCL=10A */
    g_sil.plant.sim_temp_ddegc[2] = 540;    /* DCL=40A, CCL=0A */
    for (t = 260UL; t <= 300UL; t += 10UL) {
        step_pipeline(t, true, false);
    }
    ok = g_sil.lim.valid && (g_sil.lim.dcl_ma == 40000UL) && (g_sil.lim.ccl_ma == 0UL);
    if (report_scen('F', "Simultaneous V + T multi-constraints", ok) != 0) { return 1; }

    /* G: Invalid / stale mandatory measurement (stale eval timestamp -> 0 A invalid) */
    setup_sil(false, 60000UL);
    boot_healthy_monitoring();
    step_pipeline(600UL, false, false); /* 540 ms > 250 ms age */
    ok = !g_sil.lim.valid && (g_sil.lim.state == KR_OPLIM_STATE_STALE_INPUT) &&
         (g_sil.lim.dcl_ma == 0UL) && (g_sil.lim.ccl_ma == 0UL);
    if (report_scen('G', "Stale measurement fail-safe (0 A)", ok) != 0) { return 1; }

    /* H: Unavailable or diverged estimator does NOT suppress valid direct-meas limits */
    setup_sil(false, 60000UL);
    boot_healthy_monitoring();
    g_sil.esnap.est_state = (uint8_t)KR_EST_STATE_DIVERGED;
    g_sil.esnap.soc_valid = false;
    g_sil.esnap.numerical_fault_fallback = true;
    (void)kr_op_limits_eval(60UL, &g_sil.cv, &g_sil.tm, &g_sil.pk, &g_sil.ssnap, &g_sil.esnap, &g_sil.lim);
    ok = g_sil.lim.valid && (g_sil.lim.state == KR_OPLIM_STATE_VALID_DEGRADED_EST) &&
         (g_sil.lim.dcl_ma == 120000UL) && !g_sil.lim.est_used;
    if (report_scen('H', "Diverged EKF falls back to meas limits", ok) != 0) { return 1; }

    /* I: Synthetic cell imbalance + logical balancing selection + closed-loop bleed convergence */
    setup_sil(false, 60000UL);
    g_sil.plant.sim_cell_uv[5] = 3690000L; /* +40 mV on SG 5 */
    boot_healthy_monitoring();
    for (t = 100UL; t <= 200UL; t += 20UL) {
        step_pipeline(t, true, true);
        kr_batt_plant_step_bal_sim(&g_sil.plant, g_sil.fb.obs_sg_mask, 10.0f);
    }
    ok = (g_sil.bsnap.obs_channel_count >= 1U) && (g_sil.bsnap.bal_state == (uint8_t)KR_BAL_STATE_SIMULATED_ACTIVE) &&
         !g_sil.bsnap.bal_hw_authorized; /* Sim active, NEVER physically authorized! */
    if (report_scen('I', "Synthetic imbalance & sim bal active", ok) != 0) { return 1; }

    /* J: Balancing session expiration -> clears request & enters cooldown */
    setup_sil(false, 120UL);
    g_sil.plant.sim_cell_uv[5] = 3690000L;
    boot_healthy_monitoring();
    step_pipeline(100UL, true, true);
    step_pipeline(150UL, true, true);
    step_pipeline(280UL, true, true);
    ok = (g_sil.bsnap.bal_state == (uint8_t)KR_BAL_STATE_INHIBITED) &&
         (g_sil.bsnap.inhibit_reason == (uint8_t)KR_BAL_REASON_SESSION_TIMEOUT) &&
         (g_sil.fb.obs_dev_dcc_mask[0] == 0U);
    if (report_scen('J', "Balancing session timeout -> cleared", ok) != 0) { return 1; }

    /* K: Balancing inhibition + OpLim inhibit following mandatory OV fault (4.32 V) */
    setup_sil(false, 60000UL);
    g_sil.plant.sim_cell_uv[5] = 3690000L;
    boot_healthy_monitoring();
    g_sil.plant.sim_cell_uv[5] = 4320000L; /* Cell OV */
    for (t = 70UL; t <= 220UL; t += 10UL) {
        step_pipeline(t, true, true);
    }
    ok = !g_sil.ssnap.logical_ams_in_ok_req && g_sil.lim.dcl_inhibited &&
         (g_sil.lim.dcl_ma == 0UL) && (g_sil.bsnap.bal_state == (uint8_t)KR_BAL_STATE_INHIBITED);
    if (report_scen('K', "Safety OV inhibits OpLim & Balancing", ok) != 0) { return 1; }

    /* L: Unexpected balancing readback (stuck DCC bit) -> Safety latches READBACK/UNINTENDED fault */
    setup_sil(false, 60000UL);
    boot_healthy_monitoring();
    g_sil.emu.faults.stuck_dcc_mask[1] = 0x0008U;
    step_pipeline(100UL, true, true);
    step_pipeline(110UL, true, true);
    ok = g_sil.fb.unintended_active && g_sil.fb.readback_mismatch &&
         !g_sil.ssnap.logical_ams_in_ok_req &&
         kr_fault_mask_test(g_sil.ssnap.latched_fault_mask_lo, 0UL, KR_FLT_BAL_UNINTENDED);
    if (report_scen('L', "Unexpected DCC trips BAL_UNINTENDED", ok) != 0) { return 1; }

    /* M: Stale balancing request rejected at consumption */
    setup_sil(false, 60000UL);
    boot_healthy_monitoring();
    g_sil.req.valid = true;
    g_sil.req.clear_all = false;
    g_sil.req.safety_ok_at_gen = true;
    g_sil.req.req_timestamp_ms = 50UL;
    g_sil.req.expiry_ms = 120UL;
    g_sil.req.cfg_crc32 = g_sil.cfg.crc32;
    g_sil.req.dev_dcc_mask[0] = 0x0002U;
    (void)kr_afe_acq_process_bal_req(500UL, true, &g_sil.req, &g_sil.fb);
    ok = g_sil.fb.req_rejected && (g_sil.fb.reject_reason == (uint8_t)KR_BAL_REASON_REQ_STALE_OR_EXPIRED) &&
         (g_sil.fb.obs_dev_dcc_mask[0] == 0U);
    if (report_scen('M', "Stale balancing request rejected", ok) != 0) { return 1; }

    /* N: Directional isoSPI failure during balancing request rejects & does not mask fault */
    setup_sil(false, 60000UL);
    boot_healthy_monitoring();
    g_sil.emu.faults.port_a_broken = true;
    step_pipeline(100UL, true, false);
    g_sil.req.valid = true;
    g_sil.req.clear_all = false;
    g_sil.req.safety_ok_at_gen = true;
    g_sil.req.req_timestamp_ms = 100UL;
    g_sil.req.expiry_ms = 400UL;
    g_sil.req.cfg_crc32 = g_sil.cfg.crc32;
    g_sil.req.dev_dcc_mask[0] = 0x0002U;
    (void)kr_afe_acq_process_bal_req(110UL, g_sil.ssnap.logical_ams_in_ok_req, &g_sil.req, &g_sil.fb);
    ok = g_sil.fb.req_rejected && g_sil.aobs.port_a_fault_latched && !g_sil.diag.port_a_ok;
    if (report_scen('N', "Broken Port A rejects bal & latches fault", ok) != 0) { return 1; }

    /* O: Unverified target hardware stays completely UNAVAILABLE & zero physical outputs */
    setup_sil(true, 60000UL);
    step_pipeline(50UL, false, true);
    ok = !g_sil.lim.valid && (g_sil.lim.state == KR_OPLIM_STATE_UNAVAILABLE) &&
         (g_sil.lim.dcl_ma == 0UL) && (g_sil.bsnap.bal_state == (uint8_t)KR_BAL_STATE_UNAVAILABLE) &&
         !g_sil.ssnap.hw_outputs_authorized && !kr_bal_hw_authorized();
    if (report_scen('O', "Target unverified fail-closed all ctrl", ok) != 0) { return 1; }

    /* P: Mandatory OV protection STILL trips when estimation & control are unavailable */
    setup_sil(false, 60000UL);
    boot_healthy_monitoring();
    kr_op_limits_build_target_unverified_cfg(&g_sil.lim_cfg);
    (void)kr_op_limits_init(&g_sil.lim_cfg);
    g_sil.plant.sim_cell_uv[10] = 4320000L;
    for (t = 70UL; t <= 220UL; t += 10UL) {
        step_pipeline(t, true, false);
    }
    ok = !g_sil.lim.valid && !g_sil.ssnap.logical_ams_in_ok_req &&
         kr_fault_mask_test(g_sil.ssnap.latched_fault_mask_lo, 0UL, KR_FLT_CELL_OV);
    if (report_scen('P', "OV trips cleanly with OpLim UNAVAILABLE", ok) != 0) { return 1; }

    printf("CTRL_SIL_PASS: All 16 operating-limits & balancing SIL scenarios (A-P) passed.\n");
    return 0;
}
