// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file estimation_sil.c
 * @brief Deterministic Host-Only Multi-Rate Acquisition + EKF + SOH + Safety SIL Suite.
 */

#include "kr_batt_plant.h"
#include "kr_cfg_defaults.h"
#include "kr_data_mgr.h"
#include "kr_hr_time.h"
#include "kr_safety.h"
#include "kr_state_est.h"

#include <math.h>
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
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_afe_chain_diag_t diag;
    kr_acq_diag_obs_t obs;
    kr_acq_sim_pack_in_t pin;
    kr_safety_snapshot_t ssnap;
    kr_est_snapshot_t esnap;
    float32_t sim_v_rc1_v;
} g_sil;

static int setup_sil(bool target_mode, float32_t init_soc_frac, bool allow_soh) {
    g_sil.sim_v_rc1_v = 0.0f;
    kr_host_reset_all();
    if ((kr_platform_init() != KR_OK) ||
        (kr_platform_hr_time_init() != KR_OK) ||
        (kr_data_mgr_init() != KR_OK)) {
        return -1;
    }

    if (target_mode) {
        kr_cfg_build_target_unverified_default(&g_sil.cfg);
        g_sil.saf_ext.is_target_hw = true;
        g_sil.saf_ext.sim_allow_logical_auth = false;
        g_sil.acq_ext.is_target_hw = true;
        if (kr_state_est_init(KR_EST_MODEL_PACK_1RC_EKF, &g_sil.cfg.calib) != KR_OK) {
            return -1;
        }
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

        g_sil.acq_ext.chain_cfg = &g_sil.chain_cfg;
        g_sil.acq_ext.temp_map = g_sil.tmap;
        g_sil.acq_ext.temp_map_count = 20U;
        g_sil.acq_ext.use_redundant_s_adc = true;
        g_sil.acq_ext.is_target_hw = false;
        if (kr_afe_acq_init_ext(&g_sil.cfg, &g_sil.acq_ext) != KR_OK) {
            return -1;
        }

        g_sil.saf_ext.is_target_hw = false;
        g_sil.saf_ext.sim_allow_logical_auth = true;

        memset(&g_sil.est_ext, 0, sizeof(g_sil.est_ext));
        g_sil.est_ext.model = KR_EST_MODEL_PACK_1RC_EKF;
        kr_est_build_synthetic_p42a_params(&g_sil.est_ext.params);
        g_sil.est_ext.is_target_hw = false;
        g_sil.est_ext.calib_calibrated = true;
        g_sil.est_ext.allow_soh_update = allow_soh;
        g_sil.est_ext.init_soc_frac = init_soc_frac;
        g_sil.est_ext.max_meas_age_ms = 250U;
        if (kr_state_est_init_ext(&g_sil.est_ext) != KR_OK) {
            return -1;
        }
    }

    if (kr_safety_init_ext(&g_sil.cfg, &g_sil.saf_ext) != KR_OK) {
        return -1;
    }
    return 0;
}

static void sync_plant_cell_v_to_soc(float32_t soc_frac, float32_t curr_a, float32_t dt_s) {
    float32_t ocv_pack = 0.0f;
    float32_t vt_pack;
    float32_t vt_cell_uv;
    uint16_t k;
    (void)kr_ocv_eval(&g_sil.est_ext.params.ocv, soc_frac, &ocv_pack, NULL);
    if (dt_s > 0.0f) {
        const float32_t tau1 = g_sil.est_ext.params.rc1_r1_ohm * g_sil.est_ext.params.rc1_c1_f;
        const float32_t alpha = expf(-dt_s / tau1);
        g_sil.sim_v_rc1_v = (alpha * g_sil.sim_v_rc1_v) +
                            (g_sil.est_ext.params.rc1_r1_ohm * (1.0f - alpha) * curr_a);
    }
    vt_pack = ocv_pack - (g_sil.est_ext.params.rc1_r0_ohm * curr_a) - g_sil.sim_v_rc1_v;
    vt_cell_uv = (vt_pack / 130.0f) * 1000000.0f;
    for (k = 0U; k < KR_PACK_SERIES_GROUPS; k++) {
        g_sil.plant.sim_cell_uv[k] = (int32_t)vt_cell_uv;
    }
    g_sil.plant.sim_pack_curr_ma = (int32_t)(curr_a * 1000.0f);
    g_sil.plant.sim_hv_node_mv = (int32_t)(vt_pack * 10.0f); /* 100:1 div */
}

static void run_step_10ms(uint32_t now_ms, bool run_est, float32_t inj_hv_spike_v) {
    kr_safety_eval_in_t sin;
    uint32_t dm_el = 0UL;
    kr_status_t dm_st;

    kr_host_set_time_ms(now_ms);
    if (!g_sil.acq_ext.is_target_hw) {
        kr_batt_plant_sync_to_emulator(&g_sil.plant, &g_sil.chain_cfg, g_sil.tmap, 20U,
                                       &g_sil.cfg.calib, &g_sil.emu, now_ms, &g_sil.pin);
        (void)kr_afe_acq_set_sim_pack_inputs(&g_sil.pin);
        (void)kr_afe_acq_run_cycle(now_ms, &g_sil.cv, &g_sil.tm, &g_sil.pk, &g_sil.diag);
        (void)kr_afe_acq_get_diag_obs(&g_sil.obs);
    }

    dm_st = kr_data_read_safety_inputs(&g_sil.cv, &g_sil.tm, &g_sil.pk, 4UL, &dm_el);

    if (run_est) {
        kr_pack_snapshot_t pk_est = g_sil.pk;
        pk_est.pack_v_hv_mv += (int32_t)(inj_hv_spike_v * 1000.0f);
        (void)kr_state_est_eval_snapshots(now_ms, &g_sil.cv, &g_sil.tm, &pk_est,
                                          (dm_st == KR_OK), &g_sil.esnap);
        (void)kr_data_publish_est(&g_sil.esnap, 4UL);
    }

    memset(&sin, 0, sizeof(sin));
    sin.cell_v = &g_sil.cv;
    sin.temp = &g_sil.tm;
    sin.pack = &g_sil.pk;
    sin.afe_diag = &g_sil.diag;
    sin.acq_obs = &g_sil.obs;
    sin.data_mgr_read_ok = (dm_st == KR_OK);
    sin.sys_mon_all_healthy = true;
    sin.self_test_passed = true;
    sin.est_diverged = g_sil.esnap.numerical_fault_fallback;
    (void)kr_safety_eval_ext(now_ms, &sin, &g_sil.ssnap);
    (void)kr_data_publish_safety(&g_sil.ssnap, 2UL);
}

int main(void) {
    uint32_t t;
    float32_t true_soc;
    bool ok;

    /* Scen A: Rest OCV init (50% SOC at 0 A) + healthy monitoring */
    if (setup_sil(false, -1.0f, false) != 0) { return 1; }
    sync_plant_cell_v_to_soc(0.50f, 0.0f, 0.0f);
    for (t = 10UL; t <= 200UL; t += 10UL) {
        run_step_10ms(t, (t % 100UL) == 0UL, 0.0f);
    }
    ok = g_sil.esnap.soc_valid && (g_sil.esnap.est_state == (uint8_t)KR_EST_STATE_VALID) &&
         (fabsf(g_sil.esnap.soc_pct - 50.0f) < 1.0f) && g_sil.ssnap.logical_ams_in_ok_req;
    printf("EST SIL A | soc=%.2f%% est_st=%u bms=%u ams=%d lat=0x%08X | Rest OCV init + monitoring [%s]\n",
           (double)g_sil.esnap.soc_pct, (unsigned)g_sil.esnap.est_state,
           (unsigned)g_sil.ssnap.bms_state, g_sil.ssnap.logical_ams_in_ok_req ? 1 : 0,
           (unsigned)g_sil.ssnap.latched_fault_mask_lo, ok ? "PASS" : "FAIL");
    if (!ok) { return 1; }

    /* Scen B: Multi-rate 10 ms sub-period pulses integrated over 100 ms cycles (zero loss) */
    if (setup_sil(false, 0.70f, false) != 0) { return 1; }
    true_soc = 0.70f;
    for (t = 10UL; t <= 1000UL; t += 10UL) {
        /* 50 ms at +40 A, 50 ms at -40 A within each 100 ms window -> net 0 Ah */
        float32_t cur = (((t / 10UL) % 10UL) < 5UL) ? 40.0f : -40.0f;
        sync_plant_cell_v_to_soc(true_soc, cur, 0.01f);
        run_step_10ms(t, (t % 100UL) == 0UL, 0.0f);
    }
    ok = g_sil.esnap.soc_valid && (fabsf(g_sil.esnap.soc_pct - 70.0f) < 1.5f);
    printf("EST SIL B | soc=%.2f%% | Multi-rate 10 ms sub-period pulse integration [%s]\n",
           (double)g_sil.esnap.soc_pct, ok ? "PASS" : "FAIL");
    if (!ok) { return 1; }

    /* Scen C: +15% Initial SOC error convergence over 30 s */
    if (setup_sil(false, 0.85f, false) != 0) { return 1; }
    true_soc = 0.70f;
    for (t = 10UL; t <= 30000UL; t += 10UL) {
        float32_t cur = 25.0f;
        true_soc -= (cur * 0.01f) / (3600.0f * 16.8f);
        sync_plant_cell_v_to_soc(true_soc, cur, 0.01f);
        run_step_10ms(t, (t % 100UL) == 0UL, 0.0f);
    }
    ok = g_sil.esnap.soc_valid && (fabsf(g_sil.esnap.soc_pct - (true_soc * 100.0f)) < 3.0f);
    printf("EST SIL C | est=%.2f%% true=%.2f%% | +15%% Initial SOC convergence [%s]\n",
           (double)g_sil.esnap.soc_pct, (double)(true_soc * 100.0f), ok ? "PASS" : "FAIL");
    if (!ok) { return 1; }

    /* Scen D: Target unverified build fails closed cleanly (UNAVAILABLE, soc_valid=0, ams=0) */
    if (setup_sil(true, -1.0f, false) != 0) { return 1; }
    for (t = 10UL; t <= 200UL; t += 10UL) {
        run_step_10ms(t, (t % 100UL) == 0UL, 0.0f);
    }
    ok = !g_sil.esnap.soc_valid && !g_sil.esnap.soh_valid &&
         (g_sil.esnap.est_state == (uint8_t)KR_EST_STATE_UNAVAILABLE) &&
         !g_sil.ssnap.logical_ams_in_ok_req && !g_sil.ssnap.hw_outputs_authorized;
    printf("EST SIL D | est_st=%u valid=%d ams=%d | Target unverified fail-closed [%s]\n",
           (unsigned)g_sil.esnap.est_state, g_sil.esnap.soc_valid ? 1 : 0,
           g_sil.ssnap.logical_ams_in_ok_req ? 1 : 0, ok ? "PASS" : "FAIL");
    if (!ok) { return 1; }

    /* Scen E: Estimator divergence concurrent with Cell OV 4.32 V -> Safety STILL trips! */
    if (setup_sil(false, 0.65f, false) != 0) { return 1; }
    true_soc = 0.65f;
    sync_plant_cell_v_to_soc(true_soc, 10.0f, 0.0f);
    for (t = 10UL; t <= 100UL; t += 10UL) {
        run_step_10ms(t, (t % 100UL) == 0UL, 0.0f);
    }
    /* Trigger estimator divergence via +150 V spikes + inject 4.32 V Cell OV */
    for (t = 110UL; t <= 500UL; t += 10UL) {
        if (t >= 200UL) {
            g_sil.plant.sim_cell_uv[3] = 4320000L;
        }
        run_step_10ms(t, (t % 100UL) == 0UL, 150.0f);
    }
    ok = g_sil.esnap.numerical_fault_fallback &&
         (g_sil.esnap.est_state == (uint8_t)KR_EST_STATE_DIVERGED) &&
         !g_sil.ssnap.logical_ams_in_ok_req &&
         kr_fault_mask_test(g_sil.ssnap.latched_fault_mask_lo, 0UL, KR_FLT_CELL_OV);
    printf("EST SIL E | est_st=%u ssnap_ams=%d lat=0x%08X | EKF diverged + OV trip independent [%s]\n",
           (unsigned)g_sil.esnap.est_state, g_sil.ssnap.logical_ams_in_ok_req ? 1 : 0,
           (unsigned)g_sil.ssnap.latched_fault_mask_lo, ok ? "PASS" : "FAIL");
    if (!ok) { return 1; }

    printf("EST_SIL_PASS: All 5 integrated estimation + safety-independence scenarios passed.\n");
    return 0;
}
