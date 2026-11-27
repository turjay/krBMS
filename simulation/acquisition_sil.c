// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file acquisition_sil.c
 * @brief Deterministic host-only Battery Measurement SIL Scenarios A through F.
 */

#include "kr_batt_plant.h"
#include "kr_cfg_defaults.h"
#include "kr_data_mgr.h"
#include "kr_hr_time.h"

#include <stdio.h>
#include <string.h>

static kr_adi_emu_t g_sil_emu;
static kr_batt_plant_t g_sil_plant;
static kr_cfg_bundle_t g_sil_cfg;
static kr_adi_chain_cfg_t g_sil_chain_cfg;
static kr_acq_temp_sensor_map_t g_sil_tmap[20];
static kr_acq_ext_cfg_t g_sil_ext;

static int setup_sil_env(bool target_mode) {
    kr_host_reset_all();
    if ((kr_platform_init() != KR_OK) ||
        (kr_platform_hr_time_init() != KR_OK) ||
        (kr_data_mgr_init() != KR_OK)) {
        return -1;
    }
    if (target_mode) {
        kr_cfg_build_target_unverified_default(&g_sil_cfg);
    } else {
        kr_cfg_build_simulation_default(&g_sil_cfg);
        g_sil_cfg.hw.temp_sensor_count = 20U;
        g_sil_cfg.calib.hv_divider_gain = 100.0f;
        g_sil_cfg.crc32 = kr_cfg_compute_crc32(&g_sil_cfg);
    }
    kr_adi_emu_init(&g_sil_emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_attach(&g_sil_emu);
    kr_adi_chain_build_candidate_130s4p_cfg(&g_sil_chain_cfg, 1U);
    kr_batt_plant_init(&g_sil_plant, 20U);
    kr_batt_plant_build_sim_temp_map(g_sil_tmap, 20U, 10U);

    memset(&g_sil_ext, 0, sizeof(g_sil_ext));
    g_sil_ext.chain_cfg = &g_sil_chain_cfg;
    g_sil_ext.temp_map = g_sil_tmap;
    g_sil_ext.temp_map_count = 20U;
    g_sil_ext.use_redundant_s_adc = true;
    g_sil_ext.is_target_hw = target_mode;
    return 0;
}

int main(void) {
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_afe_chain_diag_t diag;
    kr_acq_sim_pack_in_t pin;

    /* Scenario A: Healthy Synthetic 130s4p Battery */
    if (setup_sil_env(false) != 0) { return 1; }
    if (kr_afe_acq_init_ext(&g_sil_cfg, &g_sil_ext) != KR_OK) { return 1; }
    kr_batt_plant_apply_profile(&g_sil_plant, KR_PLANT_PROF_NOMINAL_BALANCED);
    kr_batt_plant_sync_to_emulator(&g_sil_plant, &g_sil_chain_cfg, g_sil_tmap, 20U,
                                   &g_sil_cfg.calib, &g_sil_emu, 100U, &pin);
    (void)kr_afe_acq_set_sim_pack_inputs(&pin);
    if ((kr_afe_acq_run_cycle(100U, &cv, &tm, &pk, &diag) != KR_OK) ||
        !cv.complete || !tm.complete || (cv.pack_v_sum_mv != 474500UL) ||
        !pk.pack_v_plausibility_ok) {
        printf("M4_SIL_FAIL: Scenario A failed\n");
        return 1;
    }

    /* Scenario B: Measurement Degradation (Invalid cell + NTC short + pack current still observable) */
    g_sil_emu.devs[0].cell_raw[1] = KR_6830B_RAW_INVALID_SENTINEL;
    g_sil_emu.devs[2].gpio_raw[0] = -9900; /* 15 mV shorted NTC on sensor 2 */
    g_sil_plant.sim_pack_curr_ma = -30000L; /* Charge current observable separately */
    kr_batt_plant_sync_to_emulator(&g_sil_plant, &g_sil_chain_cfg, g_sil_tmap, 20U,
                                   &g_sil_cfg.calib, &g_sil_emu, 150U, &pin);
    g_sil_emu.devs[0].cell_raw[1] = KR_6830B_RAW_INVALID_SENTINEL;
    g_sil_emu.devs[2].gpio_raw[0] = -9900;
    (void)kr_afe_acq_set_sim_pack_inputs(&pin);
    for (uint32_t step = 110U; step <= 150U; step += 10U) {
        (void)kr_afe_acq_run_cycle(step, &cv, &tm, &pk, &diag);
    }
    if (cv.complete || (cv.valid_count != 129U) || tm.complete ||
        (pk.curr_status != KR_MEAS_VALID) || (pk.pack_curr_ma != -30000L)) {
        printf("M4_SIL_FAIL: Scenario B failed\n");
        return 1;
    }

    /* Scenario C: Communication Interruption (Mid-run Port A break -> immediate Port B failover preserving FSG26 #90) */
    g_sil_emu.faults.port_a_broken = true;
    if ((kr_afe_acq_run_cycle(160U, &cv, &tm, &pk, &diag) != KR_OK) ||
        !diag.broken_chain_detected || diag.port_a_ok || !diag.port_b_ok ||
        (diag.status != KR_COMM_DEGRADED)) {
        printf("M4_SIL_FAIL: Scenario C detect & failover failed\n");
        return 1;
    }
    if ((kr_afe_acq_run_cycle(170U, &cv, &tm, &pk, &diag) != KR_OK) ||
        !diag.broken_chain_detected || diag.port_a_ok || !diag.port_b_ok ||
        (diag.status != KR_COMM_DEGRADED)) {
        printf("M4_SIL_FAIL: Scenario C Port B recovery persistence failed\n");
        return 1;
    }

    /* Scenario D: Freshness Failure (Updates fail, clock advances, STALE surfaced) */
    g_sil_emu.faults.force_all_ff_resp = true;
    kr_host_set_time_ms(1000U);
    (void)kr_afe_acq_run_cycle(1000U, &cv, &tm, &pk, &diag);
    if ((pk.curr_status != KR_MEAS_STALE) || (tm.overall_status != KR_MEAS_STALE) ||
        (cv.overall_status != KR_MEAS_INVALID)) {
        printf("M4_SIL_FAIL: Scenario D failed\n");
        return 1;
    }

    /* Scenario E: Unverified Hardware Configuration stays fail-closed */
    if (setup_sil_env(true) != 0) { return 1; }
    kr_host_set_spi_backend(NULL);
    if (kr_afe_acq_init_ext(&g_sil_cfg, &g_sil_ext) != KR_ERR_NOT_SUPPORTED) {
        printf("M4_SIL_FAIL: Scenario E expected NOT_SUPPORTED\n");
        return 1;
    }
    (void)kr_afe_acq_run_cycle(200U, &cv, &tm, &pk, &diag);
    if ((pk.curr_status != KR_MEAS_INVALID) || (tm.overall_status != KR_MEAS_INVALID) ||
        cv.complete) {
        printf("M4_SIL_FAIL: Scenario E fabricated valid output\n");
        return 1;
    }

    /* Scenario F: Numeric Extremes (546,000 mV pack sum, 109,200 mV seg sum) */
    if (setup_sil_env(false) != 0) { return 1; }
    if (kr_afe_acq_init_ext(&g_sil_cfg, &g_sil_ext) != KR_OK) { return 1; }
    for (uint16_t k = 0U; k < KR_PACK_SERIES_GROUPS; k++) {
        g_sil_plant.sim_cell_uv[k] = 4200000L;
    }
    g_sil_plant.sim_hv_node_mv = 5460L; /* 546,000 mV */
    kr_batt_plant_sync_to_emulator(&g_sil_plant, &g_sil_chain_cfg, g_sil_tmap, 20U,
                                   &g_sil_cfg.calib, &g_sil_emu, 10U, &pin);
    (void)kr_afe_acq_set_sim_pack_inputs(&pin);
    if ((kr_afe_acq_run_cycle(10U, &cv, &tm, &pk, &diag) != KR_OK) ||
        (cv.pack_v_sum_mv != 546000UL) || (cv.seg_sum_mv[0] != 109200UL) ||
        !pk.pack_v_plausibility_ok) {
        printf("M4_SIL_FAIL: Scenario F failed\n");
        return 1;
    }

    printf("M4_SIL_PASS: Scenarios A-F passed (546000 mV pack sum, 109200 mV seg sum, non-masking faults verified).\n");
    return 0;
}
