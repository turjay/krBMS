// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file system_stress_sil.c
 * @brief Long-Duration (600,000 ms virtual + rollover burst) integrated system stress test.
 *
 * Strictly distinguishes accelerated virtual elapsed time (600.0 s) from actual host wall-clock runtime.
 */

#include "kr_adi_emulator.h"
#include "kr_app_runtime.h"
#include "kr_batt_plant.h"
#include "kr_can.h"
#include "kr_cfg_defaults.h"
#include "kr_data_mgr.h"
#include "kr_diag_log.h"
#include "kr_platform_host.h"
#include "kr_sys_mon.h"

#include <stdio.h>
#include <string.h>
#include <time.h>

typedef struct {
    uint32_t tx_ok;
    uint32_t drops;
} stress_can_ctx_t;

static stress_can_ctx_t g_sc;
static kr_adi_emu_t g_emu;
static kr_batt_plant_t g_plant;
static kr_adi_chain_cfg_t g_chain_cfg;
static kr_acq_temp_sensor_map_t g_tmap[20];
static kr_cfg_bundle_t g_cfg;

static kr_status_t st_init(uint32_t bps, void *ctx) { (void)ctx; return (bps == 500000UL) ? KR_OK : KR_ERR_INVALID_ARG; }
static kr_status_t st_status(kr_can_bus_status_t *s, void *ctx) { (void)ctx; s->state = KR_PERIPH_READY; return KR_OK; }
static kr_status_t st_recover(void *ctx) { (void)ctx; return KR_OK; }
static kr_status_t st_tx(uint16_t id, const uint8_t *d, uint8_t dlc, uint32_t to, void *ctx) {
    stress_can_ctx_t *c = (stress_can_ctx_t *)ctx;
    (void)id; (void)d; (void)dlc; (void)to;
    c->tx_ok++;
    return KR_OK;
}

int main(void) {
    kr_host_can_backend_t cbe;
    kr_app_rt_boot_cfg_t bcfg;
    kr_app_rt_state_t rstate;
    kr_task_health_t h_saf, h_acq, h_can, h_est, h_diag;
    kr_data_domain_stats_t d_pack, d_cv, d_est;
    clock_t wc_start, wc_end;
    uint32_t tick;
    const uint32_t total_ticks = 60000UL; /* 60,000 * 10 ms = 600,000 ms (10 min virtual) */
    uint32_t rollover_ticks = 500UL;

    kr_host_reset_all();
    memset(&g_sc, 0, sizeof(g_sc));
    kr_host_set_wdg_hw_supported(true);

    kr_cfg_build_simulation_default(&g_cfg);
    g_cfg.hw.temp_sensor_count = 20U;
    g_cfg.safety.required_temp_sensors = 20U;
    g_cfg.calib.hv_divider_gain = 100.0f;
    g_cfg.crc32 = kr_cfg_compute_crc32(&g_cfg);

    kr_adi_emu_init(&g_emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_attach(&g_emu);
    kr_adi_chain_build_candidate_130s4p_cfg(&g_chain_cfg, 1U);
    kr_batt_plant_init(&g_plant, 20U);
    kr_batt_plant_build_sim_temp_map(g_tmap, 20U, 10U);

    memset(&cbe, 0, sizeof(cbe));
    cbe.on_init = st_init;
    cbe.on_tx = st_tx;
    cbe.on_status = st_status;
    cbe.on_recover = st_recover;
    cbe.user_ctx = &g_sc;
    kr_host_set_can_backend(&cbe);

    memset(&bcfg, 0, sizeof(bcfg));
    bcfg.is_target_hw = false;
    bcfg.allow_sim_logical_auth = true;
    bcfg.custom_cfg = &g_cfg;
    bcfg.custom_chain_cfg = &g_chain_cfg;
    bcfg.custom_temp_map = g_tmap;
    bcfg.custom_temp_map_count = 20U;

    if (kr_app_rt_boot_init(&bcfg) != KR_OK) { return 1; }
    if (kr_app_rt_init_subsystems() != KR_OK) { return 2; }

    wc_start = clock();

    /* 1. Sustained 600,000 ms dynamic drive + regen + fault/recovery cycle */
    for (tick = 1U; tick <= total_ticks; tick++) {
        uint32_t t_ms = tick * UINT32_C(10);
        uint64_t sum_uv = 0ULL;
        kr_acq_sim_pack_in_t pin;
        uint16_t i;

        g_plant.sim_pack_curr_ma = ((tick / 500UL) % 2UL == 0UL) ? 45000L : -18000L;
        if ((tick % 12000UL) == 5000UL) {
            /* Brief diagnostic/CAN warning pulse without critical fault trip */
            kr_fault_event_t evt;
            memset(&evt, 0, sizeof(evt));
            evt.fault_id = KR_FLT_CAN_BUS_OFF;
            (void)kr_can_submit_fault_event(&evt);
        }

        kr_host_set_time_ms(t_ms);
        for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
            sum_uv += (uint64_t)g_plant.sim_cell_uv[i];
        }
        g_plant.sim_hv_node_mv = (int32_t)(sum_uv / 100000ULL);
        kr_batt_plant_sync_to_emulator(&g_plant, &g_chain_cfg, g_tmap, 20U,
                                       &g_cfg.calib, &g_emu, t_ms, &pin);
        (void)kr_afe_acq_set_sim_pack_inputs(&pin);

        kr_app_rt_step_safety_sup(t_ms, t_ms, 0UL, 380U, true);
        kr_app_rt_step_afe_acq(t_ms, t_ms + UINT32_C(1), 0UL, 420U, true);
        if ((t_ms % 20UL) == 0UL) { kr_app_rt_step_sys_mon(t_ms, t_ms + UINT32_C(2), 0UL, 300U, true); }
        kr_app_rt_step_can_comm(t_ms, t_ms + UINT32_C(3), 0UL, 410U, true);
        if ((t_ms % 100UL) == 0UL) { kr_app_rt_step_app_est(t_ms, t_ms + UINT32_C(4), 0UL, 520U, true); }
        if ((t_ms % 200UL) == 0UL) { kr_app_rt_step_diag_log(t_ms, t_ms + UINT32_C(5), 0UL, 300U, true); }
    }

    /* 2. Accelerated 5,000 ms UINT32_MAX rollover burst */
    for (tick = 0U; tick < rollover_ticks; tick++) {
        uint32_t t_ms = (uint32_t)(UINT32_C(0xFFFFFF00) + tick * UINT32_C(10));
        kr_host_set_time_ms(t_ms);
        kr_app_rt_step_safety_sup(t_ms, t_ms, 0UL, 380U, true);
        kr_app_rt_step_afe_acq(t_ms, t_ms + UINT32_C(1), 0UL, 420U, true);
        kr_app_rt_step_can_comm(t_ms, t_ms + UINT32_C(3), 0UL, 410U, true);
    }

    wc_end = clock();

    if (kr_app_rt_get_state(&rstate) != KR_OK) { return 3; }
    (void)kr_sys_mon_get_task_health(KR_TASK_SAFETY_SUP, &h_saf);
    (void)kr_sys_mon_get_task_health(KR_TASK_AFE_ACQ, &h_acq);
    (void)kr_sys_mon_get_task_health(KR_TASK_CAN_COMM, &h_can);
    (void)kr_sys_mon_get_task_health(KR_TASK_APP_EST, &h_est);
    (void)kr_sys_mon_get_task_health(KR_TASK_DIAG_LOG, &h_diag);
    (void)kr_data_mgr_get_domain_stats(KR_DOM_PACK, &d_pack);
    (void)kr_data_mgr_get_domain_stats(KR_DOM_CELL_V, &d_cv);
    (void)kr_data_mgr_get_domain_stats(KR_DOM_EST, &d_est);

    if (h_saf.timing.cycle_count < 60500UL || d_pack.timeout_count != 0UL || d_cv.timeout_count != 0UL) {
        return 4;
    }

    printf("M9_STRESS_PASS: virtual_ms=%lu wall_s=%.3f saf_cyc=%lu acq_cyc=%lu can_cyc=%lu est_cyc=%lu diag_cyc=%lu "
           "hp_hwm=%lu bulk_hwm=%lu rx_hwm=%lu can_tx=%lu evt_drop=%lu pack_pub=%lu cv_pub=%lu est_pub=%lu\n",
           (unsigned long)(total_ticks * UINT32_C(10) + rollover_ticks * UINT32_C(10)),
           (double)(wc_end - wc_start) / (double)CLOCKS_PER_SEC,
           (unsigned long)h_saf.timing.cycle_count,
           (unsigned long)h_acq.timing.cycle_count,
           (unsigned long)h_can.timing.cycle_count,
           (unsigned long)h_est.timing.cycle_count,
           (unsigned long)h_diag.timing.cycle_count,
           (unsigned long)rstate.can_diag.hp_queue_hwm,
           (unsigned long)rstate.can_diag.bulk_queue_hwm,
           (unsigned long)rstate.can_diag.rx_queue_hwm,
           (unsigned long)rstate.can_diag.tx_ok_count,
           (unsigned long)rstate.can_diag.fault_evt_dropped_count,
           (unsigned long)d_pack.publish_count,
           (unsigned long)d_cv.publish_count,
           (unsigned long)d_est.publish_count);
    return 0;
}
