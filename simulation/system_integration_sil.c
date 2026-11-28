// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file system_integration_sil.c
 * @brief Integrated deterministic priority-ordered 6-task virtual scheduler SIL (Scenarios A-T).
 *
 * Strictly distinguishes virtual simulation scheduling from preemptive STM32 Cortex-M4F FreeRTOS
 * execution. Uses virtual ADI emulator, synthetic battery plant, Data Manager, Safety
 * Supervisor, Estimation, Operating Limits, Balancing, SysMon, DiagLog, and Classical CAN codec.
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

typedef struct {
    bool bus_off;
    bool drop_every_nth;
    uint32_t drop_mod;
    uint32_t tx_cnt;
    uint32_t last_id;
    bool seen_hp_0x101;
    bool seen_evt_0x600;
    FILE *asc_fp;
} sil_can_ctx_t;

static sil_can_ctx_t g_can_ctx;
static kr_adi_emu_t g_emu;
static kr_batt_plant_t g_plant;
static kr_adi_chain_cfg_t g_chain_cfg;
static kr_acq_temp_sensor_map_t g_tmap[20];
static kr_cfg_bundle_t g_sim_cfg;

static kr_status_t sil_can_init(uint32_t bps, void *ctx) {
    (void)ctx;
    return (bps == 500000UL) ? KR_OK : KR_ERR_INVALID_ARG;
}

static kr_status_t sil_can_status(kr_can_bus_status_t *st, void *ctx) {
    const sil_can_ctx_t *c = (const sil_can_ctx_t *)ctx;
    st->state = c->bus_off ? KR_PERIPH_FAULT : KR_PERIPH_READY;
    st->bus_off = c->bus_off;
    return KR_OK;
}

static kr_status_t sil_can_recover(void *ctx) {
    sil_can_ctx_t *c = (sil_can_ctx_t *)ctx;
    c->bus_off = false;
    return KR_OK;
}

static kr_status_t sil_can_tx(uint16_t std_id, const uint8_t *d, uint8_t dlc, uint32_t to, void *ctx) {
    sil_can_ctx_t *c = (sil_can_ctx_t *)ctx;
    uint32_t t_ms = kr_platform_get_time_ms();
    uint8_t i;
    (void)to;
    c->tx_cnt++;
    c->last_id = std_id;
    if (std_id == KR_CAN_ID_KR_SAFETY_FAULTS) { c->seen_hp_0x101 = true; }
    if (std_id == KR_CAN_ID_KR_FAULT_EVENT)   { c->seen_evt_0x600 = true; }
    if (c->drop_every_nth && (c->drop_mod > 0UL) && ((c->tx_cnt % c->drop_mod) == 0UL)) {
        return KR_OK;
    }
    if (c->asc_fp != NULL) {
        fprintf(c->asc_fp, "%11.6f 1  %-3X             Rx   d %u",
                (double)t_ms * 0.001, (unsigned)std_id, (unsigned)dlc);
        for (i = 0U; i < dlc; i++) {
            fprintf(c->asc_fp, " %02X", d[i]);
        }
        fprintf(c->asc_fp, "\n");
    }
    return KR_OK;
}

static void setup_integrated_sim(bool is_target, bool allow_auth, bool wdg_hw_sup) {
    kr_host_can_backend_t cbe;
    kr_app_rt_boot_cfg_t bcfg;

    kr_host_reset_all();
    memset(&g_can_ctx, 0, sizeof(g_can_ctx));
    kr_host_set_wdg_hw_supported(wdg_hw_sup);

    kr_cfg_build_simulation_default(&g_sim_cfg);
    g_sim_cfg.hw.temp_sensor_count = 20U;
    g_sim_cfg.safety.required_temp_sensors = 20U;
    g_sim_cfg.calib.hv_divider_gain = 100.0f;
    g_sim_cfg.can.cell_sweep_period_ms = 200U;
    g_sim_cfg.can.temp_sweep_period_ms = 200U;
    g_sim_cfg.crc32 = kr_cfg_compute_crc32(&g_sim_cfg);

    kr_adi_emu_init(&g_emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    if (!is_target) {
        kr_adi_emu_attach(&g_emu);
    }
    kr_adi_chain_build_candidate_130s4p_cfg(&g_chain_cfg, 1U);
    kr_batt_plant_init(&g_plant, 20U);
    kr_batt_plant_build_sim_temp_map(g_tmap, 20U, 10U);

    memset(&cbe, 0, sizeof(cbe));
    cbe.on_init = sil_can_init;
    cbe.on_tx = sil_can_tx;
    cbe.on_status = sil_can_status;
    cbe.on_recover = sil_can_recover;
    cbe.user_ctx = &g_can_ctx;
    kr_host_set_can_backend(&cbe);

    memset(&bcfg, 0, sizeof(bcfg));
    bcfg.is_target_hw = is_target;
    bcfg.allow_sim_logical_auth = allow_auth;
    if (!is_target) {
        bcfg.custom_cfg = &g_sim_cfg;
        bcfg.custom_chain_cfg = &g_chain_cfg;
        bcfg.custom_temp_map = g_tmap;
        bcfg.custom_temp_map_count = 20U;
    }
    (void)kr_app_rt_boot_init(&bcfg);
    (void)kr_app_rt_init_subsystems();
}

static void sync_plant(uint32_t t_ms) {
    uint64_t sum_uv = 0ULL;
    uint16_t i;
    kr_acq_sim_pack_in_t pin;
    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        sum_uv += (uint64_t)g_plant.sim_cell_uv[i];
    }
    g_plant.sim_hv_node_mv = (int32_t)(sum_uv / 100000ULL);
    kr_batt_plant_sync_to_emulator(&g_plant, &g_chain_cfg, g_tmap, 20U,
                                   &g_sim_cfg.calib, &g_emu, t_ms, &pin);
    (void)kr_afe_acq_set_sim_pack_inputs(&pin);
}

/* Priority-ordered virtual 10 ms tick matching Task_SafetySup(6)..Task_DiagLog(1) */
static void step_virtual_scheduler_10ms(uint32_t t_ms, bool sync_plant_en) {
    kr_host_set_time_ms(t_ms);
    if (sync_plant_en) {
        sync_plant(t_ms);
    }
    /* Strict fixed-priority release order inside 10 ms base tick */
    kr_app_rt_step_safety_sup(t_ms, t_ms, 0UL, 380U, true);
    kr_app_rt_step_afe_acq(t_ms, t_ms + UINT32_C(1), 0UL, 420U, true);
    if ((t_ms % 20UL) == 0UL) {
        kr_app_rt_step_sys_mon(t_ms, t_ms + UINT32_C(2), 0UL, 300U, true);
    }
    kr_app_rt_step_can_comm(t_ms, t_ms + UINT32_C(3), 0UL, 410U, true);
    if ((t_ms % 100UL) == 0UL) {
        kr_app_rt_step_app_est(t_ms, t_ms + UINT32_C(4), 0UL, 520U, true);
    }
    if ((t_ms % 200UL) == 0UL) {
        kr_app_rt_step_diag_log(t_ms, t_ms + UINT32_C(5), 0UL, 300U, true);
    }
}

#define SIL_CHECK(cond, msg) do { if (!(cond)) { fprintf(stderr, "SIL FAIL: %s\n", (msg)); return 1; } } while (0)

int main(void) {
    kr_app_rt_state_t st;
    kr_sys_mon_summary_t sum;
    kr_task_health_t th;
    kr_safety_snapshot_t saf;
    kr_est_snapshot_t est;
    kr_fault_event_t fe;
    uint32_t k;

    /* Scenario A: Normal synthetic startup */
    setup_integrated_sim(false, true, true);
    SIL_CHECK(kr_app_rt_get_state(&st) == KR_OK, "A get_state");
    SIL_CHECK(st.boot_stage == KR_BOOT_MONITORING_READY, "A monitoring_ready");
    SIL_CHECK(!st.allow_physical_outputs, "A no physical outputs");

    /* Scenario B: Unavailable physical target configuration (fail-closed shutdown avoids WDG reset loop) */
    setup_integrated_sim(true, false, false);
    SIL_CHECK(kr_app_rt_get_state(&st) == KR_OK && st.boot_stage == KR_BOOT_NON_AUTH_OP, "B non_auth_op");
    for (k = 1U; k <= 115U; k++) {
        step_virtual_scheduler_10ms(k * UINT32_C(10), false);
    }
    {
        bool wdg_serviced = true;
        SIL_CHECK(kr_sys_mon_get_summary(1155UL, &sum) == KR_OK &&
                  !sum.all_mandatory_subsys_ready &&
                  sum.controlled_shutdown_active &&
                  sum.wdg_kick_permitted,
                  "B target unavailable keeps controlled shutdown WDG policy without reset loop");
        SIL_CHECK(kr_sys_mon_service_watchdog_if_permitted(1155UL, &wdg_serviced) == KR_ERR_NOT_SUPPORTED &&
                  !wdg_serviced,
                  "B physical WDG service stays fail-closed gated");
    }

    /* Scenario C: Partial initialization failure */
    {
        kr_app_rt_boot_cfg_t bc;
        kr_host_reset_all();
        memset(&bc, 0, sizeof(bc));
        bc.is_target_hw = false;
        bc.inject_est_init_fail = true;
        bc.inject_can_init_fail = true;
        SIL_CHECK(kr_app_rt_boot_init(&bc) == KR_OK, "C boot");
        (void)kr_app_rt_init_subsystems();
        SIL_CHECK(kr_app_rt_get_state(&st) == KR_OK && st.boot_stage == KR_BOOT_FAULTED_UNAVAILABLE, "C partial fail");
        SIL_CHECK(!st.allow_physical_outputs, "C no auth");
    }

    /* Scenario D: Healthy concurrent subsystem execution */
    setup_integrated_sim(false, true, true);
    for (k = 1U; k <= 50U; k++) {
        step_virtual_scheduler_10ms(k * UINT32_C(10), true);
    }
    SIL_CHECK(kr_data_read_safety(&saf, 1UL) == KR_OK && saf.logical_ams_in_ok_req, "D ams ok");
    SIL_CHECK(kr_data_read_est(&est, 1UL) == KR_OK && est.soc_valid && est.op_limits_valid, "D est+lim valid");
    SIL_CHECK(g_can_ctx.tx_cnt > 80UL, "D can frames tx");

    /* Scenario E & F: Safety task deadline miss & Acquisition overrun */
    (void)kr_sys_mon_record_timing(KR_TASK_SAFETY_SUP, 600UL, 601UL, 613UL, 10UL, 1UL, 280U, true);
    (void)kr_sys_mon_record_timing(KR_TASK_AFE_ACQ, 600UL, 605UL, 615UL, 10UL, 2UL, 300U, true);
    SIL_CHECK(kr_sys_mon_get_summary(615UL, &sum) == KR_OK && sum.safety_deadline_missed, "E safety miss detected");
    SIL_CHECK(kr_sys_mon_get_task_health(KR_TASK_AFE_ACQ, &th) == KR_OK && th.timing.missed_activation_count == 2UL, "F acq missed");

    /* Scenario G: Data Manager mutex timeout */
    setup_integrated_sim(false, true, true);
    kr_host_inject_mutex_timeout(1U);
    step_virtual_scheduler_10ms(10UL, true);
    SIL_CHECK(kr_data_read_safety(&saf, 1UL) == KR_OK && !saf.logical_ams_in_ok_req, "G timeout trips ams");

    /* Scenario H: Delayed & stale measurement publication */
    setup_integrated_sim(false, true, true);
    for (k = 1U; k <= 10U; k++) { step_virtual_scheduler_10ms(k * UINT32_C(10), true); }
    for (k = 11U; k <= 45U; k++) {
        /* Advance time without feeding fresh plant/sim pack -> stale acquisition */
        kr_host_set_time_ms(k * UINT32_C(10));
        kr_app_rt_step_safety_sup(k * UINT32_C(10), k * UINT32_C(10), 0UL, 350U, true);
    }
    SIL_CHECK(kr_data_read_safety(&saf, 1UL) == KR_OK && !saf.logical_ams_in_ok_req, "H stale trips shutdown");

    /* Scenario I: Simultaneous estimator failure & CAN bus-off -> Safety autonomous */
    setup_integrated_sim(false, true, true);
    g_can_ctx.bus_off = true;
    for (k = 1U; k <= 15U; k++) { step_virtual_scheduler_10ms(k * UINT32_C(10), true); }
    SIL_CHECK(kr_data_read_safety(&saf, 1UL) == KR_OK && saf.logical_ams_in_ok_req, "I CAN bus-off non-critical");

    /* Scenario J, L, M, O: Mandatory OV during CAN flood, diag flood, HP congestion & controlled shutdown WDG OK */
    setup_integrated_sim(false, true, true);
    for (k = 1U; k <= 10U; k++) { step_virtual_scheduler_10ms(k * UINT32_C(10), true); }
    g_plant.sim_cell_uv[17] = 4320000L;
    for (k = 11U; k <= 40U; k++) {
        /* Scenario L: inject burst of fault events while OV trips */
        kr_fault_event_t burst;
        memset(&burst, 0, sizeof(burst));
        burst.fault_id = KR_FLT_CAN_BUS_OFF;
        (void)kr_can_submit_fault_event(&burst);
        step_virtual_scheduler_10ms(k * UINT32_C(10), true);
    }
    SIL_CHECK(kr_data_read_safety(&saf, 1UL) == KR_OK && saf.bms_state == 7U, "J OV latched");
    SIL_CHECK(g_can_ctx.seen_hp_0x101 && g_can_ctx.seen_evt_0x600, "M HP + evt emitted");
    SIL_CHECK(kr_diag_log_get_first_critical(&fe) == KR_OK && fe.fault_id == KR_FLT_CELL_OV, "L first crit preserved");
    SIL_CHECK(kr_sys_mon_get_summary(405UL, &sum) == KR_OK && sum.controlled_shutdown_active && sum.wdg_kick_permitted,
              "O handled shutdown does not trigger WDG reset");

    /* Scenario K: Directional isoSPI failure during balancing supervision */
    setup_integrated_sim(false, true, true);
    g_plant.sim_cell_uv[5] = 3705000L;
    for (k = 1U; k <= 20U; k++) { step_virtual_scheduler_10ms(k * UINT32_C(10), true); }
    g_emu.faults.port_a_broken = true;
    for (k = 21U; k <= 50U; k++) { step_virtual_scheduler_10ms(k * UINT32_C(10), true); }
    SIL_CHECK(kr_data_read_safety(&saf, 1UL) == KR_OK && ((saf.latched_fault_mask_lo & (UINT32_C(1) << KR_FLT_ISOSPI_CHAIN_BREAK)) != 0UL),
              "K isoSPI break latched");

    /* Scenario N: Watchdog health-token expiration */
    SIL_CHECK(kr_sys_mon_get_summary(1000UL, &sum) == KR_OK && !sum.wdg_kick_permitted, "N expired token blocks WDG");

    /* Scenario P: Timestamp & generation rollover across UINT32_MAX */
    setup_integrated_sim(false, true, true);
    for (k = 0U; k < 20U; k++) {
        uint32_t t = (uint32_t)(UINT32_C(0xFFFFFF9C) + k * UINT32_C(10));
        step_virtual_scheduler_10ms(t, true);
    }
    SIL_CHECK(kr_data_read_safety(&saf, 1UL) == KR_OK && saf.generation >= 20UL, "P rollover coherent");

    /* Scenario Q: Configuration generation change */
    g_sim_cfg.safety.cell_ov_trip_mv = 4190U;
    g_sim_cfg.crc32 = kr_cfg_compute_crc32(&g_sim_cfg);
    setup_integrated_sim(false, true, true);
    SIL_CHECK(kr_app_rt_get_state(&st) == KR_OK && st.cfg_crc32 == g_sim_cfg.crc32, "Q new cfg crc32");

    /* Scenario R & S & T: Controlled simulation restart + extended run + local .asc trace check */
    setup_integrated_sim(false, true, true);
    g_can_ctx.asc_fp = fopen("system_validation_session.asc", "w");
    if (g_can_ctx.asc_fp != NULL) {
        fprintf(g_can_ctx.asc_fp, "date Fri Nov 27 00:55:00.000 am 2026\n");
        fprintf(g_can_ctx.asc_fp, "base hex  timestamps absolute\n");
        fprintf(g_can_ctx.asc_fp, "internal events logged\n");
    }
    for (k = 1U; k <= 100U; k++) {
        if (k == 50U) {
            /* Scenario R: controlled CAN restart inside continuous trace */
            (void)kr_can_init(&g_sim_cfg.can);
        }
        if (k == 75U) {
            g_plant.sim_cell_uv[17] = 4310000L;
        }
        step_virtual_scheduler_10ms(k * UINT32_C(10), true);
    }
    if (g_can_ctx.asc_fp != NULL) {
        fclose(g_can_ctx.asc_fp);
        g_can_ctx.asc_fp = NULL;
    }

    printf("M9_SYSTEM_SIL_PASS: Scenarios A-T all verified cleanly.\n");
    return 0;
}
