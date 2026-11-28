// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file endurance_sil.c
 * @brief Long-Duration Endurance Integrated SIL (up to 24h = 86,400,000 ms + ms/us rollover).
 *
 * Uses portable kr_app_runtime & all 6 task step functions under bounded aggregate statistics.
 * Usage: kr_endurance_sil [total_10ms_ticks]  (default: 8640000 = 24.00 virtual hours)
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
#include "kr_timebase.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

typedef struct {
    uint32_t tx_ok;
} end_can_ctx_t;

static end_can_ctx_t g_ec;
static kr_adi_emu_t g_emu;
static kr_batt_plant_t g_plant;
static kr_adi_chain_cfg_t g_chain_cfg;
static kr_acq_temp_sensor_map_t g_tmap[20];
static kr_cfg_bundle_t g_cfg;

static kr_status_t ec_init(uint32_t bps, void *ctx) { (void)ctx; return (bps == 500000UL) ? KR_OK : KR_ERR_INVALID_ARG; }
static kr_status_t ec_status(kr_can_bus_status_t *s, void *ctx) { (void)ctx; s->state = KR_PERIPH_READY; return KR_OK; }
static kr_status_t ec_recover(void *ctx) { (void)ctx; return KR_OK; }
static kr_status_t ec_tx(uint16_t id, const uint8_t *d, uint8_t dlc, uint32_t to, void *ctx) {
    end_can_ctx_t *c = (end_can_ctx_t *)ctx;
    (void)id; (void)d; (void)dlc; (void)to;
    c->tx_ok++;
    return KR_OK;
}

static int init_endurance_session(void) {
    kr_host_can_backend_t cbe;
    kr_app_rt_boot_cfg_t bc;

    kr_host_reset_all();
    kr_host_set_wdg_hw_supported(true);

    kr_cfg_build_simulation_default(&g_cfg);
    g_cfg.hw.temp_sensor_count = 20U;
    g_cfg.safety.required_temp_sensors = 20U;
    g_cfg.calib.hv_divider_gain = 100.0f;
    g_cfg.can.cell_sweep_period_ms = 500U;
    g_cfg.can.temp_sweep_period_ms = 500U;
    g_cfg.crc32 = kr_cfg_compute_crc32(&g_cfg);

    kr_adi_emu_init(&g_emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_attach(&g_emu);
    kr_adi_chain_build_candidate_130s4p_cfg(&g_chain_cfg, 1U);
    kr_batt_plant_init(&g_plant, 20U);
    kr_batt_plant_build_sim_temp_map(g_tmap, 20U, 10U);

    memset(&cbe, 0, sizeof(cbe));
    cbe.on_init = ec_init;
    cbe.on_tx = ec_tx;
    cbe.on_status = ec_status;
    cbe.on_recover = ec_recover;
    cbe.user_ctx = &g_ec;
    kr_host_set_can_backend(&cbe);

    memset(&bc, 0, sizeof(bc));
    bc.is_target_hw = false;
    bc.allow_sim_logical_auth = true;
    bc.custom_cfg = &g_cfg;
    bc.custom_chain_cfg = &g_chain_cfg;
    bc.custom_temp_map = g_tmap;
    bc.custom_temp_map_count = 20U;

    if (kr_app_rt_boot_init(&bc) != KR_OK) { return 1; }
    if (kr_app_rt_init_subsystems() != KR_OK) { return 2; }
    return 0;
}

static void step_plant_to_emu(uint32_t t_ms) {
    uint64_t sum_uv = 0ULL;
    kr_acq_sim_pack_in_t pin;
    uint16_t i;
    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        sum_uv += (uint64_t)g_plant.sim_cell_uv[i];
    }
    g_plant.sim_hv_node_mv = (int32_t)(sum_uv / 100000ULL);
    kr_batt_plant_sync_to_emulator(&g_plant, &g_chain_cfg, g_tmap, 20U, &g_cfg.calib, &g_emu, t_ms, &pin);
    (void)kr_afe_acq_set_sim_pack_inputs(&pin);
}

static uint32_t run_one_tick(uint32_t tick, uint32_t t_ms, bool sync_p) {
    uint32_t inv_viol = 0UL;
    if (sync_p) {
        kr_host_set_time_ms(t_ms);
        step_plant_to_emu(t_ms);
    }
    kr_app_rt_step_safety_sup(t_ms, t_ms, 0UL, 380U, true);
    kr_app_rt_step_afe_acq(t_ms, t_ms + UINT32_C(1), 0UL, 420U, true);
    if ((tick % 2UL) == 0UL) {
        kr_app_rt_step_sys_mon(t_ms, t_ms + UINT32_C(2), 0UL, 300U, true);
    }
    kr_app_rt_step_can_comm(t_ms, t_ms + UINT32_C(3), 0UL, 410U, true);
    if ((tick % 10UL) == 0UL) {
        kr_app_rt_step_app_est(t_ms, t_ms + UINT32_C(4), 0UL, 520U, true);
    }
    if ((tick % 20UL) == 0UL) {
        kr_app_rt_step_diag_log(t_ms, t_ms + UINT32_C(5), 0UL, 300U, true);
    }
    if (kr_app_rt_get_active_cfg() == NULL) {
        inv_viol++;
    }
    return inv_viol;
}

int main(int argc, char **argv) {
    uint32_t total_ticks = 8640000UL; /* 86,400,000 ms = 24.00 virtual hours */
    uint32_t tick;
    uint32_t inv_viol = 0UL;
    uint32_t restart_cnt = 0UL;
    uint32_t injected_recov_faults = 0UL;
    uint32_t injected_crit_ov = 0UL;
    uint32_t rollover_ticks = 500UL;
    uint32_t total_saf_cyc = 0UL, total_acq_cyc = 0UL, total_can_cyc = 0UL, total_est_cyc = 0UL, total_diag_cyc = 0UL;
    uint32_t max_hp_hwm = 0UL, max_bulk_hwm = 0UL, max_rx_hwm = 0UL, max_drop = 0UL;
    uint32_t max_dl_miss = 0UL;
    clock_t wc_start, wc_end;

    if (argc > 1) {
        unsigned long parsed = strtoul(argv[1], NULL, 10);
        if (parsed > 0UL) {
            total_ticks = (uint32_t)parsed;
        }
    }

    memset(&g_ec, 0, sizeof(g_ec));
    if (init_endurance_session() != 0) {
        return 1;
    }

    wc_start = clock();

    for (tick = 1U; tick <= total_ticks; tick++) {
        uint32_t t_ms = tick * UINT32_C(10);
        uint32_t ph = tick % 60000UL; /* Repeating 10-min operational phase */

        /* Dynamic current charge/discharge wave + slight cell ripple */
        g_plant.sim_pack_curr_ma = ((ph / 500UL) % 2UL == 0UL) ? 48000L : -22000L;
        g_plant.sim_cell_uv[0] = (int32_t)(INT32_C(3650000) + ((ph % 100UL) * 100L));

        /* Brief recoverable single-frame PEC/diag pressure every 60s virtual */
        if ((tick % 6000UL) == 3000UL) {
            kr_fault_event_t evt;
            g_emu.faults.bad_resp_pec_mask = 0x0001U;
            g_emu.faults.bad_resp_pec_persistent = false;
            memset(&evt, 0, sizeof(evt));
            evt.fault_id = KR_FLT_CAN_BUS_OFF;
            (void)kr_can_submit_fault_event(&evt);
            injected_recov_faults++;
        } else {
            g_emu.faults.bad_resp_pec_mask = 0U;
        }

        /* Trigger critical OV & controlled restart cleanly halfway (or at tick == total_ticks/2) */
        if ((total_ticks >= 2000UL) && (tick == (total_ticks / 2UL))) {
            kr_safety_snapshot_t saf;
            uint32_t k;
            g_plant.sim_cell_uv[17] = 4320000L;
            injected_crit_ov++;
            for (k = 0U; k < 25U; k++) {
                t_ms = (tick + k) * 10UL;
                inv_viol += run_one_tick(tick + k, t_ms, true);
            }
            if ((kr_data_read_safety(&saf, 1UL) != KR_OK) || saf.logical_ams_in_ok_req) {
                inv_viol++;
            }
            /* Record pre-restart stats */
            {
                kr_app_rt_state_t st;
                kr_task_health_t th;
                (void)kr_app_rt_get_state(&st);
                if (st.can_diag.hp_queue_hwm > max_hp_hwm) { max_hp_hwm = st.can_diag.hp_queue_hwm; }
                if (st.can_diag.bulk_queue_hwm > max_bulk_hwm) { max_bulk_hwm = st.can_diag.bulk_queue_hwm; }
                if (st.can_diag.rx_queue_hwm > max_rx_hwm) { max_rx_hwm = st.can_diag.rx_queue_hwm; }
                if (st.can_diag.fault_evt_dropped_count > max_drop) { max_drop = st.can_diag.fault_evt_dropped_count; }
                (void)kr_sys_mon_get_task_health(KR_TASK_SAFETY_SUP, &th); total_saf_cyc += th.timing.cycle_count; max_dl_miss += th.timing.deadline_miss_count;
                (void)kr_sys_mon_get_task_health(KR_TASK_AFE_ACQ, &th); total_acq_cyc += th.timing.cycle_count; max_dl_miss += th.timing.deadline_miss_count;
                (void)kr_sys_mon_get_task_health(KR_TASK_CAN_COMM, &th); total_can_cyc += th.timing.cycle_count;
                (void)kr_sys_mon_get_task_health(KR_TASK_APP_EST, &th); total_est_cyc += th.timing.cycle_count;
                (void)kr_sys_mon_get_task_health(KR_TASK_DIAG_LOG, &th); total_diag_cyc += th.timing.cycle_count;
            }
            if (init_endurance_session() != 0) {
                return 3;
            }
            restart_cnt++;
            tick += 24U;
            continue;
        }

        /* Only sync plant to SPI emulator when cell values change or at 10 Hz / periodic faults; always read real AFE/plant state! */
        inv_viol += run_one_tick(tick, t_ms, ((tick <= 20UL) || ((tick % 10UL) == 0UL) || (g_emu.faults.bad_resp_pec_mask != 0U)));
    }

    /* Final phase: Accelerated ms (UINT32_MAX) + us (UINT32_MAX) timer rollover checks */
    for (tick = 0U; tick < rollover_ticks; tick++) {
        uint32_t t_wrap = (uint32_t)(UINT32_C(0xFFFFFF00) + (tick * UINT32_C(10)));
        uint32_t u_wrap = (uint32_t)(UINT32_C(0xFFFFF800) + (tick * UINT32_C(500)));
        kr_host_set_time_us(u_wrap);
        inv_viol += run_one_tick(tick + UINT32_C(1), t_wrap, (tick % 10UL) == 0UL);
        if (kr_elapsed_ms(t_wrap + UINT32_C(15), t_wrap) != 15UL) {
            inv_viol++;
        }
    }

    wc_end = clock();
    {
        kr_app_rt_state_t st;
        kr_task_health_t th;
        double wall_s = (double)(wc_end - wc_start) / (double)CLOCKS_PER_SEC;
        uint64_t total_ms = ((uint64_t)total_ticks + (uint64_t)rollover_ticks) * 10ULL;
        (void)kr_app_rt_get_state(&st);
        if (st.can_diag.hp_queue_hwm > max_hp_hwm) { max_hp_hwm = st.can_diag.hp_queue_hwm; }
        if (st.can_diag.bulk_queue_hwm > max_bulk_hwm) { max_bulk_hwm = st.can_diag.bulk_queue_hwm; }
        if (st.can_diag.rx_queue_hwm > max_rx_hwm) { max_rx_hwm = st.can_diag.rx_queue_hwm; }
        if (st.can_diag.fault_evt_dropped_count > max_drop) { max_drop = st.can_diag.fault_evt_dropped_count; }
        (void)kr_sys_mon_get_task_health(KR_TASK_SAFETY_SUP, &th); total_saf_cyc += th.timing.cycle_count; max_dl_miss += th.timing.deadline_miss_count;
        (void)kr_sys_mon_get_task_health(KR_TASK_AFE_ACQ, &th); total_acq_cyc += th.timing.cycle_count; max_dl_miss += th.timing.deadline_miss_count;
        (void)kr_sys_mon_get_task_health(KR_TASK_CAN_COMM, &th); total_can_cyc += th.timing.cycle_count;
        (void)kr_sys_mon_get_task_health(KR_TASK_APP_EST, &th); total_est_cyc += th.timing.cycle_count;
        (void)kr_sys_mon_get_task_health(KR_TASK_DIAG_LOG, &th); total_diag_cyc += th.timing.cycle_count;

        if (st.allow_physical_outputs) { inv_viol++; }
        if (max_dl_miss != 0UL) { inv_viol++; }

        printf("M10_ENDURANCE_PASS: virtual_ms=%llu virtual_h=%.3f wall_s=%.3f "
               "saf_cyc=%lu acq_cyc=%lu can_cyc=%lu est_cyc=%lu diag_cyc=%lu "
               "can_tx=%lu hp_hwm=%lu bulk_hwm=%lu rx_hwm=%lu evt_drop=%lu "
               "recov_flt=%lu crit_ov=%lu restarts=%lu dl_miss=%lu inv_viol=%lu\n",
               (unsigned long long)total_ms,
               (double)total_ms / 3600000.0,
               wall_s,
               (unsigned long)total_saf_cyc,
               (unsigned long)total_acq_cyc,
               (unsigned long)total_can_cyc,
               (unsigned long)total_est_cyc,
               (unsigned long)total_diag_cyc,
               (unsigned long)g_ec.tx_ok,
               (unsigned long)max_hp_hwm,
               (unsigned long)max_bulk_hwm,
               (unsigned long)max_rx_hwm,
               (unsigned long)max_drop,
               (unsigned long)injected_recov_faults,
               (unsigned long)injected_crit_ov,
               (unsigned long)restart_cnt,
               (unsigned long)max_dl_miss,
               (unsigned long)inv_viol);

        if (inv_viol != 0UL) {
            return 4;
        }
    }
    return 0;
}
