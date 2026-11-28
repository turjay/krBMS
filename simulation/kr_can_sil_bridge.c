// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_can_sil_bridge.c
 * @brief Deterministic Firmware-to-Inspector Classical CAN 2.0A Virtual Streamer.
 *
 * Executes the complete C11 firmware stack:
 *   Virtual Plant -> ADI Emulator -> AFE Acq -> Data Manager -> Safety -> EKF/OpLim/Bal -> CAN Codec
 * Emits real binary-encoded 8-byte Classical CAN 2.0A frames as deterministic JSON lines (and
 * optional `.asc` CAN log) to feed `krBMS Inspector` SIMULATION mode and parity verification.
 */

#include "kr_adi_emulator.h"
#include "kr_afe_acq.h"
#include "kr_balancing.h"
#include "kr_batt_plant.h"
#include "kr_can.h"
#include "kr_cfg_defaults.h"
#include "kr_data_mgr.h"
#include "kr_hr_time.h"
#include "kr_op_limits.h"
#include "kr_platform_host.h"
#include "kr_safety.h"
#include "kr_state_est.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    bool bus_off;
    bool drop_every_nth_enabled;
    uint32_t drop_every_nth;
    uint32_t tx_seq;
    FILE *asc_fp;
} bridge_can_ctx_t;

static bridge_can_ctx_t g_bridge_can;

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
    kr_afe_chain_diag_t adi_diag;
    kr_acq_diag_obs_t aobs;
    kr_acq_sim_pack_in_t pin;
    kr_safety_snapshot_t ssnap;
    kr_est_snapshot_t esnap;
    kr_op_limits_out_t lim;
    kr_bal_snapshot_t bsnap;
    kr_bal_afe_req_t req;
    kr_bal_afe_fb_t fb;
    kr_bal_safety_obs_t bobs;
    kr_can_service_inputs_t can_in;
    kr_can_diag_t can_diag;
    bool inject_can_drop;
    bool inject_est_div;
    bool inject_invalid_lim;
    bool stale_mode;
} g_br;

static kr_status_t bridge_can_init_cb(uint32_t bitrate_bps, void *user_ctx) {
    (void)user_ctx;
    return (bitrate_bps == 500000UL) ? KR_OK : KR_ERR_INVALID_ARG;
}

static kr_status_t bridge_can_status_cb(kr_can_bus_status_t *st, void *user_ctx) {
    const bridge_can_ctx_t *ctx = (const bridge_can_ctx_t *)user_ctx;
    st->state = ctx->bus_off ? KR_PERIPH_FAULT : KR_PERIPH_READY;
    st->bus_off = ctx->bus_off;
    return KR_OK;
}

static kr_status_t bridge_can_recover_cb(void *user_ctx) {
    bridge_can_ctx_t *ctx = (bridge_can_ctx_t *)user_ctx;
    ctx->bus_off = false;
    return KR_OK;
}

static kr_status_t bridge_can_tx_cb(uint16_t std_id, const uint8_t *data, uint8_t dlc,
                                    uint32_t timeout_ms, void *user_ctx) {
    bridge_can_ctx_t *ctx = (bridge_can_ctx_t *)user_ctx;
    uint32_t now_ms = kr_platform_get_time_ms();
    char hex_buf[20];
    uint8_t i;
    (void)timeout_ms;
    ctx->tx_seq++;
    if (ctx->drop_every_nth_enabled && (ctx->drop_every_nth > 0UL) &&
        ((ctx->tx_seq % ctx->drop_every_nth) == 0UL)) {
        return KR_OK; /* Simulate frame drop on wire cleanly */
    }
    for (i = 0U; (i < dlc) && (i < 8U); i++) {
        (void)snprintf(&hex_buf[i * 2U], 3U, "%02X", data[i]);
    }
    hex_buf[dlc * 2U] = '\0';
    printf("{\"t_ms\":%lu,\"id\":%u,\"id_hex\":\"0x%03X\",\"dlc\":%u,\"hex\":\"%s\"}\n",
           (unsigned long)now_ms, (unsigned)std_id, (unsigned)std_id, (unsigned)dlc, hex_buf);
    if (ctx->asc_fp != NULL) {
        fprintf(ctx->asc_fp, "%11.6f 1  %-3X             Rx   d %u",
                (double)now_ms * 0.001, (unsigned)std_id, (unsigned)dlc);
        for (i = 0U; i < dlc; i++) {
            fprintf(ctx->asc_fp, " %02X", data[i]);
        }
        fprintf(ctx->asc_fp, "\n");
    }
    return KR_OK;
}

static void init_sim_stack(void) {
    kr_host_can_backend_t can_be;
    kr_host_reset_all();
    (void)kr_platform_init();
    (void)kr_platform_hr_time_init();
    (void)kr_data_mgr_init();

    memset(&can_be, 0, sizeof(can_be));
    can_be.on_init = bridge_can_init_cb;
    can_be.on_tx = bridge_can_tx_cb;
    can_be.on_status = bridge_can_status_cb;
    can_be.on_recover = bridge_can_recover_cb;
    can_be.user_ctx = &g_bridge_can;
    kr_host_set_can_backend(&can_be);

    kr_cfg_build_simulation_default(&g_br.cfg);
    g_br.cfg.hw.temp_sensor_count = 20U;
    g_br.cfg.safety.required_temp_sensors = 20U;
    g_br.cfg.calib.hv_divider_gain = 100.0f;
    g_br.cfg.can.cell_sweep_period_ms = 200U;
    g_br.cfg.can.temp_sweep_period_ms = 200U;
    g_br.cfg.crc32 = kr_cfg_compute_crc32(&g_br.cfg);

    kr_adi_emu_init(&g_br.emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_attach(&g_br.emu);
    kr_adi_chain_build_candidate_130s4p_cfg(&g_br.chain_cfg, 1U);
    kr_batt_plant_init(&g_br.plant, 20U);
    kr_batt_plant_build_sim_temp_map(g_br.tmap, 20U, 10U);

    memset(&g_br.acq_ext, 0, sizeof(g_br.acq_ext));
    g_br.acq_ext.chain_cfg = &g_br.chain_cfg;
    g_br.acq_ext.temp_map = g_br.tmap;
    g_br.acq_ext.temp_map_count = 20U;
    g_br.acq_ext.use_redundant_s_adc = true;
    g_br.acq_ext.is_target_hw = false;
    g_br.acq_ext.sim_allow_emulated_bal = true;
    (void)kr_afe_acq_init_ext(&g_br.cfg, &g_br.acq_ext);

    memset(&g_br.saf_ext, 0, sizeof(g_br.saf_ext));
    g_br.saf_ext.is_target_hw = false;
    g_br.saf_ext.sim_allow_logical_auth = true;
    (void)kr_safety_init_ext(&g_br.cfg, &g_br.saf_ext);

    memset(&g_br.est_ext, 0, sizeof(g_br.est_ext));
    g_br.est_ext.model = KR_EST_MODEL_PACK_2RC_EKF;
    kr_est_build_synthetic_p42a_params(&g_br.est_ext.params);
    g_br.est_ext.is_target_hw = false;
    g_br.est_ext.calib_calibrated = true;
    g_br.est_ext.init_soc_frac = 0.72f;
    g_br.est_ext.max_meas_age_ms = 250U;
    (void)kr_state_est_init_ext(&g_br.est_ext);

    kr_op_limits_build_sim_default_cfg(&g_br.lim_cfg);
    (void)kr_op_limits_init(&g_br.lim_cfg);

    memset(&g_br.bal_ext, 0, sizeof(g_br.bal_ext));
    g_br.bal_ext.sys_cfg = &g_br.cfg;
    kr_bal_build_sim_default_cfg(&g_br.bal_ext.bal_cfg);
    g_br.bal_ext.bal_cfg.relax_dwell_ms = 30UL;
    (void)kr_bal_init_ext(&g_br.bal_ext);

    (void)kr_can_init(&g_br.cfg.can);
}

static void step_sim_tick(uint32_t now_ms) {
    uint64_t sum_uv = 0ULL;
    uint16_t i;
    kr_safety_eval_in_t sin;
    kr_status_t acq_st;
    kr_status_t dm_st;
    kr_fault_event_t evt;

    kr_host_set_time_ms(now_ms);
    if (!g_br.stale_mode) {
        for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
            sum_uv += (uint64_t)g_br.plant.sim_cell_uv[i];
        }
        g_br.plant.sim_hv_node_mv = (int32_t)(sum_uv / 100000ULL);
        kr_batt_plant_sync_to_emulator(&g_br.plant, &g_br.chain_cfg, g_br.tmap, 20U,
                                       &g_br.cfg.calib, &g_br.emu, now_ms, &g_br.pin);
        (void)kr_afe_acq_set_sim_pack_inputs(&g_br.pin);
    }

    acq_st = kr_afe_acq_run_cycle(now_ms, &g_br.cv, &g_br.tm, &g_br.pk, &g_br.adi_diag);
    (void)kr_afe_acq_get_diag_obs(&g_br.aobs);
    dm_st = kr_data_read_safety_inputs(&g_br.cv, &g_br.tm, &g_br.pk, 4UL, NULL);

    if (g_br.fb.obs_state_known) {
        g_br.bobs.unavailable = g_br.fb.unavailable;
        g_br.bobs.cmd_rejected = g_br.fb.req_rejected;
        g_br.bobs.not_achieved = g_br.fb.not_achieved;
        g_br.bobs.unintended_active = g_br.fb.unintended_active;
        g_br.bobs.state_unverifiable = g_br.fb.state_unverifiable;
        g_br.bobs.readback_mismatch = g_br.fb.readback_mismatch;
    }

    memset(&sin, 0, sizeof(sin));
    sin.cell_v = &g_br.cv;
    sin.temp = &g_br.tm;
    sin.pack = &g_br.pk;
    sin.afe_diag = &g_br.adi_diag;
    sin.acq_obs = &g_br.aobs;
    sin.bal_obs = &g_br.bobs;
    sin.data_mgr_read_ok = (dm_st == KR_OK);
    sin.sys_mon_all_healthy = true;
    sin.self_test_passed = (acq_st == KR_OK) || (g_br.adi_diag.status == KR_COMM_DEGRADED);
    sin.est_diverged = g_br.esnap.numerical_fault_fallback;
    (void)kr_safety_eval_ext(now_ms, &sin, &g_br.ssnap);
    (void)kr_data_publish_safety(&g_br.ssnap, 2UL);

    while (kr_safety_pop_event(&evt) == KR_OK) {
        (void)kr_can_submit_fault_event(&evt);
    }

    (void)kr_state_est_eval_snapshots(now_ms, &g_br.cv, &g_br.tm, &g_br.pk,
                                      (dm_st == KR_OK), &g_br.esnap);
    if (g_br.inject_est_div) {
        g_br.esnap.est_state = (uint8_t)KR_EST_STATE_DIVERGED;
        g_br.esnap.soc_valid = false;
        g_br.esnap.numerical_fault_fallback = true;
    }

    if (g_br.inject_invalid_lim) {
        g_br.cv.overall_status = KR_MEAS_INVALID;
    }

    if (kr_op_limits_eval(now_ms, &g_br.cv, &g_br.tm, &g_br.pk, &g_br.ssnap,
                          &g_br.esnap, &g_br.lim) == KR_OK) {
        g_br.esnap.dcl_mag_ma = g_br.lim.dcl_ma;
        g_br.esnap.ccl_mag_ma = g_br.lim.ccl_ma;
        g_br.esnap.op_limits_state = (uint8_t)g_br.lim.state;
        g_br.esnap.op_limits_valid = g_br.lim.valid;
        g_br.esnap.op_limits_provenance = (uint8_t)g_br.lim.provenance;
        g_br.esnap.dcl_reason = (uint8_t)g_br.lim.dcl_reason;
        g_br.esnap.ccl_reason = (uint8_t)g_br.lim.ccl_reason;
        g_br.esnap.dcl_limiting_ch = g_br.lim.dcl_limiting_ch;
        g_br.esnap.dcl_inhibited = g_br.lim.dcl_inhibited;
        g_br.esnap.ccl_inhibited = g_br.lim.ccl_inhibited;
    }

    (void)kr_bal_eval(now_ms, &g_br.cv, &g_br.tm, &g_br.pk, &g_br.ssnap,
                      &g_br.fb, &g_br.bsnap, &g_br.req, &g_br.bobs);
    (void)kr_afe_acq_process_bal_req(now_ms, g_br.ssnap.logical_ams_in_ok_req, &g_br.req, &g_br.fb);
    if (!g_br.stale_mode) {
        kr_batt_plant_step_bal_sim(&g_br.plant, g_br.fb.obs_sg_mask, 5.0f);
    }

    memset(&g_br.can_in, 0, sizeof(g_br.can_in));
    g_br.can_in.sys_cfg = &g_br.cfg;
    g_br.can_in.safety = &g_br.ssnap;
    g_br.can_in.pack = &g_br.pk;
    g_br.can_in.cell_v = &g_br.cv;
    g_br.can_in.temp = &g_br.tm;
    g_br.can_in.est = &g_br.esnap;
    g_br.can_in.bal = &g_br.bsnap;
    g_br.can_in.fw_major = 1U;
    g_br.can_in.fw_minor = 0U;
    g_br.can_in.fw_patch = 0U;
    {
        uint8_t d_idx;
        uint8_t valid_cnt = 0U;
        for (d_idx = 0U; d_idx < KR_AFE_COUNT_MAX; d_idx++) {
            if ((g_br.adi_diag.active_chain_bitmap & (uint16_t)(1U << d_idx)) != 0U) {
                valid_cnt++;
            }
        }
        g_br.can_in.afe_valid_cnt = valid_cnt;
    }
    g_br.can_in.port_a_ok = g_br.adi_diag.port_a_ok;
    g_br.can_in.port_b_ok = g_br.adi_diag.port_b_ok;
    g_br.can_in.redundant_ring_intact = !g_br.aobs.port_a_fault_latched && !g_br.aobs.port_b_fault_latched;
    g_br.can_in.is_sim_mode = true;
    (void)kr_can_service_run(now_ms, &g_br.can_in, &g_br.can_diag);
}

static void apply_scenario_setup(const char *scen, uint32_t tick_idx) {
    if (strcmp(scen, "healthy") == 0) {
        g_br.plant.sim_pack_curr_ma = 25000L;
    } else if (strcmp(scen, "imbalance") == 0) {
        g_br.plant.sim_cell_uv[5] = 3695000L;
        g_br.plant.sim_cell_uv[42] = 3685000L;
    } else if (strcmp(scen, "ov") == 0) {
        if (tick_idx >= 12U) { g_br.plant.sim_cell_uv[17] = 4320000L; }
    } else if (strcmp(scen, "ot") == 0) {
        if (tick_idx >= 10U) { g_br.plant.sim_temp_ddegc[3] = 635; }
    } else if (strcmp(scen, "current_step") == 0) {
        g_br.plant.sim_pack_curr_ma = (tick_idx < 15U) ? 85000L : -28000L;
    } else if (strcmp(scen, "stale") == 0) {
        if (tick_idx >= 12U) { g_br.stale_mode = true; }
    } else if (strcmp(scen, "isospi_break") == 0) {
        if (tick_idx >= 10U) { g_br.emu.faults.port_a_broken = true; }
    } else if (strcmp(scen, "est_div") == 0) {
        if (tick_idx >= 10U) { g_br.inject_est_div = true; }
    } else if (strcmp(scen, "invalid_lim") == 0) {
        if (tick_idx >= 10U) { g_br.inject_invalid_lim = true; }
    } else if (strcmp(scen, "sim_bal") == 0) {
        g_br.plant.sim_cell_uv[5] = 3705000L;
        g_br.plant.sim_cell_uv[9] = 3695000L;
        g_br.plant.sim_pack_curr_ma = 0L;
    } else if (strcmp(scen, "bal_unintended") == 0) {
        if (tick_idx >= 10U) { g_br.emu.faults.stuck_dcc_mask[1] = 0x0008U; }
    } else if (strcmp(scen, "can_drop") == 0) {
        g_bridge_can.drop_every_nth_enabled = true;
        g_bridge_can.drop_every_nth = 9UL;
    } else if (strcmp(scen, "restart") == 0) {
        if (tick_idx == 20U) {
            /* Simulated MCU reset restarts CAN heartbeat counter & sets producer_restarted */
            (void)kr_can_init(&g_br.cfg.can);
        }
    } else if (strcmp(scen, "demo") == 0) {
        /* Multi-stage reproducible release demo (startup -> imbalance -> mandatory OV latch) */
        if (tick_idx < 40U) {
            g_br.plant.sim_pack_curr_ma = 25000L;
        } else if (tick_idx < 80U) {
            g_br.plant.sim_pack_curr_ma = 45000L;
            g_br.plant.sim_cell_uv[5] = 3695000L;
            g_br.plant.sim_cell_uv[42] = 3685000L;
        } else {
            g_br.plant.sim_cell_uv[17] = 4320000L;
        }
    }
}

int main(int argc, char **argv) {
    const char *scenario = (argc >= 2) ? argv[1] : "all";
    const char *asc_out = (argc >= 3) ? argv[2] : NULL;
    uint32_t ticks = (argc >= 4) ? (uint32_t)strtoul(argv[3], NULL, 10) : 60UL;
    uint32_t k;

    memset(&g_bridge_can, 0, sizeof(g_bridge_can));
    if (asc_out != NULL) {
        g_bridge_can.asc_fp = fopen(asc_out, "w");
        if (g_bridge_can.asc_fp != NULL) {
            fprintf(g_bridge_can.asc_fp, "date Thu Nov 26 23:55:00.000 pm 2026\n");
            fprintf(g_bridge_can.asc_fp, "base hex  timestamps absolute\n");
            fprintf(g_bridge_can.asc_fp, "internal events logged\n");
        }
    }

    init_sim_stack();

    if (strcmp(scenario, "all") == 0) {
        uint32_t t = 10UL;
        /* Composite deterministic demonstration covering nominal, load, regen, isoSPI break, and OV fault */
        for (k = 0U; k < 120U; k++) {
            if (k < 25U) {
                g_br.plant.sim_cell_uv[5] = 3705000L;
                g_br.plant.sim_pack_curr_ma = 0L; /* Healthy + imbalance + sim_bal active */
            } else if (k < 45U) {
                g_br.plant.sim_pack_curr_ma = 65000L; /* High discharge step */
            } else if (k < 65U) {
                g_br.plant.sim_pack_curr_ma = -25000L; /* Regen negative current */
            } else if (k < 85U) {
                g_br.emu.faults.port_a_broken = true; /* isoSPI Port A break recovery */
            } else {
                g_br.plant.sim_cell_uv[17] = 4320000L; /* Cell OV latch + fault event */
            }
            step_sim_tick(t);
            t += UINT32_C(10);
        }
    } else {
        for (k = 0U; k < ticks; k++) {
            uint32_t t = (k + UINT32_C(1)) * 10UL;
            apply_scenario_setup(scenario, k);
            step_sim_tick(t);
        }
    }

    if (g_bridge_can.asc_fp != NULL) {
        fclose(g_bridge_can.asc_fp);
    }
    fflush(stdout);
    return 0;
}
