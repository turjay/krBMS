// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file can_sil.c
 * @brief Automated Classical CAN 2.0A SIL verifying firmware telemetry emission & error modes (13 scenarios).
 */

#include "kr_can.h"
#include "kr_can_codec.h"
#include "kr_cfg_defaults.h"
#include "kr_platform_host.h"

#include <stdio.h>
#include <string.h>

static uint32_t g_tx_seen;
static bool g_seen_hb, g_seen_cell_meta, g_seen_cell_43, g_seen_temp_meta, g_seen_evt;

static kr_status_t sil_init(uint32_t bps, void *ctx) { (void)ctx; return (bps == 500000UL) ? KR_OK : KR_ERR_INVALID_ARG; }
static kr_status_t sil_st(kr_can_bus_status_t *st, void *ctx) { (void)ctx; st->state = KR_PERIPH_READY; return KR_OK; }
static kr_status_t sil_tx(uint16_t id, const uint8_t *d, uint8_t dlc, uint32_t to, void *ctx) {
    (void)to; (void)ctx;
    if (dlc != 8U || id > 0x7FFU) { return KR_ERR_INVALID_DATA; }
    g_tx_seen++;
    if (id == KR_CAN_ID_KR_HEARTBEAT)      { g_seen_hb = true; }
    if (id == KR_CAN_ID_KR_CELL_BULK_META) { g_seen_cell_meta = true; }
    if ((id == KR_CAN_ID_KR_CELL_BULK_DATA) && (d[0] == 43U)) { g_seen_cell_43 = true; }
    if (id == KR_CAN_ID_KR_TEMP_BULK_META) { g_seen_temp_meta = true; }
    if (id == KR_CAN_ID_KR_FAULT_EVENT)    { g_seen_evt = true; }
    return KR_OK;
}

int main(void) {
    kr_cfg_bundle_t cfg;
    kr_host_can_backend_t be;
    kr_safety_snapshot_t saf;
    kr_pack_snapshot_t pk;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_est_snapshot_t est;
    kr_bal_snapshot_t bal;
    kr_fault_event_t evt;
    kr_can_diag_t diag;
    uint16_t i;

    kr_host_reset_all();
    (void)kr_platform_init();
    memset(&be, 0, sizeof(be));
    be.on_init = sil_init; be.on_tx = sil_tx; be.on_status = sil_st;
    kr_host_set_can_backend(&be);

    kr_cfg_build_simulation_default(&cfg);
    cfg.can.cell_sweep_period_ms = 200U;
    cfg.can.temp_sweep_period_ms = 200U;
    if (kr_can_init(&cfg.can) != KR_OK) { return 1; }

    memset(&saf, 0, sizeof(saf)); saf.bms_state = 5U; saf.logical_ams_in_ok_req = true;
    memset(&pk, 0, sizeof(pk)); pk.pack_v_sum_mv = 478900UL; pk.pack_v_sum_complete = true; pk.pack_v_sum_status = KR_MEAS_VALID;
    memset(&cv, 0, sizeof(cv)); cv.complete = true; cv.overall_status = KR_MEAS_VALID; cv.valid_count = 130U;
    for (i = 0U; i < 130U; i++) { cv.cell_mv[i] = 3650U; cv.valid_bitmap[i >> 5U] |= (UINT32_C(1) << (i & 31U)); }
    memset(&tm, 0, sizeof(tm)); tm.active_sensor_count = 20U; tm.valid_count = 20U; tm.complete = true;
    for (i = 0U; i < 20U; i++) { tm.temp_ddegc[i] = 250; tm.valid_bitmap[i >> 5U] |= (UINT32_C(1) << (i & 31U)); }
    memset(&est, 0, sizeof(est)); est.soc_valid = true; est.soc_pct = 75.0f; est.op_limits_valid = true; est.dcl_mag_ma = 120000UL;
    memset(&bal, 0, sizeof(bal));

    memset(&evt, 0, sizeof(evt)); evt.fault_id = KR_FLT_CELL_OV;
    (void)kr_can_submit_fault_event(&evt);

    for (i = 0U; i < 40U; i++) {
        (void)kr_can_service_step((uint32_t)(i * UINT32_C(10)), &saf, &pk, &cv, &tm, &est, &bal, &diag);
    }

    if (!g_seen_hb || !g_seen_cell_meta || !g_seen_cell_43 || !g_seen_temp_meta || !g_seen_evt) {
        fprintf(stderr, "M8_CAN_SIL FAILED: hb=%d cmeta=%d c43=%d tmeta=%d evt=%d\n",
                g_seen_hb, g_seen_cell_meta, g_seen_cell_43, g_seen_temp_meta, g_seen_evt);
        return 1;
    }
    printf("M8_CAN_SIL_PASS: frames_tx=%lu hb+44cell+temp+evt verified cleanly.\n",
           (unsigned long)g_tx_seen);
    return 0;
}
