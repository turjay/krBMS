// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_can_integration.c
 * @brief Firmware end-to-end CAN integration & safety isolation tests.
 */

#include "unity.h"
#include "kr_adi_emulator.h"
#include "kr_afe_acq.h"
#include "kr_batt_plant.h"
#include "kr_can.h"
#include "kr_can_codec.h"
#include "kr_cfg_defaults.h"
#include "kr_data_mgr.h"
#include "kr_hr_time.h"
#include "kr_platform_host.h"
#include "kr_safety.h"

#include <string.h>

typedef struct {
    bool bus_off;
    uint32_t tx_cnt;
    kr_can_frame_t last_frames[32];
} int_can_t;

static int_can_t g_ican;

static kr_status_t ican_init(uint32_t bps, void *ctx) {
    (void)ctx;
    return (bps == 500000UL) ? KR_OK : KR_ERR_INVALID_ARG;
}
static kr_status_t ican_tx(uint16_t id, const uint8_t *d, uint8_t dlc, uint32_t to, void *ctx) {
    int_can_t *c = (int_can_t *)ctx;
    kr_can_frame_t *slot = &c->last_frames[c->tx_cnt % 32U];
    (void)to;
    slot->std_id = id;
    slot->dlc = dlc;
    memcpy(slot->data, d, 8U);
    c->tx_cnt++;
    return KR_OK;
}
static kr_status_t ican_st(kr_can_bus_status_t *st, void *ctx) {
    const int_can_t *c = (const int_can_t *)ctx;
    st->state = c->bus_off ? KR_PERIPH_FAULT : KR_PERIPH_READY;
    st->bus_off = c->bus_off;
    return KR_OK;
}

void setUp(void) { kr_host_reset_all(); }
void tearDown(void) {}

void test_can_busoff_and_malformed_rx_never_disable_safety_or_clear_latches(void) {
    static kr_adi_emu_t emu;
    static kr_batt_plant_t plant;
    static kr_cfg_bundle_t cfg;
    static kr_adi_chain_cfg_t ch;
    static kr_acq_temp_sensor_map_t tm_map[20];
    static kr_acq_ext_cfg_t aext;
    static kr_safety_ext_cfg_t sext;
    kr_host_can_backend_t be;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_afe_chain_diag_t adi_diag;
    kr_safety_eval_in_t sin;
    kr_safety_snapshot_t ssnap;
    kr_can_diag_t cdiag;
    kr_can_frame_t bad_rx;
    kr_acq_sim_pack_in_t pin;
    uint32_t t;

    (void)kr_platform_init();
    (void)kr_platform_hr_time_init();
    (void)kr_data_mgr_init();

    memset(&g_ican, 0, sizeof(g_ican));
    memset(&be, 0, sizeof(be));
    be.on_init = ican_init;
    be.on_tx = ican_tx;
    be.on_status = ican_st;
    be.user_ctx = &g_ican;
    kr_host_set_can_backend(&be);

    kr_cfg_build_simulation_default(&cfg);
    cfg.hw.temp_sensor_count = 20U;
    cfg.safety.required_temp_sensors = 20U;
    cfg.calib.hv_divider_gain = 100.0f;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);

    kr_adi_emu_init(&emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_attach(&emu);
    kr_adi_chain_build_candidate_130s4p_cfg(&ch, 1U);
    kr_batt_plant_init(&plant, 20U);
    kr_batt_plant_build_sim_temp_map(tm_map, 20U, 10U);

    memset(&aext, 0, sizeof(aext));
    aext.chain_cfg = &ch; aext.temp_map = tm_map; aext.temp_map_count = 20U;
    aext.is_target_hw = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_afe_acq_init_ext(&cfg, &aext));

    memset(&sext, 0, sizeof(sext));
    sext.is_target_hw = false; sext.sim_allow_logical_auth = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_init_ext(&cfg, &sext));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_init(&cfg.can));

    /* Force CAN bus-off AND submit rogue CAN frame + inject Cell OV (4.32 V) */
    g_ican.bus_off = true;
    plant.sim_cell_uv[10] = 4320000L;
    memset(&bad_rx, 0xAA, sizeof(bad_rx));
    bad_rx.std_id = 0x101U; bad_rx.dlc = 8U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_submit_rx_frame(&bad_rx));

    for (t = 10UL; t <= 200UL; t += 10UL) {
        kr_host_set_time_ms(t);
        plant.sim_hv_node_mv = 4745L;
        kr_batt_plant_sync_to_emulator(&plant, &ch, tm_map, 20U, &cfg.calib, &emu, t, &pin);
        (void)kr_afe_acq_set_sim_pack_inputs(&pin);
        (void)kr_afe_acq_run_cycle(t, &cv, &tm, &pk, &adi_diag);
        memset(&sin, 0, sizeof(sin));
        sin.cell_v = &cv; sin.temp = &tm; sin.pack = &pk; sin.afe_diag = &adi_diag;
        sin.data_mgr_read_ok = true; sin.sys_mon_all_healthy = true; sin.self_test_passed = true;
        sin.can_bus_off = true;
        (void)kr_safety_eval_ext(t, &sin, &ssnap);
        (void)kr_can_service_step(t, &ssnap, &pk, &cv, &tm, NULL, NULL, &cdiag);
    }

    /* Mandatory OV protection STILL trips & latches AMS_IN despite CAN bus-off! */
    TEST_ASSERT_FALSE(ssnap.logical_ams_in_ok_req);
    TEST_ASSERT_TRUE(kr_fault_mask_test(ssnap.latched_fault_mask_lo, 0UL, KR_FLT_CELL_OV));
    TEST_ASSERT_TRUE(cdiag.bus_off_active);
    TEST_ASSERT_EQUAL_UINT32(0UL, g_ican.tx_cnt);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_can_busoff_and_malformed_rx_never_disable_safety_or_clear_latches);
    return UNITY_END();
}
