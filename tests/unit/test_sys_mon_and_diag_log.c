// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_sys_mon_and_diag_log.c
 * @brief Unit tests for kr_sys_mon timing/lifecycle, kr_diag_log, and kr_app_runtime (12 boot stages).
 */

#include "unity.h"
#include "kr_adi_emulator.h"
#include "kr_app_runtime.h"
#include "kr_batt_plant.h"
#include "kr_cfg_defaults.h"
#include "kr_diag_log.h"
#include "kr_platform_host.h"
#include "kr_safety.h"
#include "kr_sys_mon.h"

#include <string.h>

void setUp(void) {
    kr_host_reset_all();
}

void tearDown(void) {}

void test_sys_mon_timing_rollover_controlled_shutdown_and_guards(void) {
    kr_sys_mon_summary_t sum;
    kr_task_health_t th;
    kr_health_token_t tok;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());

    /* Pre-init rejections */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sys_mon_set_lifecycle(KR_TASK_COUNT, KR_TASK_LC_READY_SIM));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_sys_mon_set_lifecycle(KR_TASK_SYS_MON, KR_TASK_LC_READY_SIM));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_sys_mon_record_timing(KR_TASK_COUNT, 0UL, 0UL, 1UL, 10UL, 0UL, 100U, true));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED,
                          kr_sys_mon_record_timing(KR_TASK_SYS_MON, 0UL, 0UL, 1UL, 10UL, 0UL, 100U, true));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_sys_mon_set_controlled_shutdown(true));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sys_mon_get_summary(0UL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_sys_mon_get_summary(0UL, &sum));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_set_lifecycle(KR_TASK_SAFETY_SUP, KR_TASK_LC_READY_NON_AUTH));

    /* Rollover timing across UINT32_MAX */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_record_timing(KR_TASK_SAFETY_SUP,
                                                          0xFFFFFFFCUL, 0xFFFFFFFEUL, 0x00000001UL,
                                                          10UL, 0UL, 300U, true));
    /* Second recording with lower HWM and explicit overrun + missed activation */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_record_timing(KR_TASK_SAFETY_SUP,
                                                          100UL, 103UL, 112UL,
                                                          10UL, 1UL, 220U, true));
    /* Timing unavailable case (timing_valid = false) */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_record_timing(KR_TASK_AFE_ACQ, 0UL, 0UL, 0UL, 10UL, 0UL, 0U, false));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_get_task_health(KR_TASK_SAFETY_SUP, &th));
    TEST_ASSERT_EQUAL_UINT16(220U, th.timing.stack_hwm_words);
    TEST_ASSERT_EQUAL_UINT32(1UL, th.timing.deadline_miss_count);
    TEST_ASSERT_EQUAL_UINT32(1UL, th.timing.missed_activation_count);
    TEST_ASSERT_TRUE(th.timing.max_jitter_ms >= 3UL);
    TEST_ASSERT_TRUE(th.timing.max_exec_ms >= 9UL);

    /* Controlled shutdown (e.g. valid battery fault) + ready mandatory tasks permits WDG */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_checkin(KR_TASK_SAFETY_SUP, 200UL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_checkin(KR_TASK_AFE_ACQ, 200UL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_checkin(KR_TASK_SYS_MON, 200UL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_set_controlled_shutdown(true));

    /* Stale non-critical task flags non_critical_degraded without blocking mandatory WDG */
    tok.task_id = KR_TASK_CAN_COMM;
    tok.timestamp_ms = 50UL;
    tok.generation = 1UL;
    tok.subsystem_ready = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_report_token(&tok));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_get_summary(210UL, &sum));
    TEST_ASSERT_TRUE(sum.all_mandatory_exec_healthy);
    TEST_ASSERT_TRUE(sum.all_mandatory_subsys_ready);
    TEST_ASSERT_TRUE(sum.controlled_shutdown_active);
    TEST_ASSERT_TRUE(sum.safety_deadline_missed);
    TEST_ASSERT_TRUE(sum.non_critical_degraded);
    TEST_ASSERT_TRUE(sum.wdg_kick_permitted);
}

void test_diag_log_drain_overflow_freeze_frame_and_can_forward(void) {
    kr_diag_log_stats_t ds;
    kr_fault_event_t evt;
    kr_cfg_bundle_t cfg;
    kr_safety_eval_in_t sin;
    kr_safety_snapshot_t saf_snap;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    uint16_t k;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());

    /* Uninitialized / NULL argument checks */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_diag_log_get_stats(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_diag_log_pop_entry(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_diag_log_get_first_critical(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_diag_log_get_stats(&ds));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_diag_log_step(0UL, false, &ds));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_diag_log_pop_entry(&evt));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_diag_log_get_first_critical(&evt));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_diag_log_init());
    TEST_ASSERT_EQUAL_INT(KR_ERR_QUEUE_EMPTY, kr_diag_log_pop_entry(&evt));
    TEST_ASSERT_EQUAL_INT(KR_ERR_QUEUE_EMPTY, kr_diag_log_get_first_critical(&evt));

    /* Setup safety + CAN (without CAN running so CAN event queue fills & drops cleanly) */
    kr_cfg_build_simulation_default(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_init(&cfg, false));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_init(&cfg.can));

    memset(&cv, 0, sizeof(cv)); memset(&tm, 0, sizeof(tm)); memset(&pk, 0, sizeof(pk));
    cv.complete = true; cv.overall_status = KR_MEAS_VALID; cv.valid_count = 130U;
    for (k = 0U; k < 130U; k++) { cv.cell_mv[k] = 3650U; cv.valid_bitmap[k >> 5U] |= (UINT32_C(1) << (k & 31U)); }
    cv.min_cell_mv = 3650U; cv.max_cell_mv = 4350U; cv.cell_mv[5] = 4350U;
    tm.complete = true; tm.overall_status = KR_MEAS_VALID; tm.active_sensor_count = 1U; tm.valid_count = 1U;
    tm.temp_ddegc[0] = 250; tm.valid_bitmap[0] = 1UL; tm.min_temp_ddegc = 250; tm.max_temp_ddegc = 250;
    pk.curr_status = KR_MEAS_VALID; pk.pack_v_hv_status = KR_MEAS_VALID; pk.pack_v_sum_status = KR_MEAS_VALID;

    /* Inject critical fault transitions across 6 cycles to generate >8 events & drain batches */
    memset(&sin, 0, sizeof(sin));
    sin.cell_v = &cv; sin.temp = &tm; sin.pack = &pk;
    sin.data_mgr_read_ok = true; sin.sys_mon_all_healthy = true; sin.self_test_passed = true;
    for (k = 0U; k < 40U; k++) {
        sin.can_bus_off = ((k % 2U) == 0U);
        (void)kr_safety_eval_ext((uint32_t)(k * UINT32_C(20)), &sin, &saf_snap);
    }

    for (k = 0U; k < 8U; k++) {
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_diag_log_step((uint32_t)(UINT32_C(1000) + k * UINT32_C(200)), true, &ds));
    }
    TEST_ASSERT_TRUE(ds.drained_count > 0UL);
    TEST_ASSERT_TRUE(ds.can_forwarded_count >= 1UL);
    TEST_ASSERT_EQUAL_INT(KR_DIAG_NVM_UNAVAILABLE, ds.nvm_storage_status);

    /* Saturate 32-entry ring and 16-entry CAN event queue via alternating transitions */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_init_ext(&cfg, &(const kr_safety_ext_cfg_t){ .is_target_hw = false, .sim_allow_logical_auth = true }));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_init(&cfg.can));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_diag_log_init());
    sin.ext_latch_known = false;
    sin.ext_latch_active = false;
    for (k = 0U; k < 50U; k++) {
        sin.can_bus_off = ((k % 2U) == 0U);
        sin.est_diverged = ((k % 3U) == 0U);
        (void)kr_safety_eval_ext((uint32_t)(UINT32_C(2000) + k * UINT32_C(25)), &sin, &saf_snap);
        (void)kr_diag_log_step((uint32_t)(UINT32_C(2000) + k * UINT32_C(25)), true, NULL);
    }
    /* Trigger critical OV so first_critical is captured (lines 79-82 & 112-115) */
    for (k = 50U; k < 60U; k++) {
        (void)kr_safety_eval_ext((uint32_t)(UINT32_C(2000) + k * UINT32_C(25)), &sin, &saf_snap);
        (void)kr_diag_log_step((uint32_t)(UINT32_C(2000) + k * UINT32_C(25)), false, &ds);
    }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_diag_log_get_stats(&ds));
    TEST_ASSERT_TRUE(ds.ring_overflow_count > 0UL);
    TEST_ASSERT_TRUE(ds.can_dropped_count > 0UL);
    TEST_ASSERT_TRUE(ds.has_first_critical);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_diag_log_get_first_critical(&evt));
    while (kr_diag_log_pop_entry(&evt) == KR_OK) {}
    TEST_ASSERT_EQUAL_INT(KR_ERR_QUEUE_EMPTY, kr_diag_log_pop_entry(&evt));

    /* Also exercise sup_first adoption when diag_log initializes after safety already latched */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_diag_log_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_diag_log_step(5000UL, false, &ds));
    TEST_ASSERT_TRUE(ds.has_first_critical);
}

void test_app_runtime_boot_stages_target_fail_closed_and_partial_init(void) {
    kr_app_rt_boot_cfg_t bcfg;
    kr_app_rt_state_t st;
    kr_cfg_bundle_t bad_cfg;
    const kr_cfg_bundle_t *pcfg;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_get_state(&st));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_app_rt_get_state(NULL));
    TEST_ASSERT_NULL(kr_app_rt_get_active_cfg());
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_app_rt_init_subsystems());

    /* Invalid custom config on target (forbidden simulation origin) fails closed at Stage 4 */
    kr_host_reset_all();
    kr_cfg_build_simulation_default(&bad_cfg);
    bad_cfg.crc32 = kr_cfg_compute_crc32(&bad_cfg);
    memset(&bcfg, 0, sizeof(bcfg));
    bcfg.is_target_hw = true;
    bcfg.custom_cfg = &bad_cfg;
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_app_rt_boot_init(&bcfg));

    /* Invalid custom config fails cleanly at stage CFG_VALIDATE */
    kr_host_reset_all();
    memset(&bcfg, 0, sizeof(bcfg));
    memset(&bad_cfg, 0, sizeof(bad_cfg));
    bcfg.is_target_hw = false;
    bcfg.custom_cfg = &bad_cfg;
    TEST_ASSERT_NOT_EQUAL(KR_OK, kr_app_rt_boot_init(&bcfg));

    /* Fail-closed STM32 target profile initializes without physical outputs */
    kr_host_reset_all();
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_boot_init(NULL));
    (void)kr_app_rt_init_subsystems();
    pcfg = kr_app_rt_get_active_cfg();
    TEST_ASSERT_NOT_NULL(pcfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_get_state(&st));
    TEST_ASSERT_TRUE(st.is_target_hw);
    TEST_ASSERT_FALSE(st.allow_physical_outputs);
    TEST_ASSERT_EQUAL_INT(KR_BOOT_NON_AUTH_OP, st.boot_stage);

    /* Partial subsystem initialization failure (e.g., AFE/CAN/Est/Bal fail) -> KR_BOOT_FAULTED_UNAVAILABLE */
    kr_host_reset_all();
    memset(&bcfg, 0, sizeof(bcfg));
    bcfg.is_target_hw = false;
    bcfg.inject_afe_init_fail = true;
    bcfg.inject_can_init_fail = true;
    bcfg.inject_est_init_fail = true;
    bcfg.inject_bal_init_fail = true;
    bcfg.self_test_fault_inject = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_boot_init(&bcfg));
    TEST_ASSERT_NOT_EQUAL(KR_OK, kr_app_rt_init_subsystems());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_get_state(&st));
    TEST_ASSERT_TRUE(st.partial_init_failure);
    TEST_ASSERT_FALSE(st.allow_physical_outputs);
    TEST_ASSERT_EQUAL_INT(KR_BOOT_FAULTED_UNAVAILABLE, st.boot_stage);

    /* Step tasks safely under partial failure without crashing or authorizing */
    kr_app_rt_step_afe_acq(0UL, 0UL, 0UL, 200U, true);
    kr_app_rt_step_safety_sup(0UL, 1UL, 0UL, 200U, true);
    kr_app_rt_step_can_comm(0UL, 2UL, 0UL, 200U, true);
    kr_app_rt_step_app_est(0UL, 3UL, 0UL, 200U, true);
    kr_app_rt_step_diag_log(0UL, 4UL, 0UL, 200U, true);
    kr_app_rt_step_sys_mon(0UL, 5UL, 0UL, 200U, true);
}

static bool g_ut_bus_off;
static kr_status_t ut_can_init(uint32_t bps, void *ctx) { (void)ctx; return (bps == 500000UL) ? KR_OK : KR_ERR_INVALID_ARG; }
static kr_status_t ut_can_st(kr_can_bus_status_t *s, void *ctx) {
    (void)ctx;
    s->state = g_ut_bus_off ? KR_PERIPH_FAULT : KR_PERIPH_READY;
    s->bus_off = g_ut_bus_off;
    return KR_OK;
}
static kr_status_t ut_can_tx(uint16_t id, const uint8_t *d, uint8_t dlc, uint32_t to, void *ctx) {
    (void)id; (void)d; (void)dlc; (void)to; (void)ctx; return KR_OK;
}

void test_app_runtime_healthy_sim_steps_and_fault_transitions(void) {
    kr_adi_emu_t emu;
    kr_batt_plant_t plant;
    kr_adi_chain_cfg_t ccfg;
    kr_acq_temp_sensor_map_t tmap[20];
    kr_cfg_bundle_t cfg;
    kr_host_can_backend_t cbe;
    kr_app_rt_boot_cfg_t bcfg;
    kr_app_rt_state_t st;
    uint32_t t;

    kr_host_reset_all();
    g_ut_bus_off = false;
    kr_cfg_build_simulation_default(&cfg);
    cfg.hw.temp_sensor_count = 20U;
    cfg.safety.required_temp_sensors = 20U;
    cfg.calib.hv_divider_gain = 100.0f;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);

    kr_adi_emu_init(&emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_attach(&emu);
    kr_adi_chain_build_candidate_130s4p_cfg(&ccfg, 1U);
    kr_batt_plant_init(&plant, 20U);
    kr_batt_plant_build_sim_temp_map(tmap, 20U, 10U);
    plant.sim_cell_uv[5] = 3705000L; /* Imbalance so passive balancing request & feedback run */

    memset(&cbe, 0, sizeof(cbe));
    cbe.on_init = ut_can_init;
    cbe.on_tx = ut_can_tx;
    cbe.on_status = ut_can_st;
    kr_host_set_can_backend(&cbe);

    memset(&bcfg, 0, sizeof(bcfg));
    bcfg.is_target_hw = false;
    bcfg.allow_sim_logical_auth = true;
    bcfg.custom_cfg = &cfg;
    bcfg.custom_chain_cfg = &ccfg;
    bcfg.custom_temp_map = tmap;
    bcfg.custom_temp_map_count = 20U;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_boot_init(&bcfg));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_init_subsystems());

    for (t = 10UL; t <= 260UL; t += 10UL) {
        kr_acq_sim_pack_in_t pin;
        if (t >= 140UL) {
            plant.sim_cell_uv[17] = 4320000L; /* Force OV fault transition */
            g_ut_bus_off = true;              /* Exercise CAN_COMM degraded lifecycle */
        }
        kr_host_set_time_ms(t);
        plant.sim_hv_node_mv = 474500L;
        kr_batt_plant_sync_to_emulator(&plant, &ccfg, tmap, 20U, &cfg.calib, &emu, t, &pin);
        (void)kr_afe_acq_set_sim_pack_inputs(&pin);

        kr_app_rt_step_safety_sup(t, t, 0UL, 380U, true);
        kr_app_rt_step_afe_acq(t, t + UINT32_C(1), 0UL, 420U, true);
        if ((t % 20UL) == 0UL) { kr_app_rt_step_sys_mon(t, t + UINT32_C(2), 0UL, 300U, true); }
        kr_app_rt_step_can_comm(t, t + UINT32_C(3), 0UL, 410U, true);
        if ((t % 100UL) == 0UL) { kr_app_rt_step_app_est(t, t + UINT32_C(4), 0UL, 520U, true); }
        if ((t % 200UL) == 0UL) { kr_app_rt_step_diag_log(t, t + UINT32_C(5), 0UL, 300U, true); }
    }

    /* Advance beyond mandatory AFE/Safety periods without running them -> SysMon FAULTED lifecycle */
    kr_host_set_time_ms(400UL);
    kr_app_rt_step_sys_mon(400UL, 400UL, 0UL, 300U, false);
    kr_app_rt_step_safety_sup(400UL, 401UL, 1UL, 380U, true);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_app_rt_get_state(&st));
    TEST_ASSERT_TRUE(st.can_diag.tx_ok_count > 10UL);
    TEST_ASSERT_EQUAL_UINT8(7U, st.last_safety.bms_state); /* FAULT_LATCHED */
    TEST_ASSERT_FALSE(st.sys_mon_summary.wdg_kick_permitted);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_sys_mon_timing_rollover_controlled_shutdown_and_guards);
    RUN_TEST(test_diag_log_drain_overflow_freeze_frame_and_can_forward);
    RUN_TEST(test_app_runtime_boot_stages_target_fail_closed_and_partial_init);
    RUN_TEST(test_app_runtime_healthy_sim_steps_and_fault_transitions);
    return UNITY_END();
}
