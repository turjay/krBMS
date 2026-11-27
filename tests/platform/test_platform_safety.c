// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_platform_safety.c
 * @brief Unity tests for platform boundaries, fail-closed safety interface, and gated SysMon/WDG.
 */

#include "unity.h"
#include "kr_cfg.h"
#include "kr_cfg_defaults.h"
#include "kr_platform_host.h"
#include "kr_safety.h"
#include "kr_sys_mon.h"

#include <string.h>

void setUp(void) {
    kr_host_reset_all();
}

void tearDown(void) {
}

void test_platform_uninitialized_rejected_everywhere(void) {
    kr_sdc_auth_state_t auth;
    kr_spi_bus_status_t spi_st;
    kr_can_bus_status_t can_st;
    uint8_t dummy[8] = { 0 };

    kr_host_set_initialized(false);
    TEST_ASSERT_FALSE(kr_platform_is_initialized());
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_sdc_if_init(true, false));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_sdc_if_set_request(true, &auth));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_platform_wdg_service());
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_platform_spi_init(KR_SPI_BUS_AFE));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_platform_can_init(500000UL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_platform_can_tx(0x100U, dummy, 8U, 5U));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_spi_get_status(KR_SPI_BUS_AFE, &spi_st));
    TEST_ASSERT_EQUAL_INT(KR_PERIPH_UNINIT, spi_st.state);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_can_get_status(&can_st));
    TEST_ASSERT_EQUAL_INT(KR_PERIPH_UNINIT, can_st.state);
}

void test_platform_unsupported_physical_spi_can_and_fd_rejection(void) {
    uint8_t payload[8] = { 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U };
    kr_spi_bus_status_t spi_st;
    kr_can_bus_status_t can_st;
    kr_spi_xfer_t xfer = { payload, payload, 4U, 5U, true };

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());

    /* Valid arguments still return NOT_SUPPORTED until PCB schematics resolved */
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_platform_spi_init(KR_SPI_BUS_AFE));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_platform_spi_transfer(KR_SPI_BUS_AFE, &xfer));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_platform_can_init(500000UL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_platform_can_tx(0x120U, payload, 8U, 5U));

    /* Enforce Classical CAN 2.0A only: reject extended ID / >8 byte DLC / wrong bitrate */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_platform_can_init(1000000UL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_platform_can_tx(0x800U, payload, 8U, 5U));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_platform_can_tx(0x120U, payload, 12U, 5U));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_spi_get_status(KR_SPI_BUS_AFE, &spi_st));
    TEST_ASSERT_EQUAL_INT(KR_PERIPH_UNSUPPORTED_HW, spi_st.state);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_can_get_status(&can_st));
    TEST_ASSERT_EQUAL_INT(KR_PERIPH_UNSUPPORTED_HW, can_st.state);
}

void test_safety_missing_or_unverified_hw_cfg_stays_fail_closed(void) {
    kr_sdc_if_state_t st_snapshot;
    kr_sdc_auth_state_t auth;
    kr_cfg_bundle_t unverified_cfg;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());

    /* Missing HW config */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_init(NULL, true));
    TEST_ASSERT_TRUE(kr_safety_is_fault_latched());
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_sdc_if_set_request(true, &auth));
    TEST_ASSERT_FALSE(auth.logical_ams_in_ok_req);
    TEST_ASSERT_FALSE(auth.hw_output_driver_enabled);

    /* Target-unverified HW config must keep physical outputs unauthorized */
    kr_cfg_build_target_unverified_default(&unverified_cfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_safety_init(&unverified_cfg, true));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sdc_if_get_state(&st_snapshot));
    TEST_ASSERT_TRUE(st_snapshot.hw_cfg_valid);
    TEST_ASSERT_FALSE(st_snapshot.hw_outputs_authorized);
    TEST_ASSERT_FALSE(st_snapshot.physical_sdc_state_known);

    /* Even requesting OK logically still denies HW driver enablement */
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_sdc_if_set_request(true, &auth));
    TEST_ASSERT_TRUE(auth.logical_ams_in_ok_req);
    TEST_ASSERT_FALSE(auth.hw_output_driver_enabled);
}

void test_sys_mon_prevents_fabricated_health_and_blocks_missing_or_stale_tokens(void) {
    bool permit = true;
    bool serviced = true;
    kr_health_token_t tok;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_init());
    kr_host_set_wdg_hw_supported(true);
    kr_host_set_time_ms(1000U);

    /* 1. Missing mandatory tokens -> block WDG kick */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_eval_wdg(1000U, &permit));
    TEST_ASSERT_FALSE(permit);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED,
                          kr_sys_mon_service_watchdog_if_permitted(1000U, &serviced));
    TEST_ASSERT_FALSE(serviced);
    TEST_ASSERT_EQUAL_UINT32(0U, kr_host_get_wdg_kick_count());

    /* 2. Unimplemented task with subsystem_ready=false cannot forge WDG permission */
    tok.task_id = KR_TASK_SAFETY_SUP;
    tok.timestamp_ms = 1000U;
    tok.generation = 1U;
    tok.subsystem_ready = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_report_token(&tok));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_checkin(KR_TASK_AFE_ACQ, 1000U));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_checkin(KR_TASK_SYS_MON, 1000U));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_eval_wdg(1000U, &permit));
    TEST_ASSERT_FALSE(permit);

    /* 3. All mandatory tasks ready & fresh -> permit WDG kick */
    tok.subsystem_ready = true;
    tok.generation = 2U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_report_token(&tok));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_eval_wdg(1010U, &permit));
    TEST_ASSERT_TRUE(permit);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_service_watchdog_if_permitted(1010U, &serviced));
    TEST_ASSERT_TRUE(serviced);
    TEST_ASSERT_EQUAL_UINT32(1U, kr_host_get_wdg_kick_count());

    /* 4. Stale mandatory token (SafetySup max_period=25 ms -> age=26 ms) blocks WDG kick */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_eval_wdg(1026U, &permit));
    TEST_ASSERT_FALSE(permit);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED,
                          kr_sys_mon_service_watchdog_if_permitted(1026U, &serviced));
    TEST_ASSERT_FALSE(serviced);
    TEST_ASSERT_EQUAL_UINT32(1U, kr_host_get_wdg_kick_count());

    /* 5. Target HW unsupported blocks physical kick even when SW tokens pass */
    kr_host_set_wdg_hw_supported(false);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_checkin(KR_TASK_SAFETY_SUP, 1030U));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_checkin(KR_TASK_AFE_ACQ, 1030U));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_checkin(KR_TASK_SYS_MON, 1030U));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED,
                          kr_sys_mon_service_watchdog_if_permitted(1030U, &serviced));
    TEST_ASSERT_FALSE(serviced);
}

void test_sys_mon_uninitialized_before_init(void) {
    kr_task_health_t h;
    kr_health_token_t tok;
    bool permit = false;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());
    memset(&tok, 0, sizeof(tok));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_sys_mon_configure_task(KR_TASK_SYS_MON, 50U, true));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_sys_mon_report_token(&tok));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_sys_mon_checkin(KR_TASK_SYS_MON, 100U));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_sys_mon_get_task_health(KR_TASK_SYS_MON, &h));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_sys_mon_eval_wdg(100U, &permit));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sys_mon_eval_wdg(100U, NULL));
}

void test_sys_mon_error_paths_and_generation_rollover(void) {
    kr_task_health_t h;
    kr_health_token_t tok;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_init());

    /* Bad arguments */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sys_mon_configure_task(KR_TASK_COUNT, 50U, true));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sys_mon_configure_task(KR_TASK_CAN_COMM, 0U, false));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sys_mon_report_token(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sys_mon_checkin(KR_TASK_COUNT, 100U));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sys_mon_get_task_health(KR_TASK_SYS_MON, NULL));

    /* Configure optional task, reject generation == 0 and duplicate generation */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_configure_task(KR_TASK_CAN_COMM, 100U, true));
    tok.task_id = KR_TASK_CAN_COMM;
    tok.timestamp_ms = 500U;
    tok.generation = 0UL;
    tok.subsystem_ready = true;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_sys_mon_report_token(&tok));

    tok.generation = UINT32_MAX;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_report_token(&tok));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_sys_mon_report_token(&tok)); /* duplicate */

    /* Wraps UINT32_MAX -> 1U cleanly via checkin() */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_checkin(KR_TASK_CAN_COMM, 510U));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sys_mon_get_task_health(KR_TASK_CAN_COMM, &h));
    TEST_ASSERT_EQUAL_UINT32(1UL, h.last_generation);

    /* Service with serviced_out == NULL when blocked */
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_sys_mon_service_watchdog_if_permitted(510U, NULL));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_sys_mon_uninitialized_before_init);
    RUN_TEST(test_platform_uninitialized_rejected_everywhere);
    RUN_TEST(test_platform_unsupported_physical_spi_can_and_fd_rejection);
    RUN_TEST(test_safety_missing_or_unverified_hw_cfg_stays_fail_closed);
    RUN_TEST(test_sys_mon_prevents_fabricated_health_and_blocks_missing_or_stale_tokens);
    RUN_TEST(test_sys_mon_error_paths_and_generation_rollover);
    return UNITY_END();
}
