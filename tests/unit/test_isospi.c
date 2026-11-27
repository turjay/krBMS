// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_isospi.c
 * @brief Unity tests for isoSPI transport lifecycle, ownership, timeouts, retries & ADBMS6822.
 */

#include "unity.h"
#include "kr_adi_emulator.h"
#include "kr_hr_time.h"
#include "kr_isospi.h"

#include <string.h>

static kr_adi_emu_t g_emu;

void setUp(void) {
    kr_host_reset_all();
    (void)kr_platform_init();
    (void)kr_platform_hr_time_init();
    kr_adi_emu_init(&g_emu, 2U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_attach(&g_emu);
}

void tearDown(void) {
    kr_host_set_spi_backend(NULL);
}

void test_adbms6822_capability_and_mode_validation(void) {
    kr_adbms6822_cfg_t cfg;
    kr_adbms6822_get_default_cfg(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adbms6822_validate_cfg(&cfg, true));
    TEST_ASSERT_EQUAL_UINT32(2000000UL, kr_adbms6822_get_max_spi_hz(cfg.xcvr_mode));

    cfg.variant = KR_ADI_DEV_ADBMS6821_UNSUPPORTED;
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_adbms6822_validate_cfg(&cfg, false));

    cfg.variant = KR_ADI_DEV_ADBMS6822;
    cfg.xcvr_mode = KR_6822_MODE_4MBPS_UNIDIR;
    TEST_ASSERT_EQUAL_UINT32(4000000UL, kr_adbms6822_get_max_spi_hz(cfg.xcvr_mode));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_adbms6822_validate_cfg(&cfg, false));

    cfg.xcvr_mode = KR_6822_MODE_STD_2MBPS_BIDIR;
    cfg.dual_port_wired = false;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_adbms6822_validate_cfg(&cfg, true));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adbms6822_validate_cfg(NULL, false));
}

void test_isospi_hw_unavailable_and_ownership_guards(void) {
    kr_isospi_ctx_t ctx;
    kr_isospi_cfg_t cfg;
    kr_isospi_diag_t diag;
    uint8_t tx[4] = { 0U, 0x2CU, 0x59U, 0x90U };
    uint8_t rx[4] = { 0U };

    kr_host_set_spi_backend(NULL);
    kr_isospi_get_default_cfg(&cfg, 7U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_isospi_init(&ctx, &cfg));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_get_diag(&ctx, &diag));
    TEST_ASSERT_EQUAL_INT(KR_ISOSPI_STATE_HW_UNAVAILABLE, diag.state);
    TEST_ASSERT_FALSE(kr_isospi_is_redundant_ring_intact(&ctx));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED,
                          kr_isospi_transceive(&ctx, 7U, KR_ISOSPI_DIR_PORT_A, tx, rx, 4U, 0UL));

    /* Attach virtual SPI backend and test single owner + frame bounds */
    kr_adi_emu_attach(&g_emu);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_init(&ctx, &cfg));
    TEST_ASSERT_TRUE(kr_isospi_is_redundant_ring_intact(&ctx));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED,
                          kr_isospi_transceive(&ctx, 99U, KR_ISOSPI_DIR_PORT_A, tx, rx, 4U, 0UL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_isospi_transceive(&ctx, 7U, KR_ISOSPI_DIR_PORT_A, tx, rx, 0U, 0UL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_isospi_transceive(&ctx, 7U, KR_ISOSPI_DIR_PORT_A, tx, rx, 129U, 0UL));
}

void test_isospi_wake_retry_timeout_cancel_and_non_masking_faults(void) {
    kr_isospi_ctx_t ctx;
    kr_isospi_cfg_t cfg;
    kr_isospi_diag_t diag;
    uint8_t tx[4] = { 0U, 0x2EU, 0xC4U, 0xC6U }; /* RSTCC */
    uint8_t rx[4] = { 0U };

    kr_isospi_get_default_cfg(&cfg, 3U);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_init(&ctx, &cfg));

    /* First transceive auto-wakes and advances virtual clock cleanly */
    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_isospi_transceive(&ctx, 3U, KR_ISOSPI_DIR_PORT_A, tx, rx, 4U, 0UL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_get_diag(&ctx, &diag));
    TEST_ASSERT_EQUAL_UINT32(1UL, diag.wake_count);
    TEST_ASSERT_EQUAL_UINT32(1UL, diag.tx_count);

    /* Idle beyond t_idle_us triggers a fresh wake */
    kr_host_advance_time_us(5000UL);
    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_isospi_transceive(&ctx, 3U, KR_ISOSPI_DIR_PORT_A, tx, rx, 4U, 0UL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_get_diag(&ctx, &diag));
    TEST_ASSERT_EQUAL_UINT32(2UL, diag.wake_count);

    /* Timeout triggers bounded retries (max_retries=2 -> 3 attempts) & aborts & latches Port A */
    g_emu.faults.spi_extra_delay_us = 3000UL;
    TEST_ASSERT_EQUAL_INT(KR_ERR_TIMEOUT,
                          kr_isospi_transceive(&ctx, 3U, KR_ISOSPI_DIR_PORT_A, tx, rx, 4U, 1000UL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_get_diag(&ctx, &diag));
    TEST_ASSERT_EQUAL_UINT32(2UL, diag.retry_count);
    TEST_ASSERT_EQUAL_UINT32(3UL, diag.timeout_count);
    TEST_ASSERT_TRUE(diag.port_a_fault_latched);
    TEST_ASSERT_TRUE(diag.broken_ring_detected);
    TEST_ASSERT_FALSE(kr_isospi_is_redundant_ring_intact(&ctx));

    /* Switching to PORT_B works, yet PORT_A fault latch MUST remain visible (FSG26 #90) */
    g_emu.faults.spi_extra_delay_us = 0UL;
    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_isospi_transceive(&ctx, 3U, KR_ISOSPI_DIR_PORT_B, tx, rx, 4U, 0UL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_get_diag(&ctx, &diag));
    TEST_ASSERT_TRUE(diag.port_a_fault_latched);
    TEST_ASSERT_TRUE(diag.broken_ring_detected);
    TEST_ASSERT_FALSE(kr_isospi_is_redundant_ring_intact(&ctx));

    /* Cancel + late completion notification handling */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_cancel(&ctx, 3U));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_isospi_notify_late_completion(&ctx));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_get_diag(&ctx, &diag));
    TEST_ASSERT_EQUAL_UINT32(1UL, diag.cancel_count);
    TEST_ASSERT_EQUAL_UINT32(1UL, diag.late_completion_count);

    /* Explicit fault clear restores ring_intact check */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_clear_fault_latches(&ctx, 3U));
    TEST_ASSERT_TRUE(kr_isospi_is_redundant_ring_intact(&ctx));
}

void test_isospi_error_paths_and_defensive_branches(void) {
    kr_isospi_ctx_t ctx;
    kr_isospi_cfg_t cfg;
    kr_isospi_diag_t diag;
    uint8_t tx[4] = { 0U, 0x2EU, 0xC4U, 0xC6U };
    uint8_t rx[4] = { 0U };

    memset(&ctx, 0, sizeof(ctx));
    kr_isospi_get_default_cfg(NULL, 1U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_isospi_get_diag(&ctx, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_isospi_init(NULL, &cfg));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED,
                          kr_isospi_transceive(&ctx, 1U, KR_ISOSPI_DIR_PORT_A, tx, rx, 4U, 0UL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_isospi_cancel(&ctx, 1U));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED, kr_isospi_notify_late_completion(&ctx));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_isospi_notify_late_completion(NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_INITIALIZED,
                          kr_isospi_record_dir_fault(&ctx, KR_ISOSPI_DIR_PORT_A));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_isospi_record_dir_fault(&ctx, (kr_isospi_dir_t)9U));
    TEST_ASSERT_FALSE(kr_isospi_is_redundant_ring_intact(NULL));

    /* Bad config validation */
    kr_isospi_get_default_cfg(&cfg, 0U);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_isospi_init(&ctx, &cfg));
    kr_isospi_get_default_cfg(&cfg, 2U);
    cfg.port_b_bus = KR_SPI_BUS_COUNT;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_isospi_init(&ctx, &cfg));
    cfg.port_b_bus = KR_SPI_BUS_PACK_MON;
    cfg.xcvr_cfg.variant = KR_ADI_DEV_ADBMS6821_UNSUPPORTED;
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_isospi_init(&ctx, &cfg));

    /* HR time unavailable during init */
    kr_isospi_get_default_cfg(&cfg, 2U);
    kr_host_set_hr_time_available(false);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_isospi_init(&ctx, &cfg));
    kr_host_set_hr_time_available(true);

    /* Normal init, non-reversible mode rejects PORT_B and ring_intact == false */
    cfg.reversible_enabled = false;
    cfg.xcvr_cfg.dual_port_wired = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_init(&ctx, &cfg));
    TEST_ASSERT_FALSE(kr_isospi_is_redundant_ring_intact(&ctx));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED,
                          kr_isospi_transceive(&ctx, 2U, KR_ISOSPI_DIR_PORT_B, tx, rx, 4U, 0UL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_isospi_wake_chain(&ctx, 2U, KR_ISOSPI_DIR_PORT_A, 0U, true));
    /* Sleep wake with clamp on large delay (30 * 400 us = 12000 -> clamped to 10000 us) */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_wake_chain(&ctx, 2U, KR_ISOSPI_DIR_PORT_A, 30U, true));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_notify_late_completion(&ctx));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_isospi_transceive(&ctx, 2U, KR_ISOSPI_DIR_PORT_A, tx, rx, 4U,
                                               KR_HR_TIME_MAX_INTERVAL_US + UINT32_C(1)));

    /* DMA HW fault on transceive & wake + BUSY guard checks */
    g_emu.faults.force_dma_error = true;
    TEST_ASSERT_EQUAL_INT(KR_ERR_HW_FAULT,
                          kr_isospi_wake_chain(&ctx, 2U, KR_ISOSPI_DIR_PORT_A, 1U, false));
    g_emu.faults.force_dma_error = false;
    kr_host_advance_time_us(5000UL);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_wake_chain(&ctx, 2U, KR_ISOSPI_DIR_PORT_A, 1U, false));
    /* Second transfer hits DMA fault after retries */
    kr_host_advance_time_us(5000UL);
    g_emu.faults.force_dma_error = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_transceive(&ctx, 2U, KR_ISOSPI_DIR_PORT_A, tx, rx, 4U, 0UL));
    g_emu.faults.force_dma_error = true;
    TEST_ASSERT_EQUAL_INT(KR_ERR_HW_FAULT,
                          kr_isospi_transceive(&ctx, 2U, KR_ISOSPI_DIR_PORT_A, tx, rx, 4U, 0UL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_get_diag(&ctx, &diag));
    TEST_ASSERT_TRUE(diag.dma_error_count >= 1UL);

    /* Direct BUSY guard & fault latch branch coverage */
    ctx.diag.state = KR_ISOSPI_STATE_IN_PROGRESS;
    TEST_ASSERT_EQUAL_INT(KR_ERR_BUSY,
                          kr_isospi_wake_chain(&ctx, 2U, KR_ISOSPI_DIR_PORT_A, 1U, false));
    TEST_ASSERT_EQUAL_INT(KR_ERR_BUSY,
                          kr_isospi_transceive(&ctx, 2U, KR_ISOSPI_DIR_PORT_A, tx, rx, 4U, 0UL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_BUSY, kr_isospi_clear_fault_latches(&ctx, 2U));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_isospi_clear_fault_latches(&ctx, 99U));

    ctx.diag.state = KR_ISOSPI_STATE_IDLE;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_record_dir_fault(&ctx, KR_ISOSPI_DIR_PORT_B));
    ctx.cfg.reversible_enabled = true;
    TEST_ASSERT_FALSE(kr_isospi_is_redundant_ring_intact(&ctx));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_isospi_wake_chain(&ctx, 2U, (kr_isospi_dir_t)9U, 1U, false));

    /* Force wake timeout + hr_time loss mid-transceive */
    g_emu.faults.force_dma_error = false;
    g_emu.faults.force_spi_timeout = true;
    TEST_ASSERT_EQUAL_INT(KR_ERR_TIMEOUT,
                          kr_isospi_wake_chain(&ctx, 2U, KR_ISOSPI_DIR_PORT_A, 1U, false));
    g_emu.faults.force_spi_timeout = false;

    kr_host_set_hr_time_available(false);
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED,
                          kr_isospi_transceive(&ctx, 2U, KR_ISOSPI_DIR_PORT_A, tx, rx, 4U, 0UL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_isospi_get_diag(NULL, &diag));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_isospi_transceive(&ctx, 2U, KR_ISOSPI_DIR_PORT_A, NULL, rx, 4U, 0UL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_isospi_record_dir_fault(NULL, KR_ISOSPI_DIR_PORT_A));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_isospi_notify_late_completion_id(NULL, 1UL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA,
                          kr_isospi_notify_late_completion_id(&ctx, ctx.active_xfer_id + UINT32_C(1)));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_isospi_notify_late_completion_id(&ctx, 0UL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_notify_late_completion_id(&ctx, ctx.active_xfer_id));

    /* Active transfer ID rollover skips 0UL cleanly (`UINT32_MAX -> 1UL`) */
    kr_host_set_hr_time_available(true);
    kr_host_advance_time_us(5000UL);
    ctx.diag.state = KR_ISOSPI_STATE_IDLE;
    ctx.active_xfer_id = UINT32_MAX;
    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_isospi_transceive(&ctx, 2U, KR_ISOSPI_DIR_PORT_A, tx, rx, 4U, 0UL));
    TEST_ASSERT_EQUAL_UINT32(1UL, ctx.active_xfer_id);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_isospi_notify_late_completion_id(&ctx, UINT32_MAX));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_adbms6822_capability_and_mode_validation);
    RUN_TEST(test_isospi_hw_unavailable_and_ownership_guards);
    RUN_TEST(test_isospi_wake_retry_timeout_cancel_and_non_masking_faults);
    RUN_TEST(test_isospi_error_paths_and_defensive_branches);
    return UNITY_END();
}
