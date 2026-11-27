// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_cfg.c
 * @brief Unity tests for 5-domain configuration validation, 9-point AFE map, and canonical CRC-32.
 */

#include "unity.h"
#include "kr_cfg.h"
#include "kr_cfg_defaults.h"
#include "kr_platform_host.h"

#include <string.h>

void setUp(void) {
    kr_host_reset_all();
}

void tearDown(void) {
}

static void build_asymmetric_14_12_hw(kr_hw_cfg_t *hw) {
    uint8_t seg;
    uint8_t ch;
    const uint16_t lower_mask = 0x5FFFU; /* 14 active pins (C0..C12, C14) */
    const uint16_t upper_mask = 0x0FFFU; /* 12 active pins (C0..C11) */

    memset(hw, 0, sizeof(*hw));
    hw->origin = KR_CFG_ORIGIN_SIMULATION;
    hw->afe_count = KR_AFE_COUNT_MAX;
    for (seg = 0U; seg < KR_PACK_SEGMENTS; seg++) {
        uint8_t lo = (uint8_t)(seg * 2U);
        uint8_t hi = (uint8_t)(lo + 1U);
        int16_t sg_cursor = (int16_t)((uint16_t)seg * KR_SEG_SERIES_GROUPS);

        hw->afe_map[lo].device_id = lo;
        hw->afe_map[lo].chain_position = (uint8_t)(9U - lo); /* Reversed chain position */
        hw->afe_map[lo].segment_index = seg;
        hw->afe_map[lo].expected_ic_type_id = 0x6830U;
        hw->afe_map[lo].active_channel_mask = lower_mask;
        hw->afe_map[lo].unused_short_expected_mask = (uint16_t)(~lower_mask);
        hw->afe_map[lo].balance_capable_mask = lower_mask;
        for (ch = 0U; ch < KR_AFE_CHANNELS_MAX; ch++) {
            hw->afe_map[lo].local_to_global_sg[ch] =
                ((lower_mask & (uint16_t)(1U << ch)) != 0U) ? sg_cursor++ : -1;
        }

        hw->afe_map[hi].device_id = hi;
        hw->afe_map[hi].chain_position = (uint8_t)(9U - hi);
        hw->afe_map[hi].segment_index = seg;
        hw->afe_map[hi].expected_ic_type_id = 0x6830U;
        hw->afe_map[hi].active_channel_mask = upper_mask;
        hw->afe_map[hi].unused_short_expected_mask = (uint16_t)(~upper_mask);
        hw->afe_map[hi].balance_capable_mask = upper_mask;
        for (ch = 0U; ch < KR_AFE_CHANNELS_MAX; ch++) {
            hw->afe_map[hi].local_to_global_sg[ch] =
                ((upper_mask & (uint16_t)(1U << ch)) != 0U) ? sg_cursor++ : -1;
        }
    }
}

void test_cfg_valid_logical_130_equal_and_asymmetric(void) {
    kr_cfg_bundle_t b;
    kr_afe_map_diag_t diag;
    kr_hw_cfg_t asym;

    kr_cfg_build_simulation_default(&b);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_cfg_validate_afe_map(&b.hw, &diag));
    TEST_ASSERT_EQUAL_UINT16(KR_PACK_SERIES_GROUPS, diag.active_channel_total);
    TEST_ASSERT_EQUAL_UINT16(0U, diag.missing_sg_count);
    TEST_ASSERT_EQUAL_UINT16(0U, diag.duplicate_sg_count);

    build_asymmetric_14_12_hw(&asym);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_cfg_validate_afe_map(&asym, &diag));
    TEST_ASSERT_EQUAL_UINT16(KR_PACK_SERIES_GROUPS, diag.active_channel_total);
}

void test_cfg_rejects_duplicate_and_missing_group_mapping(void) {
    kr_cfg_bundle_t b;
    kr_afe_map_diag_t diag;

    kr_cfg_build_simulation_default(&b);
    b.hw.afe_map[0].local_to_global_sg[1] = 0; /* Duplicate SG 0, omits SG 1 */

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_afe_map(&b.hw, &diag));
    TEST_ASSERT_GREATER_THAN_UINT16(0U, diag.duplicate_sg_count);
    TEST_ASSERT_GREATER_THAN_UINT16(0U, diag.missing_sg_count);
}

void test_cfg_rejects_out_of_range_group_mapping(void) {
    kr_cfg_bundle_t b;
    kr_afe_map_diag_t diag;

    kr_cfg_build_simulation_default(&b);
    b.hw.afe_map[9].local_to_global_sg[12] = 130; /* Must be <= 129 */

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_afe_map(&b.hw, &diag));
    TEST_ASSERT_GREATER_THAN_UINT16(0U, diag.out_of_range_count);
}

void test_cfg_rejects_invalid_active_and_unused_masks(void) {
    kr_cfg_bundle_t b;
    kr_afe_map_diag_t diag;

    kr_cfg_build_simulation_default(&b);
    b.hw.afe_map[2].local_to_global_sg[15] = 0; /* Unused channel bit 15 mapped non-(-1) */

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_afe_map(&b.hw, &diag));
    TEST_ASSERT_GREATER_THAN_UINT16(0U, diag.mask_mismatch_count);
}

void test_cfg_rejects_duplicate_device_id_and_chain_position(void) {
    kr_cfg_bundle_t b;
    kr_afe_map_diag_t diag;

    kr_cfg_build_simulation_default(&b);
    b.hw.afe_map[1].device_id = 0U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_afe_map(&b.hw, &diag));
    TEST_ASSERT_GREATER_THAN_UINT16(0U, diag.out_of_range_count);

    kr_cfg_build_simulation_default(&b);
    b.hw.afe_map[1].chain_position = 0U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_afe_map(&b.hw, &diag));
    TEST_ASSERT_GREATER_THAN_UINT16(0U, diag.out_of_range_count);
}

void test_cfg_rejects_incorrect_segment_membership(void) {
    kr_cfg_bundle_t b;
    kr_afe_map_diag_t diag;

    kr_cfg_build_simulation_default(&b);
    b.hw.afe_map[0].local_to_global_sg[0] = 26; /* Belongs to segment 1 */
    b.hw.afe_map[2].local_to_global_sg[0] = 0;  /* Belongs to segment 0 */

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_afe_map(&b.hw, &diag));
    TEST_ASSERT_GREATER_THAN_UINT16(0U, diag.segment_violation_count);
}

void test_cfg_rejects_unsupported_schema_version_and_crc_corruption(void) {
    kr_cfg_bundle_t b;
    bool allow = true;

    kr_cfg_build_simulation_default(&b);
    b.schema_major = KR_CFG_SCHEMA_MAJOR + 1U;
    b.crc32 = kr_cfg_compute_crc32(&b);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&b, false, &allow));
    TEST_ASSERT_FALSE(allow);

    /* Corrupt payload bit without updating CRC */
    kr_cfg_build_simulation_default(&b);
    b.safety.cell_ov_trip_mv ^= 1U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_CFG_CRC, kr_cfg_validate_for_target(&b, false, &allow));
    TEST_ASSERT_FALSE(allow);
}

void test_cfg_unverified_hw_origin_disallows_physical_outputs(void) {
    kr_cfg_bundle_t b;
    bool allow = true;

    kr_cfg_build_target_unverified_default(&b);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_cfg_validate_for_target(&b, true, &allow));
    TEST_ASSERT_FALSE(allow);

    /* Even if provenance claims verified HW, unverified buffer or missing calib blocks outputs */
    b.hw.origin = KR_CFG_ORIGIN_TARGET_HW_VERIFIED;
    b.hw.temp_sensor_count = 156U;
    b.hw.temp_monitored_cell_count = 156U;
    b.safety.limits_verified_for_target_hw = true;
    b.calib.calibrated = false;
    b.hw.sdc_hw_buffer_verified = false;
    b.crc32 = kr_cfg_compute_crc32(&b);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_cfg_validate_for_target(&b, true, &allow));
    TEST_ASSERT_FALSE(allow);
}

void test_cfg_rejects_simulation_origin_on_target_and_can_fd(void) {
    kr_cfg_bundle_t b;
    bool allow = true;

    kr_cfg_build_simulation_default(&b);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_cfg_validate_for_target(&b, false, &allow));
    TEST_ASSERT_FALSE(allow);

    /* Simulation config must be explicitly rejected on target hardware */
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_cfg_validate_for_target(&b, true, &allow));
    TEST_ASSERT_FALSE(allow);

    /* Reject CAN FD violation */
    b.can.fd_frames_enabled = true;
    b.crc32 = kr_cfg_compute_crc32(&b);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&b, false, &allow));
    TEST_ASSERT_FALSE(allow);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_cfg_valid_logical_130_equal_and_asymmetric);
    RUN_TEST(test_cfg_rejects_duplicate_and_missing_group_mapping);
    RUN_TEST(test_cfg_rejects_out_of_range_group_mapping);
    RUN_TEST(test_cfg_rejects_invalid_active_and_unused_masks);
    RUN_TEST(test_cfg_rejects_duplicate_device_id_and_chain_position);
    RUN_TEST(test_cfg_rejects_incorrect_segment_membership);
    RUN_TEST(test_cfg_rejects_unsupported_schema_version_and_crc_corruption);
    RUN_TEST(test_cfg_unverified_hw_origin_disallows_physical_outputs);
    RUN_TEST(test_cfg_rejects_simulation_origin_on_target_and_can_fd);
    return UNITY_END();
}
