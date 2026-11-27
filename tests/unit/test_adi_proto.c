// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_adi_proto.c
 * @brief Unity tests for ADI PEC-15, PEC-10, CCNT rollover, wire framing & bit-error detection.
 */

#include "unity.h"
#include "kr_adi_proto.h"

#include <string.h>

void setUp(void) {
}

void tearDown(void) {
}

void test_adi_pec15_golden_vectors_and_corruption(void) {
    static const uint8_t wrcfga[2] = { 0x00U, 0x01U };
    static const uint8_t rdcfga[2] = { 0x00U, 0x02U };
    static const uint8_t rdcva[2] = { 0x00U, 0x04U };
    static const uint8_t rdsid[2] = { 0x00U, 0x2CU };
    static const uint8_t rstcc[2] = { 0x00U, 0x2EU };
    uint8_t frame[4];
    uint16_t cmd11 = 0U;
    size_t b;

    TEST_ASSERT_EQUAL_UINT16(0x3D6EU, kr_adi_pec15(wrcfga, 2U));
    TEST_ASSERT_EQUAL_UINT16(0x2B0AU, kr_adi_pec15(rdcfga, 2U));
    TEST_ASSERT_EQUAL_UINT16(0x07C2U, kr_adi_pec15(rdcva, 2U));
    TEST_ASSERT_EQUAL_UINT16(0x5990U, kr_adi_pec15(rdsid, 2U));
    TEST_ASSERT_EQUAL_UINT16(0xC4C6U, kr_adi_pec15(rstcc, 2U));

    TEST_ASSERT_EQUAL_UINT16(0U, kr_adi_pec15(NULL, 2U));
    TEST_ASSERT_EQUAL_UINT16(0U, kr_adi_pec15(wrcfga, 0U));
    TEST_ASSERT_EQUAL_UINT16(0U, kr_adi_pec10(wrcfga, 0U, false, 0U));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_encode_cmd(0x0001U, frame));
    TEST_ASSERT_EQUAL_UINT8(0x3DU, frame[2]);
    TEST_ASSERT_EQUAL_UINT8(0x6EU, frame[3]);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_verify_cmd_frame(frame, NULL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_verify_cmd_frame(frame, &cmd11));
    TEST_ASSERT_EQUAL_UINT16(0x0001U, cmd11);

    /* Reserved upper bits on byte 0 must be rejected */
    {
        uint8_t bad_top[4];
        memcpy(bad_top, frame, sizeof(bad_top));
        bad_top[0] |= 0x08U;
        TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_PEC, kr_adi_verify_cmd_frame(bad_top, &cmd11));
    }

    /* Every single-bit flip in the 4-byte command frame must be rejected */
    for (b = 0U; b < 32U; b++) {
        uint8_t corrupt[4];
        memcpy(corrupt, frame, sizeof(corrupt));
        corrupt[b / 8U] ^= (uint8_t)(1U << (b % 8U));
        TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_PEC, kr_adi_verify_cmd_frame(corrupt, &cmd11));
    }

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_encode_cmd(0x0800U, frame));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_encode_cmd(0x0001U, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_verify_cmd_frame(NULL, &cmd11));
}

void test_adi_pec10_write_read_and_bit_flips(void) {
    static const uint8_t zeros[6] = { 0U, 0U, 0U, 0U, 0U, 0U };
    static const uint8_t payload[6] = { 0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U };
    uint8_t wr_slot[8];
    uint8_t rd_slot[8];
    uint8_t out_reg[6];
    uint8_t ccnt_out = 0U;
    uint16_t pec_rd;
    size_t bit_pos;

    /* Golden vectors verified independently from ADBMS6830B/2950B LFSR spec */
    TEST_ASSERT_EQUAL_UINT16(0x03E3U, kr_adi_pec10(zeros, 6U, false, 0U));
    TEST_ASSERT_EQUAL_UINT16(0x036CU, kr_adi_pec10(zeros, 6U, true, 1U));
    TEST_ASSERT_EQUAL_UINT16(0U, kr_adi_pec10(NULL, 6U, false, 0U));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_encode_write_slot(zeros, wr_slot));
    TEST_ASSERT_EQUAL_UINT8(0x03U, wr_slot[6]);
    TEST_ASSERT_EQUAL_UINT8(0xE3U, wr_slot[7]);

    /* Construct valid read slot with CCNT=42 and test single/double-bit corruption */
    memcpy(rd_slot, payload, 6U);
    pec_rd = kr_adi_pec10(payload, 6U, true, 42U);
    rd_slot[6] = (uint8_t)((42U << 2U) | (((unsigned int)pec_rd >> 8U) & 0x03U));
    rd_slot[7] = (uint8_t)(pec_rd & 0xFFU);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_decode_read_slot(rd_slot, out_reg, NULL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_decode_read_slot(rd_slot, out_reg, &ccnt_out));
    TEST_ASSERT_EQUAL_UINT8(42U, ccnt_out);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(payload, out_reg, 6U);

    for (bit_pos = 0U; bit_pos < 64U; bit_pos++) {
        uint8_t corrupt[8];
        memcpy(corrupt, rd_slot, sizeof(corrupt));
        corrupt[bit_pos / 8U] ^= (uint8_t)(1U << (bit_pos % 8U));
        TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_PEC, kr_adi_decode_read_slot(corrupt, out_reg, &ccnt_out));
    }

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_encode_write_slot(NULL, wr_slot));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_encode_write_slot(zeros, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_decode_read_slot(NULL, out_reg, &ccnt_out));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_decode_read_slot(rd_slot, NULL, &ccnt_out));
}

void test_adi_ccnt_progression_and_chain_wire_order(void) {
    bool rst = false;
    uint8_t wr_regs[2 * 6];
    uint8_t wire_buf[4 + (2 * 8)];
    uint8_t rd_regs[2 * 6];
    uint8_t ccnts[2];
    bool pec_ok[2];
    size_t tx_len = 0U;
    uint16_t pec;

    /* 0 -> 1 -> ... -> 63 -> 1 rollover (never wraps to 0) */
    TEST_ASSERT_EQUAL_UINT8(1U, kr_adi_ccnt_next(0U));
    TEST_ASSERT_EQUAL_UINT8(63U, kr_adi_ccnt_next(62U));
    TEST_ASSERT_EQUAL_UINT8(1U, kr_adi_ccnt_next(63U));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_ccnt_verify(5U, 5U, NULL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_ccnt_verify(5U, 5U, &rst));
    TEST_ASSERT_FALSE(rst);
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_CCNT, kr_adi_ccnt_verify(5U, 0U, &rst));
    TEST_ASSERT_TRUE(rst);
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_CCNT, kr_adi_ccnt_verify(5U, 4U, &rst));
    TEST_ASSERT_FALSE(rst);

    /* Port A Write: farthest (dev 1) first, closest (dev 0) second */
    memset(&wr_regs[0], 0xAA, 6U);
    memset(&wr_regs[6], 0xBB, 6U);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_build_chain_write_frame(
        0x0001U, wr_regs, 2U, KR_ISOSPI_DIR_PORT_A, wire_buf, sizeof(wire_buf), NULL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_build_chain_write_frame(
        0x0001U, wr_regs, 2U, KR_ISOSPI_DIR_PORT_A, wire_buf, sizeof(wire_buf), &tx_len));
    TEST_ASSERT_EQUAL_UINT32(20U, (uint32_t)tx_len);
    TEST_ASSERT_EQUAL_UINT8(0xBBU, wire_buf[4]);  /* dev 1 first */
    TEST_ASSERT_EQUAL_UINT8(0xAAU, wire_buf[12]); /* dev 0 second */

    /* Port B Read response: dev 1 closest -> slot 0, dev 0 farthest -> slot 1 */
    pec = kr_adi_pec10(&wire_buf[4], 6U, true, 7U);
    wire_buf[10] = (uint8_t)((7U << 2U) | (((unsigned int)pec >> 8U) & 0x03U));
    wire_buf[11] = (uint8_t)((unsigned int)pec & 0xFFU);
    pec = kr_adi_pec10(&wire_buf[12], 6U, true, 8U);
    wire_buf[18] = (uint8_t)((8U << 2U) | (((unsigned int)pec >> 8U) & 0x03U));
    wire_buf[19] = (uint8_t)((unsigned int)pec & 0xFFU);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_parse_chain_read_frame(
        wire_buf, sizeof(wire_buf), 2U, KR_ISOSPI_DIR_PORT_B, rd_regs, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_parse_chain_read_frame(
        wire_buf, sizeof(wire_buf), 2U, KR_ISOSPI_DIR_PORT_B, rd_regs, ccnts, pec_ok));
    /* Corrupt one slot with pec_ok == NULL vs non-NULL */
    wire_buf[19] ^= 0x01U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_PEC, kr_adi_parse_chain_read_frame(
        wire_buf, sizeof(wire_buf), 2U, KR_ISOSPI_DIR_PORT_B, rd_regs, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_COMM_PEC, kr_adi_parse_chain_read_frame(
        wire_buf, sizeof(wire_buf), 2U, KR_ISOSPI_DIR_PORT_B, rd_regs, ccnts, pec_ok));
    TEST_ASSERT_FALSE(pec_ok[0]);
    TEST_ASSERT_TRUE(pec_ok[1]);
    wire_buf[19] ^= 0x01U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_parse_chain_read_frame(
        wire_buf, sizeof(wire_buf), 2U, KR_ISOSPI_DIR_PORT_B, rd_regs, ccnts, pec_ok));

    /* Bounds & null args */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_build_chain_write_frame(
        0x0001U, NULL, 2U, KR_ISOSPI_DIR_PORT_A, wire_buf, sizeof(wire_buf), &tx_len));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_build_chain_write_frame(
        0x0001U, wr_regs, 2U, KR_ISOSPI_DIR_PORT_A, NULL, sizeof(wire_buf), &tx_len));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_build_chain_write_frame(
        0x0001U, wr_regs, 13U, KR_ISOSPI_DIR_PORT_A, wire_buf, sizeof(wire_buf), &tx_len));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_build_chain_write_frame(
        0x0001U, wr_regs, 2U, (kr_isospi_dir_t)9U, wire_buf, sizeof(wire_buf), &tx_len));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_parse_chain_read_frame(
        NULL, sizeof(wire_buf), 2U, KR_ISOSPI_DIR_PORT_A, rd_regs, ccnts, pec_ok));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_parse_chain_read_frame(
        wire_buf, sizeof(wire_buf), 2U, KR_ISOSPI_DIR_PORT_A, NULL, ccnts, pec_ok));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_parse_chain_read_frame(
        wire_buf, sizeof(wire_buf), 13U, KR_ISOSPI_DIR_PORT_A, rd_regs, ccnts, pec_ok));
    TEST_ASSERT_EQUAL_UINT8(0xAAU, rd_regs[0]);
    TEST_ASSERT_EQUAL_UINT8(0xBBU, rd_regs[6]);
    TEST_ASSERT_EQUAL_UINT8(8U, ccnts[0]);
    TEST_ASSERT_EQUAL_UINT8(7U, ccnts[1]);
    TEST_ASSERT_TRUE(pec_ok[0] && pec_ok[1]);

    /* Bounds & device capability checks */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_build_chain_write_frame(
        0x0001U, wr_regs, 0U, KR_ISOSPI_DIR_PORT_A, wire_buf, sizeof(wire_buf), &tx_len));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_build_chain_write_frame(
        0x0800U, wr_regs, 1U, KR_ISOSPI_DIR_PORT_A, wire_buf, sizeof(wire_buf), &tx_len));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_build_chain_write_frame(
        0x0001U, wr_regs, 2U, KR_ISOSPI_DIR_PORT_A, wire_buf, 10U, &tx_len));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_parse_chain_read_frame(
        wire_buf, 10U, 2U, KR_ISOSPI_DIR_PORT_A, rd_regs, ccnts, pec_ok));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_parse_chain_read_frame(
        wire_buf, sizeof(wire_buf), 2U, (kr_isospi_dir_t)99U, rd_regs, ccnts, pec_ok));

    {
        kr_adi_dev_caps_t caps;
        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_get_device_caps(KR_ADI_DEV_ADBMS6830B, NULL));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_get_device_caps(KR_ADI_DEV_ADBMS6830B, &caps));
        TEST_ASSERT_TRUE(caps.production_supported);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_get_device_caps(KR_ADI_DEV_ADBMS2950B_CANDIDATE, &caps));
        TEST_ASSERT_TRUE(caps.raw_only_preliminary);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_get_device_caps(KR_ADI_DEV_ADBMS2950_UNRESOLVED, &caps));
        TEST_ASSERT_FALSE(caps.production_supported);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_get_device_caps(KR_ADI_DEV_ADBMS6822, &caps));
        TEST_ASSERT_TRUE(caps.supports_reversible_isospi);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_get_device_caps(KR_ADI_DEV_ADBMS6821_UNSUPPORTED, &caps));
        TEST_ASSERT_FALSE(caps.supports_reversible_isospi);
        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_adi_get_device_caps(KR_ADI_DEV_NONE, &caps));
    }
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_adi_pec15_golden_vectors_and_corruption);
    RUN_TEST(test_adi_pec10_write_read_and_bit_flips);
    RUN_TEST(test_adi_ccnt_progression_and_chain_wire_order);
    return UNITY_END();
}
