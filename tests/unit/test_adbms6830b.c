// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_adbms6830b.c
 * @brief Unity tests for ADBMS6830B conversions, registers, balancing gate, open-wire & mapping.
 */

#include "unity.h"
#include "kr_adbms6830b.h"

#include <string.h>

void setUp(void) {
}

void tearDown(void) {
}

void test_6830b_commands_and_exact_integer_scaling(void) {
    uint16_t cmd = 0U;
    int32_t uv = 0L;
    int32_t cdegc = 0L;

    TEST_ASSERT_EQUAL_UINT16(0x0260U, kr_6830b_cmd_adcv(false, false, false, false, 0U));
    TEST_ASSERT_EQUAL_UINT16(0x03F7U, kr_6830b_cmd_adcv(true, true, true, true, 3U));
    TEST_ASSERT_EQUAL_UINT16(0x01FAU, kr_6830b_cmd_adsv(true, true, 2U));
    TEST_ASSERT_EQUAL_UINT16(0x05D2U, kr_6830b_cmd_adax(true, true, 0x12U));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_get_rdcv_cmd(4U, &cmd));
    TEST_ASSERT_EQUAL_UINT16(KR_6830B_CMD_RDCVE, cmd);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_get_rdsv_cmd(5U, &cmd));
    TEST_ASSERT_EQUAL_UINT16(KR_6830B_CMD_RDSVF, cmd);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_get_rdaux_cmd(3U, &cmd));
    TEST_ASSERT_EQUAL_UINT16(KR_6830B_CMD_RDAUXD, cmd);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_6830b_get_rdcv_cmd(6U, &cmd));

    /* Exact voltage & die temperature scaling + 0x8000 / 0x7FFF sentinel rejection */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_raw_to_cell_uv(0, &uv));
    TEST_ASSERT_EQUAL_INT32(1500000L, uv);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_raw_to_cell_uv(14000, &uv));
    TEST_ASSERT_EQUAL_INT32(3600000L, uv);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_raw_to_cell_uv(18000, &uv));
    TEST_ASSERT_EQUAL_INT32(4200000L, uv);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA,
                          kr_6830b_raw_to_cell_uv(KR_6830B_RAW_INVALID_SENTINEL, &uv));

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA,
                          kr_6830b_raw_to_aux_uv(KR_6830B_RAW_POR_SENTINEL, true, &uv));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_raw_to_aux_uv(KR_6830B_RAW_POR_SENTINEL, false, &uv));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_raw_to_vpv_uv(0, &uv));
    TEST_ASSERT_EQUAL_INT32(37500000L, uv);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA,
                          kr_6830b_raw_to_vpv_uv(KR_6830B_RAW_INVALID_SENTINEL, &uv));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_raw_to_itmp_cdegc(5000, &cdegc));
    TEST_ASSERT_EQUAL_INT32(2700L, cdegc); /* 27.00 degC */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA,
                          kr_6830b_raw_to_itmp_cdegc(KR_6830B_RAW_POR_SENTINEL, &cdegc));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA,
                          kr_6830b_raw_to_itmp_cdegc(KR_6830B_RAW_INVALID_SENTINEL, &cdegc));
}

void test_6830b_registers_balancing_inhibit_and_decoders(void) {
    kr_6830b_cfga_t ca_in;
    kr_6830b_cfga_t ca_out;
    kr_6830b_cfgb_t cb_in;
    kr_6830b_cfgb_t cb_out;
    uint8_t raw6[6];
    uint8_t rb6[6];
    uint8_t mask6[6] = { 0x87U, 0xFFU, 0xF8U, 0xFFU, 0x03U, 0x07U };
    int32_t grp_uv[3];
    kr_meas_status_t grp_st[3];
    kr_6830b_statc_t sc;
    uint8_t sid[6] = { 0x10U, (0x03U << 1U), 0xA5U, 0x01U, 0x02U, 0x03U };
    uint8_t code = 0U;
    bool is_6830b = false;

    memset(&ca_in, 0, sizeof(ca_in));
    ca_in.refon = true;
    ca_in.cth = 5U;
    ca_in.soakon = true;
    ca_in.owrng = true;
    ca_in.owa = 6U;
    ca_in.gpo_mask = 0x02AAU;
    ca_in.fc = 3U;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_encode_cfga(&ca_in, raw6));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_decode_cfga(raw6, &ca_out));
    TEST_ASSERT_TRUE(ca_out.refon);
    TEST_ASSERT_EQUAL_UINT8(5U, ca_out.cth);
    TEST_ASSERT_EQUAL_UINT16(0x02AAU, ca_out.gpo_mask);
    TEST_ASSERT_EQUAL_UINT8(6U, ca_out.owa);
    TEST_ASSERT_EQUAL_UINT8(3U, ca_out.fc);

    /* Readback verification with volatile status bits masked vs mismatch */
    memcpy(rb6, raw6, 6U);
    rb6[5] |= 0x38U; /* Set SNAP_ST/MUTE_ST/COMM_BK readback bits */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_verify_cfg_readback(raw6, rb6, mask6));
    rb6[3] ^= 0x01U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_6830b_verify_cfg_readback(raw6, rb6, mask6));

    /* CFGB + strict balancing inhibition */
    memset(&cb_in, 0, sizeof(cb_in));
    cb_in.vuv_raw = 0x0682U;
    cb_in.vov_raw = 0x0F40U;
    cb_in.dtmen = true;
    cb_in.dcto = 12U;
    cb_in.dcc_mask = 0x0001U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_6830b_encode_cfgb(&cb_in, raw6));

    cb_in.dcc_mask = 0U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_encode_cfgb(&cb_in, raw6));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_decode_cfgb(raw6, &cb_out));
    TEST_ASSERT_EQUAL_UINT16(0x0682U, cb_out.vuv_raw);
    TEST_ASSERT_EQUAL_UINT16(0x0F40U, cb_out.vov_raw);
    TEST_ASSERT_EQUAL_UINT16(0U, cb_out.dcc_mask);

    /* Group 5 (RDCVF) has cell 16 in bytes 0..1 and masked padding in bytes 2..5 */
    kr_adi_pack_u16_le(14000U, &raw6[0]);
    memset(&raw6[2], 0xFF, 4U);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_decode_cell_group(5U, raw6, grp_uv, grp_st));
    TEST_ASSERT_EQUAL_INT32(3600000L, grp_uv[0]);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, grp_st[0]);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_MASKED, grp_st[1]);
    TEST_ASSERT_EQUAL_INT(KR_MEAS_MASKED, grp_st[2]);

    /* RDSTATC + RDSID */
    memset(raw6, 0, sizeof(raw6));
    raw6[0] = 0x05U;
    raw6[4] = 0x88U;
    raw6[5] = 0x11U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_decode_statc(raw6, &sc));
    TEST_ASSERT_EQUAL_UINT16(0x0005U, sc.cs_flt_mask);
    TEST_ASSERT_TRUE(sc.va_ov && sc.ced && sc.spiflt && sc.oscchk);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_decode_sid(sid, &code, &is_6830b));
    TEST_ASSERT_EQUAL_UINT8(0x03U, code);
    TEST_ASSERT_TRUE(is_6830b);
}

void test_6830b_open_wire_and_non_contiguous_asymmetric_mapping(void) {
    bool ow = false;
    kr_6830b_chan_map_t map;
    int32_t dev_uv[KR_6830B_CELL_CHANNELS];
    kr_meas_status_t dev_st[KR_6830B_CELL_CHANNELS];
    int32_t pack_uv[KR_PACK_SERIES_GROUPS];
    kr_meas_status_t pack_st[KR_PACK_SERIES_GROUPS];
    uint8_t ch;

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_eval_open_wire(3600000L, 3590000L, 100000L, &ow));
    TEST_ASSERT_FALSE(ow);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_eval_open_wire(3600000L, 1800000L, 100000L, &ow));
    TEST_ASSERT_TRUE(ow);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_6830b_eval_open_wire(0L, 0L, 0L, &ow));

    /* Non-contiguous asymmetric map: skip ch 5 and map reverse/sparse SGs 12, 50, 129 */
    memset(&map, 0, sizeof(map));
    for (ch = 0U; ch < KR_6830B_CELL_CHANNELS; ch++) {
        map.local_to_pack_sg[ch] = -1;
        dev_uv[ch] = INT32_C(3600000) + ((int32_t)ch * INT32_C(1000));
        dev_st[ch] = KR_MEAS_VALID;
    }
    map.active_mask = (uint16_t)((1U << 0U) | (1U << 6U) | (1U << 15U));
    map.local_to_pack_sg[0] = 129;
    map.local_to_pack_sg[6] = 50;
    map.local_to_pack_sg[15] = 12;

    for (uint16_t i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        pack_uv[i] = 0L;
        pack_st[i] = KR_MEAS_MASKED;
    }
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_6830b_map_channels(
        &map, dev_uv, dev_st, pack_uv, pack_st, KR_PACK_SERIES_GROUPS));
    TEST_ASSERT_EQUAL_INT32(3600000L, pack_uv[129]);
    TEST_ASSERT_EQUAL_INT32(3606000L, pack_uv[50]);
    TEST_ASSERT_EQUAL_INT32(3615000L, pack_uv[12]);

    /* Reject duplicate SG or masked channel having >= 0 SG */
    map.local_to_pack_sg[15] = 50;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG,
                          kr_6830b_validate_chan_map(&map, KR_PACK_SERIES_GROUPS));
    map.local_to_pack_sg[15] = 12;
    map.local_to_pack_sg[1] = 0; /* Bit 1 inactive but SG != -1 */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG,
                          kr_6830b_validate_chan_map(&map, KR_PACK_SERIES_GROUPS));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_6830b_commands_and_exact_integer_scaling);
    RUN_TEST(test_6830b_registers_balancing_inhibit_and_decoders);
    RUN_TEST(test_6830b_open_wire_and_non_contiguous_asymmetric_mapping);
    return UNITY_END();
}
