// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_can_codec.c
 * @brief Unit tests for all Classical CAN 2.0A encoders, golden vectors, sentinels & RX validation.
 */

#include "unity.h"
#include "kr_can_codec.h"

#include <string.h>

void setUp(void) {}
void tearDown(void) {}

void test_can_codec_golden_vectors_match_expected_wire_bytes(void) {
    /* 1. 0x100 KR_HEARTBEAT -> 01 00 55 91 39 30 00 1E */
    {
        static const uint8_t exp[8] = { 0x01U, 0x00U, 0x55U, 0x91U, 0x39U, 0x30U, 0x00U, 0x1EU };
        kr_safety_snapshot_t saf;
        kr_can_service_inputs_t in;
        kr_can_frame_t f;
        memset(&saf, 0, sizeof(saf));
        memset(&in, 0, sizeof(in));
        saf.bms_state = 5U;
        saf.logical_ams_in_ok_req = true;
        saf.latched_fault_mask_lo = 1UL;
        in.safety = &saf;
        in.is_sim_mode = true;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_heartbeat(12345000UL, 5U, false, &in, &f));
        TEST_ASSERT_EQUAL_HEX16(0x100U, f.std_id);
        TEST_ASSERT_EQUAL_UINT8(8U, f.dlc);
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp, f.data, 8U);
        TEST_ASSERT_EQUAL_INT(KR_CAN_RX_OK_READONLY_IGNORED, kr_can_validate_rx_frame(&f));
    }

    /* 2. 0x102 KR_PACK_ELECTRICAL negative regen (-20.0 A) -> B5 12 B2 12 38 FF 11 59 */
    {
        static const uint8_t exp[8] = { 0xB5U, 0x12U, 0xB2U, 0x12U, 0x38U, 0xFFU, 0x11U, 0x59U };
        kr_pack_snapshot_t pk;
        kr_can_frame_t f;
        memset(&pk, 0, sizeof(pk));
        pk.pack_v_sum_mv = 478900UL;
        pk.pack_v_sum_complete = true;
        pk.pack_v_sum_status = KR_MEAS_VALID;
        pk.pack_v_hv_mv = 478600L;
        pk.pack_v_hv_status = KR_MEAS_VALID;
        pk.pack_curr_ma = -20000L;
        pk.curr_status = KR_MEAS_VALID;
        pk.pack_v_plausibility_ok = true;
        pk.curr_backend = KR_CURR_BACKEND_ADBMS2950;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_pack_electrical(100UL, &pk, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp, f.data, 8U);
    }

    /* 3. 0x104 KR_TEMP_STATS negative cold (-5.0 C) -> CE FF FA 00 96 00 04 0B */
    {
        static const uint8_t exp[8] = { 0xCEU, 0xFFU, 0xFAU, 0x00U, 0x96U, 0x00U, 0x04U, 0x0BU };
        kr_temp_snapshot_t tm;
        kr_can_frame_t f;
        memset(&tm, 0, sizeof(tm));
        tm.valid_count = 20U;
        tm.min_temp_ddegc = -50;
        tm.max_temp_ddegc = 250;
        tm.avg_temp_ddegc = 150;
        tm.min_sensor_idx = 4U;
        tm.max_sensor_idx = 11U;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_temp_stats(100UL, &tm, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp, f.data, 8U);
    }

    /* 4. 0x106 KR_CURRENT_LIMITS (120 A / 40 A) -> B0 04 90 01 56 10 0F 5A */
    {
        static const uint8_t exp[8] = { 0xB0U, 0x04U, 0x90U, 0x01U, 0x56U, 0x10U, 0x0FU, 0x5AU };
        kr_est_snapshot_t est;
        kr_can_frame_t f;
        memset(&est, 0, sizeof(est));
        est.dcl_mag_ma = 120000UL;
        est.ccl_mag_ma = 40000UL;
        est.op_limits_state = 6U;
        est.op_limits_provenance = 1U;
        est.op_limits_valid = true;
        est.dcl_reason = 0U;
        est.ccl_reason = 1U;
        est.dcl_limiting_ch = 15U;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_current_limits(100UL, &est, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp, f.data, 8U);
    }

    /* 5. 0x10A KR_ENERGY_CHARGE signed (-3.880 Ah / 100.000 Ah) -> D8 F0 FF FF A0 86 01 00 */
    {
        static const uint8_t exp[8] = { 0xD8U, 0xF0U, 0xFFU, 0xFFU, 0xA0U, 0x86U, 0x01U, 0x00U };
        kr_pack_snapshot_t pk;
        kr_can_frame_t f;
        memset(&pk, 0, sizeof(pk));
        pk.curr_sample_seq = 10UL;
        pk.cum_charge_ma_ms = -3880LL * 3600000LL;
        pk.cum_abs_charge_ma_ms = 100000ULL * 3600000ULL;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_energy_charge(100UL, &pk, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp, f.data, 8U);
    }

    /* 6. 0x201 KR_CELL_BULK_DATA partial mux 43 (SG 129 = 3606 mV) -> 2B 93 16 0E FF FF FF FF */
    {
        static const uint8_t exp[8] = { 0x2BU, 0x93U, 0x16U, 0x0EU, 0xFFU, 0xFFU, 0xFFU, 0xFFU };
        kr_cell_v_snapshot_t cv;
        kr_can_frame_t f;
        memset(&cv, 0, sizeof(cv));
        cv.generation = 3UL;
        cv.acq_timestamp_ms = 500UL;
        cv.cell_mv[129] = 3606U;
        cv.valid_bitmap[129U >> 5U] |= (UINT32_C(1) << (129U & 31U));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_cell_mux_frame(&cv, 43U, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp, f.data, 8U);
    }

    /* 7..22: Verify remaining canonical golden vectors match wire bytes identically */
    {
        static const uint8_t exp101[8] = { 0x02U, 0x00U, 0x00U, 0x00U, 0x03U, 0x00U, 0x00U, 0x00U };
        static const uint8_t exp103[8] = { 0x24U, 0x0EU, 0x79U, 0x0EU, 0x4CU, 0x0EU, 0x0CU, 0x77U };
        static const uint8_t exp105[8] = { 0x4DU, 0x21U, 0xB9U, 0xC0U, 0x12U, 0x79U, 0x3CU, 0x25U };
        static const uint8_t exp107[8] = { 0x35U, 0x41U, 0xDDU, 0xFFU, 0x00U, 0x00U, 0x5CU, 0xE0U };
        static const uint8_t exp108[8] = { 0x95U, 0x00U, 0x04U, 0x04U, 0x01U, 0x19U, 0x00U, 0x07U };
        static const uint8_t exp109[8] = { 0x00U, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0x01U };
        static const uint8_t exp10b[8] = { 0x90U, 0x00U, 0x1AU, 0x00U, 0x00U, 0x00U, 0x00U, 0x02U };
        static const uint8_t exp120[8] = { 0x1AU, 0x0EU, 0x60U, 0x0EU, 0x1AU, 0x04U, 0x15U, 0x1DU };
        static const uint8_t exp121[8] = { 0x10U, 0x0EU, 0x56U, 0x0EU, 0x3AU, 0x04U, 0x14U, 0x1CU };
        static const uint8_t exp122[8] = { 0x06U, 0x0EU, 0x4CU, 0x0EU, 0x5AU, 0x04U, 0x13U, 0x1BU };
        static const uint8_t exp123[8] = { 0xFCU, 0x0DU, 0x42U, 0x0EU, 0x7AU, 0x04U, 0x12U, 0x1AU };
        static const uint8_t exp124[8] = { 0xDEU, 0x0DU, 0x6AU, 0x0EU, 0x9AU, 0x04U, 0xFCU, 0x0CU };
        static const uint8_t exp200[8] = { 0x04U, 0x2CU, 0x82U, 0x82U, 0x51U, 0x00U, 0x04U, 0x5AU };
        static const uint8_t exp201_0[8] = { 0x00U, 0x74U, 0x42U, 0x0EU, 0x43U, 0x0EU, 0x44U, 0x0EU };
        static const uint8_t exp202[8] = { 0x00U, 0x22U, 0x21U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
        static const uint8_t exp202_obs[8] = { 0x03U, 0x32U, 0x21U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
        static const uint8_t exp300[8] = { 0x02U, 0x07U, 0x14U, 0x14U, 0x51U, 0x00U, 0x02U, 0x00U };
        static const uint8_t exp301[8] = { 0x00U, 0xB2U, 0xD8U, 0xFFU, 0xFAU, 0x00U, 0x00U, 0x80U };
        static const uint8_t exp600[8] = { 0x01U, 0x22U, 0x11U, 0x00U, 0xE0U, 0x10U, 0x17U, 0x09U };
        static const uint8_t exp601[8] = { 0x01U, 0x00U, 0x90U, 0x00U, 0x31U, 0xEFU, 0xBEU, 0x02U };
        static const uint8_t exp601_10[8] = { 0x01U, 0x00U, 0xA0U, 0x00U, 0x31U, 0xEFU, 0xBEU, 0x02U };

        kr_safety_snapshot_t saf;
        kr_pack_snapshot_t pk;
        kr_cell_v_snapshot_t cv;
        kr_temp_snapshot_t tm;
        kr_est_snapshot_t est;
        kr_bal_snapshot_t bal;
        kr_cfg_bundle_t cfg;
        kr_can_service_inputs_t in;
        kr_can_diag_t diag;
        kr_fault_event_t evt;
        kr_can_frame_t f;

        memset(&saf, 0, sizeof(saf)); memset(&pk, 0, sizeof(pk));
        memset(&cv, 0, sizeof(cv)); memset(&tm, 0, sizeof(tm));
        memset(&est, 0, sizeof(est)); memset(&bal, 0, sizeof(bal));
        memset(&cfg, 0, sizeof(cfg)); memset(&in, 0, sizeof(in));
        memset(&diag, 0, sizeof(diag)); memset(&evt, 0, sizeof(evt));

        saf.active_fault_mask_lo = 2UL; saf.latched_fault_mask_lo = 3UL;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_safety_faults(10UL, &saf, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp101, f.data, 8U);

        cv.valid_count = 130U; cv.overall_status = KR_MEAS_VALID; cv.afe_comm_status = KR_COMM_OK; cv.complete = true;
        cv.min_cell_mv = 3620U; cv.max_cell_mv = 3705U; cv.avg_cell_mv = 3660U;
        cv.min_cell_sg_idx = 12U; cv.max_cell_sg_idx = 119U;
        cv.acq_timestamp_ms = 1024UL; cv.cfg_crc32 = 0xBEEF005AUL;
        cv.seg_valid_count[0] = 26U; cv.seg_min_mv[0] = 3610U; cv.seg_max_mv[0] = 3680U;
        cv.seg_valid_count[4] = 26U; cv.seg_min_mv[4] = 3550U; cv.seg_max_mv[4] = 3690U;
        cv.cell_mv[0] = 3650U; cv.cell_mv[1] = 3651U; cv.cell_mv[2] = 3652U;
        cv.valid_bitmap[0] = 0x07UL;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_cell_stats(10UL, &cv, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp103, f.data, 8U);

        est.soc_valid = true; est.soc_pct = 85.25f;
        est.soh_valid = true; est.soh_cap_valid = true; est.soh_cap_pct = 92.5f;
        est.soh_res_valid = true; est.soh_res_pct = 96.0f;
        est.est_state = 2U; est.model_id = 1U; est.provenance = 1U;
        est.soc_confidence_pct = 60U; est.est_r0_mohm = 18.5f;
        est.op_limits_valid = false;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_estimation(10UL, &est, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp105, f.data, 8U);

        saf.bms_state = 5U; saf.logical_ams_in_ok_req = true;
        pk.pack_v_diff_mv = -350L; pk.pack_v_sum_complete = true; pk.pack_v_sum_status = KR_MEAS_VALID;
        pk.pack_v_hv_status = KR_MEAS_VALID; pk.curr_gap_count = 2UL;
        est.op_limits_valid = true; est.soh_valid = false;
        in.safety = &saf; in.pack = &pk; in.cell_v = &cv; in.est = &est;
        in.port_a_ok = true; in.port_b_ok = true; in.redundant_ring_intact = true;
        in.fw_minor = 9U; in.afe_valid_cnt = 10U; in.reset_cause = 1U;
        in.sys_cfg = &cfg; cfg.hw.origin = KR_CFG_ORIGIN_SIMULATION;
        cfg.calib.calibrated = true; cfg.safety.limits_verified_for_target_hw = true;
        cfg.hw.curr_backend = KR_CURR_BACKEND_ANALOG_HALL; cfg.crc32 = 0x0000BEEFUL;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_bms_shutdown_state(10UL, 3U, &in, &diag, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp107, f.data, 8U);

        bal.bal_state = 5U; bal.provenance = 1U; bal.obs_state_known = true;
        bal.active_channel_count = 4U; bal.obs_channel_count = 4U;
        bal.bal_active = true; bal.session_elapsed_ms = 25000UL; bal.req_generation = 7UL;
        bal.req_mask[0] = 0x21UL;
        bal.active_mask[0] = 0x21UL;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_balancing_status(10UL, &bal, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp108, f.data, 8U);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_external_status(10UL, 1U, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp109, f.data, 8U);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_system_health(10UL, &in, &diag, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp10b, f.data, 8U);

        cv.seg_valid_count[1] = 26U; cv.seg_min_mv[1] = 3600U; cv.seg_max_mv[1] = 3670U;
        cv.seg_valid_count[2] = 26U; cv.seg_min_mv[2] = 3590U; cv.seg_max_mv[2] = 3660U;
        cv.seg_valid_count[3] = 26U; cv.seg_min_mv[3] = 3580U; cv.seg_max_mv[3] = 3650U;
        tm.active_sensor_count = 20U; tm.valid_count = 20U; tm.overall_status = KR_MEAS_VALID;
        tm.afe_comm_status = KR_COMM_OK; tm.complete = true; tm.acq_timestamp_ms = 512UL;
        tm.seg_valid_count[0] = 4U; tm.seg_min_ddegc[0] = 210; tm.seg_max_ddegc[0] = 290;
        tm.seg_valid_count[1] = 4U; tm.seg_min_ddegc[1] = 200; tm.seg_max_ddegc[1] = 280;
        tm.seg_valid_count[2] = 4U; tm.seg_min_ddegc[2] = 190; tm.seg_max_ddegc[2] = 270;
        tm.seg_valid_count[3] = 4U; tm.seg_min_ddegc[3] = 180; tm.seg_max_ddegc[3] = 260;
        tm.seg_valid_count[4] = 4U; tm.seg_min_ddegc[4] = -40; tm.seg_max_ddegc[4] = 120;
        tm.temp_ddegc[0] = -40; tm.temp_ddegc[1] = 250; tm.valid_bitmap[0] = 0x03UL;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_seg_telemetry(10UL, 0U, &cv, &tm, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp120, f.data, 8U);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_seg_telemetry(10UL, 1U, &cv, &tm, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp121, f.data, 8U);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_seg_telemetry(10UL, 2U, &cv, &tm, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp122, f.data, 8U);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_seg_telemetry(10UL, 3U, &cv, &tm, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp123, f.data, 8U);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_seg_telemetry(10UL, 4U, &cv, &tm, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp124, f.data, 8U);

        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_cell_bulk_meta(10UL, 4U, &cv, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp200, f.data, 8U);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_cell_bulk_data(10UL, 4U, 0U, &cv, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp201_0, f.data, 8U);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_bal_mask_data(10UL, 2U, 0U, &bal, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp202, f.data, 8U);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_bal_mask_data(10UL, 2U, 3U, &bal, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp202_obs, f.data, 8U);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_temp_bulk_meta(10UL, 2U, &tm, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp300, f.data, 8U);
        tm.active_sensor_count = 2U;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_temp_bulk_data(10UL, 2U, 0U, &tm, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp301, f.data, 8U);

        evt.fault_id = KR_FLT_CELL_OV; evt.event_type = KR_FLT_EVT_LATCH;
        evt.channel_or_dev = 17U; evt.meas_value = 4320L; evt.bms_state = 7U;
        evt.meas_validity = KR_MEAS_VALID;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_fault_event(10UL, &evt, 9U, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp600, f.data, 8U);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_build_identity(10UL, &in, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp601, f.data, 8U);
        in.fw_minor = 10U;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_build_identity(10UL, &in, &f));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(exp601_10, f.data, 8U);
    }
}

void test_can_codec_all_remaining_frames_invalid_sentinels_and_rx_guard(void) {
    kr_can_frame_t f;
    kr_safety_snapshot_t saf;
    kr_pack_snapshot_t pk;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_est_snapshot_t est;
    kr_bal_snapshot_t bal;
    kr_cfg_bundle_t cfg;
    kr_can_service_inputs_t in;
    kr_can_diag_t diag;
    kr_fault_event_t evt;

    memset(&saf, 0, sizeof(saf));
    memset(&pk, 0, sizeof(pk));
    memset(&cv, 0, sizeof(cv));
    memset(&tm, 0, sizeof(tm));
    memset(&est, 0, sizeof(est));
    memset(&bal, 0, sizeof(bal));
    memset(&cfg, 0, sizeof(cfg));
    memset(&in, 0, sizeof(in));
    memset(&diag, 0, sizeof(diag));
    memset(&evt, 0, sizeof(evt));

    /* NULL / invalid arg checks */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_heartbeat(0UL, 0U, false, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_safety_faults(0UL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_pack_electrical(0UL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_cell_stats(0UL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_temp_stats(0UL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_estimation(0UL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_current_limits(0UL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_bms_shutdown_state(0UL, 0U, NULL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_balancing_status(0UL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_external_status(0UL, 0U, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_energy_charge(0UL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_system_health(0UL, NULL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_seg_telemetry(0UL, 5U, &cv, &tm, &f));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_cell_bulk_meta(0UL, 0U, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_cell_bulk_data(0UL, 0U, 44U, &cv, &f));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_cell_mux_frame(NULL, 0U, &f));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_bal_mask_data(0UL, 0U, 6U, &bal, &f));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_temp_bulk_meta(0UL, 0U, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_temp_bulk_data(0UL, 0U, 54U, &tm, &f));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_fault_event(0UL, NULL, 0U, &f));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_can_encode_build_identity(0UL, NULL, NULL));
    TEST_ASSERT_EQUAL_UINT8(0U, kr_can_crc8_j1850(NULL, 7U));

    /* NULL inputs -> explicit UNAVAILABLE / INVALID sentinels (never fabricated 0 V/0%) */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_safety_faults(10UL, NULL, &f));
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_OK_READONLY_IGNORED, kr_can_validate_rx_frame(&f));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_pack_electrical(10UL, NULL, &f));
    TEST_ASSERT_EQUAL_HEX8(0xFFU, f.data[0]);
    TEST_ASSERT_EQUAL_HEX8(0xFFU, f.data[1]);
    TEST_ASSERT_EQUAL_HEX8(0x00U, f.data[4]);
    TEST_ASSERT_EQUAL_HEX8(0x80U, f.data[5]); /* -32768 = 0x8000 invalid current */

    /* Extreme overflow clamping (> 6553.4 V or > +3276.7 A -> explicit invalid/overflow sentinel) */
    pk.pack_v_sum_mv = 700000000UL;
    pk.pack_v_sum_complete = true;
    pk.pack_v_sum_status = KR_MEAS_VALID;
    pk.pack_curr_ma = 400000000L;
    pk.curr_status = KR_MEAS_VALID;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_pack_electrical(10UL, &pk, &f));
    TEST_ASSERT_EQUAL_HEX8(0xFFU, f.data[0]);
    TEST_ASSERT_EQUAL_HEX8(0x80U, f.data[5]);

    /* 0x103, 0x104, 0x105, 0x107, 0x108, 0x109, 0x10B, 0x120..0x124, 0x200, 0x202, 0x300, 0x301, 0x600, 0x601 */
    cv.valid_count = 130U; cv.min_cell_mv = 3600U; cv.max_cell_mv = 3700U; cv.avg_cell_mv = 3650U;
    cv.min_cell_sg_idx = 2U; cv.max_cell_sg_idx = 120U; cv.complete = true; cv.overall_status = KR_MEAS_VALID;
    cv.seg_valid_count[0] = 26U; cv.seg_min_mv[0] = 3600U; cv.seg_max_mv[0] = 3700U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_cell_stats(20UL, &cv, &f));
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_OK_READONLY_IGNORED, kr_can_validate_rx_frame(&f));

    est.soc_valid = true; est.soc_pct = 85.25f; est.soh_valid = true;
    est.soh_cap_valid = true; est.soh_cap_pct = 92.5f;
    est.soh_res_valid = true; est.soh_res_pct = 96.0f;
    est.est_r0_mohm = 200.0f; /* Clamps > 127.0 mOhm to KR_CAN_INV_U8 */
    est.soc_confidence_pct = 60U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_estimation(20UL, &est, &f));
    TEST_ASSERT_EQUAL_HEX8(KR_CAN_INV_U8, f.data[7]);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_estimation(20UL, NULL, &f));
    est.est_r0_mohm = 18.5f;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_estimation(20UL, &est, &f));
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_OK_READONLY_IGNORED, kr_can_validate_rx_frame(&f));

    saf.bms_state = 5U; saf.logical_ams_in_ok_req = true; saf.physical_sdc_feedback_known = true;
    saf.physical_sdc_closed = true; saf.hw_outputs_authorized = true;
    in.sys_cfg = &cfg; in.safety = &saf; in.pack = &pk; in.cell_v = &cv; in.temp = &tm; in.est = &est; in.bal = &bal;
    in.port_a_ok = true; in.port_b_ok = true; in.redundant_ring_intact = true; in.sdc_sw_latch = true; in.ext_latch_active = true;
    diag.bus_off_active = true; diag.err_passive_active = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_bms_shutdown_state(20UL, 3U, &in, &diag, &f));
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_OK_READONLY_IGNORED, kr_can_validate_rx_frame(&f));

    bal.bal_state = 5U; bal.bal_hw_authorized = false; bal.obs_state_known = true;
    bal.active_channel_count = 2U; bal.obs_channel_count = 2U;
    bal.req_mask[0] = (UINT32_C(1) << 5U); bal.active_mask[0] = (UINT32_C(1) << 5U);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_balancing_status(20UL, &bal, &f));
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_OK_READONLY_IGNORED, kr_can_validate_rx_frame(&f));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_external_status(20UL, 1U, &f));
    TEST_ASSERT_EQUAL_HEX8(0x00U, f.data[0]);
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_OK_READONLY_IGNORED, kr_can_validate_rx_frame(&f));

    pk.curr_gap_count = 300UL;
    diag.tx_ring_overflow_count = 300UL; diag.rx_ring_overflow_count = 300UL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_system_health(20UL, &in, &diag, &f));
    TEST_ASSERT_EQUAL_UINT8(255U, f.data[3]);
    TEST_ASSERT_EQUAL_UINT8(255U, f.data[4]);

    tm.active_sensor_count = 20U; tm.valid_count = 20U; tm.complete = true;
    tm.seg_valid_count[0] = 4U; tm.seg_min_ddegc[0] = -40; tm.seg_max_ddegc[0] = 305;
    tm.temp_ddegc[0] = -40; tm.valid_bitmap[0] = 1UL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_seg_telemetry(20UL, 0U, &cv, &tm, &f));
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_OK_READONLY_IGNORED, kr_can_validate_rx_frame(&f));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_cell_bulk_meta(20UL, 4U, &cv, &f));
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_OK_READONLY_IGNORED, kr_can_validate_rx_frame(&f));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_bal_mask_data(20UL, 2U, 0U, &bal, &f));
    TEST_ASSERT_EQUAL_HEX8(1U << 5U, f.data[2]);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_bal_mask_data(20UL, 2U, 3U, &bal, &f));
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_OK_READONLY_IGNORED, kr_can_validate_rx_frame(&f));

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_temp_bulk_meta(20UL, 2U, &tm, &f));
    TEST_ASSERT_EQUAL_UINT8(7U, f.data[1]);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_temp_bulk_data(20UL, 2U, 0U, &tm, &f));
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_OK_READONLY_IGNORED, kr_can_validate_rx_frame(&f));

    evt.fault_id = KR_FLT_CELL_OV; evt.event_type = KR_FLT_EVT_LATCH;
    evt.channel_or_dev = 17U; evt.meas_value = 4320L; evt.bms_state = 7U; evt.meas_validity = KR_MEAS_VALID;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_fault_event(20UL, &evt, 9U, &f));
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_OK_READONLY_IGNORED, kr_can_validate_rx_frame(&f));

    cfg.calib.calibrated = true; cfg.safety.limits_verified_for_target_hw = true;
    cfg.hw.bal_hw_verified = true; cfg.hw.sdc_hw_buffer_verified = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_build_identity(20UL, &in, &f));
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_OK_READONLY_IGNORED, kr_can_validate_rx_frame(&f));

    /* Negative RX checks: bad DLC, bad ID, bad CRC8 (0x100 & 0x106 & 0x107), unsupported proto, NULL inputs */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_heartbeat(20UL, 3U, false, NULL, &f));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_energy_charge(20UL, NULL, &f));
    tm.seg_min_ddegc[0] = 255; tm.seg_max_ddegc[0] = 305;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_seg_telemetry(20UL, 0U, &cv, &tm, &f));
    tm.active_sensor_count = 200U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_temp_bulk_meta(20UL, 2U, &tm, &f));
    tm.active_sensor_count = 20U;

    f.dlc = 7U;
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_ERR_BAD_DLC, kr_can_validate_rx_frame(&f));
    f.dlc = 8U;
    f.std_id = 0x555U;
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_ERR_UNSUPPORTED_ID, kr_can_validate_rx_frame(&f));
    f.std_id = KR_CAN_ID_KR_BUILD_IDENTITY;
    f.data[0] = 99U;
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_ERR_UNSUPPORTED_PROTO, kr_can_validate_rx_frame(&f));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_heartbeat(20UL, 1U, false, &in, &f));
    f.data[7] ^= 0x01U;
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_ERR_CRC_MISMATCH, kr_can_validate_rx_frame(&f));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_encode_bms_shutdown_state(20UL, 1U, &in, &diag, &f));
    f.data[7] ^= 0x01U;
    TEST_ASSERT_EQUAL_INT(KR_CAN_RX_ERR_CRC_MISMATCH, kr_can_validate_rx_frame(&f));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_can_codec_golden_vectors_match_expected_wire_bytes);
    RUN_TEST(test_can_codec_all_remaining_frames_invalid_sentinels_and_rx_guard);
    return UNITY_END();
}
