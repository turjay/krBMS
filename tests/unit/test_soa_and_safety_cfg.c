// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_soa_and_safety_cfg.c
 * @brief Unity tests for SOA evaluation Safety Config Governance (§8) & Integer SOA Evaluator (§9).
 */

#include "unity.h"
#include "kr_cfg.h"
#include "kr_cfg_defaults.h"
#include "kr_soa.h"

#include <string.h>

static void init_valid_snapshots(const kr_cfg_bundle_t *cfg,
                                 uint32_t now_ms,
                                 kr_cell_v_snapshot_t *cv,
                                 kr_temp_snapshot_t *tm,
                                 kr_pack_snapshot_t *pk) {
    uint16_t i;

    memset(cv, 0, sizeof(*cv));
    cv->acq_timestamp_ms = now_ms;
    cv->cfg_crc32 = cfg->crc32;
    cv->afe_comm_status = KR_COMM_OK;
    cv->overall_status = KR_MEAS_VALID;
    cv->complete = true;
    cv->valid_count = KR_PACK_SERIES_GROUPS;
    cv->min_cell_mv = 3650U;
    cv->max_cell_mv = 3650U;
    cv->avg_cell_mv = 3650U;
    cv->pack_v_sum_mv = 474500UL;
    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        cv->cell_mv[i] = 3650U;
        cv->valid_bitmap[i >> 5U] |= (UINT32_C(1) << (i & 31U));
    }

    memset(tm, 0, sizeof(*tm));
    tm->acq_timestamp_ms = now_ms;
    tm->cfg_crc32 = cfg->crc32;
    tm->afe_comm_status = KR_COMM_OK;
    tm->overall_status = KR_MEAS_VALID;
    tm->active_sensor_count = cfg->safety.required_temp_sensors;
    tm->monitored_physical_cells = KR_MIN_MONITORED_TEMP_CELLS;
    tm->complete = true;
    tm->valid_count = tm->active_sensor_count;
    tm->min_temp_ddegc = 250;
    tm->max_temp_ddegc = 250;
    for (i = 0U; i < tm->active_sensor_count; i++) {
        tm->temp_ddegc[i] = 250;
        tm->valid_bitmap[i >> 5U] |= (UINT32_C(1) << (i & 31U));
    }

    memset(pk, 0, sizeof(*pk));
    pk->acq_timestamp_ms = now_ms;
    pk->curr_acq_timestamp_ms = now_ms;
    pk->hv_v_acq_timestamp_ms = now_ms;
    pk->sum_v_acq_timestamp_ms = now_ms;
    pk->cfg_crc32 = cfg->crc32;
    pk->pack_comm_status = KR_COMM_OK;
    pk->curr_status = KR_MEAS_VALID;
    pk->pack_v_hv_status = KR_MEAS_VALID;
    pk->pack_v_sum_status = KR_MEAS_VALID;
    pk->pack_v_sum_complete = true;
    pk->pack_v_plausibility_ok = true;
    pk->pack_v_sum_mv = 474500UL;
    pk->pack_v_hv_mv = 474500L;
    pk->pack_curr_ma = 10000L;
}

void setUp(void) {
}

void tearDown(void) {
}

void test_safety_cfg_hysteresis_timing_and_target_uncertainty_guards(void) {
    kr_cfg_bundle_t b;
    bool allow = true;

    /* 1. Target-verified authorization gate requires all physical flags non-synthetic */
    kr_cfg_build_target_unverified_default(&b);
    b.hw.origin = KR_CFG_ORIGIN_TARGET_HW_VERIFIED;
    b.hw.curr_backend = KR_CURR_BACKEND_ADBMS2950;
    b.hw.temp_sensor_count = 40U;
    b.hw.temp_monitored_cell_count = KR_MIN_MONITORED_TEMP_CELLS;
    b.hw.sdc_hw_buffer_verified = true;
    b.calib.calibrated = true;
    b.calib.temp_method = KR_TEMP_CONV_BETA;
    b.calib.ntc_r25_ohm = 10000UL;
    b.calib.ntc_pullup_rp_ohm = 10000UL;
    b.calib.ntc_beta_k = 3977.0f;
    b.calib.shunt_resistance_uohm = 100UL;
    b.calib.hv_divider_gain = 100.0f;
    b.calib.meas_uncertainty_v_mv = 5.0f;
    b.safety.limits_verified_for_target_hw = true;
    b.safety.limits_source_synthetic = false;
    b.safety.cell_ov_trip_mv = 4195U; /* 4195 + 5 <= 4200 */
    b.safety.cell_uv_trip_mv = 2505U; /* 2505 >= 2500 + 5 */
    b.safety.required_temp_sensors = 40U;
    b.crc32 = kr_cfg_compute_crc32(&b);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_cfg_validate_for_target(&b, true, &allow));
    TEST_ASSERT_TRUE(allow);

    /* Reject target verified if OV + uncertainty exceeds Molicel 4200 mV max */
    b.safety.cell_ov_trip_mv = 4198U;
    b.crc32 = kr_cfg_compute_crc32(&b);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&b, true, &allow));
    TEST_ASSERT_FALSE(allow);

    /* Reject synthetic flag combined with limits_verified_for_target_hw */
    kr_cfg_build_simulation_default(&b);
    b.hw.origin = KR_CFG_ORIGIN_TARGET_HW_VERIFIED;
    b.safety.limits_verified_for_target_hw = true;
    b.safety.limits_source_synthetic = true;
    b.crc32 = kr_cfg_compute_crc32(&b);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&b, true, &allow));

    /* Reject persistence / timeout exceeding regulatory <500ms / <1000ms ceilings */
    kr_cfg_build_simulation_default(&b);
    b.safety.ov_uv_oc_persist_ms = 500U;
    b.crc32 = kr_cfg_compute_crc32(&b);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&b, false, &allow));

    kr_cfg_build_simulation_default(&b);
    b.safety.ot_ut_persist_ms = 1000U;
    b.crc32 = kr_cfg_compute_crc32(&b);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&b, false, &allow));

    kr_cfg_build_simulation_default(&b);
    b.safety.comm_timeout_ms = 501U;
    b.crc32 = kr_cfg_compute_crc32(&b);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&b, false, &allow));

    /* Reject inverted OC clear hysteresis or thermal window */
    kr_cfg_build_simulation_default(&b);
    b.safety.pack_oc_charge_clear_ma = -60000L; /* more negative than trip -50000 */
    b.crc32 = kr_cfg_compute_crc32(&b);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&b, false, &allow));

    kr_cfg_build_simulation_default(&b);
    b.safety.cell_ot_charge_clear_ddegc = 460; /* clear > trip */
    b.crc32 = kr_cfg_compute_crc32(&b);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&b, false, &allow));
}

void test_soa_boundaries_charge_disch_missing_stale_and_unmasked(void) {
    kr_cfg_bundle_t cfg;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_soa_result_t soa;

    kr_cfg_build_simulation_default(&cfg);
    cfg.safety.required_temp_sensors = 20U;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);

    /* NULL guard */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_soa_evaluate(100U, NULL, &cv, &tm, &pk, false, &soa));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_soa_evaluate(100U, &cfg, &cv, &tm, &pk, false, NULL));

    /* Healthy exact threshold inclusive boundary (4200, 2500, 600, -200, +200000, -50000 -> OK) */
    init_valid_snapshots(&cfg, 1000UL, &cv, &tm, &pk);
    cv.cell_mv[0] = cfg.safety.cell_ov_trip_mv;
    cv.cell_mv[1] = cfg.safety.cell_uv_trip_mv;
    tm.temp_ddegc[0] = cfg.safety.cell_ot_discharge_ddegc;
    tm.temp_ddegc[1] = cfg.safety.cell_ut_discharge_ddegc;
    pk.pack_curr_ma = cfg.safety.pack_oc_discharge_ma;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soa_evaluate(1000UL, &cfg, &cv, &tm, &pk, false, &soa));
    TEST_ASSERT_EQUAL_INT(KR_SOA_OK, soa.overall_status);
    TEST_ASSERT_FALSE(soa.cell_ov_asserted);
    TEST_ASSERT_FALSE(soa.cell_ov_within_clear); /* Deadband hysteresis: 4200 > 4150 */
    TEST_ASSERT_FALSE(soa.cell_uv_within_clear);
    TEST_ASSERT_FALSE(soa.cell_temp_within_clear);
    TEST_ASSERT_FALSE(soa.pack_oc_within_clear);

    /* Charge direction OC boundary & charge thermal thresholds */
    init_valid_snapshots(&cfg, 1000UL, &cv, &tm, &pk);
    pk.pack_curr_ma = cfg.safety.pack_oc_charge_ma - INT32_C(1); /* -50001 mA -> VIOLATION */
    tm.temp_ddegc[5] = 460; /* > 450 charge OT, <= 600 discharge OT */
    tm.temp_ddegc[6] = -10; /* < 0 charge UT */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soa_evaluate(1000UL, &cfg, &cv, &tm, &pk, true, &soa));
    TEST_ASSERT_TRUE(soa.pack_oc_chg_asserted);
    TEST_ASSERT_FALSE(soa.pack_oc_disch_asserted);
    TEST_ASSERT_TRUE(soa.cell_ot_chg_asserted);
    TEST_ASSERT_TRUE(soa.cell_ut_chg_asserted);
    TEST_ASSERT_FALSE(soa.cell_ot_disch_asserted);

    /* Aggregate min/max CANNOT mask an individual cell violation or invalid bitmap bit */
    init_valid_snapshots(&cfg, 1000UL, &cv, &tm, &pk);
    cv.min_cell_mv = 3650U;
    cv.max_cell_mv = 3650U;
    cv.cell_mv[77] = 4205U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soa_evaluate(1000UL, &cfg, &cv, &tm, &pk, false, &soa));
    TEST_ASSERT_TRUE(soa.cell_ov_asserted);
    TEST_ASSERT_EQUAL_UINT16(77U, soa.ov_sg_idx);

    /* Stale revalidation at safety consumption + CRC mismatch + missing pointers */
    init_valid_snapshots(&cfg, 1000UL, &cv, &tm, &pk);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soa_evaluate(UINT32_C(1000) + cfg.safety.cell_v_freshness_ms + UINT32_C(1),
                                                 &cfg, &cv, &tm, &pk, false, &soa));
    TEST_ASSERT_EQUAL_INT(KR_SOA_STALE_MEAS, soa.cell_freshness);
    TEST_ASSERT_TRUE(soa.cell_v_stale_or_invalid);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soa_evaluate(1000UL, &cfg, NULL, NULL, NULL, false, &soa));
    TEST_ASSERT_EQUAL_INT(KR_SOA_MISSING_MEAS, soa.cell_ov_status);
    TEST_ASSERT_EQUAL_INT(KR_SOA_MISSING_MEAS, soa.cell_ot_status);
    TEST_ASSERT_EQUAL_INT(KR_SOA_MISSING_MEAS, soa.pack_oc_disch_status);

    /* Uncalibrated and Unknown Mandatory Limits fail explicitly */
    {
        kr_cfg_bundle_t uncal = cfg;
        uncal.calib.calibrated = false;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_soa_evaluate(1000UL, &uncal, &cv, &tm, &pk, false, &soa));
        TEST_ASSERT_EQUAL_INT(KR_SOA_UNCALIBRATED, soa.overall_status);

        kr_cfg_bundle_t unk = cfg;
        unk.safety.cell_ov_trip_mv = 0U;
        unk.safety.required_temp_sensors = 0U;
        unk.safety.pack_oc_discharge_ma = 0L;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_soa_evaluate(1000UL, &unk, &cv, &tm, &pk, false, &soa));
        TEST_ASSERT_EQUAL_INT(KR_SOA_UNKNOWN_LIMIT, soa.cell_ov_status);
        TEST_ASSERT_EQUAL_INT(KR_SOA_UNKNOWN_LIMIT, soa.cell_ot_status);
        TEST_ASSERT_EQUAL_INT(KR_SOA_UNKNOWN_LIMIT, soa.pack_oc_disch_status);
    }

    /* Hardware OC alert in charge vs discharge + plausibility failure */
    init_valid_snapshots(&cfg, 1000UL, &cv, &tm, &pk);
    pk.oc_hw_alert_active = true;
    pk.pack_curr_ma = -1000L;
    pk.pack_v_plausibility_ok = false;
    pk.pack_v_diff_mv = 6000L;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soa_evaluate(1000UL, &cfg, &cv, &tm, &pk, false, &soa));
    TEST_ASSERT_TRUE(soa.pack_oc_chg_asserted);
    TEST_ASSERT_TRUE(soa.meas_plaus_asserted);
}

void test_soa_multi_channel_disch_ut_ot_crc_and_hv_oor(void) {
    kr_cfg_bundle_t cfg;
    kr_cell_v_snapshot_t cv;
    kr_temp_snapshot_t tm;
    kr_pack_snapshot_t pk;
    kr_soa_result_t soa;

    kr_cfg_build_simulation_default(&cfg);
    cfg.safety.required_temp_sensors = 20U;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);

    /* Multiple open-wire + multiple UV + discharge OT + discharge UT + HV OOR */
    init_valid_snapshots(&cfg, 1000UL, &cv, &tm, &pk);
    cv.open_wire_bitmap[0] |= 0x03UL; /* SG 0 and SG 1 open wire */
    cv.cell_mv[2] = 2400U;
    cv.cell_mv[3] = 2350U;
    tm.open_short_bitmap[0] |= 0x03UL; /* Sensor 0 and 1 open/short */
    tm.valid_bitmap[0] &= ~(UINT32_C(1) << 2U); /* Invalid without open/short flag */
    tm.temp_ddegc[3] = 620; /* > 600 disch OT */
    tm.temp_ddegc[4] = 630;
    tm.temp_ddegc[5] = -250; /* < -200 disch UT */
    tm.temp_ddegc[6] = -260;
    pk.pack_v_hv_status = KR_MEAS_OUT_OF_RANGE;
    pk.oc_hw_alert_active = true;
    pk.pack_curr_ma = 210000L; /* Disch HW OC + SW OC */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soa_evaluate(1000UL, &cfg, &cv, &tm, &pk, false, &soa));
    TEST_ASSERT_TRUE(soa.open_wire_cell_asserted);
    TEST_ASSERT_EQUAL_UINT16(0U, soa.ow_sg_idx);
    TEST_ASSERT_TRUE(soa.cell_uv_asserted);
    TEST_ASSERT_EQUAL_UINT16(2U, soa.uv_sg_idx);
    TEST_ASSERT_EQUAL_INT(KR_SOA_VIOLATION, soa.cell_uv_status);
    TEST_ASSERT_TRUE(soa.open_short_ntc_asserted);
    TEST_ASSERT_EQUAL_UINT16(0U, soa.bad_ntc_sensor_idx);
    TEST_ASSERT_TRUE(soa.cell_ot_disch_asserted);
    TEST_ASSERT_EQUAL_UINT16(3U, soa.ot_sensor_idx);
    TEST_ASSERT_TRUE(soa.cell_ut_disch_asserted);
    TEST_ASSERT_EQUAL_UINT16(5U, soa.ut_sensor_idx);
    TEST_ASSERT_TRUE(soa.meas_plaus_asserted);
    TEST_ASSERT_EQUAL_INT(KR_SOA_INVALID_MEAS, soa.pack_plaus_status);

    /* Charge mode multiple OT/UT + CRC mismatches across all 3 domains + STALE flags */
    init_valid_snapshots(&cfg, 1000UL, &cv, &tm, &pk);
    tm.temp_ddegc[0] = 460;
    tm.temp_ddegc[1] = 470;
    tm.temp_ddegc[2] = -10;
    tm.temp_ddegc[3] = -20;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soa_evaluate(1000UL, &cfg, &cv, &tm, &pk, true, &soa));
    TEST_ASSERT_TRUE(soa.cell_ot_chg_asserted);
    TEST_ASSERT_TRUE(soa.cell_ut_chg_asserted);

    init_valid_snapshots(&cfg, 1000UL, &cv, &tm, &pk);
    cv.cfg_crc32 ^= 1UL;
    tm.cfg_crc32 ^= 1UL;
    pk.cfg_crc32 ^= 1UL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soa_evaluate(1000UL, &cfg, &cv, &tm, &pk, false, &soa));
    TEST_ASSERT_EQUAL_INT(KR_SOA_INVALID_MEAS, soa.cell_freshness);
    TEST_ASSERT_EQUAL_INT(KR_SOA_INVALID_MEAS, soa.temp_freshness);
    TEST_ASSERT_EQUAL_INT(KR_SOA_INVALID_MEAS, soa.pack_freshness);

    init_valid_snapshots(&cfg, 1000UL, &cv, &tm, &pk);
    cv.overall_status = KR_MEAS_STALE;
    tm.overall_status = KR_MEAS_STALE;
    pk.curr_status = KR_MEAS_STALE;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_soa_evaluate(1000UL, &cfg, &cv, &tm, &pk, false, &soa));
    TEST_ASSERT_EQUAL_INT(KR_SOA_STALE_MEAS, soa.overall_status);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_safety_cfg_hysteresis_timing_and_target_uncertainty_guards);
    RUN_TEST(test_soa_boundaries_charge_disch_missing_stale_and_unmasked);
    RUN_TEST(test_soa_multi_channel_disch_ut_ot_crc_and_hv_oor);
    return UNITY_END();
}
