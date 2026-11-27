// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_calib_and_sensors.c
 * @brief Unity tests for calibration provenance, current, NTC (Beta/SH/LUT) & HV pack V.
 */

#include "unity.h"
#include "kr_calib.h"

#include <math.h>
#include <string.h>

void setUp(void) {
}

void tearDown(void) {
}

void test_calib_record_origin_guards_and_ntc_lut_validation(void) {
    kr_calib_record_t rec;
    kr_cfg_bundle_t cfg;
    kr_ntc_lut_t lut;

    memset(&rec, 0, sizeof(rec));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_calib_validate_record(NULL, false));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_calib_validate_record(&rec, false));
    TEST_ASSERT_FALSE(kr_calib_is_physically_validated(NULL));
    TEST_ASSERT_FALSE(kr_calib_is_physically_validated(&rec));

    rec.model_id = 1U;
    rec.version = 1U;
    rec.origin = KR_CALIB_ORIGIN_SYNTHETIC_SIM;
    rec.valid_in_min = 0.0f;
    rec.valid_in_max = 100.0f;
    rec.valid_out_min = -40.0f;
    rec.valid_out_max = 125.0f;
    rec.uncertainty = 1.0f;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_calib_validate_record(&rec, false));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_AUTHORIZED, kr_calib_validate_record(&rec, true));
    TEST_ASSERT_FALSE(kr_calib_is_physically_validated(&rec));

    rec.origin = KR_CALIB_ORIGIN_PHYSICALLY_VALIDATED;
    TEST_ASSERT_TRUE(kr_calib_is_physically_validated(&rec));
    rec.coeff[2] = (float32_t)NAN;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_calib_validate_record(&rec, true));
    rec.coeff[2] = 0.0f;
    rec.uncertainty = -0.1f;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_calib_validate_record(&rec, true));

    /* cfg -> record extraction */
    memset(&cfg, 0, sizeof(cfg));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_calib_record_from_cfg(NULL, 1U, &rec));
    TEST_ASSERT_EQUAL_INT(KR_ERR_NOT_SUPPORTED, kr_calib_record_from_cfg(&cfg, 1U, &rec));
    TEST_ASSERT_EQUAL_INT(KR_CALIB_ORIGIN_UNCONFIGURED, rec.origin);

    cfg.calib.calibrated = true;
    cfg.hw.origin = KR_CFG_ORIGIN_SIMULATION;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_calib_record_from_cfg(&cfg, 1U, &rec));
    TEST_ASSERT_EQUAL_INT(KR_CALIB_ORIGIN_SYNTHETIC_SIM, rec.origin);
    cfg.hw.origin = KR_CFG_ORIGIN_TARGET_HW_VERIFIED;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_calib_record_from_cfg(&cfg, 2U, &rec));
    TEST_ASSERT_EQUAL_INT(KR_CALIB_ORIGIN_PHYSICALLY_VALIDATED, rec.origin);
    cfg.hw.origin = KR_CFG_ORIGIN_TARGET_HW_UNVERIFIED;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_calib_record_from_cfg(&cfg, 2U, &rec));
    TEST_ASSERT_EQUAL_INT(KR_CALIB_ORIGIN_HW_ENGINEERING, rec.origin);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_calib_validate_record(&rec, true));
    TEST_ASSERT_FALSE(kr_calib_is_physically_validated(&rec));
    rec.origin = KR_CALIB_ORIGIN_UNCONFIGURED;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_calib_validate_record(&rec, false));
    rec.origin = (kr_calib_origin_t)99;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_calib_validate_record(&rec, false));
    rec.origin = KR_CALIB_ORIGIN_PHYSICALLY_VALIDATED;
    rec.valid_in_min = 10.0f; rec.valid_in_max = 5.0f;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_calib_validate_record(&rec, true));
    rec.valid_in_min = 0.0f; rec.valid_in_max = 10.0f;
    rec.valid_out_min = 10.0f; rec.valid_out_max = 5.0f;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_calib_validate_record(&rec, true));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_calib_record_from_cfg(&cfg, 1U, NULL));

    /* LUT monotonicity checks */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_calib_validate_ntc_lut(NULL));
    memset(&lut, 0, sizeof(lut));
    lut.count = 1U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_calib_validate_ntc_lut(&lut));
    lut.count = KR_NTC_LUT_MAX_POINTS + 1U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_calib_validate_ntc_lut(&lut));
    lut.count = 2U;
    lut.points[0].res_ohm = 10000UL;
    lut.points[0].temp_ddegc = 250;
    lut.points[1].res_ohm = 10000UL; /* non-decreasing resistance rejected */
    lut.points[1].temp_ddegc = 300;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_calib_validate_ntc_lut(&lut));
    lut.points[1].res_ohm = 5000UL;
    lut.points[1].temp_ddegc = 250; /* non-increasing temp rejected */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_calib_validate_ntc_lut(&lut));
    lut.points[0].res_ohm = 0UL;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_calib_validate_ntc_lut(&lut));
}

void test_current_conversion_shunt_hall_sim_and_faults(void) {
    kr_calib_cfg_t cal;
    kr_curr_sample_t s;

    memset(&cal, 0, sizeof(cal));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG,
                          kr_sensor_convert_current(&cal, KR_CURR_BACKEND_SIMULATION, 0L, 0U, false, 10U, NULL));

    /* Uncalibrated -> KR_MEAS_INVALID */
    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_sensor_convert_current(&cal, KR_CURR_BACKEND_ADBMS2950, 10000L, 0U, false, 10U, &s));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, s.status);

    /* ADBMS2950 shunt backend (+ = discharge, - = charge) */
    cal.calibrated = true;
    cal.current_sign_mult = 1;
    cal.shunt_resistance_uohm = 0UL;
    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_sensor_convert_current(&cal, KR_CURR_BACKEND_ADBMS2950, 10000L, 0U, false, 10U, &s));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, s.status);

    cal.shunt_resistance_uohm = 100UL;
    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_sensor_convert_current(&cal, KR_CURR_BACKEND_ADBMS2950, 10000L, 0U, true, 12U, &s));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, s.status);
    TEST_ASSERT_EQUAL_INT32(100000L, s.current_ma);
    TEST_ASSERT_TRUE(s.hw_oc_flag);

    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_sensor_convert_current(&cal, KR_CURR_BACKEND_ADBMS2950, -5000L, 0U, false, 13U, &s));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, s.status);
    TEST_ASSERT_EQUAL_INT32(-50000L, s.current_ma);

    /* Saturation overflow check */
    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_sensor_convert_current(&cal, KR_CURR_BACKEND_ADBMS2950, 300000L, 0U, false, 14U, &s));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_OUT_OF_RANGE, s.status);

    /* Analog Hall backend: valid (+, 0, -), <50 mV EEPROM fault, >4950 mV OOR, invalid gain */
    cal.analog_hall_sens_mv_per_a = 4.0f; /* 4.0 mV/A */
    cal.analog_hall_vref_mv = 2500.0f;
    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_sensor_convert_current(&cal, KR_CURR_BACKEND_ANALOG_HALL, 2900L, 2500U, false, 20U, &s));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, s.status);
    TEST_ASSERT_EQUAL_INT32(100000L, s.current_ma);

    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_sensor_convert_current(&cal, KR_CURR_BACKEND_ANALOG_HALL, 2500L, 0U, false, 21U, &s));
    TEST_ASSERT_EQUAL_INT32(0L, s.current_ma);

    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_sensor_convert_current(&cal, KR_CURR_BACKEND_ANALOG_HALL, 40L, 2500U, false, 22U, &s));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, s.status);

    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_sensor_convert_current(&cal, KR_CURR_BACKEND_ANALOG_HALL, 4980L, 2500U, false, 23U, &s));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_OUT_OF_RANGE, s.status);

    cal.analog_hall_sens_mv_per_a = 0.0f;
    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_sensor_convert_current(&cal, KR_CURR_BACKEND_ANALOG_HALL, 2900L, 2500U, false, 24U, &s));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, s.status);

    /* Simulation backend + NONE backend */
    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_sensor_convert_current(&cal, KR_CURR_BACKEND_SIMULATION, -35000L, 0U, false, 25U, &s));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, s.status);
    TEST_ASSERT_EQUAL_INT32(-35000L, s.current_ma);
    TEST_ASSERT_EQUAL_INT(KR_OK,
                          kr_sensor_convert_current(&cal, KR_CURR_BACKEND_NONE, 100L, 0U, false, 26U, &s));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, s.status);
}

void test_temperature_beta_sh_lut_and_pack_v_conversion(void) {
    kr_calib_cfg_t cal;
    kr_ntc_raw_t raw;
    kr_temp_sample_t t;
    kr_pack_v_sample_t pv;
    kr_ntc_sh_coeff_t sh = { 1.129241e-3f, 2.341077e-4f, 8.775468e-8f };
    kr_ntc_lut_t lut;

    memset(&cal, 0, sizeof(cal));
    memset(&raw, 0, sizeof(raw));

    /* Beta synthetic checks matched against Python float64 reference */
    cal.calibrated = true;
    cal.temp_method = KR_TEMP_CONV_BETA;
    cal.ntc_r25_ohm = 10000UL;
    cal.ntc_pullup_rp_ohm = 10000UL;
    cal.ntc_beta_k = 3977.0f;
    cal.hv_divider_gain = 100.0f;

    raw.raw_valid = true;
    raw.vref2_mv = 3000U;
    raw.gpio_mv = 1500U; /* 10k == Rp -> exactly 25.0 degC */
    raw.raw_acq_timestamp_ms = 100U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&cal, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, t.status);
    TEST_ASSERT_EQUAL_INT16(250, t.temp_ddegc);

    /* Hot synthetic (644/3000 mV -> 57.1135 degC -> 571 ddegC per Python ref) */
    raw.gpio_mv = 644U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&cal, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, t.status);
    TEST_ASSERT_INT16_WITHIN(1, 571, t.temp_ddegc);

    /* Cold negative synthetic (2725/3000 mV -> negative degC) */
    raw.gpio_mv = 2725U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&cal, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, t.status);
    TEST_ASSERT_TRUE(t.temp_ddegc < 0);

    /* Short & open circuit guards */
    raw.gpio_mv = 10U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&cal, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_SHORT_CIRCUIT, t.status);
    raw.gpio_mv = 2990U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&cal, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_OPEN_WIRE, t.status);
    raw.gpio_mv = 3050U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&cal, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_OPEN_WIRE, t.status);

    /* Out of [-40, +125] degC envelope -> KR_MEAS_OUT_OF_RANGE */
    raw.gpio_mv = 80U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&cal, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_OUT_OF_RANGE, t.status);

    /* Steinhart-Hart conversion at ~25 C (10k NTC) */
    cal.temp_method = KR_TEMP_CONV_STEINHART_HART;
    raw.gpio_mv = 1500U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_sh(&cal, &sh, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, t.status);
    TEST_ASSERT_INT16_WITHIN(5, 250, t.temp_ddegc);

    /* Monotonic LUT interpolation & bounds */
    cal.temp_method = KR_TEMP_CONV_LUT;
    lut.count = 3U;
    lut.points[0].res_ohm = 30000UL; lut.points[0].temp_ddegc = 0;
    lut.points[1].res_ohm = 10000UL; lut.points[1].temp_ddegc = 250;
    lut.points[2].res_ohm = 2500UL;  lut.points[2].temp_ddegc = 600;
    raw.gpio_mv = 1500U; /* 10k exactly -> 25.0 degC */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_lut(&cal, &lut, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, t.status);
    TEST_ASSERT_EQUAL_INT16(250, t.temp_ddegc);

    raw.gpio_mv = 2900U; /* R > 30k LUT max -> OUT_OF_RANGE */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_lut(&cal, &lut, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_OUT_OF_RANGE, t.status);

    /* Pack HV divider conversion */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_pack_v(&cal, 4680L, 100U, &pv));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, pv.status);
    TEST_ASSERT_EQUAL_INT32(468000L, pv.pack_mv);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_pack_v(&cal, -10L, 100U, &pv));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_OUT_OF_RANGE, pv.status);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_pack_v(&cal, 9000L, 100U, &pv));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_OUT_OF_RANGE, pv.status);
    cal.hv_divider_gain = 0.0f;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_pack_v(&cal, 4680L, 100U, &pv));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, pv.status);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sensor_convert_pack_v(&cal, 4680L, 100U, NULL));

    /* NULL & fault branches across Beta, SH, and LUT */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sensor_convert_temp(&cal, &raw, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sensor_convert_temp(NULL, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sensor_convert_temp_sh(&cal, &sh, &raw, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sensor_convert_temp_sh(&cal, NULL, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sensor_convert_temp_lut(&cal, &lut, &raw, NULL));
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sensor_convert_temp_lut(&cal, NULL, &raw, &t));

    cal.calibrated = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&cal, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, t.status);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_sh(&cal, &sh, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, t.status);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_lut(&cal, &lut, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, t.status);

    cal.calibrated = true;
    cal.temp_method = KR_TEMP_CONV_LUT;
    raw.gpio_mv = 1500U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&cal, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, t.status);

    /* LUT interpolation midpoint + below minimum resistance OOR */
    raw.gpio_mv = 1000U; /* R = 10k * 1000 / 2000 = 5000 ohm -> midpoint between 10k(250) and 2.5k(600) = 483 */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_lut(&cal, &lut, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, t.status);
    raw.gpio_mv = 300U; /* R < 2500 -> OUT_OF_RANGE */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_lut(&cal, &lut, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_OUT_OF_RANGE, t.status);
    lut.count = 1U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_lut(&cal, &lut, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, t.status);

    /* Bad SH / Simulation OOR */
    cal.temp_method = KR_TEMP_CONV_STEINHART_HART;
    sh.coeff_a = (float32_t)NAN;
    raw.gpio_mv = 1500U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_sh(&cal, &sh, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, t.status);
    sh.coeff_a = -1.0f; sh.coeff_b = 0.0f; sh.coeff_c = 0.0f;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_sh(&cal, &sh, &raw, &t));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, t.status);

    {
        kr_curr_sample_t cs;
        kr_ntc_raw_t bad_raw = raw;
        kr_calib_cfg_t bad_cal = cal;

        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_current(NULL, KR_CURR_BACKEND_SIMULATION, 0L, 0U, false, 1U, &cs));
        TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, cs.status);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_pack_v(NULL, 4680L, 100U, &pv));
        TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, pv.status);

        cal.calibrated = true;
        cal.current_sign_mult = 1;
        cal.shunt_resistance_uohm = 100UL;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_current(&cal, KR_CURR_BACKEND_ADBMS2950, -300000L, 0U, false, 1U, &cs));
        TEST_ASSERT_EQUAL_INT(KR_MEAS_OUT_OF_RANGE, cs.status);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_current(&cal, KR_CURR_BACKEND_SIMULATION, 3000000L, 0U, false, 1U, &cs));
        TEST_ASSERT_EQUAL_INT(KR_MEAS_OUT_OF_RANGE, cs.status);
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_current(&cal, KR_CURR_BACKEND_SIMULATION, -3000000L, 0U, false, 1U, &cs));
        TEST_ASSERT_EQUAL_INT(KR_MEAS_OUT_OF_RANGE, cs.status);

        bad_cal = cal;
        bad_cal.calibrated = true;
        bad_cal.analog_hall_sens_mv_per_a = 4.0f;
        bad_cal.analog_hall_vref_mv = -1.0f;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_current(&bad_cal, KR_CURR_BACKEND_ANALOG_HALL, 2500L, 0U, false, 1U, &cs));
        TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, cs.status);

        bad_cal.analog_hall_sens_mv_per_a = 1e-6f;
        bad_cal.analog_hall_vref_mv = 2500.0f;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_current(&bad_cal, KR_CURR_BACKEND_ANALOG_HALL, 4000L, 2500U, false, 1U, &cs));
        TEST_ASSERT_EQUAL_INT(KR_MEAS_OUT_OF_RANGE, cs.status);

        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sensor_convert_temp(&cal, NULL, &t));
        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sensor_convert_temp_sh(&cal, &sh, NULL, &t));
        TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sensor_convert_temp_lut(&cal, &lut, NULL, &t));

        bad_raw.raw_valid = false;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&cal, &bad_raw, &t));
        bad_raw.raw_valid = true;
        bad_raw.vref2_mv = 0U;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&cal, &bad_raw, &t));
        bad_cal = cal;
        bad_cal.ntc_pullup_rp_ohm = 0UL;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&bad_cal, &raw, &t));
        bad_cal = cal;
        bad_cal.temp_method = KR_TEMP_CONV_BETA;
        bad_cal.ntc_r25_ohm = 0UL;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&bad_cal, &raw, &t));
        bad_cal.ntc_r25_ohm = 10000UL;
        bad_cal.ntc_beta_k = -100.0f;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&bad_cal, &raw, &t));
        bad_cal.ntc_beta_k = (float32_t)NAN;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp(&bad_cal, &raw, &t));

        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_sh(&bad_cal, &sh, &raw, &t));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_lut(&bad_cal, &lut, &raw, &t));
    }
}

void test_sensor_conv_nan_inf_bounds_and_null_guards(void) {
    kr_calib_cfg_t cal;
    kr_ntc_raw_t raw;
    kr_ntc_sh_coeff_t sh = { 1.129241e-3f, 2.341077e-4f, 8.775468e-8f };
    kr_ntc_lut_t lut;
    kr_curr_sample_t cs;
    kr_temp_sample_t ts;
    kr_pack_v_sample_t pv;

    memset(&cal, 0, sizeof(cal));
    memset(&raw, 0, sizeof(raw));
    cal.calibrated = true;
    cal.current_sign_mult = 0; /* invalid sign */
    cal.ntc_pullup_rp_ohm = 10000UL;
    cal.ntc_r25_ohm = 10000UL;
    cal.ntc_beta_k = 3977.0f;
    cal.temp_method = KR_TEMP_CONV_BETA;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_current(&cal, KR_CURR_BACKEND_SIMULATION, 100L, 0U, false, 1U, &cs));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, cs.status);

    cal.current_sign_mult = 1;
    cal.analog_hall_sens_mv_per_a = (float32_t)NAN;
    cal.analog_hall_vref_mv = 2500.0f;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_current(&cal, KR_CURR_BACKEND_ANALOG_HALL, 2600L, 2500U, false, 1U, &cs));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, cs.status);
    cal.analog_hall_sens_mv_per_a = 4.0f;
    cal.analog_hall_vref_mv = (float32_t)NAN;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_current(&cal, KR_CURR_BACKEND_ANALOG_HALL, 2600L, 0U, false, 1U, &cs));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, cs.status);
    cal.analog_hall_sens_mv_per_a = 1e-6f;
    cal.analog_hall_vref_mv = 2500.0f;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_current(&cal, KR_CURR_BACKEND_ANALOG_HALL, 1000L, 2500U, false, 1U, &cs));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_OUT_OF_RANGE, cs.status);

    /* Pack V NaN/Inf/OOR */
    cal.hv_divider_gain = (float32_t)NAN;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_pack_v(&cal, 4680L, 1U, &pv));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, pv.status);
    cal.hv_divider_gain = (float32_t)INFINITY;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_pack_v(&cal, 4680L, 1U, &pv));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, pv.status);

    /* SH NaN coefficients + NULL guards */
    raw.raw_valid = true;
    raw.vref2_mv = 3000U;
    raw.gpio_mv = 1500U;
    cal.temp_method = KR_TEMP_CONV_STEINHART_HART;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sensor_convert_temp_sh(NULL, &sh, &raw, &ts));
    sh.coeff_b = (float32_t)NAN;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_sh(&cal, &sh, &raw, &ts));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, ts.status);
    sh.coeff_b = 2.341077e-4f;
    sh.coeff_c = (float32_t)INFINITY;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_sh(&cal, &sh, &raw, &ts));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, ts.status);

    /* LUT NULL guards, multi-segment lookup, and interpolated OOR */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_sensor_convert_temp_lut(NULL, &lut, &raw, &ts));
    cal.temp_method = KR_TEMP_CONV_LUT;
    memset(&lut, 0, sizeof(lut));
    lut.count = 3U;
    lut.points[0].res_ohm = 30000UL; lut.points[0].temp_ddegc = 0;
    lut.points[1].res_ohm = 10000UL; lut.points[1].temp_ddegc = 250;
    lut.points[2].res_ohm = 2500UL;  lut.points[2].temp_ddegc = 600;
    raw.gpio_mv = 2000U; /* R = 20k -> hits interval 0 */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_lut(&cal, &lut, &raw, &ts));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, ts.status);

    /* Interpolated LUT temp exceeding +125.0 degC -> stays KR_MEAS_INVALID */
    lut.points[0].res_ohm = 20000UL; lut.points[0].temp_ddegc = 1200;
    lut.points[1].res_ohm = 5000UL;  lut.points[1].temp_ddegc = 1400;
    lut.count = 2U;
    raw.gpio_mv = 1500U; /* R = 10k -> interp = 1333 ddegC > 1250 -> !ok */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_lut(&cal, &lut, &raw, &ts));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, ts.status);

    /* LUT open wire / short pass-through */
    raw.gpio_mv = 10U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_lut(&cal, &lut, &raw, &ts));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_SHORT_CIRCUIT, ts.status);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_temp_sh(&cal, &sh, &raw, &ts));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_SHORT_CIRCUIT, ts.status);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_calib_record_origin_guards_and_ntc_lut_validation);
    RUN_TEST(test_current_conversion_shunt_hall_sim_and_faults);
    RUN_TEST(test_temperature_beta_sh_lut_and_pack_v_conversion);
    RUN_TEST(test_sensor_conv_nan_inf_bounds_and_null_guards);
    return UNITY_END();
}
