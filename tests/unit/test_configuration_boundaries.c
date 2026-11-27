// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_configuration_boundaries.c
 * @brief configuration validation boundaries, numerical extremes & NaN/Inf/overflow guards.
 */

#include "unity.h"
#include "kr_adi_chain.h"
#include "kr_adi_emulator.h"
#include "kr_afe_acq.h"
#include "kr_balancing.h"
#include "kr_calib.h"
#include "kr_cfg.h"
#include "kr_cfg_defaults.h"
#include "kr_curr_integ.h"
#include "kr_hr_time.h"
#include "kr_meas_val.h"
#include "kr_op_limits.h"
#include "kr_platform_host.h"
#include "kr_sensor_if.h"
#include "kr_state_est.h"
#include "kr_timebase.h"

#include <math.h>
#include <string.h>

void setUp(void) {
    kr_host_reset_all();
}

void tearDown(void) {}

void test_m10_cfg_topology_mapping_crc_origin_and_variant_boundaries(void) {
    kr_cfg_bundle_t cfg;
    kr_afe_map_diag_t mdiag;
    bool allow_phys = true;
    const kr_cfg_bundle_t *tpl = kr_cfg_get_target_fallback_template();

    TEST_ASSERT_NOT_NULL(tpl);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)KR_CFG_ORIGIN_TARGET_HW_UNVERIFIED, (uint8_t)tpl->hw.origin);
    TEST_ASSERT_FALSE(tpl->calib.calibrated);

    /* NULL and bad schema */
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_cfg_validate_bundle(NULL, 0UL, &allow_phys));
    TEST_ASSERT_FALSE(allow_phys);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_cfg_validate_for_target(NULL, true, &allow_phys));

    kr_cfg_build_simulation_default(&cfg);
    cfg.schema_major = 99U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_bundle(&cfg, kr_cfg_compute_crc32(&cfg), &allow_phys));

    /* Incorrect CRC & 0 CRC */
    kr_cfg_build_simulation_default(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_CFG_CRC, kr_cfg_validate_bundle(&cfg, cfg.crc32 ^ 1UL, &allow_phys));
    cfg.crc32 = 0UL;
    TEST_ASSERT_EQUAL_INT(KR_ERR_CFG_CRC, kr_cfg_validate_bundle(&cfg, 0UL, &allow_phys));

    /* Invalid topology */
    kr_cfg_build_simulation_default(&cfg);
    cfg.pack.series_groups = 120U;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&cfg, false, &allow_phys));

    kr_cfg_build_simulation_default(&cfg);
    cfg.pack.physical_cells = 480U;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&cfg, false, &allow_phys));

    /* Invalid active-channel count / duplicate device ID / bad chain_position / unsupported variant */
    kr_cfg_build_simulation_default(&cfg);
    cfg.hw.afe_map[0].active_channel_mask = 0U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_afe_map(&cfg.hw, &mdiag));
    TEST_ASSERT_GREATER_THAN_UINT16(0U, mdiag.mask_mismatch_count);

    kr_cfg_build_simulation_default(&cfg);
    cfg.hw.afe_map[1].device_id = 0U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_afe_map(&cfg.hw, &mdiag));

    kr_cfg_build_simulation_default(&cfg);
    cfg.hw.afe_map[0].expected_ic_type_id = 0U;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_afe_map(&cfg.hw, &mdiag));

    /* Incorrect config origin */
    kr_cfg_build_simulation_default(&cfg);
    cfg.hw.origin = (kr_cfg_origin_t)99U;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&cfg, false, &allow_phys));

    /* Configuration ID and generation identity change */
    kr_cfg_build_simulation_default(&cfg);
    cfg.config_id = 0x20260002UL;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_cfg_validate_for_target(&cfg, false, &allow_phys));
    TEST_ASSERT_FALSE(allow_phys);

    /* Reject TARGET_HW_UNVERIFIED claiming verified limits (prevents target auth spoofing; kills MUT-11) */
    kr_cfg_build_simulation_default(&cfg);
    cfg.calib.calibrated = true;
    cfg.calib.shunt_resistance_uohm = 500U;
    cfg.calib.hv_divider_gain = 100.0f;
    cfg.safety.limits_verified_for_target_hw = true;
    cfg.safety.limits_source_synthetic = false;
    cfg.safety.required_temp_sensors = 20U;
    cfg.hw.temp_sensor_count = 20U;
    cfg.hw.sdc_hw_buffer_verified = true;
    cfg.hw.temp_monitored_cell_count = KR_MIN_MONITORED_TEMP_CELLS;
    cfg.hw.origin = KR_CFG_ORIGIN_TARGET_HW_UNVERIFIED;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    allow_phys = true;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_bundle(&cfg, cfg.crc32, &allow_phys));
    TEST_ASSERT_FALSE(allow_phys);
}

void test_m10_cfg_thresholds_zero_plausibility_and_nan_inf_guards(void) {
    kr_cfg_bundle_t cfg;
    bool allow_phys = true;
    kr_acq_ext_cfg_t aext;

    /* Invalid voltage thresholds & hysteresis */
    kr_cfg_build_simulation_default(&cfg);
    cfg.safety.cell_ov_clear_mv = cfg.safety.cell_ov_trip_mv;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&cfg, false, &allow_phys));

    kr_cfg_build_simulation_default(&cfg);
    cfg.safety.cell_uv_clear_mv = cfg.safety.cell_uv_trip_mv;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&cfg, false, &allow_phys));

    /* Invalid temp thresholds & persistence >= regulatory ceiling */
    kr_cfg_build_simulation_default(&cfg);
    cfg.safety.cell_ot_discharge_clear_ddegc = cfg.safety.cell_ot_discharge_ddegc;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&cfg, false, &allow_phys));

    kr_cfg_build_simulation_default(&cfg);
    cfg.safety.ov_uv_oc_persist_ms = 500U;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&cfg, false, &allow_phys));

    kr_cfg_build_simulation_default(&cfg);
    cfg.safety.ot_ut_persist_ms = 1000U;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&cfg, false, &allow_phys));

    /* Zero pack_v_plaus_tol_mv & zero skew MUST fail explicitly (never silently disable plausibility) */
    kr_cfg_build_simulation_default(&cfg);
    cfg.safety.pack_v_plaus_tol_mv = 0U;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&cfg, false, &allow_phys));

    kr_cfg_build_simulation_default(&cfg);
    cfg.safety.pack_v_max_skew_ms = 0U;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&cfg, false, &allow_phys));

    /* Negative acquisition plausibility tolerance explicitly rejected */
    kr_cfg_build_simulation_default(&cfg);
    memset(&aext, 0, sizeof(aext));
    aext.is_target_hw = false;
    aext.pack_v_plaus_tol_mv = -100L;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_afe_acq_init_ext(&cfg, &aext));

    /* Missing / NaN / Inf / negative prohibited calibration floats */
    kr_cfg_build_simulation_default(&cfg);
    cfg.calib.hv_divider_gain = (float32_t)NAN;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&cfg, false, &allow_phys));

    kr_cfg_build_simulation_default(&cfg);
    cfg.calib.analog_hall_sens_mv_per_a = (float32_t)INFINITY;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&cfg, false, &allow_phys));

    kr_cfg_build_simulation_default(&cfg);
    cfg.calib.ntc_beta_k = -3950.0f;
    cfg.crc32 = kr_cfg_compute_crc32(&cfg);
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_CFG, kr_cfg_validate_for_target(&cfg, false, &allow_phys));
}

void test_m10_numerical_overflow_nan_inf_and_chain_adsv_coverage(void) {
    kr_est_ext_cfg_t ecfg;
    kr_est_input_t ein;
    kr_est_output_t eout;
    kr_curr_accum_t acc;
    kr_calib_cfg_t cal;
    kr_pack_v_sample_t psamp;
    kr_adi_emu_t emu;
    kr_isospi_ctx_t iso;
    kr_isospi_cfg_t iso_cfg;
    kr_adi_chain_cfg_t ccfg;
    kr_adi_chain_ctx_t chain;
    int32_t s_uv[KR_PACK_SERIES_GROUPS];
    kr_meas_status_t s_st[KR_PACK_SERIES_GROUPS];

    /* Estimator NaN/Inf & invalid SOC extremes */
    memset(&ecfg, 0, sizeof(ecfg));
    ecfg.model = KR_EST_MODEL_PACK_2RC_EKF;
    kr_est_build_synthetic_p42a_params(&ecfg.params);
    ecfg.is_target_hw = false;
    ecfg.calib_calibrated = true;
    ecfg.init_soc_frac = 0.5f;
    ecfg.max_meas_age_ms = 250U;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_state_est_init_ext(&ecfg));

    memset(&ein, 0, sizeof(ein));
    ein.now_ms = 10UL;
    ein.inputs_valid = true;
    ein.dt_s = 0.1f;
    ein.pack_curr_a = (float32_t)NAN;
    ein.pack_v_v = 468.0f;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_state_est_step(&ein, &eout));
    TEST_ASSERT_FALSE(eout.soc_valid);

    ein.now_ms = 110UL;
    ein.pack_curr_a = 10.0f;
    ein.pack_v_v = (float32_t)INFINITY;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_DATA, kr_state_est_step(&ein, &eout));
    TEST_ASSERT_FALSE(eout.soc_valid);

    /* Sensor NaN/negative gain & uncalibrated rejection */
    memset(&cal, 0, sizeof(cal));
    cal.calibrated = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_pack_v(&cal, 4500L, 10UL, &psamp));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, psamp.status);
    cal.calibrated = true;
    cal.hv_divider_gain = (float32_t)NAN;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_sensor_convert_pack_v(&cal, 4500L, 10UL, &psamp));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_INVALID, psamp.status);

    /* 64-bit accumulator positive/negative overflow clamp & dt==0 */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_init(&acc));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 100UL, 0L, KR_MEAS_VALID));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 100UL, 50000L, KR_MEAS_VALID));
    acc.cum_charge_ma_ms = INT64_MAX - 10LL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 110UL, 50000L, KR_MEAS_VALID));
    TEST_ASSERT_EQUAL_INT64(INT64_MAX, acc.cum_charge_ma_ms);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 115UL, -50000L, KR_MEAS_VALID));
    acc.cum_charge_ma_ms = INT64_MIN + 10LL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, 120UL, -50000L, KR_MEAS_VALID));
    TEST_ASSERT_EQUAL_INT64(INT64_MIN, acc.cum_charge_ma_ms);

    /* Cover previously uncalled kr_adi_chain_start_adsv() on emulated chain */
    (void)kr_platform_init();
    (void)kr_platform_hr_time_init();
    kr_adi_emu_init(&emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_set_synthetic_pack(&emu, 3650000L, 100L);
    kr_adi_emu_attach(&emu);
    kr_isospi_get_default_cfg(&iso_cfg, 1U);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_isospi_init(&iso, &iso_cfg));
    kr_adi_chain_build_candidate_130s4p_cfg(&ccfg, 1U);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_init(&chain, &iso, &ccfg));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_reset_ccnt(&chain));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_start_adsv(&chain, false, false, 0U));
    kr_host_advance_time_us(1500UL);
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_chain_read_all_s_cells(&chain, s_uv, s_st));
    TEST_ASSERT_EQUAL_INT(KR_MEAS_VALID, s_st[0]);
    kr_host_set_spi_backend(NULL);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_m10_cfg_topology_mapping_crc_origin_and_variant_boundaries);
    RUN_TEST(test_m10_cfg_thresholds_zero_plausibility_and_nan_inf_guards);
    RUN_TEST(test_m10_numerical_overflow_nan_inf_and_chain_adsv_coverage);
    return UNITY_END();
}
