// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_sensor_if.h
 * @brief Hardware-independent sensor backend abstraction contracts (Current, Pack V, Temperature).
 *
 * Unknown calibration parameters (e.g., unresolved NRSE104 10k vs 100k or missing shunt/LEM IPN)
 * explicitly force KR_MEAS_INVALID rather than emitting plausible synthetic numbers.
 */

#ifndef KR_SENSOR_IF_H
#define KR_SENSOR_IF_H

#include "kr_cfg.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Validated current sample with explicit backend provenance and uncertainty. */
typedef struct {
    int32_t current_ma;                /**< Positive = discharge, negative = charge. */
    kr_meas_status_t status;
    kr_curr_backend_t backend;
    uint32_t timestamp_ms;
    uint16_t est_error_bound_ma;
    bool hw_oc_flag;
} kr_curr_sample_t;

/** @brief Validated pack voltage sample (HV divider vs summed cells). */
typedef struct {
    int32_t pack_mv;
    kr_meas_status_t status;
    uint32_t timestamp_ms;
    uint16_t est_error_bound_mv;
} kr_pack_v_sample_t;

/** @brief Validated temperature conversion result. */
typedef struct {
    int16_t temp_ddegc;                /**< Degrees Celsius * 10 (e.g., 600 = 60.0 degC). */
    kr_meas_status_t status;
    uint32_t timestamp_ms;
    uint16_t est_error_bound_ddegc;
} kr_temp_sample_t;

/** @brief Raw ratiometric AUX voltage inputs for one NTC sensor channel. */
typedef struct {
    uint16_t gpio_mv;
    uint16_t vref2_mv;
    uint32_t raw_acq_timestamp_ms;
    bool raw_valid;
} kr_ntc_raw_t;

/**
 * @brief Convert raw current reading from the active backend using verified calibration.
 * @param calib Pointer to active calibration config (if !calib->calibrated -> KR_MEAS_INVALID).
 * @param backend Selected backend (ADBMS2950, ANALOG_HALL, or SIMULATION).
 * @param raw_signed_input Raw ADC counts or mV depending on backend.
 * @param vref_meas_mv Measured Vref for Hall backend (0U if unused).
 * @param hw_oc_asserted Hardware OCD/OCx indicator state.
 * @param now_ms Acquisition timestamp.
 * @param sample_out Output validated sample.
 * @return KR_OK on API execution; inspect sample_out->status for data validity.
 */
kr_status_t kr_sensor_convert_current(const kr_calib_cfg_t *calib,
                                      kr_curr_backend_t backend,
                                      int32_t raw_signed_input,
                                      uint16_t vref_meas_mv,
                                      bool hw_oc_asserted,
                                      uint32_t now_ms,
                                      kr_curr_sample_t *sample_out);

/**
 * @brief Convert ratiometric NTC reading using configured method (Beta / Steinhart-Hart / LUT).
 * @note If calib->ntc_r25_ohm == 0U or calib->ntc_pullup_rp_ohm == 0U, sets KR_MEAS_INVALID.
 */
kr_status_t kr_sensor_convert_temp(const kr_calib_cfg_t *calib,
                                   const kr_ntc_raw_t *raw,
                                   kr_temp_sample_t *sample_out);

/**
 * @brief Convert scaled HV divider measurement to pack voltage (mV).
 * @note If calib->hv_divider_gain <= 0.0f or !calib->calibrated, sets KR_MEAS_INVALID.
 */
kr_status_t kr_sensor_convert_pack_v(const kr_calib_cfg_t *calib,
                                     int32_t divider_node_mv,
                                     uint32_t now_ms,
                                     kr_pack_v_sample_t *sample_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_SENSOR_IF_H */
