// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_calib.h
 * @brief Calibration provenance, uncertainty descriptors, and extended Beta/SH/LUT conversions.
 *
 * Strictly separates unconfigured, synthetic simulation, manufacturer-derived,
 * engineering-derived, and physically validated calibrations.
 */

#ifndef KR_CALIB_H
#define KR_CALIB_H

#include "kr_cfg.h"
#include "kr_sensor_if.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KR_NTC_LUT_MAX_POINTS (32U)

/** @brief Explicit provenance classification for calibration records. */
typedef enum {
    KR_CALIB_ORIGIN_UNCONFIGURED = 0U,
    KR_CALIB_ORIGIN_SYNTHETIC_SIM = 1U,
    KR_CALIB_ORIGIN_MFR_DERIVED = 2U,
    KR_CALIB_ORIGIN_HW_ENGINEERING = 3U,
    KR_CALIB_ORIGIN_PHYSICALLY_VALIDATED = 4U
} kr_calib_origin_t;

/** @brief Normalized engineering-unit tags for calibration records. */
typedef enum {
    KR_UNIT_NONE = 0U,
    KR_UNIT_MV = 1U,
    KR_UNIT_MA = 2U,
    KR_UNIT_DDEGC = 3U,
    KR_UNIT_OHM = 4U
} kr_unit_code_t;

/** @brief Explicit structured calibration & uncertainty record. */
typedef struct {
    uint16_t model_id;
    uint16_t version;
    kr_calib_origin_t origin;
    uint8_t backend_id;
    kr_unit_code_t unit_code;
    float32_t coeff[4];
    float32_t valid_in_min;
    float32_t valid_in_max;
    float32_t valid_out_min;
    float32_t valid_out_max;
    float32_t uncertainty;
} kr_calib_record_t;

/** @brief One point in a monotonic NTC lookup table (descending R_ohm with rising temp). */
typedef struct {
    uint32_t res_ohm;
    int16_t temp_ddegc;
} kr_ntc_lut_point_t;

/** @brief Bounded static NTC resistance-to-temperature lookup table. */
typedef struct {
    uint8_t count;
    kr_ntc_lut_point_t points[KR_NTC_LUT_MAX_POINTS];
} kr_ntc_lut_t;

/** @brief Steinhart-Hart 3-coefficient NTC model parameters (`1/T = A + B*ln(R) + C*(ln(R))^3`). */
typedef struct {
    float32_t coeff_a;
    float32_t coeff_b;
    float32_t coeff_c;
} kr_ntc_sh_coeff_t;

/**
 * @brief Validate calibration record metadata, coefficient finiteness, range bounds & origin.
 * @return KR_ERR_NOT_AUTHORIZED if synthetic simulation origin is presented to target hardware.
 */
kr_status_t kr_calib_validate_record(const kr_calib_record_t *rec, bool is_target_hw);

/** @brief Return true ONLY for physically validated calibration records. */
bool kr_calib_is_physically_validated(const kr_calib_record_t *rec);

/** @brief Build normalized calibration record summary from `kr_calib_cfg_t` & `kr_cfg_origin_t`. */
kr_status_t kr_calib_record_from_cfg(const kr_cfg_bundle_t *cfg,
                                     uint8_t domain_tag,
                                     kr_calib_record_t *rec_out);

/** @brief Validate monotonic NTC lookup table (`count >= 2`, strictly decreasing resistance). */
kr_status_t kr_calib_validate_ntc_lut(const kr_ntc_lut_t *lut);

/** @brief Convert ratiometric NTC reading using Steinhart-Hart equation with full fault guards. */
kr_status_t kr_sensor_convert_temp_sh(const kr_calib_cfg_t *calib,
                                      const kr_ntc_sh_coeff_t *sh,
                                      const kr_ntc_raw_t *raw,
                                      kr_temp_sample_t *sample_out);

/** @brief Convert ratiometric NTC reading using validated monotonic lookup table. */
kr_status_t kr_sensor_convert_temp_lut(const kr_calib_cfg_t *calib,
                                       const kr_ntc_lut_t *lut,
                                       const kr_ntc_raw_t *raw,
                                       kr_temp_sample_t *sample_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_CALIB_H */
