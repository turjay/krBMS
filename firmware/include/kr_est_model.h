// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_est_model.h
 * @brief OCV-SOC lookup/derivative table and 130s4p synthetic/calibrated ECM parameters.
 */

#ifndef KR_EST_MODEL_H
#define KR_EST_MODEL_H

#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KR_OCV_MAX_POINTS (21U)

/** @brief Explicit provenance tag separating synthetic/literature ECM curves from HW-calibrated data. */
typedef enum {
    KR_EST_PROV_UNSPECIFIED = 0U,
    KR_EST_PROV_SYNTHETIC_LIT = 1U,     /**< Synthetic / literature-anchored. */
    KR_EST_PROV_LAB_CHARACTERIZED = 2U  /**< Experimentally identified P42A OCV/HPPC curves. */
} kr_est_provenance_t;

/** @brief Monotonic piecewise-linear pack-level OCV-SOC lookup table. */
typedef struct {
    uint8_t count;
    kr_est_provenance_t provenance;
    float32_t soc_bp[KR_OCV_MAX_POINTS];
    float32_t pack_v[KR_OCV_MAX_POINTS];
    float32_t ref_temp_c;
    float32_t d_ocv_dT_pack_v_per_c;
} kr_ocv_table_t;

/** @brief Complete 130s4p pack-equivalent ECM & EKF parameterization. */
typedef struct {
    kr_est_provenance_t provenance;
    kr_ocv_table_t ocv;
    float32_t q_nom_ah;       /**< 16.8 Ah for 4p Molicel P42A typ. */
    float32_t eta_chg;        /**< Charge Coulombic efficiency (1.0f nominal). */

    /* 1RC Parameters (pack-equivalent: R*(130/4), C*(4/130)) */
    float32_t rc1_r0_ohm;
    float32_t rc1_r1_ohm;
    float32_t rc1_c1_f;

    /* 2RC Parameters */
    float32_t rc2_r0_ohm;
    float32_t rc2_r1_ohm;
    float32_t rc2_c1_f;
    float32_t rc2_r2_ohm;
    float32_t rc2_c2_f;

    /* Filter Tuning & Numerical Safety Bounds */
    float32_t p0_soc;
    float32_t p0_vrc;
    float32_t q_soc;
    float32_t q_vrc_1rc;
    float32_t q_vrc_2rc;
    float32_t r_meas_v2;
    float32_t s_min_v2;
    float32_t max_innov_v;
    float32_t p_min_soc;
    float32_t p_max_soc;
    float32_t p_max_vrc;
} kr_est_model_params_t;

/** @brief Populate synthetic/literature-anchored P42A 130s4p parameter set (matches MATLAB reference model). */
void kr_est_build_synthetic_p42a_params(kr_est_model_params_t *out);

/** @brief Validate OCV breakpoints (strictly increasing SOC in [0,1] and non-decreasing pack_v). */
kr_status_t kr_ocv_validate_table(const kr_ocv_table_t *tbl);

/** @brief Evaluate clamped piecewise-linear pack OCV [V] and analytical derivative dOCV/dSOC [V]. */
kr_status_t kr_ocv_eval(const kr_ocv_table_t *tbl,
                        float32_t soc,
                        float32_t *pack_v_out,
                        float32_t *docv_dsoc_out);

/** @brief Evaluate derivative dOCV/dSOC [V per unit SOC] at `soc`. */
kr_status_t kr_ocv_deriv(const kr_ocv_table_t *tbl,
                         float32_t soc,
                         float32_t *docv_dsoc_out);

/** @brief Invert clamped pack voltage [V] to equilibrium SOC [0, 1] when rest gates hold. */
kr_status_t kr_ocv_inv_lookup(const kr_ocv_table_t *tbl,
                              float32_t pack_v,
                              float32_t *soc_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_EST_MODEL_H */
