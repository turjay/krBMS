// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_state_est.h
 * @brief Pack-level State Estimation interface (CC + OCV Init + 1RC/2RC EKF + SOH, pack-level estimator architecture).
 *
 * Strictly advisory: SOC/SOH estimation never gates or replaces direct electrical protections.
 */

#ifndef KR_STATE_EST_H
#define KR_STATE_EST_H

#include "kr_cfg.h"
#include "kr_curr_integ.h"
#include "kr_data_mgr.h"
#include "kr_est_model.h"
#include "kr_soh.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Pack-equivalent ECM topology candidate under MATLAB R2025b trade study. */
typedef enum {
    KR_EST_MODEL_NONE = 0U,
    KR_EST_MODEL_PACK_1RC_EKF = 1U,
    KR_EST_MODEL_PACK_2RC_EKF = 2U,
    KR_EST_MODEL_COULOMB_COUNT = 3U
} kr_est_model_t;

/** @brief Explicit estimator health & validity state. */
typedef enum {
    KR_EST_STATE_UNINITIALIZED = 0U,
    KR_EST_STATE_INITIALIZING = 1U,
    KR_EST_STATE_VALID = 2U,
    KR_EST_STATE_DEGRADED = 3U,
    KR_EST_STATE_STALE = 4U,
    KR_EST_STATE_DIVERGED = 5U,
    KR_EST_STATE_UNAVAILABLE = 6U
} kr_est_state_t;

/** @brief Input bundle for one discrete estimation step (preserves per-domain timestamps). */
typedef struct {
    uint32_t now_ms;
    float32_t dt_s;
    float32_t pack_curr_a;             /**< Positive = discharge per pack current sign convention. */
    float32_t pack_v_v;                /**< 130s4p summed or HV divider pack voltage. */
    float32_t cell_avg_temp_c;
    bool inputs_valid;
    bool pack_relaxed_for_ocv;
} kr_est_input_t;

/** @brief Output structure containing explicit validity, confidence, and limits. */
typedef struct {
    float32_t soc_pct;
    float32_t soh_cap_pct;
    float32_t soh_res_pct;
    float32_t est_r0_mohm;
    float32_t innovation_v;
    uint8_t soc_confidence_pct;
    uint8_t soh_confidence_pct;
    bool soc_valid;
    bool soh_valid;
    bool numerical_fallback_active;
} kr_est_output_t;

/** @brief Extended estimator configuration isolating target vs host synthetic calibration. */
typedef struct {
    kr_est_model_t model;
    kr_est_model_params_t params;
    bool is_target_hw;
    bool calib_calibrated;
    bool allow_soh_update;             /**< False when synthetic synthetic model params are uncalibrated. */
    float32_t init_soc_frac;           /**< [0.0f..1.0f]; if < 0, wait for rest OCV init or 0.5f. */
    uint16_t max_meas_age_ms;
} kr_est_ext_cfg_t;

/** @brief Extended diagnostic state exposed cleanly for verification and Data Manager. */
typedef struct {
    kr_est_state_t est_state;
    kr_est_model_t active_model;
    kr_est_provenance_t provenance;
    float32_t soc_frac;
    float32_t v_rc1_v;
    float32_t v_rc2_v;
    float32_t v_pred_v;
    float32_t innovation_v;
    float32_t p_soc;
    uint8_t consecutive_outliers;
    uint32_t step_count;
    uint32_t divergence_count;
    bool ocv_initialized;
    bool soh_cap_valid;
    bool soh_res_valid;
} kr_est_diag_t;

/** @brief Initialize pack-level estimator (preserves baseline signature; defaults to synthetic params on host). */
kr_status_t kr_state_est_init(kr_est_model_t model, const kr_calib_cfg_t *calib);

/** @brief Extended estimator initialization with explicit parameter provenance & HW gate. */
kr_status_t kr_state_est_init_ext(const kr_est_ext_cfg_t *cfg);

/** @brief Execute one float32 estimation step with NaN/Inf/covariance-divergence guards. */
kr_status_t kr_state_est_step(const kr_est_input_t *in, kr_est_output_t *out);

/** @brief Execute extended step supporting multi-rate delta charge & full Data Manager snapshots. */
kr_status_t kr_state_est_eval_snapshots(uint32_t now_ms,
                                        const kr_cell_v_snapshot_t *cell_v,
                                        const kr_temp_snapshot_t *temp,
                                        const kr_pack_snapshot_t *pack,
                                        bool dm_read_ok,
                                        kr_est_snapshot_t *est_out);

/** @brief Reset filter covariance and divergence state cleanly to safe initial bounds. */
kr_status_t kr_state_est_reset(float32_t soc_frac);

/** @brief Read read-only internal EKF/SOH diagnostics. */
kr_status_t kr_state_est_get_diag(kr_est_diag_t *diag_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_STATE_EST_H */
