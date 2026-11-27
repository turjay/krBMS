// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_op_limits.h
 * @brief Battery Operating Current Limits (DCL & CCL) Configuration and Deterministic Derating API.
 *
 * Strictly advisory operating recommendations only:
 *  - DCL and CCL are nonnegative magnitudes [mA] (`0` = zero current recommended).
 * - Separate from signed pack current (`+ = discharge, - = charge`) per pack current sign convention.
 *  - Separate from mandatory safety protection (never delays or overrides `kr_safety_sup`).
 * - Zero unverified physical current-limit claims.
 */

#ifndef KR_OP_LIMITS_H
#define KR_OP_LIMITS_H

#include "kr_cfg.h"
#include "kr_data_mgr.h"
#include "kr_safety.h"
#include "kr_state_est.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KR_OPLIM_SCHEMA_MAJOR      (1U)
#define KR_OPLIM_SCHEMA_MINOR      (0U)
#define KR_OPLIM_LUT_MAX_PTS       (8U)
#define KR_OPLIM_ABS_MAX_CURR_MA   (300000UL)

/** @brief Explicit evidence provenance for control limits and balancing configs. */
typedef enum {
    KR_CTRL_PROV_UNSPECIFIED = 0U,
    KR_CTRL_PROV_SYNTHETIC_SIM = 1U,
    KR_CTRL_PROV_HW_ENGINEERING = 2U,
    KR_CTRL_PROV_PHYSICALLY_VALIDATED = 3U
} kr_ctrl_provenance_t;

/** @brief Explicit validity states distinguishing zero limit from unavailable calculation. */
typedef enum {
    KR_OPLIM_STATE_UNINITIALIZED = 0U,
    KR_OPLIM_STATE_UNAVAILABLE = 1U,
    KR_OPLIM_STATE_INVALID_INPUT = 2U,
    KR_OPLIM_STATE_STALE_INPUT = 3U,
    KR_OPLIM_STATE_INHIBITED = 4U,
    KR_OPLIM_STATE_VALID_DEGRADED_EST = 5U,
    KR_OPLIM_STATE_VALID_FULL = 6U
} kr_oplim_state_t;

/** @brief Primary limiting factor or inhibition cause. */
typedef enum {
    KR_OPLIM_REASON_NONE = 0U,
    KR_OPLIM_REASON_HW_CAP = 1U,
    KR_OPLIM_REASON_CELL_V_LOW = 2U,
    KR_OPLIM_REASON_CELL_V_HIGH = 3U,
    KR_OPLIM_REASON_TEMP_LOW = 4U,
    KR_OPLIM_REASON_TEMP_HIGH = 5U,
    KR_OPLIM_REASON_SOC_LOW = 6U,
    KR_OPLIM_REASON_SOC_HIGH = 7U,
    KR_OPLIM_REASON_SOH_CAP = 8U,
    KR_OPLIM_REASON_SOH_RES = 9U,
    KR_OPLIM_REASON_SAFETY_INHIBIT = 10U,
    KR_OPLIM_REASON_INPUT_INVALID = 11U,
    KR_OPLIM_REASON_INPUT_STALE = 12U,
    KR_OPLIM_REASON_CONFIG_UNVERIFIED = 13U,
    KR_OPLIM_REASON_RATE_LIMIT_RELAX = 14U
} kr_oplim_reason_t;

/** @brief Strictly ordered, clamped piecewise-linear lookup table. */
typedef struct {
    uint8_t count;                     /**< Valid breakpoints in [2 .. KR_OPLIM_LUT_MAX_PTS]. */
    int32_t x[KR_OPLIM_LUT_MAX_PTS];   /**< Strictly ascending independent axis. */
    uint32_t y_ma[KR_OPLIM_LUT_MAX_PTS]; /**< Bounded limit magnitude [mA]. */
} kr_oplim_lut_t;

/** @brief Versioned battery operating-limit configuration. */
typedef struct {
    uint16_t schema_major;
    uint16_t schema_minor;
    uint32_t config_id;
    kr_ctrl_provenance_t provenance;
    bool is_target_hw;
    bool target_hw_authorized;         /**< Must remain false until HW/cell testing closes. */
    uint32_t hw_max_dcl_ma;
    uint32_t hw_max_ccl_ma;
    uint16_t max_meas_age_ms;
    uint16_t max_est_age_ms;
    uint16_t meas_uncert_v_mv;         /**< Worst-case voltage margin subtracted/added [mV]. */
    int16_t meas_uncert_t_ddegc;       /**< Worst-case temperature margin [0.1 degC]. */
    kr_oplim_lut_t dcl_v_lut;          /**< x = min_cell_mv [mV], y = dcl [mA]. */
    kr_oplim_lut_t dcl_t_lut;          /**< x = worst_temp_ddegc [0.1 degC], y = dcl [mA]. */
    kr_oplim_lut_t ccl_v_lut;          /**< x = max_cell_mv [mV], y = ccl [mA]. */
    kr_oplim_lut_t ccl_t_lut;          /**< x = worst_temp_ddegc [0.1 degC], y = ccl [mA]. */
    kr_oplim_lut_t dcl_soc_lut;        /**< x = soc_dpct [0.1 % -> 0..1000], y = dcl [mA]. */
    kr_oplim_lut_t ccl_soc_lut;        /**< x = soc_dpct [0.1 % -> 0..1000], y = ccl [mA]. */
    bool use_soc_derating;
    bool use_soh_derating;
    uint32_t max_relax_ma_per_s;       /**< 0 = disabled; restrictions NEVER rate-limited. */
} kr_op_limits_cfg_t;

/** @brief Complete DCL/CCL operating-limit recommendation output. */
typedef struct {
    uint32_t dcl_ma;                   /**< Nonnegative discharge magnitude limit [mA]. */
    uint32_t ccl_ma;                   /**< Nonnegative charge magnitude limit [mA]. */
    kr_oplim_state_t state;
    bool valid;                        /**< True only when mandatory inputs & config are valid. */
    kr_ctrl_provenance_t provenance;
    uint32_t generation;
    uint32_t config_id;
    uint32_t eval_timestamp_ms;
    uint32_t src_cell_v_ts_ms;
    uint32_t src_temp_ts_ms;
    uint32_t src_safety_ts_ms;
    uint32_t src_est_ts_ms;
    kr_oplim_reason_t dcl_reason;
    kr_oplim_reason_t ccl_reason;
    uint8_t dcl_limiting_ch;           /**< Global SG or sensor index responsible for DCL. */
    uint8_t dcl_limiting_seg;          /**< Segment index 0..4 (or 0xFF if pack/est). */
    uint8_t ccl_limiting_ch;           /**< Global SG or sensor index responsible for CCL. */
    uint8_t ccl_limiting_seg;          /**< Segment index 0..4 (or 0xFF if pack/est). */
    bool dcl_inhibited;
    bool ccl_inhibited;
    kr_oplim_reason_t inhibit_reason;
    bool est_used;
    bool soh_used;
} kr_op_limits_out_t;

/** @brief Populate fail-closed unverified target hardware configuration (`0 mA`, unauthorized). */
void kr_op_limits_build_target_unverified_cfg(kr_op_limits_cfg_t *cfg_out);

/** @brief Populate explicitly labeled synthetic configuration for Host & SIL verification ONLY. */
void kr_op_limits_build_sim_default_cfg(kr_op_limits_cfg_t *cfg_out);

/** @brief Validate LUT ordering, limits, uncertainties, and provenance consistency. */
kr_status_t kr_op_limits_validate_cfg(const kr_op_limits_cfg_t *cfg);

/** @brief Initialize static operating-limit evaluator cleanly. */
kr_status_t kr_op_limits_init(const kr_op_limits_cfg_t *cfg);

/** @brief Query initialization state. */
bool kr_op_limits_is_initialized(void);

/**
 * @brief Deterministically evaluate DCL and CCL from worst-case valid measurements,
 *        mandatory safety status, and optionally qualified SOC/SOH estimates.
 */
kr_status_t kr_op_limits_eval(uint32_t now_ms,
                              const kr_cell_v_snapshot_t *cell_v,
                              const kr_temp_snapshot_t *temp,
                              const kr_pack_snapshot_t *pack,
                              const kr_safety_snapshot_t *safety,
                              const kr_est_snapshot_t *est,
                              kr_op_limits_out_t *out);

#ifdef __cplusplus
}
#endif

#endif /* KR_OP_LIMITS_H */
