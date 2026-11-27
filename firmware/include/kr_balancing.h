// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_balancing.h
 * @brief Passive Cell Balancing Selection, Session Management & Supervision Contracts.
 *
 * Unknown Slave bleed hardware parameters (`!hw_cfg->bal_hw_verified`) unconditionally
 * inhibit physical balancing authorization. Requested vs observed masks remain separate,
 * and physical target DCC outputs remain inhibited until hardware verification closes.
 */

#ifndef KR_BALANCING_H
#define KR_BALANCING_H

#include "kr_bms_sm.h"
#include "kr_cfg.h"
#include "kr_data_mgr.h"
#include "kr_op_limits.h"
#include "kr_safety.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Passive balancing session state machine. */
typedef enum {
    KR_BAL_STATE_DISABLED = 0U,
    KR_BAL_STATE_UNAVAILABLE = 1U,
    KR_BAL_STATE_IDLE = 2U,
    KR_BAL_STATE_ELIGIBILITY_CHECK = 3U,
    KR_BAL_STATE_REQUEST_PENDING = 4U,
    KR_BAL_STATE_SIMULATED_ACTIVE = 5U,
    KR_BAL_STATE_READBACK_PENDING = 6U,
    KR_BAL_STATE_INHIBITED = 7U,
    KR_BAL_STATE_FAULTED = 8U
} kr_bal_state_t;

/** @brief Explicit inhibit / rejection / diagnostic codes. */
typedef enum {
    KR_BAL_REASON_NONE = 0U,
    KR_BAL_REASON_HW_UNVERIFIED = 1U,
    KR_BAL_REASON_DISABLED_BY_CFG = 2U,
    KR_BAL_REASON_SAFETY_FAULT = 3U,
    KR_BAL_REASON_BMS_STATE_BLOCKED = 4U,
    KR_BAL_REASON_MEAS_INVALID = 5U,
    KR_BAL_REASON_MEAS_STALE = 6U,
    KR_BAL_REASON_TEMP_OUT_OF_RANGE = 7U,
    KR_BAL_REASON_CURRENT_TOO_HIGH = 8U,
    KR_BAL_REASON_RELAX_DWELL_PENDING = 9U,
    KR_BAL_REASON_SPREAD_BELOW_THRESH = 10U,
    KR_BAL_REASON_SESSION_TIMEOUT = 11U,
    KR_BAL_REASON_COOLDOWN_ACTIVE = 12U,
    KR_BAL_REASON_INVALID_MAPPING = 13U,
    KR_BAL_REASON_REQ_STALE_OR_EXPIRED = 14U,
    KR_BAL_REASON_CFG_MISMATCH = 15U,
    KR_BAL_REASON_READBACK_MISMATCH = 16U,
    KR_BAL_REASON_UNINTENDED_ACTIVE = 17U,
    KR_BAL_REASON_STATE_UNVERIFIABLE = 18U,
    KR_BAL_REASON_COMM_LOSS = 19U
} kr_bal_reason_t;

/** @brief Versioned passive balancing parameter configuration (explicitly tagged provenance). */
typedef struct {
    kr_ctrl_provenance_t provenance;
    bool is_target_hw;
    bool sim_allow_logical_bal;        /**< Ignored strictly whenever is_target_hw == true. */
    bool enabled;
    uint16_t start_delta_mv;           /**< Hysteresis turn-on delta above V_min [mV]. */
    uint16_t stop_delta_mv;            /**< Hysteresis keep-on delta (< start_delta_mv). */
    uint16_t min_cell_mv;              /**< Floor below which no cell is bled [mV]. */
    uint16_t max_cell_mv;
    int32_t max_abs_curr_ma;           /**< Rest / quasi-static current threshold [mA]. */
    uint32_t relax_dwell_ms;           /**< Required quiet time before activating session. */
    int16_t min_temp_ddegc;            /**< Minimum cell temp allowing balancing [0.1 degC]. */
    int16_t max_temp_ddegc;            /**< Maximum cell temp allowing balancing [0.1 degC]. */
    uint16_t max_meas_age_ms;
    uint32_t max_session_ms;           /**< Bounded session timeout before mandatory cooldown. */
    uint32_t cooldown_ms;
    uint16_t req_ttl_ms;               /**< Bounded request validity lifetime for Task_AfeAcq. */
    uint8_t max_concurrent_per_ic;
    uint16_t max_concurrent_pack;
    uint16_t meas_uncert_v_mv;
} kr_bal_cfg_t;

/** @brief Combined initialization structure anchoring config bundle & balancing policy. */
typedef struct {
    const kr_cfg_bundle_t *sys_cfg;
    kr_bal_cfg_t bal_cfg;
} kr_bal_ext_cfg_t;

/** @brief Build fail-closed unverified target balancing policy (disabled/unverified). */
void kr_bal_build_target_unverified_cfg(kr_bal_cfg_t *cfg_out);

/** @brief Build explicitly labeled synthetic balancing configuration for Host & SIL ONLY. */
void kr_bal_build_sim_default_cfg(kr_bal_cfg_t *cfg_out);

/** @brief Initialize balancing controller with target fail-closed defaults (preserves baseline ABI). */
kr_status_t kr_bal_init(const kr_cfg_bundle_t *cfg);

/** @brief Extended balancing initialization validating mapping, hysteresis, and provenance. */
kr_status_t kr_bal_init_ext(const kr_bal_ext_cfg_t *ext);

/**
 * @brief compatibility balancing compute entry (uses internal NULL feedback defaults).
 * @note Never enables any unused AFE channel bit or when fault/temp/mute inhibits apply.
 */
kr_status_t kr_bal_compute(uint32_t now_ms,
                           const kr_bms_sm_output_t *sm_state,
                           const kr_cell_v_snapshot_t *cell_v,
                           const kr_temp_snapshot_t *temp,
                           const kr_safety_snapshot_t *safety,
                           kr_bal_snapshot_t *bal_out);

/**
 * @brief Full cyclic evaluation: selection, mapping projection, session SM, request handoff,
 *        and readback supervision against `Task_AfeAcq` feedback.
 */
kr_status_t kr_bal_eval(uint32_t now_ms,
                        const kr_cell_v_snapshot_t *cell_v,
                        const kr_temp_snapshot_t *temp,
                        const kr_pack_snapshot_t *pack,
                        const kr_safety_snapshot_t *safety,
                        const kr_bal_afe_fb_t *afe_fb,
                        kr_bal_snapshot_t *bal_out,
                        kr_bal_afe_req_t *req_out,
                        kr_bal_safety_obs_t *obs_out);

/** @brief Project logical 130-group request mask onto physical config-validated AFE DCC masks. */
kr_status_t kr_bal_project_sg_mask_to_afe(const kr_hw_cfg_t *hw,
                                          const uint32_t sg_mask[KR_BITMAP_WORDS_130],
                                          uint16_t dev_dcc_out[KR_AFE_COUNT_MAX],
                                          bool *clipped_invalid_out);

/** @brief Query whether physical slave bleed hardware is verified and authorized. */
bool kr_bal_hw_authorized(void);

/** @brief Query current session state machine state cleanly. */
kr_bal_state_t kr_bal_get_state(void);

#ifdef __cplusplus
}
#endif

#endif /* KR_BALANCING_H */
