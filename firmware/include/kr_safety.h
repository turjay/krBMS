// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_safety.h
 * @brief Safety Supervisor, Fault Management, Diagnostics, and Fail-Closed SDC Request APIs.
 *
 * Strictly separates logical shutdown request (`logical_ams_in_ok_req`) from confirmed
 * physical SDC state and hardware latch ownership (`SN74HC74` + `IM06DGR`).
 */

#ifndef KR_SAFETY_H
#define KR_SAFETY_H

#include "kr_afe_acq.h"
#include "kr_cfg.h"
#include "kr_data_mgr.h"
#include "kr_fault_event.h"
#include "kr_fault_mgr.h"
#include "kr_fault_types.h"
#include "kr_soa.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Explicit 5-state separation for SDC & Safety Interface foundation. */
typedef struct {
    bool logical_ams_healthy;             /**< Supervisor logical health evaluation. */
    bool logical_ams_in_ok_req;           /**< Supervisor decision (false = shutdown requested). */
    bool hw_cfg_valid;                    /**< Hardware config structurally & provenance valid. */
    bool hw_outputs_authorized;           /**< False unless TARGET_HW_VERIFIED & buffer verified. */
    bool physical_sdc_state_known;        /**< True only when confirmed physical feedback exists. */
    bool physical_sdc_closed;             /**< Confirmed physical loop closed state (if known). */
    bool ext_latch_state_known;           /**< True only if confirmed external latch feedback exists. */
    bool ext_latch_open;                  /**< True when external HW latch is open/tripped. */
    bool fault_latch_sw_active;           /**< Software critical fault latch status. */
} kr_sdc_if_state_t;

/** @brief Explicit SDC interface authorization state (logical vs physical separation). */
typedef struct {
    bool logical_ams_in_ok_req;        /**< Supervisor decision (false = open shutdown request). */
    bool hw_output_driver_enabled;     /**< False until TARGET_HW_VERIFIED & buffer verified. */
    bool sdc_state_known;
    bool fault_latch_sw_active;
} kr_sdc_auth_state_t;

/** @brief Balancing safety & availability observations consumed by Safety Supervisor. */
typedef struct {
    bool unavailable;
    bool cmd_rejected;
    bool not_achieved;
    bool unintended_active;
    bool state_unverifiable;
    bool readback_mismatch;
} kr_bal_safety_obs_t;

/** @brief Extended initialization context isolating host simulation vs target hardware. */
typedef struct {
    bool is_target_hw;
    bool hw_outputs_authorized;
    bool sim_allow_logical_auth;       /**< Strictly ignored when is_target_hw == true. */
} kr_safety_ext_cfg_t;

/** @brief Complete cyclic Safety Supervisor input structure. */
typedef struct {
    const kr_cell_v_snapshot_t *cell_v;
    const kr_temp_snapshot_t *temp;
    const kr_pack_snapshot_t *pack;
    const kr_afe_chain_diag_t *afe_diag;
    const kr_acq_diag_obs_t *acq_obs;
    const kr_bal_safety_obs_t *bal_obs;
    bool data_mgr_read_ok;
    bool sys_mon_all_healthy;
    bool can_bus_off;
    bool est_diverged;
    bool self_test_passed;
    bool charger_present;
    bool shutdown_requested;
    bool ext_latch_known;
    bool ext_latch_active;
} kr_safety_eval_in_t;

/** @brief Initialize fail-closed SDC safety interface (zero physical pin actuation). */
kr_status_t kr_sdc_if_init(bool hw_cfg_valid, bool hw_outputs_authorized);

/** @brief Permanently assert software critical fault latch in SDC interface until reset/init. */
kr_status_t kr_sdc_if_latch_sw_fault(void);

/** @brief Update confirmed external latch feedback status (unknown unless verified HW input). */
kr_status_t kr_sdc_if_set_ext_latch_state(bool known, bool ext_latch_open);

/** @brief Read full 5-concern safety interface state snapshot. */
kr_status_t kr_sdc_if_get_state(kr_sdc_if_state_t *state_out);

/** @brief Initialize safety supervisor & diagnostic fault table (starts fail-closed, target mode). */
kr_status_t kr_safety_init(const kr_cfg_bundle_t *cfg, bool hw_outputs_authorized);

/** @brief Extended safety supervisor initialization with explicit target vs host-SIL mode. */
kr_status_t kr_safety_init_ext(const kr_cfg_bundle_t *cfg, const kr_safety_ext_cfg_t *ext);

/** @brief Query whether safety supervisor has completed valid initialization. */
bool kr_safety_is_initialized(void);

/**
 * @brief Compatibility safety evaluation wrapper (defaults healthy diag if non-null).
 */
kr_status_t kr_safety_eval(uint32_t now_ms,
                           const kr_cell_v_snapshot_t *cell_v,
                           const kr_temp_snapshot_t *temp,
                           const kr_pack_snapshot_t *pack,
                           bool sys_mon_all_healthy,
                           kr_safety_snapshot_t *safety_out);

/**
 * @brief Full deterministic safety evaluation independent of SOC/SOH and CAN status.
 * @note Never blocks indefinitely; updates SOA, persistence, latch, BMS SM, SDC req, and freeze-frame ring.
 */
kr_status_t kr_safety_eval_ext(uint32_t now_ms,
                               const kr_safety_eval_in_t *in,
                               kr_safety_snapshot_t *safety_out);

/** @brief Set logical shutdown output request (hardware pin remains disabled if unauthorized). */
kr_status_t kr_sdc_if_set_request(bool logical_ams_in_ok_req, kr_sdc_auth_state_t *auth_out);

/** @brief Read whether a safety-critical fault is latched (cannot be cleared via CAN). */
bool kr_safety_is_fault_latched(void);

/** @brief Inspect latest BMS state-machine state index & permissions (cast to kr_bms_state_t). */
kr_status_t kr_safety_get_sm_state(uint8_t *state_out,
                                   bool *logical_ams_in_permitted_out,
                                   bool *charging_active_out);

/** @brief Inspect latest SOA evaluation result snapshot. */
kr_status_t kr_safety_get_soa_result(kr_soa_result_t *soa_out);

/** @brief Inspect internal Fault Manager table (read-only diagnostics/tests). */
const kr_fault_mgr_ctx_t *kr_safety_get_fault_mgr(void);

/** @brief Pop next freeze-frame event from static supervisor ring buffer. */
kr_status_t kr_safety_pop_event(kr_fault_event_t *evt_out);

/** @brief Inspect first critical fault freeze-frame and ring overflow count. */
kr_status_t kr_safety_get_event_stats(uint16_t *pending_count_out,
                                      uint32_t *overflow_count_out,
                                      const kr_fault_event_t **first_critical_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_SAFETY_H */
