// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_afe_acq.h
 * @brief SPI/isoSPI transport, ADI device boundary, and acquisition cycle contracts.
 *
 * Reversible isoSPI chain failures shall never be masked silently; physical break
 * diagnostics remain directly visible to safety supervision (`FSG26 #90`).
 * Never holds Data Manager mutexes across SPI transactions or conversion waits.
 */

#ifndef KR_AFE_ACQ_H
#define KR_AFE_ACQ_H

#include "kr_adi_chain.h"
#include "kr_calib.h"
#include "kr_cfg.h"
#include "kr_data_mgr.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KR_ACQ_MAX_RECOVERY_RETRIES (2U)

/** @brief Cycle sub-phase executed inside Task_AfeAcq. */
typedef enum {
    KR_ACQ_PHASE_IDLE = 0U,
    KR_ACQ_PHASE_WAKE_AND_CFG_VERIFY = 1U,
    KR_ACQ_PHASE_CELL_VOLT_SCAN = 2U,
    KR_ACQ_PHASE_TEMP_AUX_SCAN = 3U,
    KR_ACQ_PHASE_OPEN_WIRE_DIAG = 4U,
    KR_ACQ_PHASE_PACK_MON_SCAN = 5U
} kr_acq_phase_t;

/** @brief Bounded acquisition state machine states. */
typedef enum {
    KR_ACQ_STATE_UNINIT = 0U,
    KR_ACQ_STATE_CFG_VALIDATE = 1U,
    KR_ACQ_STATE_DEV_INIT = 2U,
    KR_ACQ_STATE_WAKE_PENDING = 3U,
    KR_ACQ_STATE_CFG_CHECK = 4U,
    KR_ACQ_STATE_CONV_REQUEST = 5U,
    KR_ACQ_STATE_CONV_PENDING = 6U,
    KR_ACQ_STATE_READ_PENDING = 7U,
    KR_ACQ_STATE_RESP_VALIDATE = 8U,
    KR_ACQ_STATE_CONVERT_AND_PUB = 9U,
    KR_ACQ_STATE_DIAG_PENDING = 10U,
    KR_ACQ_STATE_RECOVERY = 11U,
    KR_ACQ_STATE_DEGRADED = 12U,
    KR_ACQ_STATE_UNAVAILABLE = 13U
} kr_acq_state_t;

/** @brief Aggregate isoSPI link & AFE diagnostic health structure. */
typedef struct {
    kr_comm_status_t status;
    uint32_t last_good_scan_ms;
    uint32_t pec_error_count;
    uint32_t ccnt_error_count;
    uint32_t retry_count;
    uint16_t active_chain_bitmap;      /**< Bit i=1 if AFE device i responded cleanly. */
    bool port_a_ok;
    bool port_b_ok;
    bool broken_chain_detected;        /**< True on any partial chain discontinuity (#90). */
    bool cfg_shadow_mismatch;
} kr_afe_chain_diag_t;

/** @brief Detailed device & pipeline diagnostic observation counters. */
typedef struct {
    uint32_t pec_errors;
    uint32_t ccnt_errors;
    uint32_t timeouts;
    uint32_t missing_dev_events;
    uint32_t partial_chain_events;
    uint32_t cfg_mismatches;
    uint32_t dev_resets;
    uint32_t open_wire_count;
    uint32_t redundancy_mismatches;
    uint32_t invalid_sensor_count;
    uint32_t unsupported_cap_events;
    uint32_t stale_events;
    uint32_t invalid_cal_events;
    uint32_t pub_fail_count;
    uint32_t pack_plaus_fail_count;
    bool port_a_fault_latched;
    bool port_b_fault_latched;
} kr_acq_diag_obs_t;

/** @brief Physical temperature sensor to AFE/AUX/MUX mapping descriptor. */
typedef struct {
    bool active;
    bool mux_present;                  /**< Must stay false unless Slave MUX verified. */
    uint8_t dev_idx;
    uint8_t aux_ch;                    /**< GPIO channel 0..9 on ADBMS6830B. */
    uint8_t mux_ch;
    uint8_t segment_index;             /**< 0..KR_PACK_SEGMENTS-1. */
    uint16_t covered_cell_count;
} kr_acq_temp_sensor_map_t;

/** @brief External runtime configuration binding (static contexts owned by caller/BSS). */
typedef struct {
    kr_isospi_ctx_t *isospi;
    const kr_isospi_cfg_t *isospi_cfg;
    const kr_adi_chain_cfg_t *chain_cfg;
    const kr_acq_temp_sensor_map_t *temp_map;
    uint16_t temp_map_count;
    bool use_redundant_s_adc;
    int32_t redundancy_max_delta_uv;
    int32_t open_wire_delta_uv;
    int32_t pack_v_plaus_tol_mv;
    uint32_t pack_v_max_skew_ms;
    bool is_target_hw;
    bool sim_allow_emulated_bal; /**< Host-only simulated balancing CFGB flag; ignored on target. */
} kr_acq_ext_cfg_t;

/** @brief Synthetic simulation pack current/HV input injector (rejected on target builds). */
typedef struct {
    bool valid;
    int32_t raw_curr_input;
    uint16_t hall_vref_mv;
    int32_t hv_divider_node_mv;
    bool hw_oc_asserted;
    uint32_t acq_timestamp_ms;
} kr_acq_sim_pack_in_t;

/** @brief Initialize isoSPI bridge and AFE acquisition state machine with target-safe defaults. */
kr_status_t kr_afe_acq_init(const kr_cfg_bundle_t *cfg);

/** @brief Initialize AFE acquisition subsystem with explicit chain/sensor/plausibility config. */
kr_status_t kr_afe_acq_init_ext(const kr_cfg_bundle_t *cfg, const kr_acq_ext_cfg_t *ext);

/**
 * @brief Execute one bounded AFE acquisition cycle (sole owner of SPI/isoSPI bus).
 * @param now_ms Current monotonic time.
 * @param cell_v_out Optional populated cell-voltage snapshot before/with publish.
 * @param temp_out Optional populated temperature snapshot when AUX slot runs.
 * @param pack_out Optional populated pack V/I snapshot.
 * @param diag_out Required link & diagnostic status output.
 * @return KR_OK if cycle completed cleanly; error code on timeout, PEC, CCNT, or unavailable HW.
 */
kr_status_t kr_afe_acq_run_cycle(uint32_t now_ms,
                                 kr_cell_v_snapshot_t *cell_v_out,
                                 kr_temp_snapshot_t *temp_out,
                                 kr_pack_snapshot_t *pack_out,
                                 kr_afe_chain_diag_t *diag_out);

/** @brief Request bounded open-wire diagnostic pass on next acquisition cycle. */
kr_status_t kr_afe_acq_trigger_open_wire(void);

/** @brief Query current acquisition state machine state and subsystem readiness. */
kr_acq_state_t kr_afe_acq_get_state(bool *ready_for_meas_out);

/** @brief Copy detailed diagnostic observation counters. */
kr_status_t kr_afe_acq_get_diag_obs(kr_acq_diag_obs_t *obs_out);

/** @brief Provide synthetic pack current/HV raw inputs when running `ORIGIN_SIMULATION` on host. */
kr_status_t kr_afe_acq_set_sim_pack_inputs(const kr_acq_sim_pack_in_t *in);

/**
 * @brief Sole-SPI-owner logical balancing request processor.
 *
 * Revalidates safety status, freshness/expiry, config CRC, chain health, and physical
 * authorization before applying (host emulation ONLY) or rejecting balancing requests,
 * updating verified RDCFGB readback diagnostics in `fb_out`.
 */
kr_status_t kr_afe_acq_process_bal_req(uint32_t now_ms,
                                       bool safety_ok,
                                       const kr_bal_afe_req_t *req,
                                       kr_bal_afe_fb_t *fb_out);

/** @brief Read latest AFE-side balancing readback & fault feedback snapshot. */
kr_status_t kr_afe_acq_get_bal_fb(kr_bal_afe_fb_t *fb_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_AFE_ACQ_H */
