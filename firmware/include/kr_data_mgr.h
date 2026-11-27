// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_data_mgr.h
 * @brief Bounded static-mutex copy-out Data Manager contracts.
 *
 * Supersedes rejected deprecated seqlock design seqlock architecture.
 * Rules:
 *  - One defined writer per measurement domain.
 *  - Static FreeRTOS mutexes with priority inheritance; zero nested locks.
 *  - Bounded timeout acquisition; zero unbounded retries; zero volatile sync.
 *  - Readers always receive private value copies; zero retained pointers.
 *  - Never called from ISR context (ISRs notify tasks or write SPSC rings).
 */

#ifndef KR_DATA_MGR_H
#define KR_DATA_MGR_H

#include "kr_types.h"
#include "kr_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Independent single-writer Data Manager snapshot domains. */
typedef enum {
    KR_DOM_CELL_V = 0U,
    KR_DOM_TEMP = 1U,
    KR_DOM_PACK = 2U,
    KR_DOM_SAFETY = 3U,
    KR_DOM_EST = 4U,
    KR_DOM_BAL = 5U,
    KR_DOM_BAL_REQ = 6U,
    KR_DOM_BAL_FB = 7U,
    KR_DOM_COUNT = 8U
} kr_data_domain_t;

/** @brief Domain 0: 130 series-group voltages (private copy-out struct). */
typedef struct {
    uint32_t acq_timestamp_ms;
    uint32_t pub_timestamp_ms;
    uint32_t generation;
    uint32_t cfg_crc32;
    kr_comm_status_t afe_comm_status;
    kr_meas_status_t overall_status;
    uint16_t cell_mv[KR_PACK_SERIES_GROUPS];
    uint32_t valid_bitmap[KR_BITMAP_WORDS_130];
    uint32_t open_wire_bitmap[KR_BITMAP_WORDS_130];
    uint16_t min_cell_mv;
    uint16_t max_cell_mv;
    uint16_t avg_cell_mv;
    uint16_t spread_mv;
    uint8_t min_cell_sg_idx;
    uint8_t max_cell_sg_idx;
    uint16_t valid_count;
    uint16_t invalid_count;
    uint16_t stale_count;
    bool complete;
    uint32_t pack_v_sum_mv;            /**< Full/partial sum of series-group voltages (up to 546,000+ mV). */
    uint32_t seg_sum_mv[KR_PACK_SEGMENTS]; /**< Wide uint32_t (26*4200 = 109,200 mV > uint16_t). */
    uint16_t seg_min_mv[KR_PACK_SEGMENTS];
    uint16_t seg_max_mv[KR_PACK_SEGMENTS];
    uint8_t seg_valid_count[KR_PACK_SEGMENTS];
} kr_cell_v_snapshot_t;

/** @brief Domain 1: Configurable physical temperature sensors (0.1 degC units). */
typedef struct {
    uint32_t acq_timestamp_ms;
    uint32_t pub_timestamp_ms;
    uint32_t generation;
    uint32_t cfg_crc32;
    kr_comm_status_t afe_comm_status;
    kr_meas_status_t overall_status;
    uint16_t active_sensor_count;
    uint16_t monitored_physical_cells;
    int16_t temp_ddegc[KR_MAX_TEMP_SENSORS];
    uint32_t valid_bitmap[KR_BITMAP_WORDS_TEMP];
    uint32_t open_short_bitmap[KR_BITMAP_WORDS_TEMP];
    int16_t min_temp_ddegc;
    int16_t max_temp_ddegc;
    int16_t avg_temp_ddegc;
    uint8_t min_sensor_idx;
    uint8_t max_sensor_idx;
    uint16_t valid_count;
    uint16_t invalid_count;
    uint16_t stale_count;
    bool complete;
    int16_t seg_min_ddegc[KR_PACK_SEGMENTS];
    int16_t seg_max_ddegc[KR_PACK_SEGMENTS];
    uint8_t seg_valid_count[KR_PACK_SEGMENTS];
} kr_temp_snapshot_t;

/** @brief Domain 2: Pack current (+ = discharge per pack current sign convention) & HV pack voltage. */
typedef struct {
    uint32_t acq_timestamp_ms;
    uint32_t pub_timestamp_ms;
    uint32_t generation;
    uint32_t cfg_crc32;
    uint32_t curr_acq_timestamp_ms;
    uint32_t hv_v_acq_timestamp_ms;
    uint32_t sum_v_acq_timestamp_ms;
    kr_comm_status_t pack_comm_status;
    kr_meas_status_t curr_status;
    kr_meas_status_t pack_v_hv_status;
    kr_meas_status_t pack_v_sum_status;
    kr_curr_backend_t curr_backend;
    int32_t pack_curr_ma;              /**< Positive = discharge, negative = charge/regen. */
    int32_t pack_v_hv_mv;              /**< Independent HV divider pack measurement (mV). */
    uint32_t pack_v_sum_mv;            /**< Sum of valid 130 series-group voltages (mV). */
    int32_t pack_v_diff_mv;            /**< Signed HV minus sum difference (mV). */
    bool pack_v_sum_complete;
    bool pack_v_plausibility_ok;
    bool oc_hw_alert_active;
    uint32_t curr_sample_seq;          /**< Monotonic 10 ms current sample counter. */
    int64_t cum_charge_ma_ms;          /**< Signed cumulative trapezoidal integral I(t) dt (mA*ms). */
    uint64_t cum_abs_charge_ma_ms;     /**< Unsigned cumulative |I(t)| dt throughput (mA*ms). */
    uint32_t valid_curr_accum_ms;      /**< Elapsed ms across valid current intervals. */
    uint32_t curr_gap_count;           /**< Count of missing/stale/excessive-gap intervals. */
} kr_pack_snapshot_t;

/** @brief Domain 3: Safety Supervisor & BMS State Machine output snapshot. */
typedef struct {
    uint32_t eval_timestamp_ms;
    uint32_t pub_timestamp_ms;
    uint32_t generation;
    uint8_t bms_state;                 /**< Maps to kr_bms_state_t. */
    bool logical_ams_in_ok_req;        /**< Requested logical AMS_IN state (false = shutdown). */
    bool hw_outputs_authorized;        /**< False if target config unverified/missing. */
    bool physical_sdc_feedback_known;
    bool physical_sdc_closed;
    uint32_t active_fault_mask_lo;
    uint32_t active_fault_mask_hi;
    uint32_t latched_fault_mask_lo;
    uint32_t latched_fault_mask_hi;
    uint32_t historical_fault_mask_lo;
    uint32_t historical_fault_mask_hi;
} kr_safety_snapshot_t;

/** @brief Domain 4: State Estimation & Battery Operating Limits snapshot. */
typedef struct {
    uint32_t eval_timestamp_ms;
    uint32_t pub_timestamp_ms;
    uint32_t generation;
    uint32_t src_cell_v_timestamp_ms;
    uint32_t src_temp_timestamp_ms;
    uint32_t src_pack_timestamp_ms;
    float32_t soc_pct;                 /**< 0.0f .. 100.0f. */
    float32_t soh_cap_pct;             /**< 0.0f .. 100.0f. */
    float32_t soh_res_pct;
    float32_t est_r0_mohm;
    uint8_t soc_confidence_pct;
    uint8_t soh_confidence_pct;
    bool soc_valid;
    bool soh_valid;
    bool numerical_fault_fallback;
    int32_t dcl_limit_ma;              /**< Signed/positive discharge limit [mA] (compat). */
    int32_t ccl_limit_ma;              /**< Signed charge limit [mA] (`<= 0`, compat). */
    uint32_t dcl_mag_ma;               /**< Nonnegative DCL magnitude [mA]. */
    uint32_t ccl_mag_ma;               /**< Nonnegative CCL magnitude [mA]. */
    uint8_t op_limits_state;           /**< Maps to kr_oplim_state_t. */
    bool op_limits_valid;
    uint8_t op_limits_provenance;      /**< Maps to kr_ctrl_provenance_t. */
    uint32_t op_limits_eval_ms;
    uint8_t dcl_reason;
    uint8_t ccl_reason;
    uint8_t dcl_limiting_ch;
    uint8_t ccl_limiting_ch;
    bool dcl_inhibited;
    bool ccl_inhibited;
    uint8_t op_limits_inhibit_reason;
    uint8_t est_state;                 /**< Maps to kr_est_state_t. */
    uint8_t model_id;                  /**< Maps to kr_est_model_t. */
    uint8_t provenance;                /**< Maps to kr_est_provenance_t. */
    bool soh_cap_valid;
    bool soh_res_valid;
    float32_t innovation_v;
    float32_t cov_soc_var;
} kr_est_snapshot_t;

/** @brief Domain 5: Passive Balancing command & diagnostic snapshot. */
typedef struct {
    uint32_t eval_timestamp_ms;
    uint32_t pub_timestamp_ms;
    uint32_t generation;
    bool bal_hw_authorized;
    bool bal_active;
    bool acq_mute_active;
    bool readback_mismatch;
    uint32_t req_mask[KR_BITMAP_WORDS_130];
    uint32_t active_mask[KR_BITMAP_WORDS_130];
    uint16_t active_channel_count;
    uint8_t bal_state;                 /**< Maps to kr_bal_state_t. */
    uint8_t inhibit_reason;            /**< Maps to kr_bal_reason_t. */
    uint8_t provenance;                /**< Maps to kr_ctrl_provenance_t. */
    bool obs_state_known;
    uint32_t cfg_crc32;
    uint32_t req_generation;
    uint32_t req_timestamp_ms;
    uint32_t req_expiry_ms;
    uint32_t session_elapsed_ms;
    uint16_t obs_channel_count;
    bool obs_unintended_active;
    bool obs_state_unverifiable;
    bool obs_cmd_rejected;
    bool obs_not_achieved;
    bool obs_unavailable;
    uint16_t dev_req_dcc_mask[KR_AFE_COUNT_MAX];
    uint16_t dev_obs_dcc_mask[KR_AFE_COUNT_MAX];
} kr_bal_snapshot_t;

/** @brief Bounded logical balancing request handoff (`Task_AppEst -> Task_AfeAcq`). */
typedef struct {
    bool valid;
    bool clear_all;
    bool safety_ok_at_gen;
    uint8_t provenance;
    uint32_t generation;
    uint32_t req_timestamp_ms;
    uint32_t expiry_ms;
    uint32_t cfg_crc32;
    uint32_t req_sg_mask[KR_BITMAP_WORDS_130];
    uint16_t dev_dcc_mask[KR_AFE_COUNT_MAX];
} kr_bal_afe_req_t;

/** @brief Bounded AFE balancing readback & supervision status (`Task_AfeAcq -> Task_AppEst`). */
typedef struct {
    uint32_t acq_timestamp_ms;
    uint32_t generation;
    uint32_t last_req_gen;
    bool hw_authorized;
    bool emu_mode_active;
    bool obs_state_known;
    bool mute_active;
    bool req_accepted;
    bool req_rejected;
    bool not_achieved;
    bool readback_mismatch;
    bool unintended_active;
    bool state_unverifiable;
    bool unavailable;
    uint8_t reject_reason;
    uint16_t obs_dev_dcc_mask[KR_AFE_COUNT_MAX];
    uint32_t obs_sg_mask[KR_BITMAP_WORDS_130];
} kr_bal_afe_fb_t;

/** @brief Per-domain runtime statistics for synchronization & coherence monitoring. */
typedef struct {
    uint32_t publish_count;
    uint32_t read_count;
    uint32_t timeout_count;
    uint32_t last_generation;
    uint32_t last_pub_ms;
} kr_data_domain_stats_t;

/** @brief Initialize static FreeRTOS priority-inheritance mutexes for all 8 domains. */
kr_status_t kr_data_mgr_init(void);

/** @brief Query whether the Data Manager static synchronization store is initialized. */
kr_status_t kr_data_mgr_is_initialized(bool *initialized_out);

/** @brief Read synchronization & publication telemetry counters for one domain. */
kr_status_t kr_data_mgr_get_domain_stats(kr_data_domain_t domain, kr_data_domain_stats_t *stats_out);

/**
 * @brief Read all three safety-critical input domains within a single cumulative blocking budget.
 *
 * Acquires each domain mutex independently (zero nested locks) and passes only remaining
 * task deadline budget to subsequent domains so worst-case cumulative blocking is bounded.
 */
kr_status_t kr_data_read_safety_inputs(kr_cell_v_snapshot_t *cell_v,
                                       kr_temp_snapshot_t *temp,
                                       kr_pack_snapshot_t *pack,
                                       uint32_t total_budget_ms,
                                       uint32_t *elapsed_ms_out);

kr_status_t kr_data_publish_cell_v(const kr_cell_v_snapshot_t *src, uint32_t timeout_ms);
kr_status_t kr_data_read_cell_v(kr_cell_v_snapshot_t *dst, uint32_t timeout_ms);

kr_status_t kr_data_publish_temp(const kr_temp_snapshot_t *src, uint32_t timeout_ms);
kr_status_t kr_data_read_temp(kr_temp_snapshot_t *dst, uint32_t timeout_ms);

kr_status_t kr_data_publish_pack(const kr_pack_snapshot_t *src, uint32_t timeout_ms);
kr_status_t kr_data_read_pack(kr_pack_snapshot_t *dst, uint32_t timeout_ms);

kr_status_t kr_data_publish_safety(const kr_safety_snapshot_t *src, uint32_t timeout_ms);
kr_status_t kr_data_read_safety(kr_safety_snapshot_t *dst, uint32_t timeout_ms);

kr_status_t kr_data_publish_est(const kr_est_snapshot_t *src, uint32_t timeout_ms);
kr_status_t kr_data_read_est(kr_est_snapshot_t *dst, uint32_t timeout_ms);

kr_status_t kr_data_publish_bal(const kr_bal_snapshot_t *src, uint32_t timeout_ms);
kr_status_t kr_data_read_bal(kr_bal_snapshot_t *dst, uint32_t timeout_ms);

kr_status_t kr_data_publish_bal_req(const kr_bal_afe_req_t *src, uint32_t timeout_ms);
kr_status_t kr_data_read_bal_req(kr_bal_afe_req_t *dst, uint32_t timeout_ms);

kr_status_t kr_data_publish_bal_fb(const kr_bal_afe_fb_t *src, uint32_t timeout_ms);
kr_status_t kr_data_read_bal_fb(kr_bal_afe_fb_t *dst, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* KR_DATA_MGR_H */
