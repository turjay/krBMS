// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_cfg.h
 * @brief Versioned 5-domain static configuration contracts & 9-point AFE validation API.
 *
 * Strictly separates Simulation configurations from Target Hardware configurations.
 * Unknown or simulation hardware config prohibits physical Tractive System authorization.
 */

#ifndef KR_CFG_H
#define KR_CFG_H

#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KR_CFG_SCHEMA_MAJOR (1U)
#define KR_CFG_SCHEMA_MINOR (0U)

/** @brief Explicit origin provenance to prevent simulation configs in production. */
typedef enum {
    KR_CFG_ORIGIN_UNSPECIFIED = 0U,
    KR_CFG_ORIGIN_SIMULATION = 1U,
    KR_CFG_ORIGIN_TARGET_HW_UNVERIFIED = 2U,
    KR_CFG_ORIGIN_TARGET_HW_VERIFIED = 3U
} kr_cfg_origin_t;

/** @brief Selectable current measurement backend. */
typedef enum {
    KR_CURR_BACKEND_NONE = 0U,
    KR_CURR_BACKEND_ADBMS2950 = 1U,
    KR_CURR_BACKEND_ANALOG_HALL = 2U,
    KR_CURR_BACKEND_SIMULATION = 3U
} kr_curr_backend_t;

/** @brief Selectable NTC conversion method. */
typedef enum {
    KR_TEMP_CONV_NONE = 0U,
    KR_TEMP_CONV_BETA = 1U,
    KR_TEMP_CONV_STEINHART_HART = 2U,
    KR_TEMP_CONV_LUT = 3U
} kr_temp_conv_method_t;

/** @brief Logical Domain 1: Pack configuration. */
typedef struct {
    uint16_t series_groups;            /**< Must equal KR_PACK_SERIES_GROUPS (130U). */
    uint8_t parallel_cells;            /**< Must equal KR_PACK_PARALLEL_CELLS (4U). */
    uint8_t segment_count;             /**< Must equal KR_PACK_SEGMENTS (5U). */
    uint8_t seg_series_groups;         /**< Must equal KR_SEG_SERIES_GROUPS (26U). */
    uint16_t physical_cells;           /**< Must equal KR_PACK_PHYSICAL_CELLS (520U). */
    uint16_t min_temp_monitored_cells; /**< Must be >= KR_MIN_MONITORED_TEMP_CELLS (156U). */
    uint16_t cell_nom_mv;              /**< Reference cell nominal voltage (mV, e.g., 3600). */
    uint16_t cell_mfr_max_mv;          /**< Reference cell max charge limit (mV, e.g., 4200). */
    uint16_t cell_mfr_min_mv;          /**< Reference cell cutoff (mV, e.g., 2500). */
    uint32_t pack_typ_cap_mah;         /**< Typical pack capacity (mAh, e.g., 16800). */
} kr_pack_cfg_t;

/** @brief Explicit per-AFE device configuration entry (zero hardcoded 13+13 assumptions). */
typedef struct {
    uint8_t device_id;                                 /**< Logical IC ID (0 .. afe_count-1). */
    uint8_t chain_position;                            /**< Physical isoSPI chain index (0 .. afe_count-1). */
    uint8_t segment_index;                             /**< Assigned segment (0 .. KR_PACK_SEGMENTS-1). */
    uint16_t expected_ic_type_id;                      /**< Silicon/family identity expectation. */
    uint16_t active_channel_mask;                      /**< Bit i=1 active, bit i=0 unused (16 bits). */
    uint16_t unused_short_expected_mask;               /**< Bit i=1 unused pin tied/verified vs open. */
    int16_t local_to_global_sg[KR_AFE_CHANNELS_MAX];   /**< 0..129 for active ch; -1 for unused. */
    uint16_t balance_capable_mask;                     /**< Subset of active_channel_mask supporting DCC. */
    uint8_t physical_temp_count;                       /**< Temperature channels mapped to this IC. */
} kr_afe_dev_cfg_t;

/** @brief Logical Domain 2: Hardware & AFE mapping configuration. */
typedef struct {
    kr_cfg_origin_t origin;
    uint16_t board_rev_id;
    uint8_t afe_count;                                 /**< Number of configured ADBMS6830B devices. */
    kr_afe_dev_cfg_t afe_map[KR_AFE_COUNT_MAX];
    kr_curr_backend_t curr_backend;
    bool pack_monitor_fitted;
    uint16_t pack_monitor_variant_id;                  /**< Distinguishes ADBMS2950 vs ADBMS2950B. */
    uint16_t temp_sensor_count;                        /**< Actual physical NTC count (<= KR_MAX_TEMP_SENSORS). */
    uint16_t temp_monitored_cell_count;                /**< Physical cells covered under EV 5.8.3/5.8.8. */
    uint8_t temp_seg_assignment[KR_MAX_TEMP_SENSORS];  /**< Segment index 0..4 per physical NTC. */
    bool sdc_ams_in_active_high;                       /**< Expected active-HIGH=OK polarity (`AMS_esf.pdf`). */
    bool sdc_hw_buffer_verified;                       /**< True only after target PCB 3.3V->5V verify. */
    bool bal_hw_verified;                              /**< True only after Slave bleed R/thermal verify. */
} kr_hw_cfg_t;

/** @brief Logical Domain 3: Sensor & estimator calibration configuration. */
typedef struct {
    bool calibrated;
    kr_temp_conv_method_t temp_method;
    uint32_t shunt_resistance_uohm;                    /**< 0U until PCB BOM confirmed. */
    int8_t current_sign_mult;                          /**< +1 or -1 enforcing pack current sign convention (+ = discharge). */
    float32_t analog_hall_sens_mv_per_a;               /**< Zero until LEM IPN confirmed. */
    float32_t analog_hall_vref_mv;
    float32_t hv_divider_gain;                         /**< Zero until HV divider ratios confirmed. */
    uint32_t ntc_r25_ohm;                              /**< 0U until NRSE104 10k vs 100k resolved. */
    uint32_t ntc_pullup_rp_ohm;                        /**< 0U until Slave Rp confirmed. */
    float32_t ntc_beta_k;
    float32_t meas_uncertainty_v_mv;
    float32_t meas_uncertainty_t_c;
} kr_calib_cfg_t;

/** @brief Logical Domain 4: Safety limits, persistence, hysteresis, and freshness. */
typedef struct {
    bool limits_verified_for_target_hw;
    bool limits_source_synthetic;                      /**< True for host/SIL synthetic profiles only. */
    uint16_t cell_ov_trip_mv;
    uint16_t cell_ov_clear_mv;
    uint16_t cell_uv_trip_mv;
    uint16_t cell_uv_clear_mv;
    int16_t cell_ot_discharge_ddegc;
    int16_t cell_ot_discharge_clear_ddegc;
    int16_t cell_ot_charge_ddegc;
    int16_t cell_ot_charge_clear_ddegc;
    int16_t cell_ut_charge_ddegc;
    int16_t cell_ut_charge_clear_ddegc;
    int16_t cell_ut_discharge_ddegc;
    int16_t cell_ut_discharge_clear_ddegc;
    int32_t pack_oc_discharge_ma;                      /**< Positive per pack current sign convention. */
    int32_t pack_oc_discharge_clear_ma;                /**< Positive hysteresis clear (< trip). */
    int32_t pack_oc_charge_ma;                         /**< Negative per pack current sign convention. */
    int32_t pack_oc_charge_clear_ma;                   /**< Negative hysteresis clear (> trip, closer to 0). */
    uint16_t ov_uv_oc_persist_ms;
    uint16_t ot_ut_persist_ms;
    uint16_t open_wire_persist_ms;
    uint16_t link_break_persist_ms;
    uint16_t meas_invalid_persist_ms;
    uint16_t comm_timeout_ms;
    uint16_t cell_v_freshness_ms;
    uint16_t temp_freshness_ms;
    uint16_t pack_vi_freshness_ms;
    uint16_t pack_v_plaus_tol_mv;
    uint16_t pack_v_max_skew_ms;
    uint16_t required_temp_sensors;
} kr_safety_cfg_t;

/** @brief Logical Domain 5: Classical CAN 2.0A communication configuration. */
typedef struct {
    uint32_t bitrate_bps;                              /**< Must equal 500000U. */
    bool classical_can_only;                           /**< Must equal true. */
    bool fd_frames_enabled;                            /**< Must equal false. */
    bool brs_enabled;                                  /**< Must equal false. */
    uint16_t protocol_version;
    uint16_t critical_tx_period_ms;
    uint16_t cell_sweep_period_ms;
    uint16_t temp_sweep_period_ms;
    uint16_t charger_rx_timeout_ms;
} kr_can_cfg_t;

/** @brief Top-level versioned configuration bundle. */
typedef struct {
    uint16_t schema_major;
    uint16_t schema_minor;
    uint32_t config_id;
    uint32_t crc32;
    kr_pack_cfg_t pack;
    kr_hw_cfg_t hw;
    kr_calib_cfg_t calib;
    kr_safety_cfg_t safety;
    kr_can_cfg_t can;
} kr_cfg_bundle_t;

/** @brief Structured diagnostic detail returned on AFE mapping validation failure. */
typedef struct {
    kr_status_t status;
    uint16_t active_channel_total;
    uint16_t missing_sg_count;
    uint16_t duplicate_sg_count;
    uint16_t out_of_range_count;
    uint16_t mask_mismatch_count;
    uint16_t segment_violation_count;
    int16_t first_offending_sg;
    int8_t first_offending_afe;
    int8_t first_offending_ch;
} kr_afe_map_diag_t;

/**
 * @brief Perform full 9-point validation on the AFE configuration table.
 * @param hw_cfg Pointer to hardware configuration structure.
 * @param diag Optional non-null diagnostic report output.
 * @return KR_OK if all 9 structural and mapping invariants pass; KR_ERR_INVALID_CFG otherwise.
 * @note Context: Boot/Init or host test. Thread-safe, pure function, non-blocking.
 */
kr_status_t kr_cfg_validate_afe_map(const kr_hw_cfg_t *hw_cfg, kr_afe_map_diag_t *diag);

/**
 * @brief Validate schema, CRC-32, topology, CAN 2.0A rules, and AFE map of full bundle.
 * @param bundle Pointer to configuration bundle.
 * @param computed_crc32 Externally computed CRC-32 over bundle payload.
 * @param allow_physical_outputs_out Optional output: true iff origin == TARGET_HW_VERIFIED and calib/limits valid.
 * @return KR_OK if structurally valid; physical output authorization still gated via output parameter.
 */
kr_status_t kr_cfg_validate_bundle(const kr_cfg_bundle_t *bundle,
                                   uint32_t computed_crc32,
                                   bool *allow_physical_outputs_out);

/**
 * @brief Compute deterministic IEEE 802.3 CRC-32 over canonical little-endian bundle serialization.
 * @note Does NOT hash raw padded struct memory (`crc32` field itself is excluded).
 */
uint32_t kr_cfg_compute_crc32(const kr_cfg_bundle_t *bundle);

/**
 * @brief Validate bundle integrity & provenance against target vs simulation execution mode.
 * @param bundle Configuration bundle under test.
 * @param is_target_hw True for physical STM32 target mode (rejects KR_CFG_ORIGIN_SIMULATION).
 * @param allow_physical_outputs_out Set true ONLY when target origin and HW verification flags pass.
 * @return KR_OK if valid for the requested mode; KR_ERR_NOT_AUTHORIZED if simulation config on target.
 */
kr_status_t kr_cfg_validate_for_target(const kr_cfg_bundle_t *bundle,
                                       bool is_target_hw,
                                       bool *allow_physical_outputs_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_CFG_H */
