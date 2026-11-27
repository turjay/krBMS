// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_meas_val.h
 * @brief Independent measurement conversion rounding, statistics, plausibility & freshness APIs.
 */

#ifndef KR_MEAS_VAL_H
#define KR_MEAS_VAL_H

#include "kr_data_mgr.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Plausible hardware cell measurement range for ADBMS6830B (`0 V` .. `5.5 V` in uV). */
#define KR_CELL_PLAUSIBLE_MIN_UV (0L)
#define KR_CELL_PLAUSIBLE_MAX_UV (5500000L)

/** @brief Convert verified cell microvolts to integer millivolts (half-up rounding, `+/-0.5 mV`). */
kr_status_t kr_meas_uv_to_mv_rounded(int32_t uv,
                                     kr_meas_status_t in_status,
                                     uint16_t *mv_out,
                                     kr_meas_status_t *out_status);

/** @brief Check C-ADC vs S-ADC redundancy consistency (`|c_uv - s_uv| <= max_delta_uv`). */
kr_status_t kr_meas_val_cell_redundancy(int32_t c_uv,
                                        int32_t s_uv,
                                        int32_t max_delta_uv,
                                        bool *consistent_out);

/**
 * @brief Compute pack & segment voltage statistics (`uint32_t` sums) with deterministic tie-breaking.
 * @note Complete ONLY when all `130` series groups have `KR_MEAS_VALID`.
 */
kr_status_t kr_meas_compute_cell_stats(const uint16_t cell_mv[KR_PACK_SERIES_GROUPS],
                                       const kr_meas_status_t sg_status[KR_PACK_SERIES_GROUPS],
                                       const bool open_wire_flags[KR_PACK_SERIES_GROUPS],
                                       kr_cell_v_snapshot_t *snap_io);

/**
 * @brief Compute temperature sensor pack & segment statistics with deterministic tie-breaking.
 */
kr_status_t kr_meas_compute_temp_stats(uint16_t active_sensor_count,
                                       const int16_t temp_ddegc[KR_MAX_TEMP_SENSORS],
                                       const kr_meas_status_t sensor_status[KR_MAX_TEMP_SENSORS],
                                       const uint8_t seg_assign[KR_MAX_TEMP_SENSORS],
                                       kr_temp_snapshot_t *snap_io);

/**
 * @brief Evaluate plausibility & inter-measurement skew between HV pack voltage and summed cells.
 */
kr_status_t kr_meas_val_pack_v_plausibility(uint32_t sum_mv,
                                            bool sum_complete,
                                            uint32_t sum_ts_ms,
                                            int32_t hv_mv,
                                            kr_meas_status_t hv_status,
                                            uint32_t hv_ts_ms,
                                            uint32_t max_skew_ms,
                                            int32_t max_diff_mv,
                                            bool *plausible_out,
                                            int32_t *diff_mv_out);

/**
 * @brief Evaluate domain freshness using acquisition timestamp (`wrap-safe`, future-ts guarded).
 */
kr_status_t kr_meas_eval_freshness_ms(uint32_t now_ms,
                                      uint32_t acq_timestamp_ms,
                                      uint32_t max_age_ms,
                                      bool has_sample,
                                      kr_meas_status_t *status_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_MEAS_VAL_H */
