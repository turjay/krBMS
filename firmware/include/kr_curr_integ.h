// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_curr_integ.h
 * @brief Bounded multi-rate current integration & Coulomb Counting baseline.
 *
 * Designed for 10 ms single-writer charge accumulation in `kr_afe_acq` paired with
 * 100 ms deterministic consumption in `Task_AppEst`, eliminating dynamic inter-task
 * queues and preventing double integration on repeated snapshot reads.
 */

#ifndef KR_CURR_INTEG_H
#define KR_CURR_INTEG_H

#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Maximum gap between valid current samples before charging-window invalidation (ms). */
#define KR_CURR_INTEG_MAX_GAP_MS (250UL)

/** @brief Acquisition-side 10 ms trapezoidal charge accumulator (published atomically inside PACK). */
typedef struct {
    bool initialized;
    bool has_prev_valid;
    uint32_t sample_seq;
    uint32_t last_valid_ms;
    int32_t last_curr_ma;
    int64_t cum_charge_ma_ms;    /**< Signed integral I(t) dt in mA*ms (+ = discharge). */
    uint64_t cum_abs_charge_ma_ms; /**< Unsigned integral |I(t)| dt in mA*ms for throughput/SOH. */
    uint32_t valid_accum_ms;     /**< Accumulated time over valid intervals (ms). */
    uint32_t gap_count;          /**< Count of missing/stale/excessive-gap events. */
} kr_curr_accum_t;

/** @brief Consumer-side delta tracker reading monotonic snapshots without double counting. */
typedef struct {
    bool initialized;
    bool has_baseline;
    uint32_t last_seq;
    int64_t last_cum_ma_ms;
    uint64_t last_cum_abs_ma_ms;
    uint32_t last_accum_ms;
    uint32_t last_gap_count;
} kr_curr_consumer_t;

/** @brief Initialize acquisition-side multi-rate charge accumulator. */
kr_status_t kr_curr_accum_init(kr_curr_accum_t *acc);

/**
 * @brief Feed one 10 ms current observation into trapezoidal accumulator.
 *
 * Duplicate timestamps (dt == 0) or invalid status never double-integrate charge.
 * Intervals exceeding `KR_CURR_INTEG_MAX_GAP_MS` increment `gap_count` without blind step fill.
 */
kr_status_t kr_curr_accum_update(kr_curr_accum_t *acc,
                                 uint32_t sample_ms,
                                 int32_t curr_ma,
                                 kr_meas_status_t status);

/** @brief Initialize consumer delta tracker (`Task_AppEst`). */
kr_status_t kr_curr_consumer_init(kr_curr_consumer_t *cons);

/**
 * @brief Consume newly integrated charge delta since last read (prevents duplicate counting).
 * @param seq Current `pack.curr_sample_seq`.
 * @param cum_ma_ms Current `pack.cum_charge_ma_ms`.
 * @param accum_ms Current `pack.valid_curr_accum_ms`.
 * @param gap_count Current `pack.curr_gap_count`.
 * @param delta_ah_out Output net charge delta [Ah] (+ = discharge) since previous read.
 * @param delta_dt_s_out Output effective integrated elapsed duration [s].
 * @param gap_occurred_out True if any new sample gap occurred since last consumption.
 * @param new_sample_out True iff `seq != last_seq` and finite positive `delta_dt_s`.
 */
kr_status_t kr_curr_consumer_read_delta(kr_curr_consumer_t *cons,
                                        uint32_t seq,
                                        int64_t cum_ma_ms,
                                        uint32_t accum_ms,
                                        uint32_t gap_count,
                                        float32_t *delta_ah_out,
                                        float32_t *delta_dt_s_out,
                                        bool *gap_occurred_out,
                                        bool *new_sample_out);

/** @brief Extended consumer delta read also reporting unsigned charge throughput [Ah]. */
kr_status_t kr_curr_consumer_read_delta_ext(kr_curr_consumer_t *cons,
                                            uint32_t seq,
                                            int64_t cum_ma_ms,
                                            uint64_t cum_abs_ma_ms,
                                            uint32_t accum_ms,
                                            uint32_t gap_count,
                                            float32_t *delta_ah_out,
                                            float32_t *delta_abs_ah_out,
                                            float32_t *delta_dt_s_out,
                                            bool *gap_occurred_out,
                                            bool *new_sample_out);

/**
 * @brief Pure standalone single-step Coulomb Counting equation.
 * `soc_next = clamp(soc - (curr_a * dt_s * eff) / (3600 * q_ah), 0, 1)`.
 */
kr_status_t kr_coulomb_count_step(float32_t soc_prev,
                                  float32_t curr_a,
                                  float32_t dt_s,
                                  float32_t q_ah,
                                  float32_t eta_chg,
                                  bool input_valid,
                                  float32_t *soc_next_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_CURR_INTEG_H */
