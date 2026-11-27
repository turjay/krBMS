// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_soa.h
 * @brief Deterministic integer Safe Operating Area (SOA) evaluator.
 *
 * Explicitly distinguishes within-limits operation, physical threshold violations,
 * invalid/missing/stale observations, uncalibrated measurements, and unknown limits.
 * Never allows aggregates (`min`/`max`) or missing channels to mask per-channel faults.
 */

#ifndef KR_SOA_H
#define KR_SOA_H

#include "kr_cfg.h"
#include "kr_data_mgr.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Distinct Safe Operating Area evaluation classification. */
typedef enum {
    KR_SOA_OK = 0U,
    KR_SOA_VIOLATION = 1U,
    KR_SOA_INVALID_MEAS = 2U,
    KR_SOA_MISSING_MEAS = 3U,
    KR_SOA_STALE_MEAS = 4U,
    KR_SOA_UNCALIBRATED = 5U,
    KR_SOA_UNKNOWN_LIMIT = 6U
} kr_soa_status_t;

/** @brief Complete per-cycle SOA domain findings and offending evidence. */
typedef struct {
    kr_soa_status_t overall_status;
    kr_soa_status_t cell_ov_status;
    kr_soa_status_t cell_uv_status;
    kr_soa_status_t cell_ot_status;
    kr_soa_status_t cell_ut_status;
    kr_soa_status_t pack_oc_disch_status;
    kr_soa_status_t pack_oc_chg_status;
    kr_soa_status_t pack_plaus_status;
    kr_soa_status_t cell_freshness;
    kr_soa_status_t temp_freshness;
    kr_soa_status_t pack_freshness;

    /* Explicit boolean trip / clear / unknown conditions for Fault Manager */
    bool cell_ov_asserted;
    bool cell_ov_within_clear;
    bool cell_uv_asserted;
    bool cell_uv_within_clear;
    bool cell_v_obs_valid;
    bool cell_v_stale_or_invalid;
    bool open_wire_cell_asserted;

    bool cell_ot_disch_asserted;
    bool cell_ot_chg_asserted;
    bool cell_ut_disch_asserted;
    bool cell_ut_chg_asserted;
    bool cell_temp_within_clear;
    bool temp_obs_valid;
    bool temp_stale_or_invalid;
    bool open_short_ntc_asserted;

    bool pack_oc_disch_asserted;
    bool pack_oc_chg_asserted;
    bool pack_oc_within_clear;
    bool curr_obs_valid;
    bool curr_sensor_loss_asserted;
    bool pack_stale_or_invalid;
    bool meas_plaus_asserted;

    /* First offending evidence for freeze-frame diagnostics */
    uint16_t ov_sg_idx;
    uint16_t uv_sg_idx;
    uint16_t ow_sg_idx;
    uint16_t ot_sensor_idx;
    uint16_t ut_sensor_idx;
    uint16_t bad_ntc_sensor_idx;
    uint16_t off_cell_mv;
    int16_t off_temp_ddegc;
    int32_t off_curr_ma;
    int32_t off_pack_diff_mv;
} kr_soa_result_t;

/**
 * @brief Evaluate all Safe Operating Area bounds cleanly using integer engineering units.
 * @param now_ms Current monotonic evaluation timestamp.
 * @param cfg Active validated configuration bundle.
 * @param cell_v Private copy of 130-group cell voltages.
 * @param temp Private copy of temperature snapshot.
 * @param pack Private copy of pack current & HV/sum voltage snapshot.
 * @param is_charging True only when active charging state requires tighter charge thermal bounds.
 * @param out Destination SOA result structure.
 * @return KR_OK on evaluation completion (check `out` for violations/invalidity); KR_ERR_INVALID_ARG on NULL.
 */
kr_status_t kr_soa_evaluate(uint32_t now_ms,
                            const kr_cfg_bundle_t *cfg,
                            const kr_cell_v_snapshot_t *cell_v,
                            const kr_temp_snapshot_t *temp,
                            const kr_pack_snapshot_t *pack,
                            bool is_charging,
                            kr_soa_result_t *out);

#ifdef __cplusplus
}
#endif

#endif /* KR_SOA_H */
