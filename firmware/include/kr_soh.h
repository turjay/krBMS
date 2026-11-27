// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_soh.h
 * @brief Separated Capacity-based SOH & Ohmic Resistance Health tracker.
 *
 * Strictly forbids inventing blended SOH percentages or updating SOH from short,
 * noisy, uncalibrated, or thermally extreme intervals.
 */

#ifndef KR_SOH_H
#define KR_SOH_H

#include "kr_est_model.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KR_SOH_R0_WINDOW_LEN (8U)

/** @brief Bounded static State-of-Health tracker context. */
typedef struct {
    bool initialized;
    bool calibrated_baseline;
    float32_t q_ref_ah;
    float32_t r0_ref_mohm;

    /* Capacity SOH dual-endpoint Kahan accumulator (float32, zero __aeabi_d*) */
    bool has_anchor;
    float32_t anchor_soc;
    float32_t accum_charge_ah;
    float32_t accum_kahan_comp_ah;
    float32_t q_est_ah;
    float32_t soh_cap_pct;
    bool cap_valid;
    uint32_t cap_updates;

    /* Resistance health fast-step median/EMA buffer */
    bool has_prev_step;
    uint32_t prev_step_ms;
    float32_t prev_curr_a;
    float32_t prev_volt_v;
    float32_t r0_samples_mohm[KR_SOH_R0_WINDOW_LEN];
    uint8_t r0_count;
    uint8_t r0_idx;
    float32_t r0_est_mohm;
    float32_t soh_res_pct;
    bool res_valid;
} kr_soh_ctx_t;

/** @brief Initialize SOH tracker cleanly with `cap_valid = false` and `res_valid = false`. */
kr_status_t kr_soh_init(kr_soh_ctx_t *ctx,
                        float32_t q_ref_ah,
                        float32_t r0_ref_mohm,
                        bool calibrated_baseline);

/**
 * @brief Update Capacity SOH and Ohmic Resistance health indicators under strict qualification gates.
 *
 * Capacity SOH requires: `calibrated_baseline`, valid inputs, zero sample gaps,
 * `10 C <= temp_c <= 45 C`, `|soc - anchor_soc| >= 0.25`, and matching sign of `dQ` / `dSOC`.
 *
 * Resistance SOH requires: `calibrated_baseline`, valid inputs, `0 < dt <= 250 ms`,
 * `|dI| >= 30.0 A`, `0.20 <= soc <= 0.85`, and `15 C <= temp_c <= 45 C`.
 */
kr_status_t kr_soh_update(kr_soh_ctx_t *ctx,
                          uint32_t now_ms,
                          float32_t curr_a,
                          float32_t delta_ah,
                          float32_t pack_v_v,
                          float32_t temp_c,
                          float32_t soc_est,
                          bool inputs_valid,
                          bool gap_occurred);

#ifdef __cplusplus
}
#endif

#endif /* KR_SOH_H */
