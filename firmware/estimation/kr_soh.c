// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_soh.c
 * @brief Separated Capacity SOH & Ohmic Resistance Health tracker with qualification gates.
 */

#include "kr_soh.h"

#include <math.h>
#include <string.h>

static float32_t kahan_add(float32_t *sum, float32_t *comp, float32_t val) {
    float32_t y = val - *comp;
    float32_t t = *sum + y;
    *comp = (t - *sum) - y;
    *sum = t;
    return *sum;
}

static float32_t compute_median_sorted(const float32_t *vals, uint8_t count) {
    float32_t tmp[KR_SOH_R0_WINDOW_LEN];
    uint8_t i;

    for (i = 0U; i < count; i++) {
        tmp[i] = vals[i];
    }
    for (i = 1U; i < count; i++) {
        float32_t key = tmp[i];
        uint8_t j = i;
        while ((j > 0U) && (tmp[j - 1U] > key)) {
            tmp[j] = tmp[j - 1U];
            j--;
        }
        tmp[j] = key;
    }
    if ((count & 1U) != 0U) {
        return tmp[count / 2U];
    }
    return 0.5f * (tmp[(count / 2U) - 1U] + tmp[count / 2U]);
}

kr_status_t kr_soh_init(kr_soh_ctx_t *ctx,
                        float32_t q_ref_ah,
                        float32_t r0_ref_mohm,
                        bool calibrated_baseline) {
    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!isfinite(q_ref_ah) || (q_ref_ah <= 0.0f) ||
        !isfinite(r0_ref_mohm) || (r0_ref_mohm <= 0.0f)) {
        return KR_ERR_INVALID_CFG;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->initialized = true;
    ctx->calibrated_baseline = calibrated_baseline;
    ctx->q_ref_ah = q_ref_ah;
    ctx->r0_ref_mohm = r0_ref_mohm;
    return KR_OK;
}

kr_status_t kr_soh_update(kr_soh_ctx_t *ctx,
                          uint32_t now_ms,
                          float32_t curr_a,
                          float32_t delta_ah,
                          float32_t pack_v_v,
                          float32_t temp_c,
                          float32_t soc_est,
                          bool inputs_valid,
                          bool gap_occurred) {
    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    if (!inputs_valid || !isfinite(curr_a) || !isfinite(delta_ah) ||
        !isfinite(pack_v_v) || !isfinite(temp_c) || !isfinite(soc_est)) {
        ctx->has_prev_step = false;
        if (gap_occurred) {
            ctx->has_anchor = false;
            ctx->accum_charge_ah = 0.0f;
            ctx->accum_kahan_comp_ah = 0.0f;
        }
        return KR_OK;
    }

    /* Without calibrated cell/pack baseline, never falsely assert valid SOH */
    if (!ctx->calibrated_baseline) {
        ctx->cap_valid = false;
        ctx->res_valid = false;
        return KR_OK;
    }

    /* --- 1. Qualified Capacity SOH (Q_est = dQ / dSOC) --- */
    if (gap_occurred || (temp_c < 10.0f) || (temp_c > 45.0f)) {
        ctx->has_anchor = false;
        ctx->accum_charge_ah = 0.0f;
        ctx->accum_kahan_comp_ah = 0.0f;
    } else if (!ctx->has_anchor) {
        ctx->has_anchor = true;
        ctx->anchor_soc = soc_est;
        ctx->accum_charge_ah = 0.0f;
        ctx->accum_kahan_comp_ah = 0.0f;
    } else {
        float32_t dq = kahan_add(&ctx->accum_charge_ah, &ctx->accum_kahan_comp_ah, delta_ah);
        float32_t dsoc = ctx->anchor_soc - soc_est;
        if ((fabsf(dsoc) >= 0.25f) && (fabsf(dq) >= 3.0f) && ((dq * dsoc) > 0.0f)) {
            float32_t q_est = dq / dsoc;
            if (isfinite(q_est) && (q_est >= (0.30f * ctx->q_ref_ah)) && (q_est <= (1.30f * ctx->q_ref_ah))) {
                float32_t raw_pct = 100.0f * (q_est / ctx->q_ref_ah);
                if (raw_pct > 100.0f) {
                    raw_pct = 100.0f;
                }
                ctx->q_est_ah = q_est;
                ctx->soh_cap_pct = raw_pct;
                ctx->cap_valid = true;
                ctx->cap_updates++;
                /* Slide anchor to keep subsequent long windows responsive without overwriting */
                ctx->anchor_soc = soc_est;
                ctx->accum_charge_ah = 0.0f;
                ctx->accum_kahan_comp_ah = 0.0f;
            }
        }
    }

    /* --- 2. Qualified Ohmic Resistance Step Indicator (R0 = -dV / dI) --- */
    if (ctx->has_prev_step) {
        uint32_t dt_ms = kr_elapsed_ms(now_ms, ctx->prev_step_ms);
        float32_t di = curr_a - ctx->prev_curr_a;
        float32_t dv = pack_v_v - ctx->prev_volt_v;
        if ((dt_ms > 0UL) && (dt_ms <= 250UL) && (fabsf(di) >= 30.0f) &&
            (soc_est >= 0.20f) && (soc_est <= 0.85f) &&
            (temp_c >= 15.0f) && (temp_c <= 45.0f)) {
            float32_t r0_mohm = (-dv / di) * 1000.0f;
            if (isfinite(r0_mohm) && (r0_mohm >= 50.0f) && (r0_mohm <= 3000.0f)) {
                float32_t r_pct;
                ctx->r0_samples_mohm[ctx->r0_idx] = r0_mohm;
                ctx->r0_idx = (uint8_t)((ctx->r0_idx + 1U) % KR_SOH_R0_WINDOW_LEN);
                if (ctx->r0_count < KR_SOH_R0_WINDOW_LEN) {
                    ctx->r0_count++;
                }
                ctx->r0_est_mohm = compute_median_sorted(ctx->r0_samples_mohm, ctx->r0_count);
                r_pct = 100.0f * (ctx->r0_ref_mohm / ctx->r0_est_mohm);
                if (r_pct > 100.0f) {
                    r_pct = 100.0f;
                }
                ctx->soh_res_pct = r_pct;
                ctx->res_valid = true;
            }
        }
    }

    ctx->has_prev_step = true;
    ctx->prev_step_ms = now_ms;
    ctx->prev_curr_a = curr_a;
    ctx->prev_volt_v = pack_v_v;
    return KR_OK;
}
