// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_curr_integ.c
 * @brief Bounded multi-rate current integration & Coulomb Counting baseline.
 */

#include "kr_curr_integ.h"

#include <math.h>
#include <string.h>

static float32_t clamp_soc_f32(float32_t soc) {
    if (soc < 0.0f) {
        return 0.0f;
    }
    if (soc > 1.0f) {
        return 1.0f;
    }
    return soc;
}

kr_status_t kr_curr_accum_init(kr_curr_accum_t *acc) {
    if (acc == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(acc, 0, sizeof(*acc));
    acc->initialized = true;
    return KR_OK;
}

kr_status_t kr_curr_accum_update(kr_curr_accum_t *acc,
                                 uint32_t sample_ms,
                                 int32_t curr_ma,
                                 kr_meas_status_t status) {
    uint32_t dt_ms;

    if (acc == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!acc->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    if (status != KR_MEAS_VALID) {
        acc->has_prev_valid = false;
        if (acc->gap_count < UINT32_MAX) {
            acc->gap_count++;
        }
        return KR_OK;
    }

    if (!acc->has_prev_valid) {
        acc->has_prev_valid = true;
        acc->last_valid_ms = sample_ms;
        acc->last_curr_ma = curr_ma;
        acc->sample_seq = (acc->sample_seq == UINT32_MAX) ? UINT32_C(1) : (acc->sample_seq + UINT32_C(1));
        return KR_OK;
    }

    dt_ms = kr_elapsed_ms(sample_ms, acc->last_valid_ms);
    if (dt_ms == 0UL) {
        /* Duplicate timestamp: never double-integrate charge */
        return KR_OK;
    }

    acc->sample_seq = (acc->sample_seq == UINT32_MAX) ? UINT32_C(1) : (acc->sample_seq + UINT32_C(1));

    if (dt_ms > KR_CURR_INTEG_MAX_GAP_MS) {
        /* Excessive sample gap: re-anchor without interpolating across blind outage */
        acc->last_valid_ms = sample_ms;
        acc->last_curr_ma = curr_ma;
        if (acc->gap_count < UINT32_MAX) {
            acc->gap_count++;
        }
        return KR_OK;
    }

    {
        /* Exact integer trapezoidal area: ((i0 + i1) * dt_ms) / 2 in mA*ms */
        int64_t i_sum = (int64_t)acc->last_curr_ma + (int64_t)curr_ma;
        int64_t dq_ma_ms = (i_sum * (int64_t)dt_ms) / 2LL;
        int64_t a0 = ((int64_t)acc->last_curr_ma >= 0LL) ? (int64_t)acc->last_curr_ma : -(int64_t)acc->last_curr_ma;
        int64_t a1 = ((int64_t)curr_ma >= 0LL) ? (int64_t)curr_ma : -(int64_t)curr_ma;
        uint64_t abs_dq_ma_ms = (uint64_t)(((a0 + a1) * (int64_t)dt_ms) / 2LL);
        if (dq_ma_ms > 0LL) {
            if (acc->cum_charge_ma_ms <= (INT64_MAX - dq_ma_ms)) {
                acc->cum_charge_ma_ms += dq_ma_ms;
            } else {
                acc->cum_charge_ma_ms = INT64_MAX;
            }
        } else if (dq_ma_ms < 0LL) {
            if (acc->cum_charge_ma_ms >= (INT64_MIN - dq_ma_ms)) {
                acc->cum_charge_ma_ms += dq_ma_ms;
            } else {
                acc->cum_charge_ma_ms = INT64_MIN;
            }
        } else {
            /* Zero net increment */
        }
        if (acc->cum_abs_charge_ma_ms <= (UINT64_MAX - abs_dq_ma_ms)) {
            acc->cum_abs_charge_ma_ms += abs_dq_ma_ms;
        } else {
            acc->cum_abs_charge_ma_ms = UINT64_MAX;
        }
        /* Unsigned modulo-2^32 elapsed time supports clean 49.7-day rollover via kr_elapsed_ms */
        acc->valid_accum_ms = (uint32_t)(acc->valid_accum_ms + dt_ms);
    }

    acc->last_valid_ms = sample_ms;
    acc->last_curr_ma = curr_ma;
    return KR_OK;
}

kr_status_t kr_curr_consumer_init(kr_curr_consumer_t *cons) {
    if (cons == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(cons, 0, sizeof(*cons));
    cons->initialized = true;
    return KR_OK;
}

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
                                            bool *new_sample_out) {
    int64_t dq_ma_ms;
    uint64_t abs_dq_ma_ms;
    uint32_t dt_ms;
    bool gap;
    bool fresh;

    if ((cons == NULL) || (delta_ah_out == NULL) || (delta_dt_s_out == NULL) ||
        (gap_occurred_out == NULL) || (new_sample_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!cons->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    *delta_ah_out = 0.0f;
    if (delta_abs_ah_out != NULL) {
        *delta_abs_ah_out = 0.0f;
    }
    *delta_dt_s_out = 0.0f;
    *gap_occurred_out = false;
    *new_sample_out = false;

    if (!cons->has_baseline) {
        cons->has_baseline = true;
        cons->last_seq = seq;
        cons->last_cum_ma_ms = cum_ma_ms;
        cons->last_cum_abs_ma_ms = cum_abs_ma_ms;
        cons->last_accum_ms = accum_ms;
        cons->last_gap_count = gap_count;
        return KR_OK;
    }

    gap = (gap_count != cons->last_gap_count);
    *gap_occurred_out = gap;
    if (seq == cons->last_seq) {
        cons->last_gap_count = gap_count;
        return KR_OK;
    }

    dq_ma_ms = (int64_t)((uint64_t)cum_ma_ms - (uint64_t)cons->last_cum_ma_ms);
    abs_dq_ma_ms = (cum_abs_ma_ms >= cons->last_cum_abs_ma_ms)
                       ? (cum_abs_ma_ms - cons->last_cum_abs_ma_ms)
                       : 0ULL;
    dt_ms = kr_elapsed_ms(accum_ms, cons->last_accum_ms);
    fresh = (dt_ms > 0UL);

    if (fresh) {
        /* 1 Ah = 3,600,000,000 mA*ms */
        *delta_ah_out = (float32_t)dq_ma_ms / 3600000000.0f;
        if (delta_abs_ah_out != NULL) {
            *delta_abs_ah_out = (float32_t)abs_dq_ma_ms / 3600000000.0f;
        }
        *delta_dt_s_out = (float32_t)dt_ms / 1000.0f;
        *new_sample_out = true;
    }

    cons->last_seq = seq;
    cons->last_cum_ma_ms = cum_ma_ms;
    cons->last_cum_abs_ma_ms = cum_abs_ma_ms;
    cons->last_accum_ms = accum_ms;
    cons->last_gap_count = gap_count;
    return KR_OK;
}

kr_status_t kr_curr_consumer_read_delta(kr_curr_consumer_t *cons,
                                        uint32_t seq,
                                        int64_t cum_ma_ms,
                                        uint32_t accum_ms,
                                        uint32_t gap_count,
                                        float32_t *delta_ah_out,
                                        float32_t *delta_dt_s_out,
                                        bool *gap_occurred_out,
                                        bool *new_sample_out) {
    return kr_curr_consumer_read_delta_ext(cons, seq, cum_ma_ms, 0ULL, accum_ms, gap_count,
                                           delta_ah_out, NULL, delta_dt_s_out,
                                           gap_occurred_out, new_sample_out);
}

kr_status_t kr_coulomb_count_step(float32_t soc_prev,
                                  float32_t curr_a,
                                  float32_t dt_s,
                                  float32_t q_ah,
                                  float32_t eta_chg,
                                  bool input_valid,
                                  float32_t *soc_next_out) {
    float32_t eff;
    float32_t dsoc;

    if (soc_next_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!isfinite(soc_prev) || (soc_prev < 0.0f) || (soc_prev > 1.0f) ||
        !isfinite(q_ah) || (q_ah <= 0.0f) ||
        !isfinite(eta_chg) || (eta_chg <= 0.0f) || (eta_chg > 1.05f)) {
        return KR_ERR_INVALID_ARG;
    }

    if (!input_valid || !isfinite(curr_a) || !isfinite(dt_s) ||
        (dt_s <= 0.0f) || (dt_s > 1.0f)) {
        *soc_next_out = soc_prev;
        return (!input_valid || !isfinite(curr_a) || !isfinite(dt_s))
                   ? KR_ERR_INVALID_DATA
                   : KR_OK;
    }

    eff = (curr_a < 0.0f) ? eta_chg : 1.0f;
    dsoc = -(curr_a * dt_s * eff) / (3600.0f * q_ah);
    *soc_next_out = clamp_soc_f32(soc_prev + dsoc);
    return KR_OK;
}
