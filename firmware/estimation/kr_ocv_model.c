// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_ocv_model.c
 * @brief Clamped OCV-SOC lookup/derivative table and 130s4p synthetic/calibrated model builder.
 */

#include "kr_est_model.h"

#include <math.h>
#include <string.h>

void kr_est_build_synthetic_p42a_params(kr_est_model_params_t *out) {
    static const float32_t k_cell_ocv[KR_OCV_MAX_POINTS] = {
        2.500f, 3.120f, 3.310f, 3.385f, 3.445f,
        3.505f, 3.560f, 3.605f, 3.645f, 3.685f,
        3.725f, 3.775f, 3.835f, 3.900f, 3.965f,
        4.025f, 4.075f, 4.115f, 4.148f, 4.176f, 4.200f
    };
    uint8_t i;
    const float32_t scale_r = (float32_t)KR_PACK_SERIES_GROUPS / (float32_t)KR_PACK_PARALLEL_CELLS;
    const float32_t scale_c = (float32_t)KR_PACK_PARALLEL_CELLS / (float32_t)KR_PACK_SERIES_GROUPS;

    if (out == NULL) {
        return;
    }

    memset(out, 0, sizeof(*out));
    out->provenance = KR_EST_PROV_SYNTHETIC_LIT;
    out->ocv.count = KR_OCV_MAX_POINTS;
    out->ocv.provenance = KR_EST_PROV_SYNTHETIC_LIT;
    for (i = 0U; i < KR_OCV_MAX_POINTS; i++) {
        out->ocv.soc_bp[i] = (float32_t)i * 0.05f;
        out->ocv.pack_v[i] = k_cell_ocv[i] * (float32_t)KR_PACK_SERIES_GROUPS;
    }
    out->ocv.ref_temp_c = 25.0f;
    out->ocv.d_ocv_dT_pack_v_per_c = -0.00025f * (float32_t)KR_PACK_SERIES_GROUPS;

    out->q_nom_ah = 4.2f * (float32_t)KR_PACK_PARALLEL_CELLS; /* 16.8 Ah */
    out->eta_chg = 1.0f;

    out->rc1_r0_ohm = 0.0120f * scale_r;
    out->rc1_r1_ohm = 0.0085f * scale_r;
    out->rc1_c1_f   = 1400.0f * scale_c;

    out->rc2_r0_ohm = 0.0120f * scale_r;
    out->rc2_r1_ohm = 0.0045f * scale_r;
    out->rc2_c1_f   = 450.0f * scale_c;
    out->rc2_r2_ohm = 0.0065f * scale_r;
    out->rc2_c2_f   = 7500.0f * scale_c;

    out->p0_soc       = 0.02f;
    out->p0_vrc       = 4.0f;
    out->q_soc        = 1.0e-7f;
    out->q_vrc_1rc    = 0.02f;
    out->q_vrc_2rc    = 0.015f;
    out->r_meas_v2    = 1.25f;
    out->s_min_v2     = 1.0e-4f;
    out->max_innov_v  = 25.0f;
    out->p_min_soc    = 1.0e-9f;
    out->p_max_soc    = 0.5f;
    out->p_max_vrc    = 250.0f;
}

kr_status_t kr_ocv_validate_table(const kr_ocv_table_t *tbl) {
    uint8_t i;

    if ((tbl == NULL) || (tbl->count < 2U) || (tbl->count > KR_OCV_MAX_POINTS)) {
        return KR_ERR_INVALID_CFG;
    }

    for (i = 0U; i < tbl->count; i++) {
        if (!isfinite(tbl->soc_bp[i]) || !isfinite(tbl->pack_v[i]) ||
            (tbl->soc_bp[i] < 0.0f) || (tbl->soc_bp[i] > 1.0f) ||
            (tbl->pack_v[i] <= 0.0f)) {
            return KR_ERR_INVALID_CFG;
        }
        if (i > 0U) {
            if ((tbl->soc_bp[i] <= tbl->soc_bp[i - 1U]) ||
                (tbl->pack_v[i] < tbl->pack_v[i - 1U])) {
                return KR_ERR_INVALID_CFG;
            }
        }
    }
    return KR_OK;
}

kr_status_t kr_ocv_eval(const kr_ocv_table_t *tbl,
                        float32_t soc,
                        float32_t *pack_v_out,
                        float32_t *docv_dsoc_out) {
    kr_status_t st;
    float32_t s_c;
    uint8_t idx = 0U;
    float32_t ds;
    float32_t slope;

    if ((tbl == NULL) || (pack_v_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    st = kr_ocv_validate_table(tbl);
    if (st != KR_OK) {
        return st;
    }
    if (!isfinite(soc)) {
        return KR_ERR_INVALID_DATA;
    }

    if (soc <= tbl->soc_bp[0]) {
        s_c = tbl->soc_bp[0];
        idx = 0U;
    } else if (soc >= tbl->soc_bp[tbl->count - 1U]) {
        s_c = tbl->soc_bp[tbl->count - 1U];
        idx = (uint8_t)(tbl->count - 2U);
    } else {
        uint8_t k;
        s_c = soc;
        for (k = 0U; k < (uint8_t)(tbl->count - 1U); k++) {
            if (soc >= tbl->soc_bp[k]) {
                idx = k;
            }
        }
    }

    ds = tbl->soc_bp[idx + 1U] - tbl->soc_bp[idx];
    slope = (tbl->pack_v[idx + 1U] - tbl->pack_v[idx]) / ds;
    *pack_v_out = tbl->pack_v[idx] + (slope * (s_c - tbl->soc_bp[idx]));
    if (docv_dsoc_out != NULL) {
        *docv_dsoc_out = slope;
    }
    return KR_OK;
}

kr_status_t kr_ocv_deriv(const kr_ocv_table_t *tbl,
                         float32_t soc,
                         float32_t *docv_dsoc_out) {
    float32_t dummy_v = 0.0f;
    if (docv_dsoc_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    return kr_ocv_eval(tbl, soc, &dummy_v, docv_dsoc_out);
}

kr_status_t kr_ocv_inv_lookup(const kr_ocv_table_t *tbl,
                              float32_t pack_v,
                              float32_t *soc_out) {
    kr_status_t st;
    uint8_t i;

    if ((tbl == NULL) || (soc_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    st = kr_ocv_validate_table(tbl);
    if (st != KR_OK) {
        return st;
    }
    if (!isfinite(pack_v)) {
        return KR_ERR_INVALID_DATA;
    }

    if (pack_v <= tbl->pack_v[0]) {
        *soc_out = tbl->soc_bp[0];
        return KR_OK;
    }
    if (pack_v >= tbl->pack_v[tbl->count - 1U]) {
        *soc_out = tbl->soc_bp[tbl->count - 1U];
        return KR_OK;
    }

    for (i = 0U; i < (uint8_t)(tbl->count - 1U); i++) {
        float32_t v0 = tbl->pack_v[i];
        float32_t v1 = tbl->pack_v[i + 1U];
        if ((pack_v >= v0) && (pack_v <= v1)) {
            float32_t dv = v1 - v0;
            if (dv <= 1.0e-6f) {
                *soc_out = tbl->soc_bp[i];
            } else {
                float32_t frac = (pack_v - v0) / dv;
                *soc_out = tbl->soc_bp[i] + frac * (tbl->soc_bp[i + 1U] - tbl->soc_bp[i]);
            }
            return KR_OK;
        }
    }

    *soc_out = tbl->soc_bp[tbl->count - 1U];
    return KR_OK;
}
