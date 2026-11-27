// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_state_est.c
 * @brief Embedded float32 pack-level State Estimator (CC + OCV + 1RC/2RC EKF + SOH,).
 *
 * Strictly advisory: zero hardware/contactor authorization, zero double-precision soft-float
 * helpers in estimation hot paths, zero dynamic memory allocation.
 */

#include "kr_state_est.h"
#include "kr_meas_val.h"
#include "kr_timebase.h"

#include <math.h>
#include <string.h>

#define KR_EST_MAX_STATES (3U)
#define KR_EST_OUTLIER_DIVERGE_CNT (3U)

static struct {
    bool initialized;
    kr_est_ext_cfg_t cfg;
    kr_est_state_t est_state;
    float32_t x[KR_EST_MAX_STATES]; /**< [0]=SOC [0..1], [1]=V_RC1 [V], [2]=V_RC2 [V] */
    float32_t p[KR_EST_MAX_STATES][KR_EST_MAX_STATES];
    float32_t v_pred_v;
    float32_t innovation_v;
    uint8_t consecutive_outliers;
    uint32_t step_count;
    uint32_t divergence_count;
    bool ocv_initialized;
    bool numerical_fallback;
    bool has_prev_tick_ms;
    uint32_t prev_tick_ms;
    kr_curr_consumer_t curr_cons;
    kr_soh_ctx_t soh;
} g_est;

static float32_t clamp_f32(float32_t v, float32_t lo, float32_t hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static float32_t max_f32(float32_t a, float32_t b) {
    return (a > b) ? a : b;
}

static void init_cov_diag(float32_t p[KR_EST_MAX_STATES][KR_EST_MAX_STATES],
                          const kr_est_model_params_t *mp) {
    memset(p, 0, sizeof(float32_t) * KR_EST_MAX_STATES * KR_EST_MAX_STATES);
    p[0][0] = mp->p0_soc;
    p[1][1] = mp->p0_vrc;
    p[2][2] = mp->p0_vrc;
}

static uint8_t model_dim(kr_est_model_t m) {
    if (m == KR_EST_MODEL_PACK_2RC_EKF) {
        return 3U;
    }
    if (m == KR_EST_MODEL_PACK_1RC_EKF) {
        return 2U;
    }
    return 1U;
}

static bool verify_matrix_finite_and_diag_psd(float32_t p[KR_EST_MAX_STATES][KR_EST_MAX_STATES],
                                              uint8_t dim,
                                              const kr_est_model_params_t *mp) {
    uint8_t r;
    uint8_t c;
    for (r = 0U; r < dim; r++) {
        for (c = 0U; c < dim; c++) {
            if (!isfinite(p[r][c])) {
                return false;
            }
        }
    }
    if ((p[0][0] <= mp->p_min_soc) || (p[0][0] > mp->p_max_soc)) {
        return false;
    }
    for (r = 1U; r < dim; r++) {
        if ((p[r][r] <= 0.0f) || (p[r][r] > mp->p_max_vrc)) {
            return false;
        }
    }
    /* For 2x2/3x3 check Cauchy-Schwarz bound on off-diagonal terms |P_0j|^2 < P_00*P_jj */
    for (r = 1U; r < dim; r++) {
        if ((p[0][r] * p[0][r]) >= (p[0][0] * p[r][r])) {
            return false;
        }
    }
    return true;
}

static bool validate_model_params(const kr_est_ext_cfg_t *cfg) {
    const kr_est_model_params_t *mp;
    if (cfg == NULL) {
        return false;
    }
    if ((cfg->model != KR_EST_MODEL_PACK_1RC_EKF) &&
        (cfg->model != KR_EST_MODEL_PACK_2RC_EKF) &&
        (cfg->model != KR_EST_MODEL_COULOMB_COUNT)) {
        return false;
    }
    mp = &cfg->params;
    if (kr_ocv_validate_table(&mp->ocv) != KR_OK) {
        return false;
    }
    if (!isfinite(mp->q_nom_ah) || (mp->q_nom_ah <= 0.0f) ||
        !isfinite(mp->eta_chg) || (mp->eta_chg <= 0.0f) || (mp->eta_chg > 1.05f) ||
        !isfinite(mp->rc1_r0_ohm) || (mp->rc1_r0_ohm <= 0.0f) ||
        !isfinite(mp->rc1_r1_ohm) || (mp->rc1_r1_ohm <= 0.0f) ||
        !isfinite(mp->rc1_c1_f) || (mp->rc1_c1_f <= 0.0f) ||
        !isfinite(mp->rc2_r0_ohm) || (mp->rc2_r0_ohm <= 0.0f) ||
        !isfinite(mp->rc2_r1_ohm) || (mp->rc2_r1_ohm <= 0.0f) ||
        !isfinite(mp->rc2_c1_f) || (mp->rc2_c1_f <= 0.0f) ||
        !isfinite(mp->rc2_r2_ohm) || (mp->rc2_r2_ohm <= 0.0f) ||
        !isfinite(mp->rc2_c2_f) || (mp->rc2_c2_f <= 0.0f) ||
        !isfinite(mp->p0_soc) || (mp->p0_soc <= 0.0f) ||
        !isfinite(mp->p0_vrc) || (mp->p0_vrc <= 0.0f) ||
        !isfinite(mp->q_soc) || (mp->q_soc < 0.0f) ||
        !isfinite(mp->q_vrc_1rc) || (mp->q_vrc_1rc < 0.0f) ||
        !isfinite(mp->q_vrc_2rc) || (mp->q_vrc_2rc < 0.0f) ||
        !isfinite(mp->r_meas_v2) || (mp->r_meas_v2 <= 0.0f) ||
        !isfinite(mp->s_min_v2) || (mp->s_min_v2 <= 0.0f) ||
        !isfinite(mp->max_innov_v) || (mp->max_innov_v <= 0.0f)) {
        return false;
    }
    return true;
}

static uint8_t compute_soc_confidence(void) {
    float32_t sigma_pct;
    uint8_t base_conf;

    if ((g_est.est_state == KR_EST_STATE_DIVERGED) ||
        (g_est.est_state == KR_EST_STATE_UNAVAILABLE) ||
        (g_est.est_state == KR_EST_STATE_UNINITIALIZED) ||
        (g_est.est_state == KR_EST_STATE_INITIALIZING)) {
        return 0U;
    }
    sigma_pct = sqrtf(max_f32(g_est.p[0][0], 0.0f)) * 100.0f;
    if (sigma_pct >= 20.0f) {
        base_conf = 15U;
    } else {
        float32_t score = 98.0f - (4.0f * sigma_pct);
        base_conf = (uint8_t)clamp_f32(score, 15.0f, 98.0f);
    }

    if (g_est.cfg.model == KR_EST_MODEL_COULOMB_COUNT) {
        if (base_conf > 55U) {
            base_conf = 55U;
        }
    }
    if (g_est.cfg.params.provenance != KR_EST_PROV_LAB_CHARACTERIZED) {
        /* Cap heuristic indicator strictly under synthetic/uncalibrated curve */
        if (base_conf > 60U) {
            base_conf = 60U;
        }
    }
    if ((g_est.est_state == KR_EST_STATE_DEGRADED) ||
        (g_est.est_state == KR_EST_STATE_STALE) ||
        (g_est.consecutive_outliers > 0U)) {
        base_conf = (uint8_t)(base_conf / 2U);
    }
    return base_conf;
}

static void handle_divergence(bool recover_with_cc, float32_t soc_cc) {
    init_cov_diag(g_est.p, &g_est.cfg.params);
    g_est.x[0] = clamp_f32(recover_with_cc ? soc_cc : g_est.x[0], 0.0f, 1.0f);
    g_est.x[1] = 0.0f;
    g_est.x[2] = 0.0f;
    g_est.numerical_fallback = true;
    g_est.est_state = KR_EST_STATE_DIVERGED;
    if (g_est.divergence_count < UINT32_MAX) {
        g_est.divergence_count++;
    }
}

static kr_status_t run_core_step(uint32_t now_ms,
                                 float32_t dt_s,
                                 float32_t delta_ah,
                                 bool use_preintegrated_dq,
                                 float32_t curr_a,
                                 float32_t pack_v_v,
                                 float32_t temp_c,
                                 bool inputs_valid,
                                 bool pack_relaxed,
                                 bool gap_occurred,
                                 kr_est_output_t *out) {
    const kr_est_model_params_t *mp = &g_est.cfg.params;
    float32_t ocv_k = 0.0f;
    float32_t docv = 0.0f;
    float32_t dq_step_ah;

    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(out, 0, sizeof(*out));
    if (!g_est.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    if (g_est.cfg.is_target_hw && !g_est.cfg.calib_calibrated) {
        g_est.est_state = KR_EST_STATE_UNAVAILABLE;
        out->est_r0_mohm = mp->rc1_r0_ohm * 1000.0f;
        return KR_OK;
    }

    if (!inputs_valid || !isfinite(dt_s) || !isfinite(curr_a) ||
        !isfinite(pack_v_v) || !isfinite(temp_c) ||
        (use_preintegrated_dq && !isfinite(delta_ah))) {
        g_est.est_state = KR_EST_STATE_DEGRADED;
        out->soc_pct = g_est.x[0] * 100.0f;
        out->est_r0_mohm = mp->rc1_r0_ohm * 1000.0f;
        out->soc_valid = false;
        out->numerical_fallback_active = g_est.numerical_fallback;
        return KR_ERR_INVALID_DATA;
    }

    /* Optional Key-On / Rest OCV Initialization */
    if (!g_est.ocv_initialized) {
        if ((g_est.cfg.init_soc_frac >= 0.0f) && (g_est.cfg.init_soc_frac <= 1.0f)) {
            g_est.x[0] = g_est.cfg.init_soc_frac;
            g_est.ocv_initialized = true;
        } else if (pack_relaxed && (fabsf(curr_a) <= 0.5f)) {
            float32_t s_ocv = 0.5f;
            if (kr_ocv_inv_lookup(&mp->ocv, pack_v_v, &s_ocv) == KR_OK) {
                g_est.x[0] = s_ocv;
                g_est.x[1] = 0.0f;
                g_est.x[2] = 0.0f;
                g_est.ocv_initialized = true;
            }
        }
        if (!g_est.ocv_initialized) {
            g_est.est_state = KR_EST_STATE_INITIALIZING;
            out->soc_pct = g_est.x[0] * 100.0f;
            out->soc_valid = false;
            return KR_OK;
        }
    }

    if (use_preintegrated_dq) {
        dq_step_ah = delta_ah;
    } else {
        if ((dt_s <= 0.0f) || (dt_s > 1.0f)) {
            g_est.est_state = (dt_s <= 0.0f) ? KR_EST_STATE_DEGRADED : KR_EST_STATE_STALE;
            out->soc_pct = g_est.x[0] * 100.0f;
            out->soc_valid = false;
            return KR_OK;
        }
        dq_step_ah = (curr_a * dt_s) / 3600.0f;
    }

    {
        float32_t eff = (dq_step_ah < 0.0f) ? mp->eta_chg : 1.0f;
        float32_t x_pred[KR_EST_MAX_STATES];
        float32_t p_pred[KR_EST_MAX_STATES][KR_EST_MAX_STATES];
        float32_t f_mat[KR_EST_MAX_STATES][KR_EST_MAX_STATES];
        float32_t h_vec[KR_EST_MAX_STATES];
        float32_t k_vec[KR_EST_MAX_STATES];
        float32_t dt_eff = clamp_f32(dt_s, 0.001f, 1.0f);
        float32_t q_scale = max_f32(dt_eff / 0.1f, 1.0f);
        float32_t dsoc = -(dq_step_ah * eff) / mp->q_nom_ah;
        float32_t soc_cc = clamp_f32(g_est.x[0] + dsoc, 0.0f, 1.0f);
        uint8_t dim = model_dim(g_est.cfg.model);
        uint8_t r;
        uint8_t c;

        if (g_est.cfg.model == KR_EST_MODEL_COULOMB_COUNT) {
            g_est.x[0] = soc_cc;
            g_est.est_state = KR_EST_STATE_VALID;
            g_est.numerical_fallback = false;
            g_est.step_count++;
            out->soc_pct = g_est.x[0] * 100.0f;
            out->soc_valid = true;
            out->soc_confidence_pct = compute_soc_confidence();
            return KR_OK;
        }

        /* 1. State & Jacobian prediction */
        memset(f_mat, 0, sizeof(f_mat));
        f_mat[0][0] = 1.0f;
        x_pred[0] = soc_cc;
        x_pred[1] = 0.0f;
        x_pred[2] = 0.0f;

        if (g_est.cfg.model == KR_EST_MODEL_PACK_1RC_EKF) {
            float32_t tau1 = mp->rc1_r1_ohm * mp->rc1_c1_f;
            float32_t a1 = expf(-dt_eff / tau1);
            x_pred[1] = (a1 * g_est.x[1]) + (mp->rc1_r1_ohm * (1.0f - a1) * curr_a);
            f_mat[1][1] = a1;
        } else {
            float32_t tau1 = mp->rc2_r1_ohm * mp->rc2_c1_f;
            float32_t tau2 = mp->rc2_r2_ohm * mp->rc2_c2_f;
            float32_t a1 = expf(-dt_eff / tau1);
            float32_t a2 = expf(-dt_eff / tau2);
            x_pred[1] = (a1 * g_est.x[1]) + (mp->rc2_r1_ohm * (1.0f - a1) * curr_a);
            x_pred[2] = (a2 * g_est.x[2]) + (mp->rc2_r2_ohm * (1.0f - a2) * curr_a);
            f_mat[1][1] = a1;
            f_mat[2][2] = a2;
        }

        /* P_pred = F * P * F^T + Q_d (since F is diagonal, F_rr * F_cc * P_rc) */
        memset(p_pred, 0, sizeof(p_pred));
        for (r = 0U; r < dim; r++) {
            for (c = 0U; c < dim; c++) {
                p_pred[r][c] = f_mat[r][r] * g_est.p[r][c] * f_mat[c][c];
            }
        }
        p_pred[0][0] += mp->q_soc * q_scale;
        if (g_est.cfg.model == KR_EST_MODEL_PACK_1RC_EKF) {
            p_pred[1][1] += mp->q_vrc_1rc * q_scale;
        } else {
            p_pred[1][1] += mp->q_vrc_2rc * q_scale;
            p_pred[2][2] += mp->q_vrc_2rc * q_scale;
        }
        for (r = 0U; r < dim; r++) {
            for (c = (uint8_t)(r + 1U); c < dim; c++) {
                float32_t avg = 0.5f * (p_pred[r][c] + p_pred[c][r]);
                p_pred[r][c] = avg;
                p_pred[c][r] = avg;
            }
        }

        /* 2. Measurement function & Jacobian H */
        if (kr_ocv_eval(&mp->ocv, x_pred[0], &ocv_k, &docv) != KR_OK) {
            handle_divergence(true, soc_cc);
            out->soc_pct = g_est.x[0] * 100.0f;
            out->numerical_fallback_active = true;
            return KR_ERR_INVALID_DATA;
        }

        {
            float32_t r0_cur = (g_est.cfg.model == KR_EST_MODEL_PACK_1RC_EKF)
                                   ? mp->rc1_r0_ohm
                                   : mp->rc2_r0_ohm;
            float32_t v_pred = ocv_k - x_pred[1] - x_pred[2] - (r0_cur * curr_a);
            float32_t innov = pack_v_v - v_pred;
            float32_t ph_t[KR_EST_MAX_STATES];
            float32_t s_cov = mp->r_meas_v2;
            float32_t gate_v;

            h_vec[0] = docv;
            h_vec[1] = -1.0f;
            h_vec[2] = (dim == 3U) ? -1.0f : 0.0f;

            for (r = 0U; r < dim; r++) {
                float32_t acc = 0.0f;
                for (c = 0U; c < dim; c++) {
                    acc += p_pred[r][c] * h_vec[c];
                }
                ph_t[r] = acc;
            }
            for (r = 0U; r < dim; r++) {
                s_cov += h_vec[r] * ph_t[r];
            }

            if (!isfinite(v_pred) || !isfinite(innov) || !isfinite(s_cov) ||
                (s_cov < mp->s_min_v2)) {
                handle_divergence(true, soc_cc);
                out->soc_pct = g_est.x[0] * 100.0f;
                out->numerical_fallback_active = true;
                return KR_OK;
            }

            gate_v = max_f32(mp->max_innov_v, 5.0f * sqrtf(s_cov));
            g_est.v_pred_v = v_pred;
            g_est.innovation_v = innov;

            if (fabsf(innov) > gate_v) {
                if (g_est.consecutive_outliers < UINT8_MAX) {
                    g_est.consecutive_outliers++;
                }
                g_est.x[0] = x_pred[0];
                g_est.x[1] = x_pred[1];
                g_est.x[2] = x_pred[2];
                memcpy(g_est.p, p_pred, sizeof(p_pred));
                if (g_est.consecutive_outliers >= KR_EST_OUTLIER_DIVERGE_CNT) {
                    handle_divergence(true, soc_cc);
                    out->numerical_fallback_active = true;
                } else {
                    g_est.est_state = KR_EST_STATE_DEGRADED;
                }
                out->soc_pct = g_est.x[0] * 100.0f;
                out->innovation_v = innov;
                out->soc_valid = (g_est.est_state != KR_EST_STATE_DIVERGED);
                out->soc_confidence_pct = compute_soc_confidence();
                return KR_OK;
            }
            g_est.consecutive_outliers = 0U;

            /* 3. Joseph-form covariance update: P_upd = (I - K*H) * P_pred * (I - K*H)^T + K*R*K^T */
            {
                float32_t i_kh[KR_EST_MAX_STATES][KR_EST_MAX_STATES];
                float32_t tmp[KR_EST_MAX_STATES][KR_EST_MAX_STATES];
                float32_t p_upd[KR_EST_MAX_STATES][KR_EST_MAX_STATES];
                uint8_t m;

                for (r = 0U; r < dim; r++) {
                    k_vec[r] = ph_t[r] / s_cov;
                }
                memset(i_kh, 0, sizeof(i_kh));
                for (r = 0U; r < dim; r++) {
                    for (c = 0U; c < dim; c++) {
                        i_kh[r][c] = ((r == c) ? 1.0f : 0.0f) - (k_vec[r] * h_vec[c]);
                    }
                }
                memset(tmp, 0, sizeof(tmp));
                for (r = 0U; r < dim; r++) {
                    for (c = 0U; c < dim; c++) {
                        float32_t acc = 0.0f;
                        for (m = 0U; m < dim; m++) {
                            acc += i_kh[r][m] * p_pred[m][c];
                        }
                        tmp[r][c] = acc;
                    }
                }
                memset(p_upd, 0, sizeof(p_upd));
                for (r = 0U; r < dim; r++) {
                    for (c = 0U; c < dim; c++) {
                        float32_t acc = (k_vec[r] * mp->r_meas_v2) * k_vec[c];
                        for (m = 0U; m < dim; m++) {
                            acc += tmp[r][m] * i_kh[c][m];
                        }
                        p_upd[r][c] = acc;
                    }
                }
                for (r = 0U; r < dim; r++) {
                    for (c = (uint8_t)(r + 1U); c < dim; c++) {
                        float32_t avg = 0.5f * (p_upd[r][c] + p_upd[c][r]);
                        p_upd[r][c] = avg;
                        p_upd[c][r] = avg;
                    }
                }

                if (!verify_matrix_finite_and_diag_psd(p_upd, dim, mp)) {
                    handle_divergence(true, soc_cc);
                    out->soc_pct = g_est.x[0] * 100.0f;
                    out->numerical_fallback_active = true;
                    return KR_OK;
                }

                g_est.x[0] = clamp_f32(x_pred[0] + (k_vec[0] * innov), 0.0f, 1.0f);
                g_est.x[1] = x_pred[1] + (k_vec[1] * innov);
                g_est.x[2] = (dim == 3U) ? (x_pred[2] + (k_vec[2] * innov)) : 0.0f;
                memcpy(g_est.p, p_upd, sizeof(p_upd));
                g_est.numerical_fallback = false;
                g_est.est_state = KR_EST_STATE_VALID;
                g_est.step_count++;
            }
        }

        /* 4. Separate Capacity & Resistance SOH Update */
        if (g_est.cfg.allow_soh_update) {
            (void)kr_soh_update(&g_est.soh, now_ms, curr_a, dq_step_ah, pack_v_v, temp_c,
                                g_est.x[0], inputs_valid, gap_occurred);
        }

        out->soc_pct = g_est.x[0] * 100.0f;
        out->soh_cap_pct = g_est.soh.soh_cap_pct;
        out->soh_res_pct = g_est.soh.soh_res_pct;
        out->est_r0_mohm = g_est.soh.res_valid ? g_est.soh.r0_est_mohm : (mp->rc1_r0_ohm * 1000.0f);
        out->innovation_v = g_est.innovation_v;
        out->soc_confidence_pct = compute_soc_confidence();
        out->soh_confidence_pct = (g_est.soh.cap_valid && g_est.soh.res_valid) ? 75U
                                  : ((g_est.soh.cap_valid || g_est.soh.res_valid) ? 50U : 0U);
        out->soc_valid = true;
        out->soh_valid = (g_est.soh.cap_valid || g_est.soh.res_valid);
        out->numerical_fallback_active = false;
    }

    return KR_OK;
}

kr_status_t kr_state_est_init_ext(const kr_est_ext_cfg_t *cfg) {
    if (!validate_model_params(cfg)) {
        return KR_ERR_INVALID_CFG;
    }

    memset(&g_est, 0, sizeof(g_est));
    g_est.cfg = *cfg;
    g_est.est_state = (cfg->is_target_hw && !cfg->calib_calibrated)
                          ? KR_EST_STATE_UNAVAILABLE
                          : KR_EST_STATE_INITIALIZING;

    init_cov_diag(g_est.p, &cfg->params);
    if ((cfg->init_soc_frac >= 0.0f) && (cfg->init_soc_frac <= 1.0f)) {
        g_est.x[0] = cfg->init_soc_frac;
        g_est.ocv_initialized = true;
    } else {
        g_est.x[0] = 0.5f;
        g_est.ocv_initialized = false;
    }

    (void)kr_curr_consumer_init(&g_est.curr_cons);
    (void)kr_soh_init(&g_est.soh, cfg->params.q_nom_ah,
                      cfg->params.rc1_r0_ohm * 1000.0f,
                      cfg->allow_soh_update && cfg->calib_calibrated);
    g_est.initialized = true;
    return KR_OK;
}

kr_status_t kr_state_est_init(kr_est_model_t model, const kr_calib_cfg_t *calib) {
    kr_est_ext_cfg_t ext;
    memset(&ext, 0, sizeof(ext));
    ext.model = model;
    kr_est_build_synthetic_p42a_params(&ext.params);
    ext.is_target_hw = (calib == NULL) ? true : !calib->calibrated;
    ext.calib_calibrated = (calib != NULL) && calib->calibrated;
    ext.allow_soh_update = false;
    ext.init_soc_frac = -1.0f;
    ext.max_meas_age_ms = 250U;
    return kr_state_est_init_ext(&ext);
}

kr_status_t kr_state_est_reset(float32_t soc_frac) {
    if (!g_est.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (!isfinite(soc_frac) || (soc_frac < 0.0f) || (soc_frac > 1.0f)) {
        return KR_ERR_INVALID_ARG;
    }
    init_cov_diag(g_est.p, &g_est.cfg.params);
    g_est.x[0] = soc_frac;
    g_est.x[1] = 0.0f;
    g_est.x[2] = 0.0f;
    g_est.consecutive_outliers = 0U;
    g_est.numerical_fallback = false;
    g_est.ocv_initialized = true;
    g_est.est_state = KR_EST_STATE_INITIALIZING;
    return KR_OK;
}

kr_status_t kr_state_est_step(const kr_est_input_t *in, kr_est_output_t *out) {
    if ((in == NULL) || (out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_est.initialized) {
        memset(out, 0, sizeof(*out));
        return KR_ERR_NOT_INITIALIZED;
    }
    if (g_est.has_prev_tick_ms && (kr_elapsed_ms(in->now_ms, g_est.prev_tick_ms) == 0UL) &&
        in->inputs_valid) {
        /* Duplicate timestamp step rejected safely */
        memset(out, 0, sizeof(*out));
        out->soc_pct = g_est.x[0] * 100.0f;
        out->est_r0_mohm = g_est.cfg.params.rc1_r0_ohm * 1000.0f;
        out->soc_valid = (g_est.est_state == KR_EST_STATE_VALID);
        out->soc_confidence_pct = compute_soc_confidence();
        return KR_OK;
    }
    g_est.has_prev_tick_ms = true;
    g_est.prev_tick_ms = in->now_ms;

    return run_core_step(in->now_ms, in->dt_s, 0.0f, false,
                         in->pack_curr_a, in->pack_v_v, in->cell_avg_temp_c,
                         in->inputs_valid, in->pack_relaxed_for_ocv, false, out);
}

kr_status_t kr_state_est_eval_snapshots(uint32_t now_ms,
                                        const kr_cell_v_snapshot_t *cell_v,
                                        const kr_temp_snapshot_t *temp,
                                        const kr_pack_snapshot_t *pack,
                                        bool dm_read_ok,
                                        kr_est_snapshot_t *est_out) {
    kr_est_output_t step_out;
    kr_meas_status_t pk_fresh = KR_MEAS_INVALID;
    bool volt_ok;
    bool temp_ok;
    bool curr_ok;
    bool use_preint = false;
    float32_t delta_ah = 0.0f;
    float32_t dt_s = 0.0f;
    bool gap = false;
    bool new_samp = false;
    float32_t pack_v_v = 0.0f;
    float32_t curr_a = 0.0f;
    float32_t avg_t_c = 25.0f;
    kr_status_t st;

    if (est_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(est_out, 0, sizeof(*est_out));
    est_out->eval_timestamp_ms = now_ms;
    est_out->model_id = (uint8_t)g_est.cfg.model;
    est_out->provenance = (uint8_t)g_est.cfg.params.provenance;

    if (!g_est.initialized) {
        est_out->est_state = (uint8_t)KR_EST_STATE_UNINITIALIZED;
        return KR_ERR_NOT_INITIALIZED;
    }

    if (g_est.cfg.is_target_hw && !g_est.cfg.calib_calibrated) {
        g_est.est_state = KR_EST_STATE_UNAVAILABLE;
        est_out->est_state = (uint8_t)KR_EST_STATE_UNAVAILABLE;
        return KR_OK;
    }

    if (!dm_read_ok || (cell_v == NULL) || (pack == NULL)) {
        g_est.est_state = KR_EST_STATE_UNAVAILABLE;
        est_out->est_state = (uint8_t)KR_EST_STATE_UNAVAILABLE;
        return KR_OK;
    }

    est_out->src_cell_v_timestamp_ms = cell_v->acq_timestamp_ms;
    est_out->src_temp_timestamp_ms = (temp != NULL) ? temp->acq_timestamp_ms : 0UL;
    est_out->src_pack_timestamp_ms = pack->curr_acq_timestamp_ms;

    (void)kr_meas_eval_freshness_ms(now_ms, pack->curr_acq_timestamp_ms,
                                    (uint32_t)g_est.cfg.max_meas_age_ms,
                                    pack->curr_status == KR_MEAS_VALID, &pk_fresh);
    if (pk_fresh == KR_MEAS_STALE) {
        g_est.est_state = KR_EST_STATE_STALE;
        est_out->est_state = (uint8_t)KR_EST_STATE_STALE;
        est_out->soc_pct = g_est.x[0] * 100.0f;
        est_out->soc_valid = false;
        est_out->soc_confidence_pct = 0U;
        return KR_OK;
    }

    curr_ok = (pack->curr_status == KR_MEAS_VALID) && (pk_fresh == KR_MEAS_VALID);
    /* Independent HV pack voltage preferred; fall back only to complete 130s sum (never partial) */
    if (pack->pack_v_hv_status == KR_MEAS_VALID) {
        pack_v_v = (float32_t)pack->pack_v_hv_mv / 1000.0f;
        volt_ok = true;
    } else if (cell_v->complete && (cell_v->overall_status == KR_MEAS_VALID)) {
        pack_v_v = (float32_t)cell_v->pack_v_sum_mv / 1000.0f;
        volt_ok = true;
    } else {
        volt_ok = false;
    }

    temp_ok = (temp != NULL) && (temp->overall_status == KR_MEAS_VALID) && (temp->valid_count > 0U);
    if (temp_ok) {
        avg_t_c = ((float32_t)(temp->min_temp_ddegc + temp->max_temp_ddegc) * 0.5f) / 10.0f;
    }
    curr_a = (float32_t)pack->pack_curr_ma / 1000.0f;

    if (pack->curr_sample_seq != 0UL) {
        (void)kr_curr_consumer_read_delta(&g_est.curr_cons, pack->curr_sample_seq,
                                          pack->cum_charge_ma_ms, pack->valid_curr_accum_ms,
                                          pack->curr_gap_count, &delta_ah, &dt_s, &gap, &new_samp);
        if (!new_samp) {
            /* Republished identical current sequence: avoid double integration! */
            g_est.est_state = KR_EST_STATE_STALE;
            est_out->est_state = (uint8_t)KR_EST_STATE_STALE;
            est_out->soc_pct = g_est.x[0] * 100.0f;
            return KR_OK;
        }
        use_preint = true;
    } else {
        dt_s = g_est.has_prev_tick_ms
                   ? ((float32_t)kr_elapsed_ms(now_ms, g_est.prev_tick_ms) / 1000.0f)
                   : 0.1f;
        g_est.has_prev_tick_ms = true;
        g_est.prev_tick_ms = now_ms;
    }

    st = run_core_step(now_ms, dt_s, delta_ah, use_preint,
                       curr_a, pack_v_v, avg_t_c,
                       curr_ok && volt_ok && temp_ok,
                       fabsf(curr_a) <= 0.5f, gap, &step_out);
    (void)st;

    est_out->est_state = (uint8_t)g_est.est_state;
    est_out->soc_pct = step_out.soc_pct;
    est_out->soh_cap_pct = step_out.soh_cap_pct;
    est_out->soh_res_pct = step_out.soh_res_pct;
    est_out->est_r0_mohm = step_out.est_r0_mohm;
    est_out->soc_confidence_pct = step_out.soc_confidence_pct;
    est_out->soh_confidence_pct = step_out.soh_confidence_pct;
    est_out->soc_valid = step_out.soc_valid;
    est_out->soh_valid = step_out.soh_valid;
    est_out->soh_cap_valid = g_est.soh.cap_valid;
    est_out->soh_res_valid = g_est.soh.res_valid;
    est_out->numerical_fault_fallback = step_out.numerical_fallback_active;
    est_out->innovation_v = step_out.innovation_v;
    est_out->cov_soc_var = g_est.p[0][0];
    /* Dynamic operating limits belong strictly to operating limits */
    est_out->dcl_limit_ma = 0L;
    est_out->ccl_limit_ma = 0L;
    return KR_OK;
}

kr_status_t kr_state_est_get_diag(kr_est_diag_t *diag_out) {
    if (diag_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(diag_out, 0, sizeof(*diag_out));
    if (!g_est.initialized) {
        diag_out->est_state = KR_EST_STATE_UNINITIALIZED;
        return KR_ERR_NOT_INITIALIZED;
    }
    diag_out->est_state = g_est.est_state;
    diag_out->active_model = g_est.cfg.model;
    diag_out->provenance = g_est.cfg.params.provenance;
    diag_out->soc_frac = g_est.x[0];
    diag_out->v_rc1_v = g_est.x[1];
    diag_out->v_rc2_v = g_est.x[2];
    diag_out->v_pred_v = g_est.v_pred_v;
    diag_out->innovation_v = g_est.innovation_v;
    diag_out->p_soc = g_est.p[0][0];
    diag_out->consecutive_outliers = g_est.consecutive_outliers;
    diag_out->step_count = g_est.step_count;
    diag_out->divergence_count = g_est.divergence_count;
    diag_out->ocv_initialized = g_est.ocv_initialized;
    diag_out->soh_cap_valid = g_est.soh.cap_valid;
    diag_out->soh_res_valid = g_est.soh.res_valid;
    return KR_OK;
}
