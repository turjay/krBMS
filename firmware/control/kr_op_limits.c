// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_op_limits.c
 * @brief Deterministic Battery Operating Limits (DCL & CCL) evaluator.
 *
 * Strictly advisory recommendations separated cleanly from mandatory safety protection.
 * Uses integer piecewise-linear LUTs (`int64_t` intermediate), worst-case channel/sensor
 * evaluation, conservative measurement uncertainty bounds, and zero dynamic allocation.
 */

#include "kr_op_limits.h"
#include "kr_bms_sm.h"
#include "kr_meas_val.h"
#include "kr_timebase.h"

#include <math.h>
#include <string.h>

static struct {
    bool initialized;
    kr_op_limits_cfg_t cfg;
    uint32_t generation;
    bool has_prev_valid;
    uint32_t prev_eval_ms;
    uint32_t prev_dcl_ma;
    uint32_t prev_ccl_ma;
} g_oplim;

static kr_status_t validate_lut(const kr_oplim_lut_t *lut, uint32_t max_y) {
    uint8_t i;
    if ((lut == NULL) || (lut->count < 2U) || (lut->count > KR_OPLIM_LUT_MAX_PTS)) {
        return KR_ERR_INVALID_CFG;
    }
    for (i = 0U; i < lut->count; i++) {
        if (lut->y_ma[i] > max_y) {
            return KR_ERR_INVALID_CFG;
        }
        if ((i > 0U) && (lut->x[i] <= lut->x[i - 1U])) {
            return KR_ERR_INVALID_CFG;
        }
    }
    return KR_OK;
}

static uint32_t eval_lut_pwl(const kr_oplim_lut_t *lut, int32_t x) {
    uint8_t i;
    if (x <= lut->x[0]) {
        return lut->y_ma[0];
    }
    if (x >= lut->x[lut->count - 1U]) {
        return lut->y_ma[lut->count - 1U];
    }
    for (i = 0U; i < (uint8_t)(lut->count - 1U); i++) {
        int32_t x0 = lut->x[i];
        int32_t x1 = lut->x[i + 1U];
        if ((x >= x0) && (x <= x1)) {
            int64_t dx = (int64_t)x1 - (int64_t)x0;
            int64_t dy = (int64_t)lut->y_ma[i + 1U] - (int64_t)lut->y_ma[i];
            int64_t y_val = (int64_t)lut->y_ma[i] + ((dy * ((int64_t)x - (int64_t)x0)) / dx);
            if (y_val < 0LL) {
                return 0UL;
            }
            return (uint32_t)y_val;
        }
    }
    return 0UL;
}

static bool bitmap_test(const uint32_t *bm, uint16_t idx) {
    return ((bm[idx >> 5U] >> (idx & 31U)) & 1UL) != 0UL;
}

static bool extract_worst_cells(const kr_cell_v_snapshot_t *cv,
                                uint16_t *min_mv_out, uint8_t *min_sg_out,
                                uint16_t *max_mv_out, uint8_t *max_sg_out) {
    uint16_t i;
    uint16_t v_min = UINT16_MAX;
    uint16_t v_max = 0U;
    uint8_t sg_min = 0U;
    uint8_t sg_max = 0U;
    uint16_t cnt = 0U;

    if ((cv == NULL) || !cv->complete || (cv->overall_status != KR_MEAS_VALID) ||
        (cv->valid_count != KR_PACK_SERIES_GROUPS)) {
        return false;
    }

    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        if (!bitmap_test(cv->valid_bitmap, i)) {
            return false;
        }
        if (cv->cell_mv[i] < v_min) {
            v_min = cv->cell_mv[i];
            sg_min = (uint8_t)i;
        }
        if (cv->cell_mv[i] > v_max) {
            v_max = cv->cell_mv[i];
            sg_max = (uint8_t)i;
        }
        cnt++;
    }
    if (cnt != KR_PACK_SERIES_GROUPS) {
        return false;
    }
    *min_mv_out = v_min;
    *min_sg_out = sg_min;
    *max_mv_out = v_max;
    *max_sg_out = sg_max;
    return true;
}

static bool extract_worst_temps(const kr_temp_snapshot_t *tm,
                                int16_t *min_t_out, uint8_t *min_idx_out,
                                int16_t *max_t_out, uint8_t *max_idx_out) {
    uint16_t i;
    int16_t t_min = INT16_MAX;
    int16_t t_max = INT16_MIN;
    uint8_t idx_min = 0U;
    uint8_t idx_max = 0U;
    uint16_t cnt = 0U;

    if ((tm == NULL) || !tm->complete || (tm->overall_status != KR_MEAS_VALID) ||
        (tm->active_sensor_count == 0U) || (tm->valid_count < tm->active_sensor_count) ||
        (tm->active_sensor_count > KR_MAX_TEMP_SENSORS)) {
        return false;
    }

    for (i = 0U; i < tm->active_sensor_count; i++) {
        if (!bitmap_test(tm->valid_bitmap, i)) {
            return false;
        }
        if (tm->temp_ddegc[i] < t_min) {
            t_min = tm->temp_ddegc[i];
            idx_min = (uint8_t)i;
        }
        if (tm->temp_ddegc[i] > t_max) {
            t_max = tm->temp_ddegc[i];
            idx_max = (uint8_t)i;
        }
        cnt++;
    }
    if (cnt == 0U) {
        return false;
    }
    *min_t_out = t_min;
    *min_idx_out = idx_min;
    *max_t_out = t_max;
    *max_idx_out = idx_max;
    return true;
}

static uint32_t apply_relax_rate_limit(uint32_t prev_ma, uint32_t target_ma,
                                       uint32_t dt_ms, uint32_t rate_ma_s,
                                       bool *rate_limited_out) {
    uint64_t step_ma;
    uint32_t max_allowed;

    *rate_limited_out = false;
    if (target_ma <= prev_ma) {
        /* Restrictions are NEVER delayed or smoothed */
        return target_ma;
    }
    if (rate_ma_s == 0UL) {
        return target_ma;
    }
    if (dt_ms == 0UL) {
        *rate_limited_out = true;
        return prev_ma;
    }
    step_ma = ((uint64_t)rate_ma_s * (uint64_t)dt_ms) / 1000ULL;
    max_allowed = (step_ma > (uint64_t)(UINT32_MAX - prev_ma))
                      ? UINT32_MAX
                      : (prev_ma + (uint32_t)step_ma);
    if (target_ma > max_allowed) {
        *rate_limited_out = true;
        return max_allowed;
    }
    return target_ma;
}

void kr_op_limits_build_target_unverified_cfg(kr_op_limits_cfg_t *cfg_out) {
    if (cfg_out == NULL) {
        return;
    }
    memset(cfg_out, 0, sizeof(*cfg_out));
    cfg_out->schema_major = KR_OPLIM_SCHEMA_MAJOR;
    cfg_out->schema_minor = KR_OPLIM_SCHEMA_MINOR;
    cfg_out->config_id = 0x4F505430UL;
    cfg_out->provenance = KR_CTRL_PROV_UNSPECIFIED;
    cfg_out->is_target_hw = true;
    cfg_out->target_hw_authorized = false;
    cfg_out->hw_max_dcl_ma = 0UL;
    cfg_out->hw_max_ccl_ma = 0UL;
    cfg_out->max_meas_age_ms = 250U;
    cfg_out->max_est_age_ms = 500U;
}

void kr_op_limits_build_sim_default_cfg(kr_op_limits_cfg_t *cfg_out) {
    if (cfg_out == NULL) {
        return;
    }
    memset(cfg_out, 0, sizeof(*cfg_out));
    cfg_out->schema_major = KR_OPLIM_SCHEMA_MAJOR;
    cfg_out->schema_minor = KR_OPLIM_SCHEMA_MINOR;
    cfg_out->config_id = 0x53494D4CUL;
    /* Explicitly marked SYNTHETIC for host & SIL only */
    cfg_out->provenance = KR_CTRL_PROV_SYNTHETIC_SIM;
    cfg_out->is_target_hw = false;
    cfg_out->target_hw_authorized = false;
    cfg_out->hw_max_dcl_ma = 120000UL;
    cfg_out->hw_max_ccl_ma = 40000UL;
    cfg_out->max_meas_age_ms = 250U;
    cfg_out->max_est_age_ms = 500U;
    cfg_out->meas_uncert_v_mv = 5U;
    cfg_out->meas_uncert_t_ddegc = 10; /* 1.0 degC */

    /* Discharge vs min cell voltage [mV] */
    cfg_out->dcl_v_lut.count = 4U;
    cfg_out->dcl_v_lut.x[0] = 2700L; cfg_out->dcl_v_lut.y_ma[0] = 0UL;
    cfg_out->dcl_v_lut.x[1] = 2900L; cfg_out->dcl_v_lut.y_ma[1] = 40000UL;
    cfg_out->dcl_v_lut.x[2] = 3100L; cfg_out->dcl_v_lut.y_ma[2] = 120000UL;
    cfg_out->dcl_v_lut.x[3] = 4200L; cfg_out->dcl_v_lut.y_ma[3] = 120000UL;

    /* Discharge vs temperature [0.1 degC] */
    cfg_out->dcl_t_lut.count = 6U;
    cfg_out->dcl_t_lut.x[0] = -200L; cfg_out->dcl_t_lut.y_ma[0] = 0UL;
    cfg_out->dcl_t_lut.x[1] = -100L; cfg_out->dcl_t_lut.y_ma[1] = 30000UL;
    cfg_out->dcl_t_lut.x[2] = 0L;    cfg_out->dcl_t_lut.y_ma[2] = 120000UL;
    cfg_out->dcl_t_lut.x[3] = 450L;  cfg_out->dcl_t_lut.y_ma[3] = 120000UL;
    cfg_out->dcl_t_lut.x[4] = 550L;  cfg_out->dcl_t_lut.y_ma[4] = 40000UL;
    cfg_out->dcl_t_lut.x[5] = 600L;  cfg_out->dcl_t_lut.y_ma[5] = 0UL;

    /* Charge vs max cell voltage [mV] */
    cfg_out->ccl_v_lut.count = 4U;
    cfg_out->ccl_v_lut.x[0] = 2700L; cfg_out->ccl_v_lut.y_ma[0] = 40000UL;
    cfg_out->ccl_v_lut.x[1] = 4050L; cfg_out->ccl_v_lut.y_ma[1] = 40000UL;
    cfg_out->ccl_v_lut.x[2] = 4180L; cfg_out->ccl_v_lut.y_ma[2] = 10000UL;
    cfg_out->ccl_v_lut.x[3] = 4250L; cfg_out->ccl_v_lut.y_ma[3] = 0UL;

    /* Charge vs temperature [0.1 degC] (0..45 C synthetic window) */
    cfg_out->ccl_t_lut.count = 7U;
    cfg_out->ccl_t_lut.x[0] = -50L; cfg_out->ccl_t_lut.y_ma[0] = 0UL;
    cfg_out->ccl_t_lut.x[1] = 0L;   cfg_out->ccl_t_lut.y_ma[1] = 0UL;
    cfg_out->ccl_t_lut.x[2] = 50L;  cfg_out->ccl_t_lut.y_ma[2] = 15000UL;
    cfg_out->ccl_t_lut.x[3] = 150L; cfg_out->ccl_t_lut.y_ma[3] = 40000UL;
    cfg_out->ccl_t_lut.x[4] = 400L; cfg_out->ccl_t_lut.y_ma[4] = 40000UL;
    cfg_out->ccl_t_lut.x[5] = 450L; cfg_out->ccl_t_lut.y_ma[5] = 15000UL;
    cfg_out->ccl_t_lut.x[6] = 500L; cfg_out->ccl_t_lut.y_ma[6] = 0UL;

    /* Optional SOC restriction LUTs (x in 0.1 % SOC = 0..1000) */
    cfg_out->dcl_soc_lut.count = 4U;
    cfg_out->dcl_soc_lut.x[0] = 0L;    cfg_out->dcl_soc_lut.y_ma[0] = 0UL;
    cfg_out->dcl_soc_lut.x[1] = 100L;  cfg_out->dcl_soc_lut.y_ma[1] = 40000UL;
    cfg_out->dcl_soc_lut.x[2] = 200L;  cfg_out->dcl_soc_lut.y_ma[2] = 120000UL;
    cfg_out->dcl_soc_lut.x[3] = 1000L; cfg_out->dcl_soc_lut.y_ma[3] = 120000UL;

    cfg_out->ccl_soc_lut.count = 4U;
    cfg_out->ccl_soc_lut.x[0] = 0L;    cfg_out->ccl_soc_lut.y_ma[0] = 40000UL;
    cfg_out->ccl_soc_lut.x[1] = 850L;  cfg_out->ccl_soc_lut.y_ma[1] = 40000UL;
    cfg_out->ccl_soc_lut.x[2] = 950L;  cfg_out->ccl_soc_lut.y_ma[2] = 12000UL;
    cfg_out->ccl_soc_lut.x[3] = 1000L; cfg_out->ccl_soc_lut.y_ma[3] = 0UL;

    cfg_out->use_soc_derating = true;
    cfg_out->use_soh_derating = true;
    cfg_out->max_relax_ma_per_s = 15000UL;
}

kr_status_t kr_op_limits_validate_cfg(const kr_op_limits_cfg_t *cfg) {
    if (cfg == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if ((cfg->schema_major != KR_OPLIM_SCHEMA_MAJOR) ||
        (cfg->hw_max_dcl_ma > KR_OPLIM_ABS_MAX_CURR_MA) ||
        (cfg->hw_max_ccl_ma > KR_OPLIM_ABS_MAX_CURR_MA) ||
        (kr_time_validate_interval_ms(cfg->max_meas_age_ms) != KR_OK) ||
        (cfg->max_meas_age_ms == 0U) ||
        (kr_time_validate_interval_ms(cfg->max_est_age_ms) != KR_OK) ||
        (cfg->meas_uncert_t_ddegc < 0)) {
        return KR_ERR_INVALID_CFG;
    }
    if (cfg->is_target_hw && !cfg->target_hw_authorized) {
        /* Fail-closed unverified target config is valid to initialize (stays UNAVAILABLE) */
        return KR_OK;
    }
    if (cfg->provenance == KR_CTRL_PROV_UNSPECIFIED) {
        return KR_ERR_INVALID_CFG;
    }
    if (cfg->is_target_hw && (cfg->provenance == KR_CTRL_PROV_SYNTHETIC_SIM)) {
        return KR_ERR_NOT_AUTHORIZED;
    }
    if ((validate_lut(&cfg->dcl_v_lut, KR_OPLIM_ABS_MAX_CURR_MA) != KR_OK) ||
        (validate_lut(&cfg->dcl_t_lut, KR_OPLIM_ABS_MAX_CURR_MA) != KR_OK) ||
        (validate_lut(&cfg->ccl_v_lut, KR_OPLIM_ABS_MAX_CURR_MA) != KR_OK) ||
        (validate_lut(&cfg->ccl_t_lut, KR_OPLIM_ABS_MAX_CURR_MA) != KR_OK)) {
        return KR_ERR_INVALID_CFG;
    }
    if (cfg->use_soc_derating) {
        if ((validate_lut(&cfg->dcl_soc_lut, KR_OPLIM_ABS_MAX_CURR_MA) != KR_OK) ||
            (validate_lut(&cfg->ccl_soc_lut, KR_OPLIM_ABS_MAX_CURR_MA) != KR_OK)) {
            return KR_ERR_INVALID_CFG;
        }
    }
    return KR_OK;
}

kr_status_t kr_op_limits_init(const kr_op_limits_cfg_t *cfg) {
    kr_status_t st;
    memset(&g_oplim, 0, sizeof(g_oplim));
    st = kr_op_limits_validate_cfg(cfg);
    if (st != KR_OK) {
        return st;
    }
    g_oplim.cfg = *cfg;
    g_oplim.initialized = true;
    return KR_OK;
}

bool kr_op_limits_is_initialized(void) {
    return g_oplim.initialized;
}

kr_status_t kr_op_limits_eval(uint32_t now_ms,
                              const kr_cell_v_snapshot_t *cell_v,
                              const kr_temp_snapshot_t *temp,
                              const kr_pack_snapshot_t *pack,
                              const kr_safety_snapshot_t *safety,
                              const kr_est_snapshot_t *est,
                              kr_op_limits_out_t *out) {
    kr_meas_status_t cv_f = KR_MEAS_INVALID;
    kr_meas_status_t tm_f = KR_MEAS_INVALID;
    kr_meas_status_t saf_f = KR_MEAS_INVALID;
    uint16_t v_min = 0U;
    uint16_t v_max = 0U;
    uint8_t sg_min = 0U;
    uint8_t sg_max = 0U;
    int16_t t_min = 0;
    int16_t t_max = 0;
    uint8_t ts_min = 0U;
    uint8_t ts_max = 0U;
    uint32_t dcl;
    uint32_t ccl;
    kr_oplim_reason_t dcl_r = KR_OPLIM_REASON_HW_CAP;
    kr_oplim_reason_t ccl_r = KR_OPLIM_REASON_HW_CAP;
    uint8_t dcl_ch = 0U;
    uint8_t dcl_seg = 0xFFU;
    uint8_t ccl_ch = 0U;
    uint8_t ccl_seg = 0xFFU;
    bool safety_inhib = false;
    bool est_ok = false;

    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(out, 0, sizeof(*out));
    out->eval_timestamp_ms = now_ms;
    out->dcl_limiting_seg = 0xFFU;
    out->ccl_limiting_seg = 0xFFU;

    if (!g_oplim.initialized) {
        out->state = KR_OPLIM_STATE_UNINITIALIZED;
        return KR_ERR_NOT_INITIALIZED;
    }

    g_oplim.generation++;
    out->generation = g_oplim.generation;
    out->config_id = g_oplim.cfg.config_id;
    out->provenance = g_oplim.cfg.provenance;

    if ((g_oplim.cfg.is_target_hw && !g_oplim.cfg.target_hw_authorized) ||
        (g_oplim.cfg.provenance == KR_CTRL_PROV_UNSPECIFIED)) {
        g_oplim.has_prev_valid = false;
        g_oplim.prev_dcl_ma = 0UL;
        g_oplim.prev_ccl_ma = 0UL;
        out->state = KR_OPLIM_STATE_UNAVAILABLE;
        out->dcl_reason = KR_OPLIM_REASON_CONFIG_UNVERIFIED;
        out->ccl_reason = KR_OPLIM_REASON_CONFIG_UNVERIFIED;
        return KR_OK;
    }

    if (cell_v != NULL) { out->src_cell_v_ts_ms = cell_v->acq_timestamp_ms; }
    if (temp != NULL)   { out->src_temp_ts_ms   = temp->acq_timestamp_ms; }
    if (safety != NULL) { out->src_safety_ts_ms = safety->eval_timestamp_ms; }
    if (est != NULL)    { out->src_est_ts_ms    = est->eval_timestamp_ms; }

    /* Mandatory safety evaluation takes immediate fail-safe precedence */
    if ((safety == NULL) || !extract_worst_cells(cell_v, &v_min, &sg_min, &v_max, &sg_max) ||
        !extract_worst_temps(temp, &t_min, &ts_min, &t_max, &ts_max)) {
        g_oplim.prev_dcl_ma = 0UL;
        g_oplim.prev_ccl_ma = 0UL;
        g_oplim.has_prev_valid = false;
        out->state = KR_OPLIM_STATE_INVALID_INPUT;
        out->dcl_reason = KR_OPLIM_REASON_INPUT_INVALID;
        out->ccl_reason = KR_OPLIM_REASON_INPUT_INVALID;
        return KR_OK;
    }

    (void)kr_meas_eval_freshness_ms(now_ms, cell_v->acq_timestamp_ms,
                                    g_oplim.cfg.max_meas_age_ms, true, &cv_f);
    (void)kr_meas_eval_freshness_ms(now_ms, temp->acq_timestamp_ms,
                                    g_oplim.cfg.max_meas_age_ms, true, &tm_f);
    (void)kr_meas_eval_freshness_ms(now_ms, safety->eval_timestamp_ms,
                                    g_oplim.cfg.max_meas_age_ms, true, &saf_f);
    if ((cv_f != KR_MEAS_VALID) || (tm_f != KR_MEAS_VALID) || (saf_f != KR_MEAS_VALID) ||
        ((pack != NULL) && (pack->pack_comm_status == KR_COMM_FAULT))) {
        g_oplim.prev_dcl_ma = 0UL;
        g_oplim.prev_ccl_ma = 0UL;
        g_oplim.has_prev_valid = false;
        out->state = KR_OPLIM_STATE_STALE_INPUT;
        out->dcl_reason = KR_OPLIM_REASON_INPUT_STALE;
        out->ccl_reason = KR_OPLIM_REASON_INPUT_STALE;
        return KR_OK;
    }

    if (!safety->logical_ams_in_ok_req ||
        (safety->bms_state == (uint8_t)KR_STATE_BOOT) ||
        (safety->bms_state == (uint8_t)KR_STATE_SELF_TEST) ||
        (safety->bms_state == (uint8_t)KR_STATE_FAULT_LATCHED) ||
        (safety->bms_state == (uint8_t)KR_STATE_SHUTDOWN) ||
        ((safety->active_fault_mask_lo & ~KR_FLT_NON_CRITICAL_WARN_MASK_LO) != 0UL) ||
        (safety->latched_fault_mask_lo != 0UL) ||
        (safety->active_fault_mask_hi != 0UL) ||
        (safety->latched_fault_mask_hi != 0UL)) {
        safety_inhib = true;
    }

    if (safety_inhib) {
        g_oplim.prev_dcl_ma = 0UL;
        g_oplim.prev_ccl_ma = 0UL;
        g_oplim.prev_eval_ms = now_ms;
        g_oplim.has_prev_valid = true;
        out->state = KR_OPLIM_STATE_INHIBITED;
        out->valid = true;
        out->dcl_ma = 0UL;
        out->ccl_ma = 0UL;
        out->dcl_inhibited = true;
        out->ccl_inhibited = true;
        out->inhibit_reason = KR_OPLIM_REASON_SAFETY_INHIBIT;
        out->dcl_reason = KR_OPLIM_REASON_SAFETY_INHIBIT;
        out->ccl_reason = KR_OPLIM_REASON_SAFETY_INHIBIT;
        return KR_OK;
    }

    /* 1. Start from hardware capability envelope */
    dcl = g_oplim.cfg.hw_max_dcl_ma;
    ccl = g_oplim.cfg.hw_max_ccl_ma;

    /* 2. Voltage worst-case derating with uncertainty margin */
    {
        int32_t v_dcl_eff = (int32_t)v_min - (int32_t)g_oplim.cfg.meas_uncert_v_mv;
        int32_t v_ccl_eff = (int32_t)v_max + (int32_t)g_oplim.cfg.meas_uncert_v_mv;
        uint32_t lv_dcl = eval_lut_pwl(&g_oplim.cfg.dcl_v_lut, v_dcl_eff);
        uint32_t lv_ccl = eval_lut_pwl(&g_oplim.cfg.ccl_v_lut, v_ccl_eff);
        if (lv_dcl < dcl) {
            dcl = lv_dcl;
            dcl_r = KR_OPLIM_REASON_CELL_V_LOW;
            dcl_ch = sg_min;
            dcl_seg = (uint8_t)(sg_min / KR_SEG_SERIES_GROUPS);
        }
        if (lv_ccl < ccl) {
            ccl = lv_ccl;
            ccl_r = KR_OPLIM_REASON_CELL_V_HIGH;
            ccl_ch = sg_max;
            ccl_seg = (uint8_t)(sg_max / KR_SEG_SERIES_GROUPS);
        }
    }

    /* 3. Worst-case thermal derating (both cold and hot extremes evaluated independently) */
    {
        int32_t t_cold = (int32_t)t_min - (int32_t)g_oplim.cfg.meas_uncert_t_ddegc;
        int32_t t_hot  = (int32_t)t_max + (int32_t)g_oplim.cfg.meas_uncert_t_ddegc;
        uint32_t ld_cold = eval_lut_pwl(&g_oplim.cfg.dcl_t_lut, t_cold);
        uint32_t ld_hot  = eval_lut_pwl(&g_oplim.cfg.dcl_t_lut, t_hot);
        uint32_t lc_cold = eval_lut_pwl(&g_oplim.cfg.ccl_t_lut, t_cold);
        uint32_t lc_hot  = eval_lut_pwl(&g_oplim.cfg.ccl_t_lut, t_hot);

        if (ld_cold < dcl) {
            dcl = ld_cold; dcl_r = KR_OPLIM_REASON_TEMP_LOW;
            dcl_ch = ts_min; dcl_seg = g_oplim.cfg.is_target_hw ? 0xFFU : (uint8_t)(ts_min / 4U);
        }
        if (ld_hot < dcl) {
            dcl = ld_hot; dcl_r = KR_OPLIM_REASON_TEMP_HIGH;
            dcl_ch = ts_max; dcl_seg = g_oplim.cfg.is_target_hw ? 0xFFU : (uint8_t)(ts_max / 4U);
        }
        if (lc_cold < ccl) {
            ccl = lc_cold; ccl_r = KR_OPLIM_REASON_TEMP_LOW;
            ccl_ch = ts_min; ccl_seg = g_oplim.cfg.is_target_hw ? 0xFFU : (uint8_t)(ts_min / 4U);
        }
        if (lc_hot < ccl) {
            ccl = lc_hot; ccl_r = KR_OPLIM_REASON_TEMP_HIGH;
            ccl_ch = ts_max; ccl_seg = g_oplim.cfg.is_target_hw ? 0xFFU : (uint8_t)(ts_max / 4U);
        }
    }

    /* 4. Optional qualified SOC & SOH restrictions (ONLY reduce, NEVER relax) */
    if (est != NULL) {
        kr_meas_status_t est_f = KR_MEAS_INVALID;
        (void)kr_meas_eval_freshness_ms(now_ms, est->eval_timestamp_ms,
                                        g_oplim.cfg.max_est_age_ms, true, &est_f);
        est_ok = est->soc_valid &&
                 (est->est_state == (uint8_t)KR_EST_STATE_VALID) &&
                 !est->numerical_fault_fallback &&
                 (est_f == KR_MEAS_VALID) &&
                 isfinite(est->soc_pct);

        if (est_ok && g_oplim.cfg.use_soc_derating) {
            float32_t s = est->soc_pct;
            int32_t s_dpct;
            uint32_t ls_d;
            uint32_t ls_c;
            if (s < 0.0f) { s = 0.0f; }
            if (s > 100.0f) { s = 100.0f; }
            s_dpct = (int32_t)((s * 10.0f) + 0.5f);
            ls_d = eval_lut_pwl(&g_oplim.cfg.dcl_soc_lut, s_dpct);
            ls_c = eval_lut_pwl(&g_oplim.cfg.ccl_soc_lut, s_dpct);
            if (ls_d < dcl) {
                dcl = ls_d; dcl_r = KR_OPLIM_REASON_SOC_LOW;
                dcl_ch = 0U; dcl_seg = 0xFFU;
            }
            if (ls_c < ccl) {
                ccl = ls_c; ccl_r = KR_OPLIM_REASON_SOC_HIGH;
                ccl_ch = 0U; ccl_seg = 0xFFU;
            }
            out->est_used = true;
        }

        if (g_oplim.cfg.use_soh_derating && (est_f == KR_MEAS_VALID) &&
            !est->numerical_fault_fallback && est->soh_valid) {
            if (est->soh_cap_valid && isfinite(est->soh_cap_pct) &&
                (est->soh_cap_pct >= 20.0f) && (est->soh_cap_pct < 100.0f)) {
                uint32_t cap_ccl = (uint32_t)(((float32_t)g_oplim.cfg.hw_max_ccl_ma *
                                               (est->soh_cap_pct * 0.01f)) + 0.5f);
                if (cap_ccl < ccl) {
                    ccl = cap_ccl; ccl_r = KR_OPLIM_REASON_SOH_CAP;
                    out->soh_used = true;
                }
            }
            if (est->soh_res_valid && isfinite(est->soh_res_pct) &&
                (est->soh_res_pct >= 20.0f) && (est->soh_res_pct < 100.0f)) {
                float32_t factor = est->soh_res_pct * 0.01f;
                uint32_t res_dcl = (uint32_t)(((float32_t)g_oplim.cfg.hw_max_dcl_ma * factor) + 0.5f);
                uint32_t res_ccl = (uint32_t)(((float32_t)g_oplim.cfg.hw_max_ccl_ma * factor) + 0.5f);
                if (res_dcl < dcl) {
                    dcl = res_dcl; dcl_r = KR_OPLIM_REASON_SOH_RES;
                    out->soh_used = true;
                }
                if (res_ccl < ccl) {
                    ccl = res_ccl; ccl_r = KR_OPLIM_REASON_SOH_RES;
                    out->soh_used = true;
                }
            }
        }
    }

    /* 5. Asymmetric rate limiting: instant drop, rate-limited relaxation */
    if (g_oplim.has_prev_valid) {
        uint32_t dt_ms = kr_elapsed_ms(now_ms, g_oplim.prev_eval_ms);
        bool rl_d = false;
        bool rl_c = false;
        dcl = apply_relax_rate_limit(g_oplim.prev_dcl_ma, dcl, dt_ms,
                                     g_oplim.cfg.max_relax_ma_per_s, &rl_d);
        ccl = apply_relax_rate_limit(g_oplim.prev_ccl_ma, ccl, dt_ms,
                                     g_oplim.cfg.max_relax_ma_per_s, &rl_c);
        if (rl_d) { dcl_r = KR_OPLIM_REASON_RATE_LIMIT_RELAX; }
        if (rl_c) { ccl_r = KR_OPLIM_REASON_RATE_LIMIT_RELAX; }
    }

    g_oplim.prev_dcl_ma = dcl;
    g_oplim.prev_ccl_ma = ccl;
    g_oplim.prev_eval_ms = now_ms;
    g_oplim.has_prev_valid = true;

    out->dcl_ma = dcl;
    out->ccl_ma = ccl;
    out->valid = true;
    out->dcl_reason = dcl_r;
    out->ccl_reason = ccl_r;
    out->dcl_limiting_ch = dcl_ch;
    out->dcl_limiting_seg = dcl_seg;
    out->ccl_limiting_ch = ccl_ch;
    out->ccl_limiting_seg = ccl_seg;
    out->state = est_ok ? KR_OPLIM_STATE_VALID_FULL : KR_OPLIM_STATE_VALID_DEGRADED_EST;
    return KR_OK;
}
