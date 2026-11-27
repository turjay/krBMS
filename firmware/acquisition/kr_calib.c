// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_calib.c
 * @brief Calibration record validation, origin provenance enforcement, and NTC LUT checks.
 */

#include "kr_calib.h"

#include <math.h>
#include <string.h>

kr_status_t kr_calib_validate_record(const kr_calib_record_t *rec, bool is_target_hw) {
    uint8_t i;

    if (rec == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if ((rec->model_id == 0U) || (rec->version == 0U) ||
        (rec->origin == KR_CALIB_ORIGIN_UNCONFIGURED) ||
        (rec->origin > KR_CALIB_ORIGIN_PHYSICALLY_VALIDATED)) {
        return KR_ERR_INVALID_CFG;
    }
    if (is_target_hw && (rec->origin == KR_CALIB_ORIGIN_SYNTHETIC_SIM)) {
        return KR_ERR_NOT_AUTHORIZED;
    }
    if (!isfinite(rec->valid_in_min) || !isfinite(rec->valid_in_max) ||
        !isfinite(rec->valid_out_min) || !isfinite(rec->valid_out_max) ||
        !isfinite(rec->uncertainty) ||
        (rec->valid_in_min >= rec->valid_in_max) ||
        (rec->valid_out_min >= rec->valid_out_max) ||
        (rec->uncertainty < 0.0f)) {
        return KR_ERR_INVALID_CFG;
    }
    for (i = 0U; i < 4U; i++) {
        if (!isfinite(rec->coeff[i])) {
            return KR_ERR_INVALID_CFG;
        }
    }
    return KR_OK;
}

bool kr_calib_is_physically_validated(const kr_calib_record_t *rec) {
    if (rec == NULL) {
        return false;
    }
    if (kr_calib_validate_record(rec, true) != KR_OK) {
        return false;
    }
    return (rec->origin == KR_CALIB_ORIGIN_PHYSICALLY_VALIDATED);
}

kr_status_t kr_calib_record_from_cfg(const kr_cfg_bundle_t *cfg,
                                     uint8_t domain_tag,
                                     kr_calib_record_t *rec_out) {
    if ((cfg == NULL) || (rec_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    memset(rec_out, 0, sizeof(*rec_out));
    rec_out->model_id = (uint16_t)(0x4D00U | (uint16_t)domain_tag);
    rec_out->version = 1U;
    rec_out->backend_id = (uint8_t)cfg->hw.curr_backend;

    if (!cfg->calib.calibrated) {
        rec_out->origin = KR_CALIB_ORIGIN_UNCONFIGURED;
        return KR_ERR_NOT_SUPPORTED;
    }

    if (cfg->hw.origin == KR_CFG_ORIGIN_SIMULATION) {
        rec_out->origin = KR_CALIB_ORIGIN_SYNTHETIC_SIM;
    } else if (cfg->hw.origin == KR_CFG_ORIGIN_TARGET_HW_VERIFIED) {
        rec_out->origin = KR_CALIB_ORIGIN_PHYSICALLY_VALIDATED;
    } else {
        rec_out->origin = KR_CALIB_ORIGIN_HW_ENGINEERING;
    }

    if (domain_tag == 1U) {
        /* Pack current */
        rec_out->unit_code = KR_UNIT_MA;
        rec_out->coeff[0] = (float32_t)cfg->calib.shunt_resistance_uohm;
        rec_out->coeff[1] = (float32_t)cfg->calib.current_sign_mult;
        rec_out->coeff[2] = cfg->calib.analog_hall_sens_mv_per_a;
        rec_out->coeff[3] = cfg->calib.analog_hall_vref_mv;
        rec_out->valid_in_min = -2000000.0f;
        rec_out->valid_in_max = 2000000.0f;
        rec_out->valid_out_min = -2000000.0f;
        rec_out->valid_out_max = 2000000.0f;
        rec_out->uncertainty = 0.0f;
    } else {
        /* Temperature NTC / Beta default */
        rec_out->unit_code = KR_UNIT_DDEGC;
        rec_out->coeff[0] = (float32_t)cfg->calib.ntc_r25_ohm;
        rec_out->coeff[1] = (float32_t)cfg->calib.ntc_pullup_rp_ohm;
        rec_out->coeff[2] = cfg->calib.ntc_beta_k;
        rec_out->valid_in_min = 1.0f;
        rec_out->valid_in_max = 5000.0f;
        rec_out->valid_out_min = -400.0f;
        rec_out->valid_out_max = 1250.0f;
        rec_out->uncertainty = cfg->calib.meas_uncertainty_t_c;
    }
    return KR_OK;
}

kr_status_t kr_calib_validate_ntc_lut(const kr_ntc_lut_t *lut) {
    uint8_t i;

    if (lut == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if ((lut->count < 2U) || (lut->count > KR_NTC_LUT_MAX_POINTS)) {
        return KR_ERR_INVALID_CFG;
    }

    for (i = 0U; i < lut->count; i++) {
        if (lut->points[i].res_ohm == 0UL) {
            return KR_ERR_INVALID_CFG;
        }
        if (i > 0U) {
            if ((lut->points[i].res_ohm >= lut->points[i - 1U].res_ohm) ||
                (lut->points[i].temp_ddegc <= lut->points[i - 1U].temp_ddegc)) {
                return KR_ERR_INVALID_CFG;
            }
        }
    }
    return KR_OK;
}
