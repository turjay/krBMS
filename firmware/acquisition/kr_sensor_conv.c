// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_sensor_conv.c
 * @brief Clean-room current, pack-voltage, and NTC temperature conversion services.
 *
 * Uncalibrated or unsupported hardware paths fail explicitly to `KR_MEAS_INVALID`
 * without fabricated shunt, Hall sensitivity, HV divider, or pull-up values.
 */

#include "kr_calib.h"

#include <math.h>
#include <string.h>

#define KR_CURR_ABS_MAX_MA          (2000000L) /* +-2000 A sanity saturation guard */
#define KR_LEM_EEPROM_ERR_LOW_MV    (50L)
#define KR_LEM_MAX_OUT_MV           (4950L)
#define KR_PACK_V_ABS_MAX_MV        (700000L)  /* 700 V plausible HV divider envelope */
#define KR_NTC_RATIO_SHORT_MIN      (0.01f)
#define KR_NTC_RATIO_OPEN_MAX       (0.99f)
#define KR_NTC_T25_KELVIN           (298.15f)
#define KR_NTC_KELVIN_OFFSET        (273.15f)
#define KR_NTC_MIN_DDEGC            (-400)     /* -40.0 degC */
#define KR_NTC_MAX_DDEGC            (1250)     /* +125.0 degC */

static int32_t round_f32_to_i32_bounded(float32_t v, int32_t min_val, int32_t max_val, bool *ok_out) {
    float32_t rounded;
    if (!isfinite(v) || (v < (float32_t)min_val) || (v > (float32_t)max_val)) {
        *ok_out = false;
        return 0L;
    }
    rounded = (v >= 0.0f) ? (v + 0.5f) : (v - 0.5f);
    if ((rounded < (float32_t)min_val) || (rounded > (float32_t)max_val)) {
        *ok_out = false;
        return 0L;
    }
    *ok_out = true;
    return (int32_t)rounded;
}

static kr_status_t compute_ntc_resistance_ohm(const kr_calib_cfg_t *calib,
                                              const kr_ntc_raw_t *raw,
                                              float32_t *r_ntc_out,
                                              kr_meas_status_t *fault_status_out) {
    float32_t ratio;
    float32_t r_ntc;

    if ((calib == NULL) || (raw == NULL) || (r_ntc_out == NULL) || (fault_status_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!calib->calibrated || (calib->ntc_pullup_rp_ohm == 0UL) || !raw->raw_valid || (raw->vref2_mv == 0U)) {
        *fault_status_out = KR_MEAS_INVALID;
        return KR_ERR_NOT_SUPPORTED;
    }
    if (raw->gpio_mv >= raw->vref2_mv) {
        *fault_status_out = KR_MEAS_OPEN_WIRE;
        return KR_OK;
    }

    ratio = (float32_t)raw->gpio_mv / (float32_t)raw->vref2_mv;
    if (!isfinite(ratio)) {
        *fault_status_out = KR_MEAS_INVALID;
        return KR_ERR_INVALID_DATA;
    }
    if (ratio <= KR_NTC_RATIO_SHORT_MIN) {
        *fault_status_out = KR_MEAS_SHORT_CIRCUIT;
        return KR_OK;
    }
    if (ratio >= KR_NTC_RATIO_OPEN_MAX) {
        *fault_status_out = KR_MEAS_OPEN_WIRE;
        return KR_OK;
    }

    r_ntc = ((float32_t)calib->ntc_pullup_rp_ohm * ratio) / (1.0f - ratio);
    if (!isfinite(r_ntc) || (r_ntc <= 0.0f)) {
        *fault_status_out = KR_MEAS_INVALID;
        return KR_ERR_INVALID_DATA;
    }

    *r_ntc_out = r_ntc;
    *fault_status_out = KR_MEAS_VALID;
    return KR_OK;
}

static void finalize_temp_c_to_sample(float32_t temp_c, kr_temp_sample_t *sample_out) {
    float32_t ddegc_f = temp_c * 10.0f;
    bool ok = false;
    int32_t ddegc_i;

    if (!isfinite(ddegc_f)) {
        sample_out->status = KR_MEAS_INVALID;
        sample_out->temp_ddegc = 0;
        return;
    }
    ddegc_i = round_f32_to_i32_bounded(ddegc_f, KR_NTC_MIN_DDEGC, KR_NTC_MAX_DDEGC, &ok);
    if (!ok) {
        sample_out->status = KR_MEAS_OUT_OF_RANGE;
        sample_out->temp_ddegc = 0;
        return;
    }
    sample_out->temp_ddegc = (int16_t)ddegc_i;
    sample_out->status = KR_MEAS_VALID;
}

kr_status_t kr_sensor_convert_current(const kr_calib_cfg_t *calib,
                                      kr_curr_backend_t backend,
                                      int32_t raw_signed_input,
                                      uint16_t vref_meas_mv,
                                      bool hw_oc_asserted,
                                      uint32_t now_ms,
                                      kr_curr_sample_t *sample_out) {
    if (sample_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }

    memset(sample_out, 0, sizeof(*sample_out));
    sample_out->backend = backend;
    sample_out->timestamp_ms = now_ms;
    sample_out->hw_oc_flag = hw_oc_asserted;
    sample_out->status = KR_MEAS_INVALID;

    if ((calib == NULL) || (!calib->calibrated) ||
        ((calib->current_sign_mult != 1) && (calib->current_sign_mult != -1))) {
        return KR_OK;
    }

    switch (backend) {
    case KR_CURR_BACKEND_ADBMS2950: {
        int64_t num_ma;
        int64_t ma;
        if (calib->shunt_resistance_uohm == 0UL) {
            return KR_OK;
        }
        /* raw_signed_input in microvolts (1 uV/LSB on preliminary ADBMS2950B I1ADC) */
        num_ma = (int64_t)raw_signed_input * 1000LL * (int64_t)calib->current_sign_mult;
        /* Symmetric integer half-away-from-zero division rounding */
        {
            int64_t den = (int64_t)calib->shunt_resistance_uohm;
            int64_t half = den / 2LL;
            ma = (num_ma >= 0LL) ? ((num_ma + half) / den) : ((num_ma - half) / den);
        }
        if ((ma > (int64_t)KR_CURR_ABS_MAX_MA) || (ma < -(int64_t)KR_CURR_ABS_MAX_MA)) {
            sample_out->status = KR_MEAS_OUT_OF_RANGE;
            return KR_OK;
        }
        sample_out->current_ma = (int32_t)ma;
        sample_out->status = KR_MEAS_VALID;
        return KR_OK;
    }

    case KR_CURR_BACKEND_ANALOG_HALL: {
        float32_t vref = (vref_meas_mv > 0U) ? (float32_t)vref_meas_mv : calib->analog_hall_vref_mv;
        float32_t diff_mv;
        float32_t ma_f;
        bool ok = false;
        int32_t ma;

        if (!isfinite(calib->analog_hall_sens_mv_per_a) || (calib->analog_hall_sens_mv_per_a <= 0.0f) ||
            !isfinite(vref) || (vref <= 0.0f)) {
            return KR_OK;
        }
        if (raw_signed_input < KR_LEM_EEPROM_ERR_LOW_MV) {
            sample_out->status = KR_MEAS_INVALID;
            return KR_OK;
        }
        if (raw_signed_input > KR_LEM_MAX_OUT_MV) {
            sample_out->status = KR_MEAS_OUT_OF_RANGE;
            return KR_OK;
        }
        diff_mv = ((float32_t)raw_signed_input - vref) * (float32_t)calib->current_sign_mult;
        ma_f = (diff_mv * 1000.0f) / calib->analog_hall_sens_mv_per_a;
        ma = round_f32_to_i32_bounded(ma_f, -KR_CURR_ABS_MAX_MA, KR_CURR_ABS_MAX_MA, &ok);
        if (!ok) {
            sample_out->status = KR_MEAS_OUT_OF_RANGE;
            return KR_OK;
        }
        sample_out->current_ma = ma;
        sample_out->status = KR_MEAS_VALID;
        return KR_OK;
    }

    case KR_CURR_BACKEND_SIMULATION: {
        int64_t ma = (int64_t)raw_signed_input * (int64_t)calib->current_sign_mult;
        if ((ma > (int64_t)KR_CURR_ABS_MAX_MA) || (ma < -(int64_t)KR_CURR_ABS_MAX_MA)) {
            sample_out->status = KR_MEAS_OUT_OF_RANGE;
            return KR_OK;
        }
        sample_out->current_ma = (int32_t)ma;
        sample_out->status = KR_MEAS_VALID;
        return KR_OK;
    }

    case KR_CURR_BACKEND_NONE:
    default:
        return KR_OK;
    }
}

kr_status_t kr_sensor_convert_temp(const kr_calib_cfg_t *calib,
                                   const kr_ntc_raw_t *raw,
                                   kr_temp_sample_t *sample_out) {
    float32_t r_ntc = 0.0f;
    kr_meas_status_t div_st = KR_MEAS_INVALID;
    float32_t inv_t;
    float32_t temp_k;

    if (sample_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(sample_out, 0, sizeof(*sample_out));
    sample_out->status = KR_MEAS_INVALID;
    if (raw != NULL) {
        sample_out->timestamp_ms = raw->raw_acq_timestamp_ms;
    }

    if ((calib == NULL) || (raw == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    (void)compute_ntc_resistance_ohm(calib, raw, &r_ntc, &div_st);
    if (div_st != KR_MEAS_VALID) {
        sample_out->status = div_st;
        return KR_OK;
    }

    if ((calib->temp_method != KR_TEMP_CONV_BETA) ||
        (calib->ntc_r25_ohm == 0UL) ||
        !isfinite(calib->ntc_beta_k) || (calib->ntc_beta_k <= 0.0f)) {
        sample_out->status = KR_MEAS_INVALID;
        return KR_OK;
    }

    inv_t = (1.0f / KR_NTC_T25_KELVIN) +
            ((1.0f / calib->ntc_beta_k) * logf(r_ntc / (float32_t)calib->ntc_r25_ohm));
    if (!isfinite(inv_t) || (inv_t <= 0.0f)) {
        sample_out->status = KR_MEAS_INVALID;
        return KR_OK;
    }

    temp_k = 1.0f / inv_t;
    finalize_temp_c_to_sample(temp_k - KR_NTC_KELVIN_OFFSET, sample_out);
    return KR_OK;
}

kr_status_t kr_sensor_convert_temp_sh(const kr_calib_cfg_t *calib,
                                      const kr_ntc_sh_coeff_t *sh,
                                      const kr_ntc_raw_t *raw,
                                      kr_temp_sample_t *sample_out) {
    float32_t r_ntc = 0.0f;
    kr_meas_status_t div_st = KR_MEAS_INVALID;
    float32_t ln_r;
    float32_t inv_t;

    if (sample_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(sample_out, 0, sizeof(*sample_out));
    sample_out->status = KR_MEAS_INVALID;
    if (raw != NULL) {
        sample_out->timestamp_ms = raw->raw_acq_timestamp_ms;
    }
    if ((calib == NULL) || (sh == NULL) || (raw == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    (void)compute_ntc_resistance_ohm(calib, raw, &r_ntc, &div_st);
    if (div_st != KR_MEAS_VALID) {
        sample_out->status = div_st;
        return KR_OK;
    }

    if ((calib->temp_method != KR_TEMP_CONV_STEINHART_HART) ||
        !isfinite(sh->coeff_a) || !isfinite(sh->coeff_b) || !isfinite(sh->coeff_c)) {
        return KR_OK;
    }

    ln_r = logf(r_ntc);
    inv_t = sh->coeff_a + (sh->coeff_b * ln_r) + (sh->coeff_c * ln_r * ln_r * ln_r);
    if (!isfinite(inv_t) || (inv_t <= 0.0f)) {
        return KR_OK;
    }

    finalize_temp_c_to_sample((1.0f / inv_t) - KR_NTC_KELVIN_OFFSET, sample_out);
    return KR_OK;
}

kr_status_t kr_sensor_convert_temp_lut(const kr_calib_cfg_t *calib,
                                       const kr_ntc_lut_t *lut,
                                       const kr_ntc_raw_t *raw,
                                       kr_temp_sample_t *sample_out) {
    float32_t r_ntc = 0.0f;
    kr_meas_status_t div_st = KR_MEAS_INVALID;
    uint8_t i;

    if (sample_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(sample_out, 0, sizeof(*sample_out));
    sample_out->status = KR_MEAS_INVALID;
    if (raw != NULL) {
        sample_out->timestamp_ms = raw->raw_acq_timestamp_ms;
    }
    if ((calib == NULL) || (lut == NULL) || (raw == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    (void)compute_ntc_resistance_ohm(calib, raw, &r_ntc, &div_st);
    if (div_st != KR_MEAS_VALID) {
        sample_out->status = div_st;
        return KR_OK;
    }

    if ((calib->temp_method != KR_TEMP_CONV_LUT) || (kr_calib_validate_ntc_lut(lut) != KR_OK)) {
        return KR_OK;
    }

    /* LUT points are sorted strictly descending in resistance vs rising temperature */
    if ((r_ntc > (float32_t)lut->points[0].res_ohm) ||
        (r_ntc < (float32_t)lut->points[lut->count - 1U].res_ohm)) {
        sample_out->status = KR_MEAS_OUT_OF_RANGE;
        return KR_OK;
    }

    for (i = 0U; i < (uint8_t)(lut->count - 1U); i++) {
        float32_t r_hi = (float32_t)lut->points[i].res_ohm;
        float32_t r_lo = (float32_t)lut->points[i + 1U].res_ohm;
        if ((r_ntc <= r_hi) && (r_ntc >= r_lo)) {
            float32_t frac = (r_hi - r_ntc) / (r_hi - r_lo);
            float32_t t_lo = (float32_t)lut->points[i].temp_ddegc;
            float32_t t_hi = (float32_t)lut->points[i + 1U].temp_ddegc;
            float32_t t_interp_ddegc = t_lo + (frac * (t_hi - t_lo));
            bool ok = false;
            int32_t val = round_f32_to_i32_bounded(t_interp_ddegc, KR_NTC_MIN_DDEGC, KR_NTC_MAX_DDEGC, &ok);
            if (ok) {
                sample_out->temp_ddegc = (int16_t)val;
                sample_out->status = KR_MEAS_VALID;
            }
            return KR_OK;
        }
    }
    return KR_OK;
}

kr_status_t kr_sensor_convert_pack_v(const kr_calib_cfg_t *calib,
                                     int32_t divider_node_mv,
                                     uint32_t now_ms,
                                     kr_pack_v_sample_t *sample_out) {
    float32_t pack_f;
    bool ok = false;
    int32_t pack_mv;

    if (sample_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(sample_out, 0, sizeof(*sample_out));
    sample_out->timestamp_ms = now_ms;
    sample_out->status = KR_MEAS_INVALID;

    if ((calib == NULL) || (!calib->calibrated) ||
        !isfinite(calib->hv_divider_gain) || (calib->hv_divider_gain <= 0.0f)) {
        return KR_OK;
    }
    if (divider_node_mv < 0L) {
        sample_out->status = KR_MEAS_OUT_OF_RANGE;
        return KR_OK;
    }

    pack_f = (float32_t)divider_node_mv * calib->hv_divider_gain;
    pack_mv = round_f32_to_i32_bounded(pack_f, 0L, KR_PACK_V_ABS_MAX_MV, &ok);
    if (!ok) {
        sample_out->status = KR_MEAS_OUT_OF_RANGE;
        return KR_OK;
    }
    sample_out->pack_mv = pack_mv;
    sample_out->status = KR_MEAS_VALID;
    return KR_OK;
}
