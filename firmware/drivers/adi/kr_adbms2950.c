// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_adbms2950.c
 * @brief Variant-gated ADBMS2950-family driver boundary & preliminary raw decoders.
 */

#include "kr_adbms2950.h"

#include <string.h>

static int32_t unpack_i24_le(const uint8_t b[3]) {
    uint32_t u = ((uint32_t)b[2] << 16U) | ((uint32_t)b[1] << 8U) | (uint32_t)b[0];
    if ((u & 0x00800000UL) != 0UL) {
        u |= 0xFF000000UL;
    }
    return (int32_t)u;
}

static bool is_cal_valid(const kr_2950_cal_t *cal) {
    if (cal == NULL) {
        return false;
    }
    return (cal->valid &&
            (cal->shunt_uohm > 0UL) &&
            (cal->vb_divider_num > 0L) &&
            (cal->vb_divider_den > 0L) &&
            ((cal->current_sign_mult == 1) || (cal->current_sign_mult == -1)));
}

kr_status_t kr_2950_init(kr_2950_ctx_t *ctx,
                         kr_adi_variant_t variant,
                         const kr_2950_cal_t *cal_opt) {
    kr_adi_dev_caps_t caps;
    kr_status_t st;

    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }

    memset(ctx, 0, sizeof(*ctx));
    st = kr_adi_get_device_caps(variant, &caps);
    if (st != KR_OK) {
        return st;
    }

    if (variant == KR_ADI_DEV_ADBMS2950_UNRESOLVED) {
        ctx->variant = variant;
        ctx->evidence = caps.evidence;
        return KR_ERR_NOT_SUPPORTED;
    }
    if (variant != KR_ADI_DEV_ADBMS2950B_CANDIDATE) {
        return KR_ERR_INVALID_ARG;
    }

    ctx->variant = variant;
    ctx->evidence = caps.evidence;
    if (is_cal_valid(cal_opt)) {
        ctx->cal = *cal_opt;
    }
    ctx->initialized = true;
    return KR_OK;
}

kr_status_t kr_2950_decode_rdiacc(const kr_2950_ctx_t *ctx,
                                  const uint8_t bytes[KR_ADI_REG_GROUP_BYTES],
                                  kr_2950_raw_meas_t *raw_out) {
    if ((ctx == NULL) || (bytes == NULL) || (raw_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    memset(raw_out, 0, sizeof(*raw_out));
    raw_out->i1_raw = unpack_i24_le(&bytes[0]);
    raw_out->ch2_raw = unpack_i24_le(&bytes[3]);
    raw_out->evidence = KR_ADI_EV_PRELIMINARY;
    raw_out->status = KR_MEAS_VALID;
    return KR_OK;
}

kr_status_t kr_2950_decode_rdivb1(const kr_2950_ctx_t *ctx,
                                  const uint8_t bytes[KR_ADI_REG_GROUP_BYTES],
                                  kr_2950_raw_meas_t *raw_out) {
    if ((ctx == NULL) || (bytes == NULL) || (raw_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    memset(raw_out, 0, sizeof(*raw_out));
    raw_out->i1_raw = unpack_i24_le(&bytes[0]);
    raw_out->vb1_raw = kr_adi_unpack_i16_le(&bytes[4]);
    raw_out->evidence = KR_ADI_EV_PRELIMINARY;
    /* Byte 3 is fixed 0xFF padding per Preliminary ADBMS2950B spec */
    raw_out->status = (bytes[3] == 0xFFU) ? KR_MEAS_VALID : KR_MEAS_INVALID;
    return (raw_out->status == KR_MEAS_VALID) ? KR_OK : KR_ERR_INVALID_DATA;
}

kr_status_t kr_2950_convert_physical(const kr_2950_ctx_t *ctx,
                                     const kr_2950_raw_meas_t *raw,
                                     kr_2950_phys_meas_t *phys_out) {
    int64_t num_ma;
    int64_t num_mv;

    if ((ctx == NULL) || (raw == NULL) || (phys_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    memset(phys_out, 0, sizeof(*phys_out));
    phys_out->curr_status = KR_MEAS_INVALID;
    phys_out->v_status = KR_MEAS_INVALID;

    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (!is_cal_valid(&ctx->cal)) {
        return KR_ERR_NOT_SUPPORTED;
    }
    if (raw->status != KR_MEAS_VALID) {
        return KR_ERR_INVALID_DATA;
    }

    /* Preliminary 1 uV/LSB on I1ADC and 100 uV/LSB on VB1ADC; zero invented defaults */
    num_ma = (int64_t)raw->i1_raw * 1000LL * (int64_t)ctx->cal.current_sign_mult;
    phys_out->current_ma = (int32_t)(num_ma / (int64_t)ctx->cal.shunt_uohm);
    phys_out->curr_status = KR_MEAS_VALID;

    num_mv = ((int64_t)raw->vb1_raw * 100LL * (int64_t)ctx->cal.vb_divider_num) /
             ((int64_t)ctx->cal.vb_divider_den * 1000LL);
    phys_out->pack_v_mv = (int32_t)num_mv;
    phys_out->v_status = KR_MEAS_VALID;
    return KR_OK;
}
