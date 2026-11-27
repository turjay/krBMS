// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_adbms2950.h
 * @brief Variant-independent ADBMS2950-family interface & capability-gated preliminary decoders.
 *
 * Source-Honesty & Calibration Gate:
 *  - `ADBMS2950` non-B (`WCCSZ`) documentation is unresolved -> strictly gated (`KR_ERR_NOT_SUPPORTED`).
 *  - `ADBMS2950B` is Preliminary Rev. 0 -> candidate raw register decoding is supported, while
 *    physical current/HV bus conversion remains blocked (`KR_ERR_NOT_SUPPORTED`) unless valid
 *    confirmed shunt/divider calibration parameters are provided (zero invented constants).
 */

#ifndef KR_ADBMS2950_H
#define KR_ADBMS2950_H

#include "kr_adi_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Preliminary Rev. 0 ADBMS2950B command codes (Table 33) */
#define KR_2950B_CMD_SRST      (0x0027U)
#define KR_2950B_CMD_RSTCC     (0x002EU)
#define KR_2950B_CMD_RDCFGA    (0x0002U)
#define KR_2950B_CMD_WRCFGA    (0x0001U)
#define KR_2950B_CMD_RDIACC    (0x0044U)
#define KR_2950B_CMD_RDVBACC   (0x0046U)
#define KR_2950B_CMD_RDIVB1    (0x0008U)
#define KR_2950B_CMD_RDSTAT    (0x0034U)
#define KR_2950B_CMD_CLRFLAG   (0x0717U)

/** @brief Optional hardware calibration parameters (must NOT be fabricated). */
typedef struct {
    bool valid;
    uint32_t shunt_uohm;           /**< Shunt resistance in micro-ohms (> 0). */
    int32_t vb_divider_num;        /**< External HV divider gain numerator (> 0). */
    int32_t vb_divider_den;        /**< External HV divider gain denominator (> 0). */
    int8_t current_sign_mult;      /**< +1 or -1 enforcing pack current sign convention (+ = discharge). */
} kr_2950_cal_t;

/** @brief Driver instance context for an ADBMS2950-family pack monitor. */
typedef struct {
    bool initialized;
    kr_adi_variant_t variant;
    kr_adi_evidence_t evidence;
    kr_2950_cal_t cal;
} kr_2950_ctx_t;

/** @brief Preliminary raw register reading (`RDIACC`, `RDVBACC`, `RDIVB1`). */
typedef struct {
    int32_t i1_raw;                /**< 24-bit signed raw I1 / I1ACC count. */
    int32_t ch2_raw;               /**< 24-bit I2ACC or VB1/VB2 count depending on command. */
    int16_t vb1_raw;               /**< 16-bit signed VB1 count (for RDIVB1). */
    kr_adi_evidence_t evidence;    /**< Tagged KR_ADI_EV_PRELIMINARY. */
    kr_meas_status_t status;
} kr_2950_raw_meas_t;

/** @brief Calibrated physical output (strictly gated on confirmed calibration). */
typedef struct {
    int32_t current_ma;
    int32_t pack_v_mv;
    kr_meas_status_t curr_status;
    kr_meas_status_t v_status;
} kr_2950_phys_meas_t;

/**
 * @brief Initialize ADBMS2950-family context according to verified capability gate.
 * @return KR_ERR_NOT_SUPPORTED for unresolved `ADBMS2950` non-B; KR_OK in preliminary raw-only
 *         mode for `ADBMS2950B_CANDIDATE`.
 */
kr_status_t kr_2950_init(kr_2950_ctx_t *ctx,
                         kr_adi_variant_t variant,
                         const kr_2950_cal_t *cal_opt);

/** @brief Decode preliminary 6-byte `RDIACC` response (`I1ACC`, `I2ACC` 24-bit signed little-endian). */
kr_status_t kr_2950_decode_rdiacc(const kr_2950_ctx_t *ctx,
                                  const uint8_t bytes[KR_ADI_REG_GROUP_BYTES],
                                  kr_2950_raw_meas_t *raw_out);

/** @brief Decode preliminary 6-byte `RDIVB1` response (`I1` 24-bit, byte 3 = `0xFF`, `VB1` 16-bit). */
kr_status_t kr_2950_decode_rdivb1(const kr_2950_ctx_t *ctx,
                                  const uint8_t bytes[KR_ADI_REG_GROUP_BYTES],
                                  kr_2950_raw_meas_t *raw_out);

/**
 * @brief Convert preliminary raw `RDIVB1` counts to physical mA / mV iff confirmed calibration exists.
 * @return KR_ERR_NOT_SUPPORTED (and sets `KR_MEAS_INVALID`) whenever calibration is missing/invalid.
 */
kr_status_t kr_2950_convert_physical(const kr_2950_ctx_t *ctx,
                                     const kr_2950_raw_meas_t *raw,
                                     kr_2950_phys_meas_t *phys_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_ADBMS2950_H */
