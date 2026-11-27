// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_adi_types.h
 * @brief Analog Devices BMS device variant model, evidence tiers, and capability gates.
 */

#ifndef KR_ADI_TYPES_H
#define KR_ADI_TYPES_H

#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Supported, preliminary, unresolved, and unsupported ADI device variants. */
typedef enum {
    KR_ADI_DEV_NONE = 0U,
    KR_ADI_DEV_ADBMS6830B = 1U,           /**< Primary verified multicell monitor (Rev. 0). */
    KR_ADI_DEV_ADBMS2950B_CANDIDATE = 2U, /**< Candidate pack monitor (Prelim Rev. 0, raw-only gate). */
    KR_ADI_DEV_ADBMS2950_UNRESOLVED = 3U, /**< Unresolved legacy/WCCSZ variant. */
    KR_ADI_DEV_ADBMS6822 = 4U,            /**< Candidate dual isoSPI transceiver (Prelim Rev. Sp0). */
    KR_ADI_DEV_ADBMS6821_UNSUPPORTED = 5U /**< Single-channel transceiver (unsupported for reversible). */
} kr_adi_variant_t;

/** @brief Source-evidence classification matching docs/drivers/ADI_SOURCE_EVIDENCE.md. */
typedef enum {
    KR_ADI_EV_UNSPECIFIED = 0U,
    KR_ADI_EV_VERIFIED = 1U,
    KR_ADI_EV_PRELIMINARY = 2U,
    KR_ADI_EV_VARIANT_DEP = 3U,
    KR_ADI_EV_UNRESOLVED = 4U,
    KR_ADI_EV_UNSUPPORTED = 5U
} kr_adi_evidence_t;

/** @brief isoSPI communication direction across dual-port daisy-chain topologies. */
typedef enum {
    KR_ISOSPI_DIR_PORT_A = 0U, /**< Forward chain traversal starting from Port A (index 0 .. N-1). */
    KR_ISOSPI_DIR_PORT_B = 1U  /**< Reverse chain traversal starting from Port B (index N-1 .. 0). */
} kr_isospi_dir_t;

/** @brief Immutable hardware capability descriptor for an ADI component variant. */
typedef struct {
    kr_adi_variant_t variant;
    kr_adi_evidence_t evidence;
    uint8_t max_cell_channels;
    uint8_t max_aux_channels;
    uint8_t sid_expected_code;     /**< Expected SIDR1[6:1] code (0x03 for ADBMS6830B, 0 if N/A). */
    bool sid_code_verified;
    bool supports_pec15_pec10;
    bool supports_ccnt;
    bool supports_reversible_isospi;
    bool production_supported;
    bool raw_only_preliminary;
} kr_adi_dev_caps_t;

/**
 * @brief Query verified capability descriptor and gate flags for a given ADI variant.
 * @return KR_OK for known variants (check `production_supported` / `evidence`);
 *         KR_ERR_INVALID_ARG if pointer invalid or variant unknown.
 */
kr_status_t kr_adi_get_device_caps(kr_adi_variant_t variant, kr_adi_dev_caps_t *caps_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_ADI_TYPES_H */
