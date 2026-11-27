// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_adbms6822.h
 * @brief ADBMS6822 dual isoSPI transceiver software mode & timing boundary (PRELIMINARY Rev. Sp0).
 *
 * Notice on Hardware Status:
 *  - ADBMS6822 operating mode (XCVRMD), SPI phase/polarity (PHAPOL), and enable/CS pins are
 *    pin-strapped or wired on the Master PCB (schematic unresolved).
 *  - This module models verified datasheet timing bounds (`tREADY <= 10 us`, `tIDLE = 4.3..6.7 ms`)
 *    and validates software-side SPI mode compatibility without touching unresolved GPIO pins.
 */

#ifndef KR_ADBMS6822_H
#define KR_ADBMS6822_H

#include "kr_adi_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief ADBMS6822 datasheet preliminary isoSPI transceiver timing constants (us). */
#define KR_ADBMS6822_TREADY_MAX_US    (10UL)
#define KR_ADBMS6822_TIDLE_MIN_US     (4300UL)
#define KR_ADBMS6822_TIDLE_MAX_US     (6700UL)
#define KR_ADBMS6822_TCS_IDLE_MIN_US  (1UL)

/** @brief Pin-strapped transceiver operating modes (`XCVRMD`, Prelim Rev. Sp0). */
typedef enum {
    KR_6822_MODE_STD_2MBPS_BIDIR = 0U,    /**< Standard 2 Mbps bidirectional isoSPI. */
    KR_6822_MODE_4MBPS_UNIDIR = 1U,       /**< 4 Mbps unidirectional isoSPI (mode-dependent). */
    KR_6822_MODE_2MBPS_1BIT_LATENCY = 2U  /**< 2 Mbps bidirectional with 1-bit pipeline latency. */
} kr_adbms6822_mode_t;

/** @brief Pin-strapped SPI clock polarity/phase selection (`PHAPOL`, Modes 0..3). */
typedef enum {
    KR_6822_SPI_MODE_0 = 0U,
    KR_6822_SPI_MODE_1 = 1U,
    KR_6822_SPI_MODE_2 = 2U,
    KR_6822_SPI_MODE_3 = 3U
} kr_adbms6822_spi_mode_t;

/** @brief ADBMS6822 transceiver descriptor for isoSPI transport integration. */
typedef struct {
    kr_adi_variant_t variant;          /**< Must be KR_ADI_DEV_ADBMS6822 (6821 unsupported). */
    kr_adbms6822_mode_t xcvr_mode;
    kr_adbms6822_spi_mode_t spi_mode;
    bool dual_port_wired;              /**< True when Ch A and Ch B form reversible ring. */
    bool hw_strapping_verified;        /**< False until PCB schematic confirms XCVRMD/PHAPOL. */
} kr_adbms6822_cfg_t;

/** @brief Populate conservative default ADBMS6822 configuration (unverified HW strapping). */
void kr_adbms6822_get_default_cfg(kr_adbms6822_cfg_t *cfg_out);

/**
 * @brief Validate ADBMS6822 software configuration against variant and reversible-ring rules.
 * @return KR_OK if valid; KR_ERR_NOT_SUPPORTED for ADBMS6821 or unverified 1-bit latency mode.
 */
kr_status_t kr_adbms6822_validate_cfg(const kr_adbms6822_cfg_t *cfg, bool require_reversible);

/**
 * @brief Return conservative max SPI bitrate (bps) permitted by the configured ADBMS6822 mode.
 */
uint32_t kr_adbms6822_get_max_spi_hz(kr_adbms6822_mode_t mode);

#ifdef __cplusplus
}
#endif

#endif /* KR_ADBMS6822_H */
