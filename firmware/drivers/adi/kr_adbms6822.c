// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_adbms6822.c
 * @brief ADBMS6822 transceiver configuration validation & preliminary timing/rate helpers.
 */

#include "kr_adbms6822.h"

#include <string.h>

void kr_adbms6822_get_default_cfg(kr_adbms6822_cfg_t *cfg_out) {
    if (cfg_out == NULL) {
        return;
    }
    memset(cfg_out, 0, sizeof(*cfg_out));
    cfg_out->variant = KR_ADI_DEV_ADBMS6822;
    cfg_out->xcvr_mode = KR_6822_MODE_STD_2MBPS_BIDIR;
    cfg_out->spi_mode = KR_6822_SPI_MODE_3;
    cfg_out->dual_port_wired = true;
    cfg_out->hw_strapping_verified = false;
}

kr_status_t kr_adbms6822_validate_cfg(const kr_adbms6822_cfg_t *cfg, bool require_reversible) {
    if (cfg == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (cfg->variant == KR_ADI_DEV_ADBMS6821_UNSUPPORTED) {
        return KR_ERR_NOT_SUPPORTED;
    }
    if (cfg->variant != KR_ADI_DEV_ADBMS6822) {
        return KR_ERR_INVALID_CFG;
    }
    if ((cfg->xcvr_mode > KR_6822_MODE_2MBPS_1BIT_LATENCY) ||
        (cfg->spi_mode > KR_6822_SPI_MODE_3)) {
        return KR_ERR_INVALID_CFG;
    }
    if (require_reversible && !cfg->dual_port_wired) {
        return KR_ERR_INVALID_CFG;
    }
    /* Standard bidirectional framing does not support unidirectional-only 4 Mbps mode */
    if (cfg->xcvr_mode == KR_6822_MODE_4MBPS_UNIDIR) {
        return KR_ERR_NOT_SUPPORTED;
    }
    return KR_OK;
}

uint32_t kr_adbms6822_get_max_spi_hz(kr_adbms6822_mode_t mode) {
    switch (mode) {
    case KR_6822_MODE_4MBPS_UNIDIR:
        return 4000000UL;
    case KR_6822_MODE_2MBPS_1BIT_LATENCY:
    case KR_6822_MODE_STD_2MBPS_BIDIR:
        return 2000000UL;
    default:
        return 0UL;
    }
}
