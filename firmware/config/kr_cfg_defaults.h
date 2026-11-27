// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_cfg_defaults.h
 * @brief Accessors for static default Simulation and Unverified Target bundles.
 */

#ifndef KR_CFG_DEFAULTS_H
#define KR_CFG_DEFAULTS_H

#include "kr_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Build a structurally valid simulation configuration bundle with computed CRC-32. */
void kr_cfg_build_simulation_default(kr_cfg_bundle_t *out);

/** @brief Build an unverified target configuration bundle (physical outputs ALWAYS disabled). */
void kr_cfg_build_target_unverified_default(kr_cfg_bundle_t *out);

/** @brief Return pointer to immutable static target-unverified fallback bundle descriptor. */
const kr_cfg_bundle_t *kr_cfg_get_target_fallback_template(void);

#ifdef __cplusplus
}
#endif

#endif /* KR_CFG_DEFAULTS_H */
