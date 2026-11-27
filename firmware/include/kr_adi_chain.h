// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_adi_chain.h
 * @brief Configuration-driven logical ADI daisy-chain model, execution & health aggregation.
 *
 * Key Safety Invariants:
 *  - Supports 1..KR_ADI_CHAIN_MAX_DEVICES in arbitrary configured logical/physical order.
 *  - Mixes verified ADBMS6830B monitors with optional ADBMS2950B-candidate pack monitors.
 *  - Rejects missing, unexpected, duplicate, misordered, unverified, or stale devices.
 *  - A single healthy IC NEVER marks the chain healthy; reversible port fallback NEVER
 *    hides physical link breaks (`FSG26 #90`).
 */

#ifndef KR_ADI_CHAIN_H
#define KR_ADI_CHAIN_H

#include "kr_adbms2950.h"
#include "kr_adbms6830b.h"
#include "kr_isospi.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Per-device static chain configuration descriptor. */
typedef struct {
    uint8_t logical_id;            /**< Unique caller ID within chain. */
    uint8_t segment_index;         /**< Segment index 0..KR_PACK_SEGMENTS-1 (or 0xFF pack mon). */
    kr_adi_variant_t variant;
    kr_6830b_chan_map_t cell_map;  /**< Validated when variant == ADBMS6830B. */
    kr_6830b_cfga_t cfga;
    kr_6830b_cfgb_t cfgb;
    uint8_t cfg_readback_mask[KR_ADI_REG_GROUP_BYTES];
    kr_2950_cal_t pack_mon_cal;    /**< Optional calibration for ADBMS2950B. */
} kr_adi_chain_dev_cfg_t;

/** @brief Chain-level configuration bundle. */
typedef struct {
    uint8_t device_count;          /**< 1..KR_ADI_CHAIN_MAX_DEVICES. */
    uint8_t owner_id;              /**< Must match `isospi->cfg.owner_id`. */
    uint32_t freshness_window_us;  /**< Max valid sample age (us). */
    bool ccnt_strict;              /**< Enforce strict expected CCNT match on reads. */
#if defined(KRBMS_TARGET_HOST) && !defined(KRBMS_TARGET_STM32G4)
    bool host_emu_bal_enabled;     /**< Host-only: mask DCC bits [4..5] during CFGB verify. */
#endif
    kr_adi_chain_dev_cfg_t devices[KR_ADI_CHAIN_MAX_DEVICES];
} kr_adi_chain_cfg_t;

/** @brief Per-device live communication & verification state. */
typedef struct {
    bool sid_verified;
    bool cfg_verified;
    bool last_pec_ok;
    bool last_ccnt_ok;
    bool unexpected_reset_seen;
    bool data_valid;
    uint8_t expected_ccnt;
    uint8_t last_rx_ccnt;
    uint8_t last_sid_code;
    uint32_t pec_error_count;
    uint32_t ccnt_error_count;
    uint32_t last_valid_us;
} kr_adi_chain_dev_state_t;

/** @brief Aggregate chain health & link diagnostic summary. */
typedef struct {
    kr_comm_status_t comm_status;
    bool chain_healthy;            /**< True ONLY when ALL configured devices are valid & fresh. */
    bool redundant_ring_intact;    /**< False if either Port A or Port B ever faulted (FSG26 #90). */
    bool broken_chain_detected;
    bool port_a_ok;
    bool port_b_ok;
    uint16_t valid_device_bitmap;  /**< Bit i=1 iff device i passed SID/CFG/PEC/CCNT/freshness. */
    uint32_t total_pec_errors;
    uint32_t total_ccnt_errors;
} kr_adi_chain_health_t;

/** @brief Static chain driver context (zero dynamic memory). */
typedef struct {
    bool initialized;
    kr_isospi_ctx_t *isospi;
    kr_adi_chain_cfg_t cfg;
    kr_isospi_dir_t active_dir;
    kr_adi_chain_dev_state_t dev_state[KR_ADI_CHAIN_MAX_DEVICES];
    kr_2950_ctx_t mon2950[KR_ADI_CHAIN_MAX_DEVICES];
    kr_adi_chain_health_t health;
    int32_t scratch_dev_uv[KR_ADI_CHAIN_MAX_DEVICES][KR_6830B_CELL_CHANNELS];
    kr_meas_status_t scratch_dev_st[KR_ADI_CHAIN_MAX_DEVICES][KR_6830B_CELL_CHANNELS];
} kr_adi_chain_ctx_t;

/** @brief Build a candidate 10 x ADBMS6830B (130s4p equal 13+13/seg) host/target chain config. */
void kr_adi_chain_build_candidate_130s4p_cfg(kr_adi_chain_cfg_t *cfg_out, uint8_t owner_id);

/** @brief Validate static chain configuration (device bounds, variants, non-overlapping SGs). */
kr_status_t kr_adi_chain_validate_cfg(const kr_adi_chain_cfg_t *cfg);

/** @brief Initialize logical chain context bound to an initialized `kr_isospi_ctx_t`. */
kr_status_t kr_adi_chain_init(kr_adi_chain_ctx_t *ctx,
                              kr_isospi_ctx_t *isospi,
                              const kr_adi_chain_cfg_t *cfg);

/** @brief Broadcast `RSTCC` resetting command counters (`expected_ccnt = 0`) across the chain. */
kr_status_t kr_adi_chain_reset_ccnt(kr_adi_chain_ctx_t *ctx);

/** @brief Probe `RDSID` across all configured devices verifying identity and chain ordering. */
kr_status_t kr_adi_chain_identify(kr_adi_chain_ctx_t *ctx);

/** @brief Write `CFGA`/`CFGB` across the chain and read back to verify zero configuration mismatch. */
kr_status_t kr_adi_chain_write_and_verify_cfg(kr_adi_chain_ctx_t *ctx);

/** @brief Read back `CFGA`/`CFGB` across the chain without writing to detect resets or drift. */
kr_status_t kr_adi_chain_verify_cfg(kr_adi_chain_ctx_t *ctx);

/** @brief Issue `ADCV` conversion command (incrementing expected CCNT on chain write/cmd). */
kr_status_t kr_adi_chain_start_adcv(kr_adi_chain_ctx_t *ctx,
                                    bool rd,
                                    bool cont,
                                    bool dcp,
                                    bool rstf,
                                    uint8_t ow);

/** @brief Issue `ADSV` redundant S-ADC conversion command (incrementing expected CCNT). */
kr_status_t kr_adi_chain_start_adsv(kr_adi_chain_ctx_t *ctx,
                                    bool cont,
                                    bool dcp,
                                    uint8_t ow);

/** @brief Issue `ADAX` auxiliary GPIO/VREF2 conversion command (incrementing expected CCNT). */
kr_status_t kr_adi_chain_start_adax(kr_adi_chain_ctx_t *ctx,
                                    bool ow,
                                    bool pup,
                                    uint8_t ch);

/** @brief Issue `SNAP` (or `UNSNAP` when `snap==false`) across the chain. */
kr_status_t kr_adi_chain_set_snap(kr_adi_chain_ctx_t *ctx, bool snap);

/**
 * @brief Read `RDCVA..F` across the entire chain and project mapped 130s4p cell voltages.
 *
 * Automatically attempts reversible `PORT_B` fallback on `PORT_A` chain/timeout/PEC faults
 * while strictly latching the `PORT_A` fault in isoSPI diagnostics (`FSG26 #90`).
 */
kr_status_t kr_adi_chain_read_all_cells(kr_adi_chain_ctx_t *ctx,
                                        int32_t pack_uv_out[KR_PACK_SERIES_GROUPS],
                                        kr_meas_status_t pack_status_out[KR_PACK_SERIES_GROUPS]);

/**
 * @brief Read `RDSVA..F` redundant S-ADC voltages across configured ADBMS6830B devices.
 */
kr_status_t kr_adi_chain_read_all_s_cells(kr_adi_chain_ctx_t *ctx,
                                          int32_t pack_s_uv_out[KR_PACK_SERIES_GROUPS],
                                          kr_meas_status_t pack_s_status_out[KR_PACK_SERIES_GROUPS]);

/**
 * @brief Read `RDAUXA..D` (`GPIO1..10`) and `RDSTATA` (`VREF2`) per configured ADBMS6830B IC.
 */
kr_status_t kr_adi_chain_read_aux_and_vref2(
    kr_adi_chain_ctx_t *ctx,
    int32_t dev_gpio_uv_out[KR_ADI_CHAIN_MAX_DEVICES][KR_6830B_AUX_CHANNELS],
    kr_meas_status_t dev_gpio_st_out[KR_ADI_CHAIN_MAX_DEVICES][KR_6830B_AUX_CHANNELS],
    int32_t dev_vref2_uv_out[KR_ADI_CHAIN_MAX_DEVICES],
    kr_meas_status_t dev_vref2_st_out[KR_ADI_CHAIN_MAX_DEVICES]);

/**
 * @brief Read preliminary raw `RDIVB1` from configured `ADBMS2950B_CANDIDATE` pack monitor slot(s).
 * @note Never misinterprets `ADBMS6830B` cells/slots (`0x0008 = RDCVC`) as pack-monitor data.
 */
kr_status_t kr_adi_chain_read_pack_mon(kr_adi_chain_ctx_t *ctx,
                                       kr_2950_raw_meas_t *raw_out,
                                       bool *found_out);

/** @brief Evaluate fresh aggregate chain health at virtual/hardware microsecond time `now_us`. */
kr_status_t kr_adi_chain_eval_health(kr_adi_chain_ctx_t *ctx,
                                     uint32_t now_us,
                                     kr_adi_chain_health_t *health_out);

/** @brief Read back observed per-device CFGB `dcc_mask` values via read-only `RDCFGB`. */
kr_status_t kr_adi_chain_read_cfgb_dcc(kr_adi_chain_ctx_t *ctx,
                                       uint16_t dev_dcc_out[KR_ADI_CHAIN_MAX_DEVICES]);

#if defined(KRBMS_TARGET_HOST) && !defined(KRBMS_TARGET_STM32G4)
/** @brief Host-only: send `MUTE` or `UNMUTE` across the emulated chain before/after scans. */
kr_status_t kr_adi_chain_set_mute(kr_adi_chain_ctx_t *ctx, bool mute);

/** @brief Host-only: write simulated CFGB `dcc_mask` per device and read back observed masks. */
kr_status_t kr_adi_chain_apply_sim_bal_and_verify(kr_adi_chain_ctx_t *ctx,
                                                  const uint16_t dev_dcc_req[KR_ADI_CHAIN_MAX_DEVICES],
                                                  uint16_t dev_dcc_obs[KR_ADI_CHAIN_MAX_DEVICES]);
#endif

#ifdef __cplusplus
}
#endif

#endif /* KR_ADI_CHAIN_H */
