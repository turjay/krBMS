// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_adbms6830b.h
 * @brief Clean-room ADBMS6830B multicell monitor driver (Rev. 0 verified).
 *
 * Implements explicit register encode/decode, PEC/CCNT integration at chain layer,
 * exact integer physical scaling (uV and 0.01 degC), sentinel rejection (`0x8000` /
 * `0x7FFF`), configuration readback verification, open-wire evaluation, and config-driven
 * asymmetric/non-contiguous channel mapping (zero hardcoded 13+13 assumptions).
 *
 * Cell balancing (`DCC[16:1]`) remains strictly inhibited by default (`KR_ERR_NOT_AUTHORIZED`).
 */

#ifndef KR_ADBMS6830B_H
#define KR_ADBMS6830B_H

#include "kr_adi_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KR_6830B_CELL_CHANNELS          (16U)
#define KR_6830B_AUX_CHANNELS           (10U)
#define KR_6830B_CELL_GROUP_COUNT       (6U)  /**< RDCVA..F / RDSVA..F. */
#define KR_6830B_AUX_GROUP_COUNT        (4U)  /**< RDAUXA..D. */
#define KR_6830B_STAT_GROUP_COUNT       (5U)  /**< RDSTATA..E. */
#define KR_6830B_SID_CODE_EXPECTED      (0x03U)
#define KR_6830B_RAW_INVALID_SENTINEL   ((int16_t)-32768) /* 0x8000 */
#define KR_6830B_RAW_POR_SENTINEL       ((int16_t)32767)  /* 0x7FFF */

/* Verified ADBMS6830B 11-bit Command Codes (Rev. 0 Table 50) */
#define KR_6830B_CMD_WRCFGA   (0x0001U)
#define KR_6830B_CMD_RDCFGA   (0x0002U)
#define KR_6830B_CMD_WRCFGB   (0x0024U)
#define KR_6830B_CMD_RDCFGB   (0x0026U)

#define KR_6830B_CMD_RDCVA    (0x0004U)
#define KR_6830B_CMD_RDCVB    (0x0006U)
#define KR_6830B_CMD_RDCVC    (0x0008U)
#define KR_6830B_CMD_RDCVD    (0x000AU)
#define KR_6830B_CMD_RDCVE    (0x0009U) /* Non-monotonic per Rev. 0 Table 50 */
#define KR_6830B_CMD_RDCVF    (0x000BU)

#define KR_6830B_CMD_RDSVA    (0x0003U)
#define KR_6830B_CMD_RDSVB    (0x0005U)
#define KR_6830B_CMD_RDSVC    (0x0007U)
#define KR_6830B_CMD_RDSVD    (0x000DU)
#define KR_6830B_CMD_RDSVE    (0x000EU)
#define KR_6830B_CMD_RDSVF    (0x000FU)

#define KR_6830B_CMD_RDAUXA   (0x0019U)
#define KR_6830B_CMD_RDAUXB   (0x001AU)
#define KR_6830B_CMD_RDAUXC   (0x001BU)
#define KR_6830B_CMD_RDAUXD   (0x001FU)

#define KR_6830B_CMD_RDSTATA  (0x0030U)
#define KR_6830B_CMD_RDSTATB  (0x0031U)
#define KR_6830B_CMD_RDSTATC  (0x0032U)
#define KR_6830B_CMD_RDSTATD  (0x0033U)
#define KR_6830B_CMD_RDSTATE  (0x0034U)

#define KR_6830B_CMD_SRST     (0x0027U)
#define KR_6830B_CMD_MUTE     (0x0028U)
#define KR_6830B_CMD_UNMUTE   (0x0029U)
#define KR_6830B_CMD_RDSID    (0x002CU)
#define KR_6830B_CMD_SNAP     (0x002DU)
#define KR_6830B_CMD_RSTCC    (0x002EU)
#define KR_6830B_CMD_UNSNAP   (0x002FU)
#define KR_6830B_CMD_CLRCELL  (0x0711U)
#define KR_6830B_CMD_CLRAUX   (0x0712U)
#define KR_6830B_CMD_CLRSPIN  (0x0716U)
#define KR_6830B_CMD_CLOVUV   (0x0715U)
#define KR_6830B_CMD_CLRFLAG  (0x0717U)
#define KR_6830B_CMD_PLADC    (0x0718U)

/** @brief Logical representation of Configuration Register Group A. */
typedef struct {
    bool refon;
    uint8_t cth;       /**< C-ADC vs S-ADC comparison threshold [0..7]. */
    uint8_t flag_d;    /**< Diagnostic flag clear/test bits. */
    bool soakon;
    bool owrng;
    uint8_t owa;       /**< Open-wire timing selection [0..7]. */
    uint16_t gpo_mask; /**< Bits [9:0] -> GPO[10:1] (10 bits). */
    bool snap_st;      /**< Read-only/status reflect bits. */
    bool mute_st;
    bool comm_bk;
    uint8_t fc;        /**< IIR filter corner frequency [0..7]. */
} kr_6830b_cfga_t;

/** @brief Logical representation of Configuration Register Group B. */
typedef struct {
    uint16_t vuv_raw;  /**< 12-bit undervoltage comparison code [0..4095]. */
    uint16_t vov_raw;  /**< 12-bit overvoltage comparison code [0..4095]. */
    bool dtmen;
    bool dtrng;
    uint8_t dcto;      /**< 6-bit discharge timeout [0..63]. */
    uint16_t dcc_mask; /**< MUST remain 0x0000U by default (balancing strictly inhibited). */
} kr_6830b_cfgb_t;

/** @brief Config-driven mapping from one ADBMS6830B's 16 channels to pack series groups. */
typedef struct {
    uint16_t active_mask;                      /**< Bit c=1 enables local channel c (0..15). */
    int16_t local_to_pack_sg[KR_6830B_CELL_CHANNELS]; /**< 0..129 when active, -1 when unused. */
} kr_6830b_chan_map_t;

/** @brief Decoded Status C / E key diagnostic fields. */
typedef struct {
    uint16_t cs_flt_mask;  /**< C-ADC vs S-ADC mismatch bits [15:0]. */
    uint16_t ct_ticks;     /**< Conversion counter CT[10:0]. */
    uint8_t cts;           /**< Conversion sub-state CTS[1:0]. */
    bool va_ov;
    bool va_uv;
    bool vd_ov;
    bool vd_uv;
    bool ced;
    bool cmed;
    bool sed;
    bool smed;
    bool vdel;
    bool vde;
    bool comp;
    bool spiflt;
    bool sleep_flag;
    bool thsd;
    bool tmodchk;
    bool oscchk;
} kr_6830b_statc_t;

/** @brief Build dynamic ADCV command word. */
uint16_t kr_6830b_cmd_adcv(bool rd, bool cont, bool dcp, bool rstf, uint8_t ow);

/** @brief Build dynamic ADSV command word. */
uint16_t kr_6830b_cmd_adsv(bool cont, bool dcp, uint8_t ow);

/** @brief Build dynamic ADAX command word. */
uint16_t kr_6830b_cmd_adax(bool ow, bool pup, uint8_t ch);

/** @brief Return RDCVx command code for group index [0..5]. */
kr_status_t kr_6830b_get_rdcv_cmd(uint8_t group_idx, uint16_t *cmd_out);

/** @brief Return RDSVx command code for group index [0..5]. */
kr_status_t kr_6830b_get_rdsv_cmd(uint8_t group_idx, uint16_t *cmd_out);

/** @brief Return RDAUXx command code for group index [0..3]. */
kr_status_t kr_6830b_get_rdaux_cmd(uint8_t group_idx, uint16_t *cmd_out);

/** @brief Convert raw signed 16-bit C/S/GPIO voltage code to microvolts (`raw*150 + 1500000`). */
kr_status_t kr_6830b_raw_to_cell_uv(int16_t raw, int32_t *uv_out);

/** @brief Convert raw AUX/supply voltage code to microvolts, optionally rejecting `0x7FFF` POR sentinel. */
kr_status_t kr_6830b_raw_to_aux_uv(int16_t raw, bool reject_por_7fff, int32_t *uv_out);

/** @brief Convert raw VPV register code to microvolts (`raw*3750 + 37500000`). */
kr_status_t kr_6830b_raw_to_vpv_uv(int16_t raw, int32_t *uv_out);

/** @brief Convert raw internal die temperature code (`ITMP`) to `0.01 degC` (`raw*2 - 7300`). */
kr_status_t kr_6830b_raw_to_itmp_cdegc(int16_t raw, int32_t *cdegc_out);

/** @brief Encode Configuration Register Group A into 6 explicit wire bytes. */
kr_status_t kr_6830b_encode_cfga(const kr_6830b_cfga_t *cfg,
                                 uint8_t out_bytes[KR_ADI_REG_GROUP_BYTES]);

/** @brief Decode 6 wire bytes into Configuration Register Group A structure. */
kr_status_t kr_6830b_decode_cfga(const uint8_t bytes[KR_ADI_REG_GROUP_BYTES],
                                 kr_6830b_cfga_t *cfg_out);

/**
 * @brief Encode Configuration Register Group B into 6 explicit wire bytes.
 * @note Returns KR_ERR_NOT_AUTHORIZED if `cfg->dcc_mask != 0U` (target balancing inhibited).
 */
kr_status_t kr_6830b_encode_cfgb(const kr_6830b_cfgb_t *cfg,
                                 uint8_t out_bytes[KR_ADI_REG_GROUP_BYTES]);

#if defined(KRBMS_TARGET_HOST) && !defined(KRBMS_TARGET_STM32G4)
/**
 * @brief Host-emulation-only CFGB encoder supporting nonzero `dcc_mask` for SIL readback tests.
 * @note Strictly excluded from all ARM STM32G473 target builds.
 */
kr_status_t kr_6830b_encode_cfgb_host_emu(const kr_6830b_cfgb_t *cfg,
                                          uint8_t out_bytes[KR_ADI_REG_GROUP_BYTES]);
#endif

/** @brief Decode 6 wire bytes into Configuration Register Group B structure. */
kr_status_t kr_6830b_decode_cfgb(const uint8_t bytes[KR_ADI_REG_GROUP_BYTES],
                                 kr_6830b_cfgb_t *cfg_out);

/** @brief Compare written vs readback 6-byte register group under explicit mutable/compare bitmask. */
kr_status_t kr_6830b_verify_cfg_readback(const uint8_t written[KR_ADI_REG_GROUP_BYTES],
                                         const uint8_t readback[KR_ADI_REG_GROUP_BYTES],
                                         const uint8_t compare_mask[KR_ADI_REG_GROUP_BYTES]);

/**
 * @brief Decode one 6-byte RDCVA..F (or RDSVA..F) register group into up to 3 cell measurements.
 * @note For `group_idx == 5` (RDCVF/RDSVF), only slot 0 (`Cell 16`) carries measurement data;
 *       slots 1..2 carry `0xFF` padding and are marked `KR_MEAS_MASKED`.
 */
kr_status_t kr_6830b_decode_cell_group(uint8_t group_idx,
                                       const uint8_t bytes[KR_ADI_REG_GROUP_BYTES],
                                       int32_t uv_out[3],
                                       kr_meas_status_t status_out[3]);

/** @brief Decode 6-byte RDSTATC response into diagnostic bitfields. */
kr_status_t kr_6830b_decode_statc(const uint8_t bytes[KR_ADI_REG_GROUP_BYTES],
                                  kr_6830b_statc_t *statc_out);

/** @brief Decode 6-byte RDSID response and verify `SIDR1[6:1] == 0x03U`. */
kr_status_t kr_6830b_decode_sid(const uint8_t bytes[KR_ADI_REG_GROUP_BYTES],
                                uint8_t *dev_id_code_out,
                                bool *is_6830b_out);

/** @brief Evaluate single-cell open-wire condition from pull-up vs pull-down C/S voltages. */
kr_status_t kr_6830b_eval_open_wire(int32_t v_pup_uv,
                                    int32_t v_pdn_uv,
                                    int32_t delta_thresh_uv,
                                    bool *open_wire_out);

/** @brief Validate one ADBMS6830B channel map (active_mask vs in-bounds unique pack SG indices). */
kr_status_t kr_6830b_validate_chan_map(const kr_6830b_chan_map_t *map, uint16_t max_pack_sg);

/**
 * @brief Project 16 local channel measurements into the pack 130-series-group array via `map`.
 */
kr_status_t kr_6830b_map_channels(const kr_6830b_chan_map_t *map,
                                  const int32_t dev_uv[KR_6830B_CELL_CHANNELS],
                                  const kr_meas_status_t dev_status[KR_6830B_CELL_CHANNELS],
                                  int32_t *pack_uv_out,
                                  kr_meas_status_t *pack_status_out,
                                  uint16_t pack_size);

#ifdef __cplusplus
}
#endif

#endif /* KR_ADBMS6830B_H */
