// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_adbms6830b.c
 * @brief Clean-room ADBMS6830B command builders, exact scaling, decoders & mapping.
 */

#include "kr_adbms6830b.h"

#include <string.h>

static const uint16_t g_rdcv_cmds[KR_6830B_CELL_GROUP_COUNT] = {
    KR_6830B_CMD_RDCVA,
    KR_6830B_CMD_RDCVB,
    KR_6830B_CMD_RDCVC,
    KR_6830B_CMD_RDCVD,
    KR_6830B_CMD_RDCVE,
    KR_6830B_CMD_RDCVF
};

static const uint16_t g_rdsv_cmds[KR_6830B_CELL_GROUP_COUNT] = {
    KR_6830B_CMD_RDSVA,
    KR_6830B_CMD_RDSVB,
    KR_6830B_CMD_RDSVC,
    KR_6830B_CMD_RDSVD,
    KR_6830B_CMD_RDSVE,
    KR_6830B_CMD_RDSVF
};

static const uint16_t g_rdaux_cmds[KR_6830B_AUX_GROUP_COUNT] = {
    KR_6830B_CMD_RDAUXA,
    KR_6830B_CMD_RDAUXB,
    KR_6830B_CMD_RDAUXC,
    KR_6830B_CMD_RDAUXD
};

uint16_t kr_6830b_cmd_adcv(bool rd, bool cont, bool dcp, bool rstf, uint8_t ow) {
    return (uint16_t)(0x0260U |
                      (rd ? 0x0100U : 0U) |
                      (cont ? 0x0080U : 0U) |
                      (dcp ? 0x0010U : 0U) |
                      (rstf ? 0x0004U : 0U) |
                      ((uint16_t)ow & 0x0003U));
}

uint16_t kr_6830b_cmd_adsv(bool cont, bool dcp, uint8_t ow) {
    return (uint16_t)(0x0168U |
                      (cont ? 0x0080U : 0U) |
                      (dcp ? 0x0010U : 0U) |
                      ((uint16_t)ow & 0x0003U));
}

uint16_t kr_6830b_cmd_adax(bool ow, bool pup, uint8_t ch) {
    uint16_t ch4 = (uint16_t)(((unsigned int)ch & 0x10U) << 2U);
    uint16_t ch30 = (uint16_t)((unsigned int)ch & 0x0FU);
    return (uint16_t)(0x0410U |
                      (ow ? 0x0100U : 0U) |
                      (pup ? 0x0080U : 0U) |
                      ch4 |
                      ch30);
}

kr_status_t kr_6830b_get_rdcv_cmd(uint8_t group_idx, uint16_t *cmd_out) {
    if ((group_idx >= KR_6830B_CELL_GROUP_COUNT) || (cmd_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    *cmd_out = g_rdcv_cmds[group_idx];
    return KR_OK;
}

kr_status_t kr_6830b_get_rdsv_cmd(uint8_t group_idx, uint16_t *cmd_out) {
    if ((group_idx >= KR_6830B_CELL_GROUP_COUNT) || (cmd_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    *cmd_out = g_rdsv_cmds[group_idx];
    return KR_OK;
}

kr_status_t kr_6830b_get_rdaux_cmd(uint8_t group_idx, uint16_t *cmd_out) {
    if ((group_idx >= KR_6830B_AUX_GROUP_COUNT) || (cmd_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    *cmd_out = g_rdaux_cmds[group_idx];
    return KR_OK;
}

kr_status_t kr_6830b_raw_to_cell_uv(int16_t raw, int32_t *uv_out) {
    if (uv_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (raw == KR_6830B_RAW_INVALID_SENTINEL) {
        *uv_out = INT32_C(0);
        return KR_ERR_INVALID_DATA;
    }
    *uv_out = ((int32_t)raw * INT32_C(150)) + INT32_C(1500000);
    return KR_OK;
}

kr_status_t kr_6830b_raw_to_aux_uv(int16_t raw, bool reject_por_7fff, int32_t *uv_out) {
    if (uv_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if ((raw == KR_6830B_RAW_INVALID_SENTINEL) ||
        (reject_por_7fff && (raw == KR_6830B_RAW_POR_SENTINEL))) {
        *uv_out = INT32_C(0);
        return KR_ERR_INVALID_DATA;
    }
    *uv_out = ((int32_t)raw * INT32_C(150)) + INT32_C(1500000);
    return KR_OK;
}

kr_status_t kr_6830b_raw_to_vpv_uv(int16_t raw, int32_t *uv_out) {
    if (uv_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (raw == KR_6830B_RAW_INVALID_SENTINEL) {
        *uv_out = INT32_C(0);
        return KR_ERR_INVALID_DATA;
    }
    *uv_out = ((int32_t)raw * INT32_C(3750)) + INT32_C(37500000);
    return KR_OK;
}

kr_status_t kr_6830b_raw_to_itmp_cdegc(int16_t raw, int32_t *cdegc_out) {
    if (cdegc_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if ((raw == KR_6830B_RAW_INVALID_SENTINEL) || (raw == KR_6830B_RAW_POR_SENTINEL)) {
        *cdegc_out = INT32_C(0);
        return KR_ERR_INVALID_DATA;
    }
    *cdegc_out = ((int32_t)raw * INT32_C(2)) - INT32_C(7300);
    return KR_OK;
}

kr_status_t kr_6830b_encode_cfga(const kr_6830b_cfga_t *cfg,
                                 uint8_t out_bytes[KR_ADI_REG_GROUP_BYTES]) {
    if ((cfg == NULL) || (out_bytes == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    out_bytes[0] = (uint8_t)((cfg->refon ? 0x80U : 0U) | ((unsigned int)cfg->cth & 0x07U));
    out_bytes[1] = cfg->flag_d;
    out_bytes[2] = (uint8_t)((cfg->soakon ? 0x80U : 0U) |
                             (cfg->owrng ? 0x40U : 0U) |
                             (((unsigned int)cfg->owa & 0x07U) << 3U));
    out_bytes[3] = (uint8_t)((unsigned int)cfg->gpo_mask & 0xFFU);
    out_bytes[4] = (uint8_t)(((unsigned int)cfg->gpo_mask >> 8U) & 0x03U);
    out_bytes[5] = (uint8_t)((unsigned int)cfg->fc & 0x07U);
    return KR_OK;
}

kr_status_t kr_6830b_decode_cfga(const uint8_t bytes[KR_ADI_REG_GROUP_BYTES],
                                 kr_6830b_cfga_t *cfg_out) {
    if ((bytes == NULL) || (cfg_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    memset(cfg_out, 0, sizeof(*cfg_out));
    cfg_out->refon = ((bytes[0] & 0x80U) != 0U);
    cfg_out->cth = (uint8_t)(bytes[0] & 0x07U);
    cfg_out->flag_d = bytes[1];
    cfg_out->soakon = ((bytes[2] & 0x80U) != 0U);
    cfg_out->owrng = ((bytes[2] & 0x40U) != 0U);
    cfg_out->owa = (uint8_t)(((unsigned int)bytes[2] >> 3U) & 0x07U);
    cfg_out->gpo_mask = (uint16_t)(((uint16_t)(bytes[4] & 0x03U) << 8U) | (uint16_t)bytes[3]);
    cfg_out->snap_st = ((bytes[5] & 0x20U) != 0U);
    cfg_out->mute_st = ((bytes[5] & 0x10U) != 0U);
    cfg_out->comm_bk = ((bytes[5] & 0x08U) != 0U);
    cfg_out->fc = (uint8_t)(bytes[5] & 0x07U);
    return KR_OK;
}

kr_status_t kr_6830b_encode_cfgb(const kr_6830b_cfgb_t *cfg,
                                 uint8_t out_bytes[KR_ADI_REG_GROUP_BYTES]) {
    if ((cfg == NULL) || (out_bytes == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    /* Physical cell balancing MUST remain strictly inhibited by default */
    if (cfg->dcc_mask != 0U) {
        return KR_ERR_NOT_AUTHORIZED;
    }

    out_bytes[0] = (uint8_t)((unsigned int)cfg->vuv_raw & 0xFFU);
    out_bytes[1] = (uint8_t)((((unsigned int)cfg->vov_raw & 0x0FU) << 4U) | (((unsigned int)cfg->vuv_raw >> 8U) & 0x0FU));
    out_bytes[2] = (uint8_t)(((unsigned int)cfg->vov_raw >> 4U) & 0xFFU);
    out_bytes[3] = (uint8_t)((cfg->dtmen ? 0x80U : 0U) |
                             (cfg->dtrng ? 0x40U : 0U) |
                             ((unsigned int)cfg->dcto & 0x3FU));
    out_bytes[4] = 0U;
    out_bytes[5] = 0U;
    return KR_OK;
}

#if defined(KRBMS_TARGET_HOST) && !defined(KRBMS_TARGET_STM32G4)
kr_status_t kr_6830b_encode_cfgb_host_emu(const kr_6830b_cfgb_t *cfg,
                                          uint8_t out_bytes[KR_ADI_REG_GROUP_BYTES]) {
    if ((cfg == NULL) || (out_bytes == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    out_bytes[0] = (uint8_t)((unsigned int)cfg->vuv_raw & 0xFFU);
    out_bytes[1] = (uint8_t)((((unsigned int)cfg->vov_raw & 0x0FU) << 4U) | (((unsigned int)cfg->vuv_raw >> 8U) & 0x0FU));
    out_bytes[2] = (uint8_t)(((unsigned int)cfg->vov_raw >> 4U) & 0xFFU);
    out_bytes[3] = (uint8_t)((cfg->dtmen ? 0x80U : 0U) |
                             (cfg->dtrng ? 0x40U : 0U) |
                             ((unsigned int)cfg->dcto & 0x3FU));
    out_bytes[4] = (uint8_t)((unsigned int)cfg->dcc_mask & 0xFFU);
    out_bytes[5] = (uint8_t)(((unsigned int)cfg->dcc_mask >> 8U) & 0xFFU);
    return KR_OK;
}
#endif

kr_status_t kr_6830b_decode_cfgb(const uint8_t bytes[KR_ADI_REG_GROUP_BYTES],
                                 kr_6830b_cfgb_t *cfg_out) {
    if ((bytes == NULL) || (cfg_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    memset(cfg_out, 0, sizeof(*cfg_out));
    cfg_out->vuv_raw = (uint16_t)(((uint16_t)(bytes[1] & 0x0FU) << 8U) | (uint16_t)bytes[0]);
    cfg_out->vov_raw = (uint16_t)(((uint16_t)bytes[2] << 4U) | (uint16_t)(((unsigned int)bytes[1] >> 4U) & 0x0FU));
    cfg_out->dtmen = ((bytes[3] & 0x80U) != 0U);
    cfg_out->dtrng = ((bytes[3] & 0x40U) != 0U);
    cfg_out->dcto = (uint8_t)(bytes[3] & 0x3FU);
    cfg_out->dcc_mask = (uint16_t)(((uint16_t)bytes[5] << 8U) | (uint16_t)bytes[4]);
    return KR_OK;
}

kr_status_t kr_6830b_verify_cfg_readback(const uint8_t written[KR_ADI_REG_GROUP_BYTES],
                                         const uint8_t readback[KR_ADI_REG_GROUP_BYTES],
                                         const uint8_t compare_mask[KR_ADI_REG_GROUP_BYTES]) {
    uint8_t i;

    if ((written == NULL) || (readback == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    for (i = 0U; i < KR_ADI_REG_GROUP_BYTES; i++) {
        uint8_t mask = (compare_mask != NULL) ? compare_mask[i] : 0xFFU;
        if ((written[i] & mask) != (readback[i] & mask)) {
            return KR_ERR_INVALID_DATA;
        }
    }
    return KR_OK;
}

kr_status_t kr_6830b_decode_cell_group(uint8_t group_idx,
                                       const uint8_t bytes[KR_ADI_REG_GROUP_BYTES],
                                       int32_t uv_out[3],
                                       kr_meas_status_t status_out[3]) {
    uint8_t slot;
    uint8_t active_slots = (group_idx == 5U) ? 1U : 3U;

    if ((group_idx >= KR_6830B_CELL_GROUP_COUNT) ||
        (bytes == NULL) || (uv_out == NULL) || (status_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    for (slot = 0U; slot < 3U; slot++) {
        if (slot >= active_slots) {
            uv_out[slot] = 0L;
            status_out[slot] = KR_MEAS_MASKED;
        } else {
            int16_t raw = kr_adi_unpack_i16_le(&bytes[(size_t)slot * 2U]);
            int32_t uv = 0L;
            if (kr_6830b_raw_to_cell_uv(raw, &uv) == KR_OK) {
                uv_out[slot] = uv;
                status_out[slot] = KR_MEAS_VALID;
            } else {
                uv_out[slot] = 0L;
                status_out[slot] = KR_MEAS_INVALID;
            }
        }
    }
    return KR_OK;
}

kr_status_t kr_6830b_decode_statc(const uint8_t bytes[KR_ADI_REG_GROUP_BYTES],
                                  kr_6830b_statc_t *statc_out) {
    if ((bytes == NULL) || (statc_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    memset(statc_out, 0, sizeof(*statc_out));
    statc_out->cs_flt_mask = (uint16_t)(((uint16_t)bytes[1] << 8U) | (uint16_t)bytes[0]);
    statc_out->ct_ticks = (uint16_t)(((uint16_t)(bytes[2] & 0x1FU) << 6U) |
                                     (uint16_t)(((unsigned int)bytes[3] >> 2U) & 0x3FU));
    statc_out->cts = (uint8_t)(bytes[3] & 0x03U);
    statc_out->va_ov = ((bytes[4] & 0x80U) != 0U);
    statc_out->va_uv = ((bytes[4] & 0x40U) != 0U);
    statc_out->vd_ov = ((bytes[4] & 0x20U) != 0U);
    statc_out->vd_uv = ((bytes[4] & 0x10U) != 0U);
    statc_out->ced = ((bytes[4] & 0x08U) != 0U);
    statc_out->cmed = ((bytes[4] & 0x04U) != 0U);
    statc_out->sed = ((bytes[4] & 0x02U) != 0U);
    statc_out->smed = ((bytes[4] & 0x01U) != 0U);
    statc_out->vdel = ((bytes[5] & 0x80U) != 0U);
    statc_out->vde = ((bytes[5] & 0x40U) != 0U);
    statc_out->comp = ((bytes[5] & 0x20U) != 0U);
    statc_out->spiflt = ((bytes[5] & 0x10U) != 0U);
    statc_out->sleep_flag = ((bytes[5] & 0x08U) != 0U);
    statc_out->thsd = ((bytes[5] & 0x04U) != 0U);
    statc_out->tmodchk = ((bytes[5] & 0x02U) != 0U);
    statc_out->oscchk = ((bytes[5] & 0x01U) != 0U);
    return KR_OK;
}

kr_status_t kr_6830b_decode_sid(const uint8_t bytes[KR_ADI_REG_GROUP_BYTES],
                                uint8_t *dev_id_code_out,
                                bool *is_6830b_out) {
    uint8_t code;

    if (bytes == NULL) {
        return KR_ERR_INVALID_ARG;
    }

    code = (uint8_t)(((unsigned int)bytes[1] >> 1U) & 0x3FU);
    if (dev_id_code_out != NULL) {
        *dev_id_code_out = code;
    }
    if (is_6830b_out != NULL) {
        *is_6830b_out = (code == KR_6830B_SID_CODE_EXPECTED);
    }
    return KR_OK;
}

kr_status_t kr_6830b_eval_open_wire(int32_t v_pup_uv,
                                    int32_t v_pdn_uv,
                                    int32_t delta_thresh_uv,
                                    bool *open_wire_out) {
    int64_t diff;

    if ((open_wire_out == NULL) || (delta_thresh_uv <= 0L)) {
        return KR_ERR_INVALID_ARG;
    }

    diff = (int64_t)v_pup_uv - (int64_t)v_pdn_uv;
    if (diff < 0LL) {
        diff = -diff;
    }
    *open_wire_out = (diff >= (int64_t)delta_thresh_uv);
    return KR_OK;
}

kr_status_t kr_6830b_validate_chan_map(const kr_6830b_chan_map_t *map, uint16_t max_pack_sg) {
    uint8_t ch;
    bool seen[KR_PACK_SERIES_GROUPS];

    if ((map == NULL) || (max_pack_sg == 0U) || (max_pack_sg > KR_PACK_SERIES_GROUPS)) {
        return KR_ERR_INVALID_ARG;
    }

    memset(seen, 0, sizeof(seen));
    for (ch = 0U; ch < KR_6830B_CELL_CHANNELS; ch++) {
        bool active = ((((unsigned int)map->active_mask >> ch) & 1U) != 0U);
        int16_t sg = map->local_to_pack_sg[ch];

        if (active) {
            if ((sg < 0) || ((uint16_t)sg >= max_pack_sg)) {
                return KR_ERR_INVALID_CFG;
            }
            if (seen[(uint16_t)sg]) {
                return KR_ERR_INVALID_CFG;
            }
            seen[(uint16_t)sg] = true;
        } else {
            if (sg != -1) {
                return KR_ERR_INVALID_CFG;
            }
        }
    }
    return KR_OK;
}

kr_status_t kr_6830b_map_channels(const kr_6830b_chan_map_t *map,
                                  const int32_t dev_uv[KR_6830B_CELL_CHANNELS],
                                  const kr_meas_status_t dev_status[KR_6830B_CELL_CHANNELS],
                                  int32_t *pack_uv_out,
                                  kr_meas_status_t *pack_status_out,
                                  uint16_t pack_size) {
    kr_status_t st;
    uint8_t ch;

    if ((dev_uv == NULL) || (dev_status == NULL) ||
        (pack_uv_out == NULL) || (pack_status_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    st = kr_6830b_validate_chan_map(map, pack_size);
    if (st != KR_OK) {
        return st;
    }

    for (ch = 0U; ch < KR_6830B_CELL_CHANNELS; ch++) {
        if ((((unsigned int)map->active_mask >> ch) & 1U) != 0U) {
            uint16_t sg = (uint16_t)map->local_to_pack_sg[ch];
            pack_uv_out[sg] = dev_uv[ch];
            pack_status_out[sg] = dev_status[ch];
        }
    }
    return KR_OK;
}
