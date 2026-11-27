// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_adi_chain.c
 * @brief Clean-room configuration-driven ADI device-chain orchestrator & health aggregator.
 */

#include "kr_adi_chain.h"
#include "kr_hr_time.h"

#include <string.h>

static void invalidate_all_pack_cells(int32_t pack_uv[KR_PACK_SERIES_GROUPS],
                                      kr_meas_status_t pack_st[KR_PACK_SERIES_GROUPS]) {
    uint16_t i;
    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        pack_uv[i] = 0L;
        pack_st[i] = KR_MEAS_INVALID;
    }
}

static bool has_valid_chan_mapping(const kr_adi_chain_cfg_t *cfg) {
    bool global_sg_used[KR_PACK_SERIES_GROUPS];
    uint8_t d;

    memset(global_sg_used, 0, sizeof(global_sg_used));
    for (d = 0U; d < cfg->device_count; d++) {
        if (cfg->devices[d].variant == KR_ADI_DEV_ADBMS6830B) {
            uint8_t ch;
            if (kr_6830b_validate_chan_map(&cfg->devices[d].cell_map, KR_PACK_SERIES_GROUPS) != KR_OK) {
                return false;
            }
            for (ch = 0U; ch < KR_6830B_CELL_CHANNELS; ch++) {
                if ((((unsigned int)cfg->devices[d].cell_map.active_mask >> ch) & 1U) != 0U) {
                    uint16_t sg = (uint16_t)cfg->devices[d].cell_map.local_to_pack_sg[ch];
                    if (global_sg_used[sg]) {
                        return false;
                    }
                    global_sg_used[sg] = true;
                }
            }
        }
    }
    return true;
}

static void bump_expected_ccnt(kr_adi_chain_ctx_t *ctx) {
    uint8_t d;
    for (d = 0U; d < ctx->cfg.device_count; d++) {
        ctx->dev_state[d].expected_ccnt = kr_adi_ccnt_next(ctx->dev_state[d].expected_ccnt);
    }
}

static kr_status_t transceive_cmd_only(kr_adi_chain_ctx_t *ctx,
                                       uint16_t cmd11,
                                       kr_isospi_dir_t dir) {
    uint8_t tx[KR_ADI_CMD_FRAME_BYTES];
    uint8_t rx[KR_ADI_CMD_FRAME_BYTES];
    kr_status_t st;

    st = kr_adi_encode_cmd(cmd11, tx);
    if (st != KR_OK) {
        return st;
    }
    memset(rx, 0, sizeof(rx));
    return kr_isospi_transceive(ctx->isospi, ctx->cfg.owner_id, dir,
                                tx, rx, (uint16_t)sizeof(tx), 0UL);
}

static kr_status_t read_group_raw_dir(kr_adi_chain_ctx_t *ctx,
                                      uint16_t cmd11,
                                      kr_isospi_dir_t dir,
                                      uint8_t *regs_out,
                                      uint8_t *ccnts_out,
                                      bool *pec_ok_out) {
    uint8_t tx[KR_SPI_MAX_XFER_BYTES];
    uint8_t rx[KR_SPI_MAX_XFER_BYTES];
    size_t xfer_len;
    kr_status_t st;

    xfer_len = (size_t)KR_ADI_CMD_FRAME_BYTES +
               ((size_t)ctx->cfg.device_count * (size_t)KR_ADI_DATA_SLOT_BYTES);
    if (xfer_len > KR_SPI_MAX_XFER_BYTES) {
        return KR_ERR_INVALID_ARG;
    }

    memset(tx, 0xFF, xfer_len);
    memset(rx, 0x00, xfer_len);
    st = kr_adi_encode_cmd(cmd11, tx);
    if (st != KR_OK) {
        return st;
    }

    st = kr_isospi_transceive(ctx->isospi, ctx->cfg.owner_id, dir,
                                tx, rx, (uint16_t)xfer_len, 0UL);
    if (st != KR_OK) {
        return st;
    }

    return kr_adi_parse_chain_read_frame(rx, xfer_len, ctx->cfg.device_count, dir,
                                         regs_out, ccnts_out, pec_ok_out);
}

static kr_status_t read_group_with_reversible(kr_adi_chain_ctx_t *ctx,
                                              uint16_t cmd11,
                                              uint8_t *regs_out,
                                              uint8_t *ccnts_out,
                                              bool *pec_ok_out) {
    kr_status_t st = read_group_raw_dir(ctx, cmd11, ctx->active_dir,
                                        regs_out, ccnts_out, pec_ok_out);
    if ((st != KR_OK) &&
        ctx->isospi->cfg.reversible_enabled &&
        (ctx->active_dir == KR_ISOSPI_DIR_PORT_A)) {
        /* Explicitly latch Port A fault so break is NEVER masked (FSG26 #90) */
        (void)kr_isospi_record_dir_fault(ctx->isospi, KR_ISOSPI_DIR_PORT_A);
        ctx->active_dir = KR_ISOSPI_DIR_PORT_B;
        st = read_group_raw_dir(ctx, cmd11, KR_ISOSPI_DIR_PORT_B,
                                regs_out, ccnts_out, pec_ok_out);
    }
    return st;
}

static kr_status_t verify_slot_pec_and_ccnt(kr_adi_chain_ctx_t *ctx,
                                            const uint8_t *ccnts,
                                            const bool *pec_ok) {
    uint8_t d;
    kr_status_t worst = KR_OK;

    for (d = 0U; d < ctx->cfg.device_count; d++) {
        kr_adi_chain_dev_state_t *ds = &ctx->dev_state[d];
        ds->last_pec_ok = pec_ok[d];
        ds->last_rx_ccnt = ccnts[d];

        if (!pec_ok[d]) {
            ds->pec_error_count++;
            ds->last_ccnt_ok = false;
            ds->data_valid = false;
            if (worst == KR_OK) {
                worst = KR_ERR_COMM_PEC;
            }
            continue;
        }

        if (ctx->cfg.ccnt_strict) {
            bool rst_seen = false;
            if (kr_adi_ccnt_verify(ds->expected_ccnt, ccnts[d], &rst_seen) != KR_OK) {
                ds->last_ccnt_ok = false;
                ds->ccnt_error_count++;
                ds->data_valid = false;
                if (rst_seen) {
                    ds->unexpected_reset_seen = true;
                }
                if (worst == KR_OK) {
                    worst = KR_ERR_COMM_CCNT;
                }
                continue;
            }
        }
        ds->last_ccnt_ok = true;
    }
    return worst;
}

void kr_adi_chain_build_candidate_130s4p_cfg(kr_adi_chain_cfg_t *cfg_out, uint8_t owner_id) {
    uint8_t d;
    uint16_t sg_cursor = 0U;

    if (cfg_out == NULL) {
        return;
    }
    memset(cfg_out, 0, sizeof(*cfg_out));
    cfg_out->device_count = 10U;
    cfg_out->owner_id = owner_id;
    cfg_out->freshness_window_us = 25000UL;
    cfg_out->ccnt_strict = true;

    for (d = 0U; d < 10U; d++) {
        kr_adi_chain_dev_cfg_t *dc = &cfg_out->devices[d];
        uint8_t ch;
        dc->logical_id = d;
        dc->segment_index = (uint8_t)(d / 2U);
        dc->variant = KR_ADI_DEV_ADBMS6830B;
        dc->cfga.refon = true;
        dc->cfgb.vuv_raw = 0x0682U;
        dc->cfgb.vov_raw = 0x0F40U;
        dc->cfgb.dcc_mask = 0U;
        dc->cfg_readback_mask[0] = 0x87U;
        dc->cfg_readback_mask[1] = 0xFFU;
        dc->cfg_readback_mask[2] = 0xF8U;
        dc->cfg_readback_mask[3] = 0xFFU;
        dc->cfg_readback_mask[4] = 0x03U;
        dc->cfg_readback_mask[5] = 0x07U;

        dc->cell_map.active_mask = 0x1FFFU; /* Candidate 13 channels */
        for (ch = 0U; ch < KR_6830B_CELL_CHANNELS; ch++) {
            if (ch < 13U) {
                dc->cell_map.local_to_pack_sg[ch] = (int16_t)sg_cursor;
                sg_cursor++;
            } else {
                dc->cell_map.local_to_pack_sg[ch] = -1;
            }
        }
    }
}

kr_status_t kr_adi_chain_validate_cfg(const kr_adi_chain_cfg_t *cfg) {
    bool id_seen[256];
    uint8_t d;

    if ((cfg == NULL) || (cfg->owner_id == 0U) ||
        (cfg->device_count == 0U) || (cfg->device_count > KR_ADI_CHAIN_MAX_DEVICES) ||
        (kr_hr_time_validate_interval_us(cfg->freshness_window_us) != KR_OK)) {
        return KR_ERR_INVALID_CFG;
    }

    memset(id_seen, 0, sizeof(id_seen));
    for (d = 0U; d < cfg->device_count; d++) {
        kr_adi_dev_caps_t caps;
        const kr_adi_chain_dev_cfg_t *dc = &cfg->devices[d];
        if (id_seen[dc->logical_id]) {
            return KR_ERR_INVALID_CFG;
        }
        id_seen[dc->logical_id] = true;

        if (kr_adi_get_device_caps(dc->variant, &caps) != KR_OK) {
            return KR_ERR_INVALID_CFG;
        }
        if ((dc->variant != KR_ADI_DEV_ADBMS6830B) &&
            (dc->variant != KR_ADI_DEV_ADBMS2950B_CANDIDATE)) {
            return KR_ERR_NOT_SUPPORTED;
        }
        if ((dc->variant == KR_ADI_DEV_ADBMS6830B) && (dc->cfgb.dcc_mask != 0U)) {
            return KR_ERR_NOT_AUTHORIZED;
        }
    }

    if (!has_valid_chan_mapping(cfg)) {
        return KR_ERR_INVALID_CFG;
    }
    return KR_OK;
}

kr_status_t kr_adi_chain_init(kr_adi_chain_ctx_t *ctx,
                              kr_isospi_ctx_t *isospi,
                              const kr_adi_chain_cfg_t *cfg) {
    kr_status_t st;
    uint8_t d;

    if ((ctx == NULL) || (isospi == NULL) || (cfg == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    memset(ctx, 0, sizeof(*ctx));
    st = kr_adi_chain_validate_cfg(cfg);
    if (st != KR_OK) {
        return st;
    }
    if (cfg->owner_id != isospi->cfg.owner_id) {
        return KR_ERR_NOT_AUTHORIZED;
    }
    if (isospi->diag.state == KR_ISOSPI_STATE_UNINIT) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (isospi->diag.state == KR_ISOSPI_STATE_HW_UNAVAILABLE) {
        return KR_ERR_NOT_SUPPORTED;
    }

    ctx->isospi = isospi;
    ctx->cfg = *cfg;
    ctx->active_dir = KR_ISOSPI_DIR_PORT_A;

    for (d = 0U; d < cfg->device_count; d++) {
        if (cfg->devices[d].variant == KR_ADI_DEV_ADBMS2950B_CANDIDATE) {
            const kr_2950_cal_t *cal_ptr =
                cfg->devices[d].pack_mon_cal.valid ? &cfg->devices[d].pack_mon_cal : NULL;
            st = kr_2950_init(&ctx->mon2950[d], KR_ADI_DEV_ADBMS2950B_CANDIDATE, cal_ptr);
            if (st != KR_OK) {
                return st;
            }
        }
    }

    ctx->initialized = true;
    return KR_OK;
}

kr_status_t kr_adi_chain_reset_ccnt(kr_adi_chain_ctx_t *ctx) {
    kr_status_t st;
    uint8_t d;

    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    st = transceive_cmd_only(ctx, KR_6830B_CMD_RSTCC, ctx->active_dir);
    if (st != KR_OK) {
        return st;
    }

    for (d = 0U; d < ctx->cfg.device_count; d++) {
        ctx->dev_state[d].expected_ccnt = 0U;
        ctx->dev_state[d].unexpected_reset_seen = false;
    }
    return KR_OK;
}

kr_status_t kr_adi_chain_identify(kr_adi_chain_ctx_t *ctx) {
    uint8_t regs[KR_ADI_CHAIN_MAX_DEVICES * KR_ADI_REG_GROUP_BYTES];
    uint8_t ccnts[KR_ADI_CHAIN_MAX_DEVICES];
    bool pec_ok[KR_ADI_CHAIN_MAX_DEVICES];
    uint8_t d;
    uint8_t j;
    kr_status_t st;

    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    memset(regs, 0, sizeof(regs));
    memset(ccnts, 0, sizeof(ccnts));
    memset(pec_ok, 0, sizeof(pec_ok));

    st = read_group_with_reversible(ctx, KR_6830B_CMD_RDSID, regs, ccnts, pec_ok);
    if (st != KR_OK) {
        (void)verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
        return st;
    }

    st = verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
    if (st != KR_OK) {
        return st;
    }

    /* Detect duplicate 48-bit serial IDs (stuck/shorted isoSPI echo) & verify 6830B device code */
    for (d = 0U; d < ctx->cfg.device_count; d++) {
        const uint8_t *sid_d = &regs[(size_t)d * KR_ADI_REG_GROUP_BYTES];
        uint8_t code = 0U;
        bool is_6830b = false;

        (void)kr_6830b_decode_sid(sid_d, &code, &is_6830b);
        ctx->dev_state[d].last_sid_code = code;

        if ((ctx->cfg.devices[d].variant == KR_ADI_DEV_ADBMS6830B) && !is_6830b) {
            ctx->dev_state[d].sid_verified = false;
            return KR_ERR_INVALID_DATA;
        }

        for (j = (uint8_t)(d + 1U); j < ctx->cfg.device_count; j++) {
            const uint8_t *sid_j = &regs[(size_t)j * KR_ADI_REG_GROUP_BYTES];
            if (memcmp(sid_d, sid_j, KR_ADI_REG_GROUP_BYTES) == 0) {
                ctx->dev_state[d].sid_verified = false;
                ctx->dev_state[j].sid_verified = false;
                return KR_ERR_COMM_CHAIN_BREAK;
            }
        }
        ctx->dev_state[d].sid_verified = true;
    }

    return KR_OK;
}

static kr_status_t verify_one_cfg_group(kr_adi_chain_ctx_t *ctx,
                                          uint16_t rd_cmd,
                                          const uint8_t *expected_regs) {
    uint8_t rd_regs[KR_ADI_CHAIN_MAX_DEVICES * KR_ADI_REG_GROUP_BYTES];
    uint8_t ccnts[KR_ADI_CHAIN_MAX_DEVICES];
    bool pec_ok[KR_ADI_CHAIN_MAX_DEVICES];
    uint8_t d;
    kr_status_t st;

    memset(rd_regs, 0, sizeof(rd_regs));
    memset(ccnts, 0, sizeof(ccnts));
    memset(pec_ok, 0, sizeof(pec_ok));
    st = read_group_with_reversible(ctx, rd_cmd, rd_regs, ccnts, pec_ok);
    if (st != KR_OK) {
        (void)verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
        return st;
    }

    st = verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
    if (st != KR_OK) {
        return st;
    }

    for (d = 0U; d < ctx->cfg.device_count; d++) {
        if (ctx->cfg.devices[d].variant == KR_ADI_DEV_ADBMS6830B) {
            const uint8_t *w = &expected_regs[(size_t)d * KR_ADI_REG_GROUP_BYTES];
            const uint8_t *r = &rd_regs[(size_t)d * KR_ADI_REG_GROUP_BYTES];
            const uint8_t *mask = NULL;
            if (rd_cmd == KR_6830B_CMD_RDCFGA) {
                mask = ctx->cfg.devices[d].cfg_readback_mask;
            }
#if defined(KRBMS_TARGET_HOST) && !defined(KRBMS_TARGET_STM32G4)
            else if ((rd_cmd == KR_6830B_CMD_RDCFGB) && ctx->cfg.host_emu_bal_enabled) {
                static const uint8_t host_cfgb_mask[KR_ADI_REG_GROUP_BYTES] = {
                    0xFFU, 0xFFU, 0xFFU, 0xFFU, 0x00U, 0x00U
                };
                mask = host_cfgb_mask;
            }
#endif
            if (kr_6830b_verify_cfg_readback(w, r, mask) != KR_OK) {
                ctx->dev_state[d].cfg_verified = false;
                return KR_ERR_INVALID_DATA;
            }
        }
    }
    return KR_OK;
}

static kr_status_t encode_chain_cfg_groups(kr_adi_chain_ctx_t *ctx,
                                           uint8_t *cfga_regs,
                                           uint8_t *cfgb_regs) {
    uint8_t d;
    kr_status_t st;

    for (d = 0U; d < ctx->cfg.device_count; d++) {
        ctx->dev_state[d].cfg_verified = false;
        if (ctx->cfg.devices[d].variant == KR_ADI_DEV_ADBMS6830B) {
            st = kr_6830b_encode_cfga(&ctx->cfg.devices[d].cfga,
                                      &cfga_regs[(size_t)d * KR_ADI_REG_GROUP_BYTES]);
            if (st != KR_OK) {
                return st;
            }
            st = kr_6830b_encode_cfgb(&ctx->cfg.devices[d].cfgb,
                                      &cfgb_regs[(size_t)d * KR_ADI_REG_GROUP_BYTES]);
            if (st != KR_OK) {
                return st;
            }
        }
    }
    return KR_OK;
}

static kr_status_t write_and_verify_one_cfg_group(kr_adi_chain_ctx_t *ctx,
                                                  uint16_t wr_cmd,
                                                  uint16_t rd_cmd,
                                                  const uint8_t *wr_regs) {
    uint8_t tx[KR_SPI_MAX_XFER_BYTES];
    uint8_t rx[KR_SPI_MAX_XFER_BYTES];
    size_t xfer_len = 0U;
    kr_status_t st;

    st = kr_adi_build_chain_write_frame(wr_cmd, wr_regs, ctx->cfg.device_count,
                                        ctx->active_dir, tx, sizeof(tx), &xfer_len);
    if (st != KR_OK) {
        return st;
    }

    memset(rx, 0, sizeof(rx));
    st = kr_isospi_transceive(ctx->isospi, ctx->cfg.owner_id, ctx->active_dir,
                                tx, rx, (uint16_t)xfer_len, 0UL);
    if (st != KR_OK) {
        return st;
    }
    bump_expected_ccnt(ctx);

    return verify_one_cfg_group(ctx, rd_cmd, wr_regs);
}

kr_status_t kr_adi_chain_write_and_verify_cfg(kr_adi_chain_ctx_t *ctx) {
    uint8_t cfga_regs[KR_ADI_CHAIN_MAX_DEVICES * KR_ADI_REG_GROUP_BYTES];
    uint8_t cfgb_regs[KR_ADI_CHAIN_MAX_DEVICES * KR_ADI_REG_GROUP_BYTES];
    uint8_t d;
    kr_status_t st;

    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    memset(cfga_regs, 0, sizeof(cfga_regs));
    memset(cfgb_regs, 0, sizeof(cfgb_regs));

    st = encode_chain_cfg_groups(ctx, cfga_regs, cfgb_regs);
    if (st != KR_OK) {
        return st;
    }

    st = write_and_verify_one_cfg_group(ctx, KR_6830B_CMD_WRCFGA, KR_6830B_CMD_RDCFGA, cfga_regs);
    if (st != KR_OK) {
        return st;
    }

    st = write_and_verify_one_cfg_group(ctx, KR_6830B_CMD_WRCFGB, KR_6830B_CMD_RDCFGB, cfgb_regs);
    if (st != KR_OK) {
        return st;
    }

    for (d = 0U; d < ctx->cfg.device_count; d++) {
        ctx->dev_state[d].cfg_verified = true;
    }
    return KR_OK;
}

kr_status_t kr_adi_chain_verify_cfg(kr_adi_chain_ctx_t *ctx) {
    uint8_t cfga_regs[KR_ADI_CHAIN_MAX_DEVICES * KR_ADI_REG_GROUP_BYTES];
    uint8_t cfgb_regs[KR_ADI_CHAIN_MAX_DEVICES * KR_ADI_REG_GROUP_BYTES];
    uint8_t d;
    kr_status_t st;

    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    memset(cfga_regs, 0, sizeof(cfga_regs));
    memset(cfgb_regs, 0, sizeof(cfgb_regs));

    st = encode_chain_cfg_groups(ctx, cfga_regs, cfgb_regs);
    if (st != KR_OK) {
        return st;
    }

    st = verify_one_cfg_group(ctx, KR_6830B_CMD_RDCFGA, cfga_regs);
    if (st != KR_OK) {
        return st;
    }

    st = verify_one_cfg_group(ctx, KR_6830B_CMD_RDCFGB, cfgb_regs);
    if (st != KR_OK) {
        return st;
    }

    for (d = 0U; d < ctx->cfg.device_count; d++) {
        ctx->dev_state[d].cfg_verified = true;
    }
    return KR_OK;
}

kr_status_t kr_adi_chain_start_adcv(kr_adi_chain_ctx_t *ctx,
                                    bool rd,
                                    bool cont,
                                    bool dcp,
                                    bool rstf,
                                    uint8_t ow) {
    uint16_t cmd;
    kr_status_t st;

    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    cmd = kr_6830b_cmd_adcv(rd, cont, dcp, rstf, ow);
    st = transceive_cmd_only(ctx, cmd, ctx->active_dir);
    if (st == KR_OK) {
        bump_expected_ccnt(ctx);
    }
    return st;
}

kr_status_t kr_adi_chain_set_snap(kr_adi_chain_ctx_t *ctx, bool snap) {
    uint16_t cmd;
    kr_status_t st;

    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    cmd = snap ? KR_6830B_CMD_SNAP : KR_6830B_CMD_UNSNAP;
    st = transceive_cmd_only(ctx, cmd, ctx->active_dir);
    if (st == KR_OK) {
        bump_expected_ccnt(ctx);
    }
    return st;
}

kr_status_t kr_adi_chain_read_all_cells(kr_adi_chain_ctx_t *ctx,
                                        int32_t pack_uv_out[KR_PACK_SERIES_GROUPS],
                                        kr_meas_status_t pack_status_out[KR_PACK_SERIES_GROUPS]) {
    uint8_t regs[KR_ADI_CHAIN_MAX_DEVICES * KR_ADI_REG_GROUP_BYTES];
    uint8_t ccnts[KR_ADI_CHAIN_MAX_DEVICES];
    bool pec_ok[KR_ADI_CHAIN_MAX_DEVICES];
    uint8_t g;
    uint8_t d;
    uint32_t now_us = 0UL;
    kr_status_t st;

    if ((ctx == NULL) || (pack_uv_out == NULL) || (pack_status_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    invalidate_all_pack_cells(pack_uv_out, pack_status_out);

    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    memset(ctx->scratch_dev_uv, 0, sizeof(ctx->scratch_dev_uv));
    memset(ctx->scratch_dev_st, 0, sizeof(ctx->scratch_dev_st));

    for (g = 0U; g < KR_6830B_CELL_GROUP_COUNT; g++) {
        uint16_t cmd = 0U;
        (void)kr_6830b_get_rdcv_cmd(g, &cmd);
        memset(regs, 0, sizeof(regs));
        memset(ccnts, 0, sizeof(ccnts));
        memset(pec_ok, 0, sizeof(pec_ok));

        st = read_group_with_reversible(ctx, cmd, regs, ccnts, pec_ok);
        if (st != KR_OK) {
            (void)verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
            return st;
        }
        st = verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
        if (st != KR_OK) {
            return st;
        }

        for (d = 0U; d < ctx->cfg.device_count; d++) {
            if (ctx->cfg.devices[d].variant == KR_ADI_DEV_ADBMS6830B) {
                int32_t grp_uv[3] = { 0L, 0L, 0L };
                kr_meas_status_t grp_st[3] = { KR_MEAS_INVALID, KR_MEAS_INVALID, KR_MEAS_INVALID };
                uint8_t slot;
                uint8_t ch_base = (uint8_t)(g * 3U);

                (void)kr_6830b_decode_cell_group(g, &regs[(size_t)d * KR_ADI_REG_GROUP_BYTES],
                                                 grp_uv, grp_st);
                for (slot = 0U; slot < 3U; slot++) {
                    uint8_t ch = (uint8_t)(ch_base + slot);
                    if (ch < KR_6830B_CELL_CHANNELS) {
                        ctx->scratch_dev_uv[d][ch] = grp_uv[slot];
                        ctx->scratch_dev_st[d][ch] = grp_st[slot];
                    }
                }
            }
        }
    }

    (void)kr_platform_hr_time_get_us(&now_us);
    for (d = 0U; d < ctx->cfg.device_count; d++) {
        if (ctx->cfg.devices[d].variant == KR_ADI_DEV_ADBMS6830B) {
            st = kr_6830b_map_channels(&ctx->cfg.devices[d].cell_map,
                                       ctx->scratch_dev_uv[d], ctx->scratch_dev_st[d],
                                       pack_uv_out, pack_status_out, KR_PACK_SERIES_GROUPS);
            if (st != KR_OK) {
                invalidate_all_pack_cells(pack_uv_out, pack_status_out);
                ctx->dev_state[d].data_valid = false;
                return st;
            }
        }
        ctx->dev_state[d].data_valid = true;
        ctx->dev_state[d].last_valid_us = now_us;
    }
    return KR_OK;
}

kr_status_t kr_adi_chain_start_adsv(kr_adi_chain_ctx_t *ctx,
                                    bool cont,
                                    bool dcp,
                                    uint8_t ow) {
    uint16_t cmd;
    kr_status_t st;

    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    cmd = kr_6830b_cmd_adsv(cont, dcp, ow);
    st = transceive_cmd_only(ctx, cmd, ctx->active_dir);
    if (st == KR_OK) {
        bump_expected_ccnt(ctx);
    }
    return st;
}

kr_status_t kr_adi_chain_start_adax(kr_adi_chain_ctx_t *ctx,
                                    bool ow,
                                    bool pup,
                                    uint8_t ch) {
    uint16_t cmd;
    kr_status_t st;

    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    cmd = kr_6830b_cmd_adax(ow, pup, ch);
    st = transceive_cmd_only(ctx, cmd, ctx->active_dir);
    if (st == KR_OK) {
        bump_expected_ccnt(ctx);
    }
    return st;
}

kr_status_t kr_adi_chain_read_all_s_cells(kr_adi_chain_ctx_t *ctx,
                                          int32_t pack_s_uv_out[KR_PACK_SERIES_GROUPS],
                                          kr_meas_status_t pack_s_status_out[KR_PACK_SERIES_GROUPS]) {
    uint8_t regs[KR_ADI_CHAIN_MAX_DEVICES * KR_ADI_REG_GROUP_BYTES];
    uint8_t ccnts[KR_ADI_CHAIN_MAX_DEVICES];
    bool pec_ok[KR_ADI_CHAIN_MAX_DEVICES];
    uint8_t g;
    uint8_t d;
    kr_status_t st;

    if ((ctx == NULL) || (pack_s_uv_out == NULL) || (pack_s_status_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    invalidate_all_pack_cells(pack_s_uv_out, pack_s_status_out);
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    memset(ctx->scratch_dev_uv, 0, sizeof(ctx->scratch_dev_uv));
    memset(ctx->scratch_dev_st, 0, sizeof(ctx->scratch_dev_st));

    for (g = 0U; g < KR_6830B_CELL_GROUP_COUNT; g++) {
        uint16_t cmd = 0U;
        (void)kr_6830b_get_rdsv_cmd(g, &cmd);
        memset(regs, 0, sizeof(regs));
        memset(ccnts, 0, sizeof(ccnts));
        memset(pec_ok, 0, sizeof(pec_ok));

        st = read_group_with_reversible(ctx, cmd, regs, ccnts, pec_ok);
        if (st != KR_OK) {
            (void)verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
            return st;
        }
        st = verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
        if (st != KR_OK) {
            return st;
        }

        for (d = 0U; d < ctx->cfg.device_count; d++) {
            if (ctx->cfg.devices[d].variant == KR_ADI_DEV_ADBMS6830B) {
                int32_t grp_uv[3] = { 0L, 0L, 0L };
                kr_meas_status_t grp_st[3] = { KR_MEAS_INVALID, KR_MEAS_INVALID, KR_MEAS_INVALID };
                uint8_t slot;
                uint8_t ch_base = (uint8_t)(g * 3U);
                (void)kr_6830b_decode_cell_group(g, &regs[(size_t)d * KR_ADI_REG_GROUP_BYTES],
                                                 grp_uv, grp_st);
                for (slot = 0U; slot < 3U; slot++) {
                    uint8_t ch = (uint8_t)(ch_base + slot);
                    if (ch < KR_6830B_CELL_CHANNELS) {
                        ctx->scratch_dev_uv[d][ch] = grp_uv[slot];
                        ctx->scratch_dev_st[d][ch] = grp_st[slot];
                    }
                }
            }
        }
    }

    for (d = 0U; d < ctx->cfg.device_count; d++) {
        if (ctx->cfg.devices[d].variant == KR_ADI_DEV_ADBMS6830B) {
            st = kr_6830b_map_channels(&ctx->cfg.devices[d].cell_map,
                                       ctx->scratch_dev_uv[d], ctx->scratch_dev_st[d],
                                       pack_s_uv_out, pack_s_status_out, KR_PACK_SERIES_GROUPS);
            if (st != KR_OK) {
                invalidate_all_pack_cells(pack_s_uv_out, pack_s_status_out);
                return st;
            }
        }
    }
    return KR_OK;
}

kr_status_t kr_adi_chain_read_aux_and_vref2(
    kr_adi_chain_ctx_t *ctx,
    int32_t dev_gpio_uv_out[KR_ADI_CHAIN_MAX_DEVICES][KR_6830B_AUX_CHANNELS],
    kr_meas_status_t dev_gpio_st_out[KR_ADI_CHAIN_MAX_DEVICES][KR_6830B_AUX_CHANNELS],
    int32_t dev_vref2_uv_out[KR_ADI_CHAIN_MAX_DEVICES],
    kr_meas_status_t dev_vref2_st_out[KR_ADI_CHAIN_MAX_DEVICES]) {
    uint8_t regs[KR_ADI_CHAIN_MAX_DEVICES * KR_ADI_REG_GROUP_BYTES];
    uint8_t ccnts[KR_ADI_CHAIN_MAX_DEVICES];
    bool pec_ok[KR_ADI_CHAIN_MAX_DEVICES];
    uint8_t g;
    uint8_t d;
    kr_status_t st;

    if ((ctx == NULL) || (dev_gpio_uv_out == NULL) || (dev_gpio_st_out == NULL) ||
        (dev_vref2_uv_out == NULL) || (dev_vref2_st_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    for (d = 0U; d < KR_ADI_CHAIN_MAX_DEVICES; d++) {
        uint8_t c;
        dev_vref2_uv_out[d] = 0L;
        dev_vref2_st_out[d] = KR_MEAS_INVALID;
        for (c = 0U; c < KR_6830B_AUX_CHANNELS; c++) {
            dev_gpio_uv_out[d][c] = 0L;
            dev_gpio_st_out[d][c] = KR_MEAS_INVALID;
        }
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    for (g = 0U; g < KR_6830B_AUX_GROUP_COUNT; g++) {
        uint16_t cmd = 0U;
        (void)kr_6830b_get_rdaux_cmd(g, &cmd);
        memset(regs, 0, sizeof(regs));
        memset(ccnts, 0, sizeof(ccnts));
        memset(pec_ok, 0, sizeof(pec_ok));
        st = read_group_with_reversible(ctx, cmd, regs, ccnts, pec_ok);
        if (st != KR_OK) {
            (void)verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
            return st;
        }
        st = verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
        if (st != KR_OK) {
            return st;
        }
        for (d = 0U; d < ctx->cfg.device_count; d++) {
            if (ctx->cfg.devices[d].variant == KR_ADI_DEV_ADBMS6830B) {
                uint8_t max_slots = (g == 3U) ? 1U : 3U; /* RDAUXD slot 0 = GPIO10 */
                uint8_t s;
                for (s = 0U; s < max_slots; s++) {
                    uint8_t ch = (uint8_t)((g * 3U) + s);
                    int16_t raw = kr_adi_unpack_i16_le(
                        &regs[((size_t)d * KR_ADI_REG_GROUP_BYTES) + ((size_t)s * 2U)]);
                    int32_t uv = 0L;
                    if (kr_6830b_raw_to_aux_uv(raw, true, &uv) == KR_OK) {
                        dev_gpio_uv_out[d][ch] = uv;
                        dev_gpio_st_out[d][ch] = KR_MEAS_VALID;
                    }
                }
            }
        }
    }

    memset(regs, 0, sizeof(regs));
    memset(ccnts, 0, sizeof(ccnts));
    memset(pec_ok, 0, sizeof(pec_ok));
    st = read_group_with_reversible(ctx, KR_6830B_CMD_RDSTATA, regs, ccnts, pec_ok);
    if (st != KR_OK) {
        (void)verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
        return st;
    }
    st = verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
    if (st != KR_OK) {
        return st;
    }
    for (d = 0U; d < ctx->cfg.device_count; d++) {
        if (ctx->cfg.devices[d].variant == KR_ADI_DEV_ADBMS6830B) {
            int16_t raw_vref = kr_adi_unpack_i16_le(&regs[(size_t)d * KR_ADI_REG_GROUP_BYTES]);
            int32_t uv = 0L;
            if (kr_6830b_raw_to_aux_uv(raw_vref, true, &uv) == KR_OK) {
                dev_vref2_uv_out[d] = uv;
                dev_vref2_st_out[d] = KR_MEAS_VALID;
            }
        }
    }
    return KR_OK;
}

kr_status_t kr_adi_chain_read_pack_mon(kr_adi_chain_ctx_t *ctx,
                                       kr_2950_raw_meas_t *raw_out,
                                       bool *found_out) {
    uint8_t regs[KR_ADI_CHAIN_MAX_DEVICES * KR_ADI_REG_GROUP_BYTES];
    uint8_t ccnts[KR_ADI_CHAIN_MAX_DEVICES];
    bool pec_ok[KR_ADI_CHAIN_MAX_DEVICES];
    uint8_t d;
    bool has_2950b = false;
    kr_status_t st;

    if ((ctx == NULL) || (raw_out == NULL) || (found_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    memset(raw_out, 0, sizeof(*raw_out));
    raw_out->status = KR_MEAS_INVALID;
    *found_out = false;
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    for (d = 0U; d < ctx->cfg.device_count; d++) {
        if (ctx->cfg.devices[d].variant == KR_ADI_DEV_ADBMS2950B_CANDIDATE) {
            has_2950b = true;
            break;
        }
    }
    if (!has_2950b) {
        return KR_OK;
    }

    memset(regs, 0, sizeof(regs));
    memset(ccnts, 0, sizeof(ccnts));
    memset(pec_ok, 0, sizeof(pec_ok));
    st = read_group_with_reversible(ctx, KR_2950B_CMD_RDIVB1, regs, ccnts, pec_ok);
    if (st != KR_OK) {
        (void)verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
        return st;
    }
    st = verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
    if (st != KR_OK) {
        return st;
    }

    for (d = 0U; d < ctx->cfg.device_count; d++) {
        if (ctx->cfg.devices[d].variant == KR_ADI_DEV_ADBMS2950B_CANDIDATE) {
            *found_out = true;
            return kr_2950_decode_rdivb1(&ctx->mon2950[d],
                                        &regs[(size_t)d * KR_ADI_REG_GROUP_BYTES],
                                        raw_out);
        }
    }
    return KR_OK;
}

kr_status_t kr_adi_chain_eval_health(kr_adi_chain_ctx_t *ctx,
                                     uint32_t now_us,
                                     kr_adi_chain_health_t *health_out) {
    kr_isospi_diag_t iso_diag;
    uint8_t d;
    bool all_ok = true;
    uint16_t valid_bits = 0U;
    uint32_t sum_pec = 0UL;
    uint32_t sum_ccnt = 0UL;

    if ((ctx == NULL) || (health_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    memset(health_out, 0, sizeof(*health_out));
    health_out->comm_status = KR_COMM_UNKNOWN;

    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    (void)kr_isospi_get_diag(ctx->isospi, &iso_diag);

    for (d = 0U; d < ctx->cfg.device_count; d++) {
        const kr_adi_chain_dev_state_t *ds = &ctx->dev_state[d];
        bool fresh = ds->data_valid &&
                     kr_hr_time_is_fresh_us(now_us, ds->last_valid_us, ctx->cfg.freshness_window_us);
        bool dev_ok = (ds->sid_verified && ds->cfg_verified &&
                       ds->last_pec_ok && ds->last_ccnt_ok &&
                       !ds->unexpected_reset_seen && fresh);
        sum_pec += ds->pec_error_count;
        sum_ccnt += ds->ccnt_error_count;

        if (dev_ok) {
            valid_bits |= (uint16_t)(1U << d);
        } else {
            all_ok = false;
        }
    }

    health_out->redundant_ring_intact = kr_isospi_is_redundant_ring_intact(ctx->isospi);
    health_out->broken_chain_detected = iso_diag.broken_ring_detected;
    health_out->port_a_ok = iso_diag.port_a_healthy && !iso_diag.port_a_fault_latched;
    health_out->port_b_ok = iso_diag.port_b_healthy && !iso_diag.port_b_fault_latched;
    health_out->valid_device_bitmap = valid_bits;
    health_out->total_pec_errors = sum_pec;
    health_out->total_ccnt_errors = sum_ccnt;
    health_out->chain_healthy = all_ok &&
                                (iso_diag.state != KR_ISOSPI_STATE_ERROR) &&
                                (iso_diag.state != KR_ISOSPI_STATE_TIMEOUT);

    if (!all_ok) {
        health_out->comm_status = KR_COMM_FAULT;
    } else if (iso_diag.broken_ring_detected || (iso_diag.retry_count > 0UL)) {
        health_out->comm_status = KR_COMM_DEGRADED;
    } else {
        health_out->comm_status = KR_COMM_OK;
    }

    ctx->health = *health_out;
    return KR_OK;
}

kr_status_t kr_adi_chain_read_cfgb_dcc(kr_adi_chain_ctx_t *ctx,
                                       uint16_t dev_dcc_out[KR_ADI_CHAIN_MAX_DEVICES]) {
    uint8_t rd_regs[KR_ADI_CHAIN_MAX_DEVICES * KR_ADI_REG_GROUP_BYTES];
    uint8_t ccnts[KR_ADI_CHAIN_MAX_DEVICES];
    bool pec_ok[KR_ADI_CHAIN_MAX_DEVICES];
    uint8_t d;
    kr_status_t st;

    if ((ctx == NULL) || (dev_dcc_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    memset(dev_dcc_out, 0, sizeof(uint16_t) * KR_ADI_CHAIN_MAX_DEVICES);
    memset(rd_regs, 0, sizeof(rd_regs));
    memset(ccnts, 0, sizeof(ccnts));
    memset(pec_ok, 0, sizeof(pec_ok));

    st = read_group_with_reversible(ctx, KR_6830B_CMD_RDCFGB, rd_regs, ccnts, pec_ok);
    if (st != KR_OK) {
        (void)verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
        return st;
    }
    st = verify_slot_pec_and_ccnt(ctx, ccnts, pec_ok);
    if (st != KR_OK) {
        return st;
    }

    for (d = 0U; d < ctx->cfg.device_count; d++) {
        if (ctx->cfg.devices[d].variant == KR_ADI_DEV_ADBMS6830B) {
            kr_6830b_cfgb_t cfgb;
            if (kr_6830b_decode_cfgb(&rd_regs[(size_t)d * KR_ADI_REG_GROUP_BYTES], &cfgb) == KR_OK) {
                dev_dcc_out[d] = cfgb.dcc_mask;
            }
        }
    }
    return KR_OK;
}

#if defined(KRBMS_TARGET_HOST) && !defined(KRBMS_TARGET_STM32G4)
kr_status_t kr_adi_chain_set_mute(kr_adi_chain_ctx_t *ctx, bool mute) {
    kr_status_t st;
    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    st = transceive_cmd_only(ctx, mute ? KR_6830B_CMD_MUTE : KR_6830B_CMD_UNMUTE, ctx->active_dir);
    if (st == KR_OK) {
        bump_expected_ccnt(ctx);
    }
    return st;
}

kr_status_t kr_adi_chain_apply_sim_bal_and_verify(kr_adi_chain_ctx_t *ctx,
                                                  const uint16_t dev_dcc_req[KR_ADI_CHAIN_MAX_DEVICES],
                                                  uint16_t dev_dcc_obs[KR_ADI_CHAIN_MAX_DEVICES]) {
    uint8_t cfgb_regs[KR_ADI_CHAIN_MAX_DEVICES * KR_ADI_REG_GROUP_BYTES];
    uint8_t tx[KR_SPI_MAX_XFER_BYTES];
    uint8_t rx[KR_SPI_MAX_XFER_BYTES];
    size_t xfer_len = 0U;
    uint8_t d;
    kr_status_t st;

    if ((ctx == NULL) || (dev_dcc_req == NULL) || (dev_dcc_obs == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    memset(cfgb_regs, 0, sizeof(cfgb_regs));
    memset(dev_dcc_obs, 0, sizeof(uint16_t) * KR_ADI_CHAIN_MAX_DEVICES);

    for (d = 0U; d < ctx->cfg.device_count; d++) {
        if (ctx->cfg.devices[d].variant == KR_ADI_DEV_ADBMS6830B) {
            kr_6830b_cfgb_t tmp = ctx->cfg.devices[d].cfgb;
            tmp.dcc_mask = dev_dcc_req[d];
            st = kr_6830b_encode_cfgb_host_emu(&tmp, &cfgb_regs[(size_t)d * KR_ADI_REG_GROUP_BYTES]);
            if (st != KR_OK) {
                return st;
            }
        }
    }

    st = kr_adi_build_chain_write_frame(KR_6830B_CMD_WRCFGB, cfgb_regs, ctx->cfg.device_count,
                                        ctx->active_dir, tx, sizeof(tx), &xfer_len);
    if (st != KR_OK) {
        return st;
    }
    memset(rx, 0, sizeof(rx));
    st = kr_isospi_transceive(ctx->isospi, ctx->cfg.owner_id, ctx->active_dir,
                              tx, rx, (uint16_t)xfer_len, 0UL);
    if (st != KR_OK) {
        return st;
    }
    bump_expected_ccnt(ctx);

    return kr_adi_chain_read_cfgb_dcc(ctx, dev_dcc_obs);
}
#endif
