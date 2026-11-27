// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_adi_emulator.c
 * @brief Deterministic virtual ADI daisy-chain emulator with independent LFSR PEC & fault injection.
 */

#include "kr_adi_emulator.h"
#include "kr_hr_time.h"

#include <string.h>

/* ============================================================================
 * Independent PEC-15 and PEC-10 Reference Engines (separate from kr_adi_proto.c)
 * ============================================================================ */
static uint16_t emu_compute_pec15(const uint8_t *buf, size_t nbytes) {
    uint16_t crc = 0x0010U;
    size_t i;
    for (i = 0U; i < nbytes; i++) {
        int b;
        for (b = 7; b >= 0; b--) {
            uint16_t din = (uint16_t)(((unsigned int)buf[i] >> (unsigned)b) & 1U);
            uint16_t top = (uint16_t)(((unsigned int)crc >> 14U) & 1U);
            crc = (uint16_t)(((unsigned int)crc << 1U) & 0x7FFFU);
            if ((din ^ top) != 0U) {
                crc ^= 0x4599U;
            }
        }
    }
    return (uint16_t)((unsigned int)crc << 1U);
}

static uint16_t emu_compute_pec10(const uint8_t *buf, size_t nbytes, bool has_ccnt, uint8_t ccnt6) {
    uint16_t crc = 0x0010U;
    size_t i;
    int b;
    for (i = 0U; i < nbytes; i++) {
        for (b = 7; b >= 0; b--) {
            uint16_t din = (uint16_t)(((unsigned int)buf[i] >> (unsigned)b) & 1U);
            uint16_t top = (uint16_t)(((unsigned int)crc >> 9U) & 1U);
            crc = (uint16_t)(((unsigned int)crc << 1U) & 0x03FFU);
            if ((din ^ top) != 0U) {
                crc ^= 0x008FU;
            }
        }
    }
    for (b = 5; b >= 0; b--) {
        uint16_t din = has_ccnt ? (uint16_t)(((unsigned int)ccnt6 >> (unsigned)b) & 1U) : 0U;
        uint16_t top = (uint16_t)(((unsigned int)crc >> 9U) & 1U);
        crc = (uint16_t)(((unsigned int)crc << 1U) & 0x03FFU);
        if ((din ^ top) != 0U) {
            crc ^= 0x008FU;
        }
    }
    return (uint16_t)((unsigned int)crc & 0x03FFU);
}

static void init_single_dev(kr_adi_emu_dev_t *dev, uint8_t idx, kr_adi_variant_t var) {
    uint8_t ch;
    memset(dev, 0, sizeof(*dev));
    dev->variant = var;
    dev->sid[0] = (uint8_t)(0x10U + idx);
    dev->sid[1] = (var == KR_ADI_DEV_ADBMS6830B) ? (uint8_t)(KR_6830B_SID_CODE_EXPECTED << 1U) : 0x08U;
    dev->sid[2] = 0xA5U;
    dev->sid[3] = (uint8_t)(0x30U + idx);
    dev->sid[4] = 0x4BU;
    dev->sid[5] = 0x52U;
    for (ch = 0U; ch < KR_6830B_CELL_CHANNELS; ch++) {
        dev->cell_raw[ch] = KR_6830B_RAW_INVALID_SENTINEL;
        dev->cell_snap[ch] = KR_6830B_RAW_INVALID_SENTINEL;
        dev->s_cell_raw[ch] = KR_6830B_RAW_INVALID_SENTINEL;
        dev->ow_pup_delta_raw[ch] = 0;
    }
    for (ch = 0U; ch < KR_6830B_AUX_CHANNELS; ch++) {
        dev->gpio_raw[ch] = KR_6830B_RAW_POR_SENTINEL;
    }
    dev->vref2_raw = 10000; /* +3.000 V nominal VREF2 */
    dev->itmp_raw = 5000;   /* +27.00 degC nominal */
}

static void bump_ccnt(kr_adi_emu_dev_t *dev) {
    if (dev->ccnt >= 63U) {
        dev->ccnt = 1U;
    } else {
        dev->ccnt++;
    }
}

static void refresh_device_sleep_and_conv(kr_adi_emu_t *emu, uint32_t now_us) {
    uint8_t d;
    for (d = 0U; d < emu->dev_count; d++) {
        kr_adi_emu_dev_t *dev = &emu->devs[d];
        if (emu->faults.force_sleep_on_next_idle) {
            dev->sleeping = true;
            dev->ccnt = 0U;
        }
        if ((((unsigned int)emu->faults.trigger_reset_mask >> d) & 1U) != 0U) {
            init_single_dev(dev, d, dev->variant);
        }
        if (dev->conv_in_progress &&
            kr_hr_time_is_deadline_reached_us(now_us, dev->conv_done_us)) {
            dev->conv_in_progress = false;
        }
    }
    emu->faults.force_sleep_on_next_idle = false;
    emu->faults.trigger_reset_mask = 0U;
}

static void populate_read_group(const kr_adi_emu_t *emu,
                                uint8_t d,
                                uint16_t cmd11,
                                uint8_t out_reg[KR_ADI_REG_GROUP_BYTES]) {
    const kr_adi_emu_dev_t *dev = &emu->devs[d];
    uint8_t g_idx = 0xFFU;
    bool use_cell = false;
    bool use_scell = false;
    uint8_t aux_g = 0xFFU;

    memset(out_reg, 0xFF, KR_ADI_REG_GROUP_BYTES);

    switch (cmd11) {
    case KR_6830B_CMD_RDCFGA:
        memcpy(out_reg, dev->cfga, KR_ADI_REG_GROUP_BYTES);
        if ((((unsigned int)emu->faults.cfg_mismatch_mask >> d) & 1U) != 0U) {
            out_reg[0] ^= 0x01U;
        }
        return;
    case KR_6830B_CMD_RDCFGB:
        memcpy(out_reg, dev->cfgb, KR_ADI_REG_GROUP_BYTES);
        out_reg[4] |= (uint8_t)((unsigned int)emu->faults.stuck_dcc_mask[d] & 0xFFU);
        out_reg[5] |= (uint8_t)(((unsigned int)emu->faults.stuck_dcc_mask[d] >> 8U) & 0xFFU);
        if ((((unsigned int)emu->faults.cfg_mismatch_mask >> d) & 1U) != 0U) {
            out_reg[0] ^= 0x04U;
        }
        return;
    case KR_6830B_CMD_RDSID:
        memcpy(out_reg, dev->sid, KR_ADI_REG_GROUP_BYTES);
        if ((((unsigned int)emu->faults.duplicate_sid_mask >> d) & 1U) != 0U) {
            memcpy(out_reg, emu->devs[0].sid, KR_ADI_REG_GROUP_BYTES);
        }
        if ((((unsigned int)emu->faults.unexpected_sid_mask >> d) & 1U) != 0U) {
            out_reg[1] ^= 0x1EU;
        }
        return;
    case KR_6830B_CMD_RDSTATA:
        kr_adi_pack_u16_le((uint16_t)dev->vref2_raw, &out_reg[0]);
        kr_adi_pack_u16_le((uint16_t)dev->itmp_raw, &out_reg[2]);
        return;
    case KR_6830B_CMD_RDCVC:
        if (dev->variant == KR_ADI_DEV_ADBMS2950B_CANDIDATE) {
            uint32_t iu = (uint32_t)dev->i1_2950_raw;
            out_reg[0] = (uint8_t)(iu & 0xFFU);
            out_reg[1] = (uint8_t)((iu >> 8U) & 0xFFU);
            out_reg[2] = (uint8_t)((iu >> 16U) & 0xFFU);
            out_reg[3] = 0xFFU;
            kr_adi_pack_u16_le((uint16_t)dev->vb1_2950_raw, &out_reg[4]);
            return;
        }
        g_idx = 2U; use_cell = true; break;
    case KR_6830B_CMD_RDCVA: g_idx = 0U; use_cell = true; break;
    case KR_6830B_CMD_RDCVB: g_idx = 1U; use_cell = true; break;
    case KR_6830B_CMD_RDCVD: g_idx = 3U; use_cell = true; break;
    case KR_6830B_CMD_RDCVE: g_idx = 4U; use_cell = true; break;
    case KR_6830B_CMD_RDCVF: g_idx = 5U; use_cell = true; break;
    case KR_6830B_CMD_RDSVA: g_idx = 0U; use_scell = true; break;
    case KR_6830B_CMD_RDSVB: g_idx = 1U; use_scell = true; break;
    case KR_6830B_CMD_RDSVC: g_idx = 2U; use_scell = true; break;
    case KR_6830B_CMD_RDSVD: g_idx = 3U; use_scell = true; break;
    case KR_6830B_CMD_RDSVE: g_idx = 4U; use_scell = true; break;
    case KR_6830B_CMD_RDSVF: g_idx = 5U; use_scell = true; break;
    case KR_6830B_CMD_RDAUXA: aux_g = 0U; break;
    case KR_6830B_CMD_RDAUXB: aux_g = 1U; break;
    case KR_6830B_CMD_RDAUXC: aux_g = 2U; break;
    case KR_6830B_CMD_RDAUXD: aux_g = 3U; break;
    default:
        return;
    }

    if (use_cell || use_scell) {
        uint8_t slot;
        uint8_t max_slots = (g_idx == 5U) ? 1U : 3U;
        const int16_t *src = use_scell
                                 ? dev->s_cell_raw
                                 : (dev->snapped ? dev->cell_snap : dev->cell_raw);

        for (slot = 0U; slot < max_slots; slot++) {
            uint8_t ch = (uint8_t)((g_idx * 3U) + slot);
            int32_t v = (int32_t)src[ch];
            if (use_cell && (dev->last_adcv_ow == 1U)) {
                v += (int32_t)dev->ow_pup_delta_raw[ch];
            }
            kr_adi_pack_u16_le((uint16_t)(int16_t)v, &out_reg[(size_t)slot * 2U]);
        }
    } else if (aux_g < KR_6830B_AUX_GROUP_COUNT) {
        uint8_t slot;
        uint8_t max_slots = (aux_g == 3U) ? 1U : 3U;
        for (slot = 0U; slot < max_slots; slot++) {
            uint8_t ch = (uint8_t)((aux_g * 3U) + slot);
            kr_adi_pack_u16_le((uint16_t)dev->gpio_raw[ch], &out_reg[(size_t)slot * 2U]);
        }
    }
}

static bool is_write_48_cmd(uint16_t cmd11) {
    return ((cmd11 == KR_6830B_CMD_WRCFGA) || (cmd11 == KR_6830B_CMD_WRCFGB));
}

static bool is_read_48_cmd(uint16_t cmd11) {
    switch (cmd11) {
    case KR_6830B_CMD_RDCFGA:
    case KR_6830B_CMD_RDCFGB:
    case KR_6830B_CMD_RDSID:
    case KR_6830B_CMD_RDSTATA:
    case KR_6830B_CMD_RDCVA:
    case KR_6830B_CMD_RDCVB:
    case KR_6830B_CMD_RDCVC:
    case KR_6830B_CMD_RDCVD:
    case KR_6830B_CMD_RDCVE:
    case KR_6830B_CMD_RDCVF:
    case KR_6830B_CMD_RDSVA:
    case KR_6830B_CMD_RDSVB:
    case KR_6830B_CMD_RDSVC:
    case KR_6830B_CMD_RDSVD:
    case KR_6830B_CMD_RDSVE:
    case KR_6830B_CMD_RDSVF:
    case KR_6830B_CMD_RDAUXA:
    case KR_6830B_CMD_RDAUXB:
    case KR_6830B_CMD_RDAUXC:
    case KR_6830B_CMD_RDAUXD:
        return true;
    default:
        return false;
    }
}

static kr_status_t emu_spi_init(kr_spi_bus_id_t bus, void *user_ctx) {
    kr_adi_emu_t *emu = (kr_adi_emu_t *)user_ctx;
    if ((emu == NULL) || (bus >= KR_SPI_BUS_COUNT)) {
        return KR_ERR_INVALID_ARG;
    }
    memset(&emu->bus_status[bus], 0, sizeof(emu->bus_status[bus]));
    emu->bus_status[bus].state = KR_PERIPH_READY;
    return KR_OK;
}

static kr_status_t emu_spi_abort(kr_spi_bus_id_t bus, void *user_ctx) {
    kr_adi_emu_t *emu = (kr_adi_emu_t *)user_ctx;
    if ((emu == NULL) || (bus >= KR_SPI_BUS_COUNT)) {
        return KR_ERR_INVALID_ARG;
    }
    emu->faults.abort_count++;
    emu->bus_status[bus].busy = false;
    return KR_OK;
}

static kr_status_t emu_spi_status(kr_spi_bus_id_t bus, kr_spi_bus_status_t *st_out, void *user_ctx) {
    kr_adi_emu_t *emu = (kr_adi_emu_t *)user_ctx;
    if ((emu == NULL) || (st_out == NULL) || (bus >= KR_SPI_BUS_COUNT)) {
        return KR_ERR_INVALID_ARG;
    }
    *st_out = emu->bus_status[bus];
    return KR_OK;
}

static kr_status_t emu_spi_xfer(kr_spi_bus_id_t bus, const kr_spi_xfer_t *xfer, void *user_ctx) {
    kr_adi_emu_t *emu = (kr_adi_emu_t *)user_ctx;
    uint32_t now_us = 0UL;
    kr_isospi_dir_t dir;
    uint16_t cmd11;
    uint16_t rx_pec15;
    uint16_t exp_pec15;
    uint8_t d;

    if ((emu == NULL) || (xfer == NULL) || (bus >= KR_SPI_BUS_COUNT)) {
        return KR_ERR_INVALID_ARG;
    }

    emu->faults.total_bus_xfers++;
    (void)kr_platform_hr_time_get_us(&now_us);
    refresh_device_sleep_and_conv(emu, now_us);

    if (emu->faults.spi_extra_delay_us > 0UL) {
        kr_host_advance_time_us(emu->faults.spi_extra_delay_us);
        now_us = (uint32_t)(now_us + emu->faults.spi_extra_delay_us);
    }

    if (emu->faults.force_spi_timeout) {
        emu->bus_status[bus].timeout_occurred = true;
        return KR_ERR_TIMEOUT;
    }
    if (emu->faults.force_dma_error) {
        emu->bus_status[bus].state = KR_PERIPH_FAULT;
        emu->bus_status[bus].err_flags = 0x01UL;
        return KR_ERR_HW_FAULT;
    }

    emu->bus_status[bus].state = KR_PERIPH_READY;
    emu->bus_status[bus].err_flags = 0UL;
    emu->bus_status[bus].timeout_occurred = false;
    emu->bus_status[bus].dma_completed = true;

    /* Handle 1-byte wake pulse cleanly */
    if ((xfer->len == 1U) && (xfer->rx_buf != NULL)) {
        xfer->rx_buf[0] = 0xFFU;
        for (d = 0U; d < emu->dev_count; d++) {
            emu->devs[d].sleeping = false;
            emu->devs[d].last_wake_us = now_us;
        }
        return KR_OK;
    }

    if ((xfer->rx_buf != NULL) && emu->faults.force_all_ff_resp) {
        memset(xfer->rx_buf, 0xFF, xfer->len);
        return KR_OK;
    }
    if ((xfer->rx_buf != NULL) && emu->faults.force_all_zero_resp) {
        memset(xfer->rx_buf, 0x00, xfer->len);
        return KR_OK;
    }

    dir = (bus == emu->port_b_bus) ? KR_ISOSPI_DIR_PORT_B : KR_ISOSPI_DIR_PORT_A;
    if (((dir == KR_ISOSPI_DIR_PORT_A) && emu->faults.port_a_broken) ||
        ((dir == KR_ISOSPI_DIR_PORT_B) && emu->faults.port_b_broken)) {
        if (xfer->rx_buf != NULL) {
            memset(xfer->rx_buf, 0xFF, xfer->len);
        }
        return KR_OK;
    }

    if (xfer->len < KR_ADI_CMD_FRAME_BYTES) {
        return KR_ERR_INVALID_ARG;
    }

    /* Independently validate host CMD0/CMD1 + PEC-15 */
    rx_pec15 = (uint16_t)(((uint16_t)xfer->tx_buf[2] << 8U) | (uint16_t)xfer->tx_buf[3]);
    exp_pec15 = emu_compute_pec15(xfer->tx_buf, 2U);
    if ((rx_pec15 != exp_pec15) || ((xfer->tx_buf[3] & 1U) != 0U)) {
        emu->faults.cmd_rx_bad_pec_count++;
        if (xfer->rx_buf != NULL) {
            memset(xfer->rx_buf, 0xFF, xfer->len);
        }
        return KR_OK;
    }

    cmd11 = (uint16_t)(((uint16_t)(xfer->tx_buf[0] & 0x07U) << 8U) | (uint16_t)xfer->tx_buf[1]);

    if (cmd11 == KR_6830B_CMD_RSTCC) {
        for (d = 0U; d < emu->dev_count; d++) {
            emu->devs[d].ccnt = 0U;
        }
        return KR_OK;
    }
    if (cmd11 == KR_6830B_CMD_SRST) {
        for (d = 0U; d < emu->dev_count; d++) {
            init_single_dev(&emu->devs[d], d, emu->devs[d].variant);
        }
        return KR_OK;
    }
    if (cmd11 == KR_6830B_CMD_SNAP) {
        for (d = 0U; d < emu->dev_count; d++) {
            memcpy(emu->devs[d].cell_snap, emu->devs[d].cell_raw, sizeof(emu->devs[d].cell_raw));
            emu->devs[d].snapped = true;
            bump_ccnt(&emu->devs[d]);
        }
        return KR_OK;
    }
    if (cmd11 == KR_6830B_CMD_UNSNAP) {
        for (d = 0U; d < emu->dev_count; d++) {
            emu->devs[d].snapped = false;
            bump_ccnt(&emu->devs[d]);
        }
        return KR_OK;
    }
    if (cmd11 == KR_6830B_CMD_MUTE) {
        for (d = 0U; d < emu->dev_count; d++) {
            emu->devs[d].muted = true;
            emu->devs[d].cfga[5] |= 0x10U;
            bump_ccnt(&emu->devs[d]);
        }
        return KR_OK;
    }
    if (cmd11 == KR_6830B_CMD_UNMUTE) {
        for (d = 0U; d < emu->dev_count; d++) {
            emu->devs[d].muted = false;
            emu->devs[d].cfga[5] &= (uint8_t)(~0x10U);
            bump_ccnt(&emu->devs[d]);
        }
        return KR_OK;
    }
    if ((cmd11 & 0x0660U) == 0x0260U) {
        /* ADCV variant */
        for (d = 0U; d < emu->dev_count; d++) {
            emu->devs[d].last_adcv_ow = (uint8_t)(cmd11 & 0x03U);
            emu->devs[d].conv_in_progress = true;
            emu->devs[d].conv_done_us = (uint32_t)(now_us + emu->conv_duration_us);
            bump_ccnt(&emu->devs[d]);
        }
        return KR_OK;
    }
    if ((cmd11 & 0x0768U) == 0x0168U) {
        /* ADSV redundant S-ADC conversion */
        for (d = 0U; d < emu->dev_count; d++) {
            emu->devs[d].conv_in_progress = true;
            emu->devs[d].conv_done_us = (uint32_t)(now_us + emu->conv_duration_us);
            bump_ccnt(&emu->devs[d]);
        }
        return KR_OK;
    }
    if ((cmd11 & 0x0600U) == 0x0400U) {
        /* ADAX / ADAX2 auxiliary ADC conversion */
        for (d = 0U; d < emu->dev_count; d++) {
            emu->devs[d].conv_in_progress = true;
            emu->devs[d].conv_done_us = (uint32_t)(now_us + emu->conv_duration_us);
            bump_ccnt(&emu->devs[d]);
        }
        return KR_OK;
    }

    if (is_write_48_cmd(cmd11)) {
        uint8_t wire_idx;
        for (wire_idx = 0U; wire_idx < emu->dev_count; wire_idx++) {
            uint8_t dev_idx = (dir == KR_ISOSPI_DIR_PORT_A)
                                  ? (uint8_t)((emu->dev_count - 1U) - wire_idx)
                                  : wire_idx;
            size_t off = (size_t)KR_ADI_CMD_FRAME_BYTES +
                         ((size_t)wire_idx * (size_t)KR_ADI_DATA_SLOT_BYTES);
            if ((off + KR_ADI_DATA_SLOT_BYTES) > xfer->len) {
                break;
            }
            {
                const uint8_t *slot = &xfer->tx_buf[off];
                uint16_t rx_p10 = (uint16_t)(((uint16_t)(slot[6] & 0x03U) << 8U) | (uint16_t)slot[7]);
                uint16_t exp_p10 = emu_compute_pec10(slot, 6U, false, 0U);
                if (rx_p10 == exp_p10) {
                    if (cmd11 == KR_6830B_CMD_WRCFGA) {
                        memcpy(emu->devs[dev_idx].cfga, slot, KR_ADI_REG_GROUP_BYTES);
                    } else if ((((unsigned int)emu->faults.ignore_wrcfgb_dcc_mask >> dev_idx) & 1U) != 0U) {
                        memcpy(emu->devs[dev_idx].cfgb, slot, 4U);
                    } else {
                        memcpy(emu->devs[dev_idx].cfgb, slot, KR_ADI_REG_GROUP_BYTES);
                    }
                    bump_ccnt(&emu->devs[dev_idx]);
                }
            }
        }
        return KR_OK;
    }

    if (is_read_48_cmd(cmd11) && (xfer->rx_buf != NULL)) {
        uint8_t wire_idx;
        memcpy(xfer->rx_buf, xfer->tx_buf, KR_ADI_CMD_FRAME_BYTES);
        for (wire_idx = 0U; wire_idx < emu->dev_count; wire_idx++) {
            uint8_t dev_idx = (dir == KR_ISOSPI_DIR_PORT_A)
                                  ? wire_idx
                                  : (uint8_t)((emu->dev_count - 1U) - wire_idx);
            size_t off = (size_t)KR_ADI_CMD_FRAME_BYTES +
                         ((size_t)wire_idx * (size_t)KR_ADI_DATA_SLOT_BYTES);
            uint8_t *slot_out;

            if ((off + KR_ADI_DATA_SLOT_BYTES) > xfer->len) {
                break;
            }
            slot_out = &xfer->rx_buf[off];

            /* Check partial chain break or missing/truncated device reachability */
            if (((emu->faults.partial_break_after_idx >= 0) &&
                 ((int8_t)wire_idx > emu->faults.partial_break_after_idx)) ||
                ((((unsigned int)emu->faults.missing_dev_mask >> dev_idx) & 1U) != 0U) ||
                ((((unsigned int)emu->faults.truncated_slot_mask >> dev_idx) & 1U) != 0U)) {
                memset(slot_out, 0xFF, KR_ADI_DATA_SLOT_BYTES);
                continue;
            }

            populate_read_group(emu, dev_idx, cmd11, slot_out);

            {
                uint8_t rep_ccnt = emu->devs[dev_idx].ccnt;
                uint16_t p10;
                if ((((unsigned int)emu->faults.bad_ccnt_mask >> dev_idx) & 1U) != 0U) {
                    rep_ccnt = emu->faults.forced_ccnt;
                }
                p10 = emu_compute_pec10(slot_out, KR_ADI_REG_GROUP_BYTES, true, rep_ccnt);
                if ((((unsigned int)emu->faults.bad_resp_pec_mask >> dev_idx) & 1U) != 0U) {
                    p10 ^= 0x001U;
                    if (!emu->faults.bad_resp_pec_persistent) {
                        emu->faults.bad_resp_pec_mask &= (uint16_t)(~(1U << dev_idx));
                    }
                }
                slot_out[6] = (uint8_t)((((unsigned int)rep_ccnt & 0x3FU) << 2U) | (((unsigned int)p10 >> 8U) & 0x03U));
                slot_out[7] = (uint8_t)((unsigned int)p10 & 0xFFU);
            }
        }
        return KR_OK;
    }

    return KR_OK;
}

void kr_adi_emu_init(kr_adi_emu_t *emu,
                     uint8_t dev_count,
                     const kr_adi_variant_t *variants_opt,
                     kr_spi_bus_id_t port_a_bus,
                     kr_spi_bus_id_t port_b_bus) {
    uint8_t d;

    if (emu == NULL) {
        return;
    }
    memset(emu, 0, sizeof(*emu));
    emu->initialized = true;
    emu->dev_count = (dev_count > KR_ADI_CHAIN_MAX_DEVICES) ? KR_ADI_CHAIN_MAX_DEVICES : dev_count;
    emu->port_a_bus = port_a_bus;
    emu->port_b_bus = port_b_bus;
    emu->conv_duration_us = 1000UL;
    emu->t_sleep_idle_us = 2000000UL;
    emu->faults.partial_break_after_idx = -1;

    for (d = 0U; d < emu->dev_count; d++) {
        kr_adi_variant_t var = (variants_opt != NULL) ? variants_opt[d] : KR_ADI_DEV_ADBMS6830B;
        init_single_dev(&emu->devs[d], d, var);
    }
}

void kr_adi_emu_attach(kr_adi_emu_t *emu) {
    if (emu == NULL) {
        kr_host_set_spi_backend(NULL);
        return;
    }
    {
        kr_host_spi_backend_t be;
        be.on_init = emu_spi_init;
        be.on_xfer = emu_spi_xfer;
        be.on_abort = emu_spi_abort;
        be.on_status = emu_spi_status;
        be.user_ctx = emu;
        kr_host_set_spi_backend(&be);
    }
}

void kr_adi_emu_set_synthetic_pack(kr_adi_emu_t *emu, int32_t base_uv, int32_t step_uv) {
    uint8_t d;
    uint16_t idx = 0U;

    if (emu == NULL) {
        return;
    }
    for (d = 0U; d < emu->dev_count; d++) {
        uint8_t ch;
        for (ch = 0U; ch < KR_6830B_CELL_CHANNELS; ch++) {
            int32_t v_uv = base_uv + ((int32_t)idx * step_uv);
            int32_t raw = (v_uv - INT32_C(1500000)) / INT32_C(150);
            emu->devs[d].cell_raw[ch] = (int16_t)raw;
            emu->devs[d].s_cell_raw[ch] = (int16_t)raw;
            idx++;
        }
    }
}

void kr_adi_emu_set_cell_raw(kr_adi_emu_t *emu, uint8_t dev_idx, uint8_t ch, int16_t raw_val) {
    if ((emu == NULL) || (dev_idx >= emu->dev_count) || (ch >= KR_6830B_CELL_CHANNELS)) {
        return;
    }
    emu->devs[dev_idx].cell_raw[ch] = raw_val;
}

void kr_adi_emu_reset_device(kr_adi_emu_t *emu, uint8_t dev_idx) {
    if ((emu == NULL) || (dev_idx >= emu->dev_count)) {
        return;
    }
    init_single_dev(&emu->devs[dev_idx], dev_idx, emu->devs[dev_idx].variant);
}

void kr_adi_emu_clear_faults(kr_adi_emu_t *emu) {
    if (emu == NULL) {
        return;
    }
    memset(&emu->faults, 0, sizeof(emu->faults));
    emu->faults.partial_break_after_idx = -1;
}
