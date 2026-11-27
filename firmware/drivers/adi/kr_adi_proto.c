// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_adi_proto.c
 * @brief Clean-room ADI device capability lookup, PEC-15, PEC-10, CCNT, and chain framing.
 */

#include "kr_adi_proto.h"

#include <string.h>

#define KR_ADI_PEC_SEED      (0x0010U)
#define KR_ADI_PEC15_POLY    (0x4599U)
#define KR_ADI_PEC15_MASK    (0x7FFFU)
#define KR_ADI_PEC10_POLY    (0x008FU)
#define KR_ADI_PEC10_MASK    (0x03FFU)

kr_status_t kr_adi_get_device_caps(kr_adi_variant_t variant, kr_adi_dev_caps_t *caps_out) {
    if (caps_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }

    memset(caps_out, 0, sizeof(*caps_out));
    caps_out->variant = variant;

    switch (variant) {
    case KR_ADI_DEV_ADBMS6830B:
        caps_out->evidence = KR_ADI_EV_VERIFIED;
        caps_out->max_cell_channels = 16U;
        caps_out->max_aux_channels = 12U;
        caps_out->sid_expected_code = 0x03U;
        caps_out->sid_code_verified = true;
        caps_out->supports_pec15_pec10 = true;
        caps_out->supports_ccnt = true;
        caps_out->supports_reversible_isospi = true;
        caps_out->production_supported = true;
        caps_out->raw_only_preliminary = false;
        return KR_OK;

    case KR_ADI_DEV_ADBMS2950B_CANDIDATE:
        caps_out->evidence = KR_ADI_EV_PRELIMINARY;
        caps_out->max_cell_channels = 0U;
        caps_out->max_aux_channels = 6U;
        caps_out->sid_expected_code = 0U;
        caps_out->sid_code_verified = false;
        caps_out->supports_pec15_pec10 = true;
        caps_out->supports_ccnt = true;
        caps_out->supports_reversible_isospi = true;
        caps_out->production_supported = false;
        caps_out->raw_only_preliminary = true;
        return KR_OK;

    case KR_ADI_DEV_ADBMS2950_UNRESOLVED:
        caps_out->evidence = KR_ADI_EV_UNRESOLVED;
        caps_out->supports_pec15_pec10 = false;
        caps_out->production_supported = false;
        return KR_OK;

    case KR_ADI_DEV_ADBMS6822:
        caps_out->evidence = KR_ADI_EV_PRELIMINARY;
        caps_out->supports_reversible_isospi = true;
        caps_out->production_supported = false;
        caps_out->raw_only_preliminary = true;
        return KR_OK;

    case KR_ADI_DEV_ADBMS6821_UNSUPPORTED:
        caps_out->evidence = KR_ADI_EV_UNSUPPORTED;
        caps_out->supports_reversible_isospi = false;
        caps_out->production_supported = false;
        return KR_OK;

    case KR_ADI_DEV_NONE:
    default:
        return KR_ERR_INVALID_ARG;
    }
}

uint16_t kr_adi_pec15(const uint8_t *data, size_t len) {
    uint16_t rem = KR_ADI_PEC_SEED;
    size_t i;

    if ((data == NULL) || (len == 0U)) {
        return 0U;
    }

    for (i = 0U; i < len; i++) {
        uint8_t byte_val = data[i];
        uint8_t bit_idx;
        for (bit_idx = 0U; bit_idx < 8U; bit_idx++) {
            uint16_t in_bit = (uint16_t)(((unsigned int)byte_val >> (7U - bit_idx)) & 1U);
            uint16_t msb = (uint16_t)(((unsigned int)rem >> 14U) & 1U);
            rem = (uint16_t)(((unsigned int)rem << 1U) & KR_ADI_PEC15_MASK);
            if ((in_bit ^ msb) != 0U) {
                rem ^= KR_ADI_PEC15_POLY;
            }
        }
    }

    return (uint16_t)(((unsigned int)rem & KR_ADI_PEC15_MASK) << 1U);
}

uint16_t kr_adi_pec10(const uint8_t *data, size_t len, bool is_read, uint8_t ccnt) {
    uint16_t rem = KR_ADI_PEC_SEED;
    uint8_t ccnt_eff = is_read ? (uint8_t)(ccnt & KR_ADI_CCNT_MAX) : 0U;
    size_t i;
    uint8_t bit_idx;

    if ((data == NULL) || (len == 0U)) {
        return 0U;
    }

    for (i = 0U; i < len; i++) {
        uint8_t byte_val = data[i];
        for (bit_idx = 0U; bit_idx < 8U; bit_idx++) {
            uint16_t in_bit = (uint16_t)(((unsigned int)byte_val >> (7U - bit_idx)) & 1U);
            uint16_t msb = (uint16_t)(((unsigned int)rem >> 9U) & 1U);
            rem = (uint16_t)(((unsigned int)rem << 1U) & KR_ADI_PEC10_MASK);
            if ((in_bit ^ msb) != 0U) {
                rem ^= KR_ADI_PEC10_POLY;
            }
        }
    }

    /* Final 6 bits: CCNT[5:0] on read responses, 0b000000 on write packets */
    for (bit_idx = 0U; bit_idx < 6U; bit_idx++) {
        uint16_t in_bit = (uint16_t)(((unsigned int)ccnt_eff >> (5U - bit_idx)) & 1U);
        uint16_t msb = (uint16_t)(((unsigned int)rem >> 9U) & 1U);
        rem = (uint16_t)(((unsigned int)rem << 1U) & KR_ADI_PEC10_MASK);
        if ((in_bit ^ msb) != 0U) {
            rem ^= KR_ADI_PEC10_POLY;
        }
    }

    return (uint16_t)((unsigned int)rem & KR_ADI_PEC10_MASK);
}

kr_status_t kr_adi_encode_cmd(uint16_t cmd11, uint8_t out_frame[KR_ADI_CMD_FRAME_BYTES]) {
    uint16_t pec;

    if ((out_frame == NULL) || (cmd11 > KR_ADI_CMD_CODE_MAX)) {
        return KR_ERR_INVALID_ARG;
    }

    out_frame[0] = (uint8_t)(((unsigned int)cmd11 >> 8U) & 0x07U);
    out_frame[1] = (uint8_t)((unsigned int)cmd11 & 0xFFU);
    pec = kr_adi_pec15(out_frame, 2U);
    out_frame[2] = (uint8_t)(((unsigned int)pec >> 8U) & 0xFFU);
    out_frame[3] = (uint8_t)((unsigned int)pec & 0xFEU);
    return KR_OK;
}

kr_status_t kr_adi_verify_cmd_frame(const uint8_t frame[KR_ADI_CMD_FRAME_BYTES], uint16_t *cmd11_out) {
    uint16_t expected_pec;
    uint16_t rx_pec;

    if (frame == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (((frame[0] & 0xF8U) != 0U) || ((frame[3] & 0x01U) != 0U)) {
        return KR_ERR_COMM_PEC;
    }

    expected_pec = kr_adi_pec15(frame, 2U);
    rx_pec = (uint16_t)(((uint16_t)frame[2] << 8U) | (uint16_t)frame[3]);
    if (expected_pec != rx_pec) {
        return KR_ERR_COMM_PEC;
    }

    if (cmd11_out != NULL) {
        *cmd11_out = (uint16_t)(((uint16_t)(frame[0] & 0x07U) << 8U) | (uint16_t)frame[1]);
    }
    return KR_OK;
}

kr_status_t kr_adi_encode_write_slot(const uint8_t reg_data[KR_ADI_REG_GROUP_BYTES],
                                     uint8_t out_slot[KR_ADI_DATA_SLOT_BYTES]) {
    uint16_t pec;

    if ((reg_data == NULL) || (out_slot == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    memcpy(out_slot, reg_data, KR_ADI_REG_GROUP_BYTES);
    pec = kr_adi_pec10(reg_data, KR_ADI_REG_GROUP_BYTES, false, 0U);
    out_slot[6] = (uint8_t)(((unsigned int)pec >> 8U) & 0x03U);
    out_slot[7] = (uint8_t)((unsigned int)pec & 0xFFU);
    return KR_OK;
}

kr_status_t kr_adi_decode_read_slot(const uint8_t slot[KR_ADI_DATA_SLOT_BYTES],
                                    uint8_t reg_data_out[KR_ADI_REG_GROUP_BYTES],
                                    uint8_t *ccnt_out) {
    uint8_t ccnt;
    uint16_t rx_pec;
    uint16_t expected_pec;

    if ((slot == NULL) || (reg_data_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    ccnt = (uint8_t)(((unsigned int)slot[6] >> 2U) & KR_ADI_CCNT_MAX);
    rx_pec = (uint16_t)(((uint16_t)(slot[6] & 0x03U) << 8U) | (uint16_t)slot[7]);
    expected_pec = kr_adi_pec10(slot, KR_ADI_REG_GROUP_BYTES, true, ccnt);
    if (expected_pec != rx_pec) {
        return KR_ERR_COMM_PEC;
    }

    memcpy(reg_data_out, slot, KR_ADI_REG_GROUP_BYTES);
    if (ccnt_out != NULL) {
        *ccnt_out = ccnt;
    }
    return KR_OK;
}

uint8_t kr_adi_ccnt_next(uint8_t current_ccnt) {
    uint8_t cur = (uint8_t)(current_ccnt & KR_ADI_CCNT_MAX);
    if (cur >= KR_ADI_CCNT_MAX) {
        return 1U;
    }
    return (uint8_t)(cur + 1U);
}

kr_status_t kr_adi_ccnt_verify(uint8_t expected_ccnt,
                               uint8_t actual_ccnt,
                               bool *reset_detected_out) {
    uint8_t exp = (uint8_t)(expected_ccnt & KR_ADI_CCNT_MAX);
    uint8_t act = (uint8_t)(actual_ccnt & KR_ADI_CCNT_MAX);

    if (reset_detected_out != NULL) {
        *reset_detected_out = ((act == 0U) && (exp != 0U));
    }
    if (act != exp) {
        return KR_ERR_COMM_CCNT;
    }
    return KR_OK;
}

kr_status_t kr_adi_build_chain_write_frame(uint16_t cmd11,
                                           const uint8_t *dev_regs_logical,
                                           uint8_t dev_count,
                                           kr_isospi_dir_t dir,
                                           uint8_t *tx_buf,
                                           size_t tx_buf_size,
                                           size_t *tx_len_out) {
    size_t req_len;
    uint8_t wire_idx;
    kr_status_t st;

    if ((dev_regs_logical == NULL) || (tx_buf == NULL) ||
        (dev_count == 0U) || (dev_count > KR_ADI_CHAIN_MAX_DEVICES) ||
        ((dir != KR_ISOSPI_DIR_PORT_A) && (dir != KR_ISOSPI_DIR_PORT_B))) {
        return KR_ERR_INVALID_ARG;
    }

    req_len = (size_t)KR_ADI_CMD_FRAME_BYTES +
              ((size_t)dev_count * (size_t)KR_ADI_DATA_SLOT_BYTES);
    if (tx_buf_size < req_len) {
        return KR_ERR_INVALID_ARG;
    }

    st = kr_adi_encode_cmd(cmd11, tx_buf);
    if (st != KR_OK) {
        return st;
    }

    /* Farthest device from the active isoSPI port is transmitted first on the wire */
    for (wire_idx = 0U; wire_idx < dev_count; wire_idx++) {
        uint8_t logical_idx = (dir == KR_ISOSPI_DIR_PORT_A)
                                  ? (uint8_t)((dev_count - 1U) - wire_idx)
                                  : wire_idx;
        const uint8_t *reg_ptr = &dev_regs_logical[(size_t)logical_idx * KR_ADI_REG_GROUP_BYTES];
        uint8_t *slot_ptr = &tx_buf[KR_ADI_CMD_FRAME_BYTES +
                                    ((size_t)wire_idx * KR_ADI_DATA_SLOT_BYTES)];
        st = kr_adi_encode_write_slot(reg_ptr, slot_ptr);
        if (st != KR_OK) {
            return st;
        }
    }

    if (tx_len_out != NULL) {
        *tx_len_out = req_len;
    }
    return KR_OK;
}

kr_status_t kr_adi_parse_chain_read_frame(const uint8_t *rx_buf,
                                          size_t rx_len,
                                          uint8_t dev_count,
                                          kr_isospi_dir_t dir,
                                          uint8_t *dev_regs_logical_out,
                                          uint8_t *dev_ccnt_out,
                                          bool *dev_pec_ok_out) {
    size_t req_len;
    uint8_t wire_idx;
    bool all_ok = true;

    if ((rx_buf == NULL) || (dev_regs_logical_out == NULL) ||
        (dev_count == 0U) || (dev_count > KR_ADI_CHAIN_MAX_DEVICES) ||
        ((dir != KR_ISOSPI_DIR_PORT_A) && (dir != KR_ISOSPI_DIR_PORT_B))) {
        return KR_ERR_INVALID_ARG;
    }

    req_len = (size_t)KR_ADI_CMD_FRAME_BYTES +
              ((size_t)dev_count * (size_t)KR_ADI_DATA_SLOT_BYTES);
    if (rx_len < req_len) {
        return KR_ERR_INVALID_ARG;
    }

    /* Closest device to the active isoSPI port arrives first on the wire */
    for (wire_idx = 0U; wire_idx < dev_count; wire_idx++) {
        uint8_t logical_idx = (dir == KR_ISOSPI_DIR_PORT_A)
                                  ? wire_idx
                                  : (uint8_t)((dev_count - 1U) - wire_idx);
        const uint8_t *slot_ptr = &rx_buf[KR_ADI_CMD_FRAME_BYTES +
                                          ((size_t)wire_idx * KR_ADI_DATA_SLOT_BYTES)];
        uint8_t *reg_out = &dev_regs_logical_out[(size_t)logical_idx * KR_ADI_REG_GROUP_BYTES];
        uint8_t ccnt_val = 0U;
        kr_status_t st = kr_adi_decode_read_slot(slot_ptr, reg_out, &ccnt_val);

        if (dev_ccnt_out != NULL) {
            dev_ccnt_out[logical_idx] = ccnt_val;
        }
        if (st != KR_OK) {
            all_ok = false;
            if (dev_pec_ok_out != NULL) {
                dev_pec_ok_out[logical_idx] = false;
            }
        } else if (dev_pec_ok_out != NULL) {
            dev_pec_ok_out[logical_idx] = true;
        }
    }

    return all_ok ? KR_OK : KR_ERR_COMM_PEC;
}
