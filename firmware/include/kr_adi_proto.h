// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_adi_proto.h
 * @brief Clean-room ADI SPI/isoSPI protocol engine (PEC-15, PEC-10, CCNT, frame serialization).
 *
 * Strictly clean-room C11 implementation derived from published protocol specifications:
 *  - PEC-15: 15-bit CRC over 16 command bits (`seed=0x0010`, `poly=0x4599`, MSB-first, LSB=0).
 *  - PEC-10: 10-bit CRC over register payload + 6 command-counter bits (`seed=0x0010`, `poly=0x08F`).
 *  - CCNT:   6-bit counter (0 = reset/sleep/RSTCC/SRST; normal increment 1..63 wrapping 63 -> 1).
 *  - Zero compiler-dependent packed structs or C bitfields on wire payloads.
 */

#ifndef KR_ADI_PROTO_H
#define KR_ADI_PROTO_H

#include "kr_adi_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KR_ADI_CMD_CODE_MAX        (0x07FFU)
#define KR_ADI_CMD_FRAME_BYTES     (4U)
#define KR_ADI_REG_GROUP_BYTES     (6U)
#define KR_ADI_DATA_SLOT_BYTES     (8U)  /**< 6 data bytes + 2 CCNT/PEC-10 bytes. */
#define KR_ADI_CHAIN_MAX_DEVICES   (12U) /**< 4 + 12*8 = 100 B <= KR_SPI_MAX_XFER_BYTES (128 B). */
#define KR_ADI_CCNT_MAX            (63U)

/**
 * @brief Compute ADI 15-bit Command PEC formatted into the 16-bit wire word (`PEC15[14:0] << 1`).
 */
uint16_t kr_adi_pec15(const uint8_t *data, size_t len);

/**
 * @brief Compute ADI 10-bit Data PEC (`seed=0x0010`, `poly=0x08F`, `54` bits for 6-byte group).
 * @param data Pointer to register payload bytes.
 * @param len Byte count (typically 6).
 * @param is_read True on read responses (includes `ccnt[5:0]`); false on writes (6 zero bits).
 * @param ccnt 6-bit command counter value when `is_read` is true.
 * @return 10-bit PEC value in bits `[9:0]`.
 */
uint16_t kr_adi_pec10(const uint8_t *data, size_t len, bool is_read, uint8_t ccnt);

/**
 * @brief Encode an 11-bit command word + PEC-15 into a 4-byte wire header.
 */
kr_status_t kr_adi_encode_cmd(uint16_t cmd11, uint8_t out_frame[KR_ADI_CMD_FRAME_BYTES]);

/**
 * @brief Verify a 4-byte command frame header (PEC-15 and wire LSB == 0).
 */
kr_status_t kr_adi_verify_cmd_frame(const uint8_t frame[KR_ADI_CMD_FRAME_BYTES], uint16_t *cmd11_out);

/**
 * @brief Encode one 6-byte register payload + write PEC-10 into an 8-byte write slot (reserved CCNT bits = 0).
 */
kr_status_t kr_adi_encode_write_slot(const uint8_t reg_data[KR_ADI_REG_GROUP_BYTES],
                                     uint8_t out_slot[KR_ADI_DATA_SLOT_BYTES]);

/**
 * @brief Decode and verify one 8-byte read slot (`6 B` data + 6-bit `CCNT` + `PEC-10`).
 * @return KR_OK on valid PEC-10; KR_ERR_COMM_PEC on corruption (does not write `reg_data_out`).
 */
kr_status_t kr_adi_decode_read_slot(const uint8_t slot[KR_ADI_DATA_SLOT_BYTES],
                                    uint8_t reg_data_out[KR_ADI_REG_GROUP_BYTES],
                                    uint8_t *ccnt_out);

/**
 * @brief Compute next expected 6-bit CCNT after an incrementing command (`0->1`, `63->1`, never `0`).
 */
uint8_t kr_adi_ccnt_next(uint8_t current_ccnt);

/**
 * @brief Validate received `actual_ccnt` against `expected_ccnt` and detect unexpected reset (`0`).
 */
kr_status_t kr_adi_ccnt_verify(uint8_t expected_ccnt,
                               uint8_t actual_ccnt,
                               bool *reset_detected_out);

/**
 * @brief Build a complete daisy-chain write frame (`4 B` cmd + `N * 8 B` slots).
 *
 * Daisy-chain write wire rule: farthest device from the active isoSPI port is clocked first
 * and closest device is clocked last (`PORT_A`: `N-1 .. 0`, `PORT_B`: `0 .. N-1`).
 */
kr_status_t kr_adi_build_chain_write_frame(uint16_t cmd11,
                                           const uint8_t *dev_regs_logical,
                                           uint8_t dev_count,
                                           kr_isospi_dir_t dir,
                                           uint8_t *tx_buf,
                                           size_t tx_buf_size,
                                           size_t *tx_len_out);

/**
 * @brief Parse and verify a complete daisy-chain read response buffer (`4 B` cmd echo + `N * 8 B`).
 *
 * Daisy-chain read wire rule: closest device to the active isoSPI port arrives first and
 * farthest arrives last (`PORT_A`: `0 .. N-1`, `PORT_B`: `N-1 .. 0`).
 * Per-device PEC status is always recorded in `dev_pec_ok_out` (when non-NULL) before returning
 * `KR_ERR_COMM_PEC` if any device failed verification.
 */
kr_status_t kr_adi_parse_chain_read_frame(const uint8_t *rx_buf,
                                          size_t rx_len,
                                          uint8_t dev_count,
                                          kr_isospi_dir_t dir,
                                          uint8_t *dev_regs_logical_out,
                                          uint8_t *dev_ccnt_out,
                                          bool *dev_pec_ok_out);

/** @brief Decode unsigned 16-bit little-endian integer explicitly from wire bytes. */
static inline uint16_t kr_adi_unpack_u16_le(const uint8_t *bytes) {
    return (uint16_t)(((uint16_t)bytes[1] << 8U) | (uint16_t)bytes[0]);
}

/** @brief Decode signed 16-bit two's-complement integer explicitly from little-endian wire bytes. */
static inline int16_t kr_adi_unpack_i16_le(const uint8_t *bytes) {
    uint16_t u = kr_adi_unpack_u16_le(bytes);
    return (int16_t)u;
}

/** @brief Encode unsigned 16-bit integer into explicit little-endian wire bytes. */
static inline void kr_adi_pack_u16_le(uint16_t val, uint8_t *bytes_out) {
    bytes_out[0] = (uint8_t)((unsigned int)val & 0xFFU);
    bytes_out[1] = (uint8_t)(((unsigned int)val >> 8U) & 0xFFU);
}

#ifdef __cplusplus
}
#endif

#endif /* KR_ADI_PROTO_H */
