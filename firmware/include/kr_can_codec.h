// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_can_codec.h
 * @brief Explicit Little-Endian Classical CAN 2.0A Wire Encoders, Sentinels & Read-Only RX Validator.
 */

#ifndef KR_CAN_CODEC_H
#define KR_CAN_CODEC_H

#include "kr_can.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Unambiguous wire sentinel constants matching protocol/krbms_can_spec.json */
#define KR_CAN_INV_U16      (0xFFFFU)
#define KR_CAN_INV_U8       (0xFFU)
#define KR_CAN_INV_I16      ((int16_t)-32768)
#define KR_CAN_INV_I8       ((int8_t)-128)
#define KR_CAN_INV_I32      ((int32_t)INT32_MIN)
#define KR_CAN_INV_U32      (0xFFFFFFFFUL)

/** @brief Read-only RX classification result (no TX/latch-clear/output-auth authority). */
typedef enum {
    KR_CAN_RX_OK_READONLY_IGNORED = 0U,
    KR_CAN_RX_ERR_BAD_DLC = 1U,
    KR_CAN_RX_ERR_UNSUPPORTED_ID = 2U,
    KR_CAN_RX_ERR_UNSUPPORTED_PROTO = 3U,
    KR_CAN_RX_ERR_CRC_MISMATCH = 4U
} kr_can_rx_verdict_t;

/** @brief Compute SAE-J1850 CRC-8 (poly=0x1D, init=0xFF, xor_out=0xFF). */
uint8_t kr_can_crc8_j1850(const uint8_t *data, size_t len);

/* Individual 8-byte Classical CAN 2.0A message encoders */
kr_status_t kr_can_encode_heartbeat(uint32_t now_ms, uint8_t alive_cnt, bool restarted,
                                    const kr_can_service_inputs_t *in, kr_can_frame_t *out);
kr_status_t kr_can_encode_safety_faults(uint32_t now_ms, const kr_safety_snapshot_t *safety,
                                        kr_can_frame_t *out);
kr_status_t kr_can_encode_pack_electrical(uint32_t now_ms, const kr_pack_snapshot_t *pack,
                                          kr_can_frame_t *out);
kr_status_t kr_can_encode_cell_stats(uint32_t now_ms, const kr_cell_v_snapshot_t *cell_v,
                                     kr_can_frame_t *out);
kr_status_t kr_can_encode_temp_stats(uint32_t now_ms, const kr_temp_snapshot_t *temp,
                                     kr_can_frame_t *out);
kr_status_t kr_can_encode_estimation(uint32_t now_ms, const kr_est_snapshot_t *est,
                                     kr_can_frame_t *out);
kr_status_t kr_can_encode_current_limits(uint32_t now_ms, const kr_est_snapshot_t *est,
                                         kr_can_frame_t *out);
kr_status_t kr_can_encode_bms_shutdown_state(uint32_t now_ms, uint8_t alive_cnt,
                                             const kr_can_service_inputs_t *in,
                                             const kr_can_diag_t *diag,
                                             kr_can_frame_t *out);
kr_status_t kr_can_encode_balancing_status(uint32_t now_ms, const kr_bal_snapshot_t *bal,
                                           kr_can_frame_t *out);
kr_status_t kr_can_encode_external_status(uint32_t now_ms, uint8_t unavail_reason,
                                          kr_can_frame_t *out);
kr_status_t kr_can_encode_energy_charge(uint32_t now_ms, const kr_pack_snapshot_t *pack,
                                        kr_can_frame_t *out);
kr_status_t kr_can_encode_system_health(uint32_t now_ms, const kr_can_service_inputs_t *in,
                                        const kr_can_diag_t *diag, kr_can_frame_t *out);
kr_status_t kr_can_encode_seg_telemetry(uint32_t now_ms, uint8_t seg_idx,
                                        const kr_cell_v_snapshot_t *cell_v,
                                        const kr_temp_snapshot_t *temp,
                                        kr_can_frame_t *out);
kr_status_t kr_can_encode_cell_bulk_meta(uint32_t now_ms, uint8_t sweep_gen,
                                         const kr_cell_v_snapshot_t *cell_v,
                                         kr_can_frame_t *out);
kr_status_t kr_can_encode_cell_bulk_data(uint32_t now_ms, uint8_t sweep_gen, uint8_t mux_idx,
                                         const kr_cell_v_snapshot_t *cell_v,
                                         kr_can_frame_t *out);
kr_status_t kr_can_encode_bal_mask_data(uint32_t now_ms, uint8_t gen_nib, uint8_t mux_idx,
                                        const kr_bal_snapshot_t *bal, kr_can_frame_t *out);
kr_status_t kr_can_encode_temp_bulk_meta(uint32_t now_ms, uint8_t sweep_gen,
                                         const kr_temp_snapshot_t *temp,
                                         kr_can_frame_t *out);
kr_status_t kr_can_encode_temp_bulk_data(uint32_t now_ms, uint8_t sweep_gen, uint8_t mux_idx,
                                         const kr_temp_snapshot_t *temp,
                                         kr_can_frame_t *out);
kr_status_t kr_can_encode_fault_event(uint32_t now_ms, const kr_fault_event_t *evt,
                                      uint8_t seq_lsb, kr_can_frame_t *out);
kr_status_t kr_can_encode_build_identity(uint32_t now_ms, const kr_can_service_inputs_t *in,
                                         kr_can_frame_t *out);

/** @brief Validate incoming RX CAN frame strictly in read-only mode (no state mutation). */
kr_can_rx_verdict_t kr_can_validate_rx_frame(const kr_can_frame_t *frame);

#ifdef __cplusplus
}
#endif

#endif /* KR_CAN_CODEC_H */
