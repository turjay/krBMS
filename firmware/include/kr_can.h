// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_can.h
 * @brief Classical CAN 2.0A Only Communication Interface Contracts.
 *
 * Exclusively Classical CAN 2.0A (`500 kbit/s`, `11-bit` standard IDs, `dlc <= 8U`).
 * CAN FD frames and Bit Rate Switching are prohibited.
 * Raw C structs are NEVER directly aliased onto CAN wire buffers.
 */

#ifndef KR_CAN_H
#define KR_CAN_H

#include "kr_bms_sm.h"
#include "kr_can_ids.h"
#include "kr_cfg.h"
#include "kr_data_mgr.h"
#include "kr_fault_event.h"
#include "kr_platform.h"
#include "kr_safety.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KR_CAN_STD_ID_MAX        (0x7FFU)
#define KR_CAN_MAX_DLC           (8U)
#define KR_CAN_CELL_SWEEP_FRAMES (44U)  /**< ceil(130 / 3) Classical CAN muxed frames. */
#define KR_CAN_TEMP_SWEEP_MAX    (54U)  /**< ceil(160 / 3) Classical CAN muxed frames. */
#define KR_CAN_BAL_MASK_FRAMES   (6U)   /**< 3 req + 3 obs muxed frames (48 bits/frame). */

/** @brief Hardware-independent Classical CAN 2.0A frame descriptor. */
typedef struct {
    uint16_t std_id;                   /**< 11-bit standard identifier (0x000 .. 0x7FF). */
    uint8_t dlc;                       /**< Payload length 0 .. 8 bytes (CAN FD disallowed). */
    uint8_t data[KR_CAN_MAX_DLC];
    uint32_t timestamp_ms;
} kr_can_frame_t;

/** @brief CAN bus-off, error state & SW priority queue diagnostic counters. */
typedef struct {
    bool initialized;
    bool hw_ready;
    bool bus_off_active;
    bool err_passive_active;
    bool err_warning_active;
    bool recovery_failed;
    bool charger_rx_fresh;
    uint32_t tx_ok_count;
    uint32_t tx_fail_count;
    uint32_t rx_ok_count;
    uint32_t rx_rejected_count;
    uint32_t tx_ring_overflow_count;
    uint32_t tx_bulk_overflow_count;
    uint32_t rx_ring_overflow_count;
    uint32_t hp_queue_hwm;
    uint32_t bulk_queue_hwm;
    uint32_t rx_queue_hwm;
    uint32_t fault_evt_dropped_count;
    uint32_t bus_off_recovery_count;
    uint32_t bus_off_recovery_attempts;
    uint32_t rx_crc_or_alive_err_count;
    uint8_t can_tec;
    uint8_t can_rec;
    uint8_t heartbeat_alive_cnt;
    uint8_t cell_sweep_gen;
    uint8_t temp_sweep_gen;
} kr_can_diag_t;

/** @brief Extended runtime context inputs for periodic telemetry frames. */
typedef struct {
    const kr_cfg_bundle_t *sys_cfg;
    const kr_safety_snapshot_t *safety;
    const kr_pack_snapshot_t *pack;
    const kr_cell_v_snapshot_t *cell_v;
    const kr_temp_snapshot_t *temp;
    const kr_est_snapshot_t *est;
    const kr_bal_snapshot_t *bal;
    uint8_t fw_major;
    uint8_t fw_minor;
    uint8_t fw_patch;
    uint8_t afe_valid_cnt;
    uint8_t reset_cause;
    uint8_t first_crit_fault_id;
    uint8_t crit_event_cnt;
    bool sdc_sw_latch;
    bool ext_latch_active;
    bool port_a_ok;
    bool port_b_ok;
    bool redundant_ring_intact;
    bool is_sim_mode;
    bool is_target_hw;
} kr_can_service_inputs_t;

/** @brief Initialize Classical CAN service (verifies Classical CAN 2.0A invariant config invariants & clears queues). */
kr_status_t kr_can_init(const kr_can_cfg_t *can_cfg);

/** @brief Query bounded CAN diagnostics cleanly. */
kr_status_t kr_can_get_diag(kr_can_diag_t *diag_out);

/** @brief Enqueue one fault transition event into token-bucket rate-limited `0x600` queue. */
kr_status_t kr_can_submit_fault_event(const kr_fault_event_t *evt);

/** @brief Enqueue an externally received raw frame into bounded RX ring buffer (read-only check). */
kr_status_t kr_can_submit_rx_frame(const kr_can_frame_t *frame);

/** @brief Trigger bounded manual/periodic bus-off recovery attempt (never fabricates HW success). */
kr_status_t kr_can_trigger_recovery(uint32_t now_ms);

/** @brief Full periodic CAN service step (scheduling, priority TX, RX drain, error supervision). */
kr_status_t kr_can_service_run(uint32_t now_ms,
                               const kr_can_service_inputs_t *in,
                               kr_can_diag_t *diag_out);

/**
 * @brief Encode one coherent 8-byte multiplexed cell-voltage frame tagged with snapshot generation.
 * @param snap Atomic private copy of cell-voltage snapshot (KR_DOM_CELL_V).
 * @param mux_idx Frame index `0 .. KR_CAN_CELL_SWEEP_FRAMES - 1` (`0 .. 43`).
 * @param frame_out Explicitly serialized little-endian 8-byte Classical CAN frame.
 */
kr_status_t kr_can_encode_cell_mux_frame(const kr_cell_v_snapshot_t *snap,
                                         uint8_t mux_idx,
                                         kr_can_frame_t *frame_out);

/** @brief compatibility wrapper forwarding cleanly to `kr_can_service_run()`. */
kr_status_t kr_can_service_step(uint32_t now_ms,
                                const kr_safety_snapshot_t *safety,
                                const kr_pack_snapshot_t *pack,
                                const kr_cell_v_snapshot_t *cell_v,
                                const kr_temp_snapshot_t *temp,
                                const kr_est_snapshot_t *est,
                                const kr_bal_snapshot_t *bal,
                                kr_can_diag_t *diag_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_CAN_H */
