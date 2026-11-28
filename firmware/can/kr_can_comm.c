// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_can_comm.c
 * @brief Priority-scheduled Classical CAN 2.0A service, sweep coherence & error supervision.
 */

#include "kr_can.h"
#include "kr_can_codec.h"
#include "kr_can_queue.h"
#include "kr_timebase.h"

#include <string.h>

#define KR_CAN_BULK_FRAMES_PER_TICK (2U)
#define KR_CAN_MAX_RECOVERY_TRIES   (5U)
#define KR_CAN_RECOVERY_COOLDOWN_MS (500UL)
#define KR_CAN_EVT_RING_CAP         (8U)
#define KR_CAN_EVT_TOKENS_MAX       (8U)
#define KR_CAN_EVT_REFILL_MS        (200UL)

static struct {
    bool initialized;
    kr_can_cfg_t cfg;
    kr_can_queues_t queues;
    kr_can_diag_t diag;
    kr_can_frame_t scratch_frame;

    uint32_t next_fast_ms;
    uint32_t next_stats50_ms;
    uint32_t next_med100_ms;
    uint32_t next_stat200_ms;
    uint32_t next_energy500_ms;
    uint32_t next_cell_sweep_ms;
    uint32_t next_temp_sweep_ms;
    uint32_t next_bal_mask_ms;
    uint32_t next_build_ms;
    uint8_t restart_hb_left;

    /* Coherent snapshot sweep caches (copied once per sweep, never mixed mid-sweep) */
    bool cell_sweep_active;
    uint8_t cell_mux_cursor;
    kr_cell_v_snapshot_t cached_cell_v;

    bool temp_sweep_active;
    uint8_t temp_mux_cursor;
    uint8_t temp_sweep_frames;
    kr_temp_snapshot_t cached_temp;

    bool bal_mask_active;
    uint8_t bal_mux_cursor;
    kr_bal_snapshot_t cached_bal;

    /* Token-bucket bounded fault event queue */
    kr_fault_event_t evt_ring[KR_CAN_EVT_RING_CAP];
    uint8_t evt_head;
    uint8_t evt_tail;
    uint8_t evt_count;
    uint8_t evt_seq;
    uint8_t evt_tokens;
    uint32_t last_token_refill_ms;

    /* Last fault mask for transition-triggered 0x101 */
    uint32_t last_active_flt_lo;
    uint32_t last_latched_flt_lo;
    uint32_t last_recovery_attempt_ms;
} g_can;

static void try_enqueue_hp(const kr_can_frame_t *f) {
    if (kr_can_queue_push_hp(&g_can.queues, f) != KR_OK) {
        g_can.diag.tx_ring_overflow_count = g_can.queues.hp_tx.overflow_count;
    }
    g_can.diag.hp_queue_hwm = g_can.queues.hp_tx.high_water_mark;
}

static void try_enqueue_bulk(const kr_can_frame_t *f) {
    if (kr_can_queue_push_bulk(&g_can.queues, f) != KR_OK) {
        g_can.diag.tx_bulk_overflow_count = g_can.queues.bulk_tx.overflow_count;
    }
    g_can.diag.bulk_queue_hwm = g_can.queues.bulk_tx.high_water_mark;
}

kr_status_t kr_can_init(const kr_can_cfg_t *can_cfg) {
    kr_status_t hw_st;
    if (can_cfg == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if ((can_cfg->bitrate_bps != KR_CAN_BITRATE_BPS) ||
        !can_cfg->classical_can_only ||
        can_cfg->fd_frames_enabled ||
        can_cfg->brs_enabled ||
        (can_cfg->protocol_version != KR_CAN_PROTO_MAJOR) ||
        (kr_time_validate_interval_ms(can_cfg->critical_tx_period_ms) != KR_OK) ||
        (can_cfg->critical_tx_period_ms == 0U)) {
        return KR_ERR_INVALID_CFG;
    }

    memset(&g_can, 0, sizeof(g_can));
    g_can.cfg = *can_cfg;
    (void)kr_can_queues_init(&g_can.queues);
    g_can.evt_tokens = KR_CAN_EVT_TOKENS_MAX;
    g_can.restart_hb_left = 5U;

    hw_st = kr_platform_can_init(can_cfg->bitrate_bps);
    g_can.diag.initialized = true;
    g_can.diag.hw_ready = (hw_st == KR_OK);
    g_can.initialized = true;
    return KR_OK;
}

kr_status_t kr_can_get_diag(kr_can_diag_t *diag_out) {
    uint32_t cs;
    if (diag_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_can.initialized) {
        memset(diag_out, 0, sizeof(*diag_out));
        return KR_ERR_NOT_INITIALIZED;
    }
    cs = kr_platform_enter_critical();
    *diag_out = g_can.diag;
    kr_platform_exit_critical(cs);
    return KR_OK;
}

kr_status_t kr_can_submit_fault_event(const kr_fault_event_t *evt) {
    uint32_t cs;
    if (evt == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_can.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    cs = kr_platform_enter_critical();
    if (g_can.evt_count >= KR_CAN_EVT_RING_CAP) {
        if (g_can.diag.fault_evt_dropped_count < UINT32_MAX) {
            g_can.diag.fault_evt_dropped_count++;
        }
        kr_platform_exit_critical(cs);
        return KR_ERR_QUEUE_FULL;
    }
    g_can.evt_ring[g_can.evt_tail] = *evt;
    g_can.evt_tail = (uint8_t)((g_can.evt_tail + 1U) % KR_CAN_EVT_RING_CAP);
    g_can.evt_count++;
    kr_platform_exit_critical(cs);
    return KR_OK;
}

kr_status_t kr_can_submit_rx_frame(const kr_can_frame_t *frame) {
    kr_status_t st;
    if (frame == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_can.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    st = kr_can_queue_push_rx(&g_can.queues, frame);
    g_can.diag.rx_ring_overflow_count = g_can.queues.rx.overflow_count;
    g_can.diag.rx_queue_hwm = g_can.queues.rx.high_water_mark;
    return st;
}

kr_status_t kr_can_trigger_recovery(uint32_t now_ms) {
    kr_status_t st;
    kr_can_bus_status_t bst;
    if (!g_can.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (g_can.diag.bus_off_recovery_attempts >= KR_CAN_MAX_RECOVERY_TRIES) {
        g_can.diag.recovery_failed = true;
        return KR_ERR_TIMEOUT;
    }
    g_can.last_recovery_attempt_ms = now_ms;
    g_can.diag.bus_off_recovery_attempts++;
    st = kr_platform_can_recover();
    if (st == KR_OK) {
        memset(&bst, 0, sizeof(bst));
        if ((kr_platform_can_get_status(&bst) == KR_OK) && !bst.bus_off &&
            (bst.state == KR_PERIPH_READY)) {
            g_can.diag.bus_off_active = false;
            g_can.diag.recovery_failed = false;
            g_can.diag.bus_off_recovery_count++;
            return KR_OK;
        }
    }
    if (g_can.diag.bus_off_recovery_attempts >= KR_CAN_MAX_RECOVERY_TRIES) {
        g_can.diag.recovery_failed = true;
    }
    return (st == KR_OK) ? KR_ERR_HW_FAULT : st;
}

static void poll_hw_status_and_rx(uint32_t now_ms) {
    kr_can_bus_status_t bst;
    uint16_t std_id = 0U;
    uint8_t dlc = 0U;
    uint8_t data[KR_CAN_MAX_DLC];
    uint8_t pulls = 0U;

    memset(&bst, 0, sizeof(bst));
    if (kr_platform_can_get_status(&bst) == KR_OK) {
        g_can.diag.hw_ready = (bst.state == KR_PERIPH_READY) || (bst.state == KR_PERIPH_FAULT);
        g_can.diag.bus_off_active = bst.bus_off;
        g_can.diag.err_passive_active = bst.err_passive;
        g_can.diag.err_warning_active = bst.err_warning;
        g_can.diag.can_tec = bst.tec;
        g_can.diag.can_rec = bst.rec;
        if (bst.rx_fifo_overflow && (g_can.diag.rx_ring_overflow_count < UINT32_MAX)) {
            g_can.diag.rx_ring_overflow_count++;
        }
        if (bst.tx_fifo_overflow && (g_can.diag.tx_ring_overflow_count < UINT32_MAX)) {
            g_can.diag.tx_ring_overflow_count++;
        }
    }

    if (g_can.diag.bus_off_active) {
        kr_can_queue_clear_bulk(&g_can.queues);
        g_can.cell_sweep_active = false;
        g_can.temp_sweep_active = false;
        g_can.bal_mask_active = false;
        if (!g_can.diag.recovery_failed &&
            (kr_elapsed_ms(now_ms, g_can.last_recovery_attempt_ms) >= KR_CAN_RECOVERY_COOLDOWN_MS)) {
            (void)kr_can_trigger_recovery(now_ms);
        }
    }

    /* Pull hardware RX frames into RX queue, then drain & validate strictly read-only */
    while ((pulls < 8U) && (kr_platform_can_rx(&std_id, data, &dlc) == KR_OK)) {
        kr_can_frame_t rx_f;
        memset(&rx_f, 0, sizeof(rx_f));
        rx_f.std_id = std_id;
        rx_f.dlc = dlc;
        if (dlc <= KR_CAN_MAX_DLC) {
            memcpy(rx_f.data, data, dlc);
        }
        rx_f.timestamp_ms = now_ms;
        (void)kr_can_submit_rx_frame(&rx_f);
        pulls++;
    }

    while (kr_can_queue_pop_rx(&g_can.queues, &g_can.scratch_frame) == KR_OK) {
        kr_can_rx_verdict_t v = kr_can_validate_rx_frame(&g_can.scratch_frame);
        if (v == KR_CAN_RX_OK_READONLY_IGNORED) {
            g_can.diag.rx_ok_count++;
        } else {
            g_can.diag.rx_rejected_count++;
            if ((v == KR_CAN_RX_ERR_CRC_MISMATCH) || (v == KR_CAN_RX_ERR_UNSUPPORTED_PROTO)) {
                g_can.diag.rx_crc_or_alive_err_count++;
            }
        }
    }
}

static void schedule_periodic_frames(uint32_t now_ms, const kr_can_service_inputs_t *in) {
    bool flt_changed = false;

    if ((in != NULL) && (in->safety != NULL)) {
        flt_changed = (in->safety->active_fault_mask_lo != g_can.last_active_flt_lo) ||
                      (in->safety->latched_fault_mask_lo != g_can.last_latched_flt_lo);
        g_can.last_active_flt_lo = in->safety->active_fault_mask_lo;
        g_can.last_latched_flt_lo = in->safety->latched_fault_mask_lo;
    }

    /* 20 ms Critical Group (0x100, 0x101, 0x102, 0x106, 0x107) */
    if (kr_time_is_deadline_reached(now_ms, g_can.next_fast_ms)) {
        bool restarted = (g_can.restart_hb_left > 0U);
        if (restarted) { g_can.restart_hb_left--; }
        g_can.next_fast_ms = (uint32_t)(now_ms + g_can.cfg.critical_tx_period_ms);
        g_can.diag.heartbeat_alive_cnt = (uint8_t)((g_can.diag.heartbeat_alive_cnt + 1U) & 0x0FU);

        (void)kr_can_encode_heartbeat(now_ms, g_can.diag.heartbeat_alive_cnt, restarted, in, &g_can.scratch_frame);
        try_enqueue_hp(&g_can.scratch_frame);
        (void)kr_can_encode_safety_faults(now_ms, (in != NULL) ? in->safety : NULL, &g_can.scratch_frame);
        try_enqueue_hp(&g_can.scratch_frame);
        (void)kr_can_encode_pack_electrical(now_ms, (in != NULL) ? in->pack : NULL, &g_can.scratch_frame);
        try_enqueue_hp(&g_can.scratch_frame);
        (void)kr_can_encode_current_limits(now_ms, (in != NULL) ? in->est : NULL, &g_can.scratch_frame);
        try_enqueue_hp(&g_can.scratch_frame);
        (void)kr_can_encode_bms_shutdown_state(now_ms, g_can.diag.heartbeat_alive_cnt, in, &g_can.diag,
                                               &g_can.scratch_frame);
        try_enqueue_hp(&g_can.scratch_frame);
    } else if (flt_changed && (in != NULL)) {
        (void)kr_can_encode_safety_faults(now_ms, in->safety, &g_can.scratch_frame);
        try_enqueue_hp(&g_can.scratch_frame);
    }

    /* 50 ms Cell Stats (0x103) */
    if (kr_time_is_deadline_reached(now_ms, g_can.next_stats50_ms)) {
        g_can.next_stats50_ms = (uint32_t)(now_ms + KR_CAN_PERIOD_KR_CELL_STATS);
        (void)kr_can_encode_cell_stats(now_ms, (in != NULL) ? in->cell_v : NULL, &g_can.scratch_frame);
        try_enqueue_hp(&g_can.scratch_frame);
    }

    /* 100 ms Temp Stats + Estimation (0x104, 0x105) */
    if (kr_time_is_deadline_reached(now_ms, g_can.next_med100_ms)) {
        g_can.next_med100_ms = (uint32_t)(now_ms + KR_CAN_PERIOD_KR_TEMP_STATS);
        (void)kr_can_encode_temp_stats(now_ms, (in != NULL) ? in->temp : NULL, &g_can.scratch_frame);
        try_enqueue_hp(&g_can.scratch_frame);
        (void)kr_can_encode_estimation(now_ms, (in != NULL) ? in->est : NULL, &g_can.scratch_frame);
        try_enqueue_hp(&g_can.scratch_frame);
    }

    /* 200 ms Bal Status, External Unavail, Health & 5 Segment Summaries (bulk ring) */
    if (kr_time_is_deadline_reached(now_ms, g_can.next_stat200_ms)) {
        uint8_t s;
        g_can.next_stat200_ms = (uint32_t)(now_ms + KR_CAN_PERIOD_KR_BALANCING_STATUS);
        (void)kr_can_encode_balancing_status(now_ms, (in != NULL) ? in->bal : NULL, &g_can.scratch_frame);
        try_enqueue_hp(&g_can.scratch_frame);
        (void)kr_can_encode_external_status(now_ms, 1U, &g_can.scratch_frame);
        try_enqueue_bulk(&g_can.scratch_frame);
        (void)kr_can_encode_system_health(now_ms, in, &g_can.diag, &g_can.scratch_frame);
        try_enqueue_bulk(&g_can.scratch_frame);
        for (s = 0U; s < KR_PACK_SEGMENTS; s++) {
            (void)kr_can_encode_seg_telemetry(now_ms, s,
                                              (in != NULL) ? in->cell_v : NULL,
                                              (in != NULL) ? in->temp : NULL,
                                              &g_can.scratch_frame);
            try_enqueue_bulk(&g_can.scratch_frame);
        }
    }

    /* 500 ms Energy Charge (0x10A) */
    if (kr_time_is_deadline_reached(now_ms, g_can.next_energy500_ms)) {
        g_can.next_energy500_ms = (uint32_t)(now_ms + KR_CAN_PERIOD_KR_ENERGY_CHARGE);
        (void)kr_can_encode_energy_charge(now_ms, (in != NULL) ? in->pack : NULL, &g_can.scratch_frame);
        try_enqueue_bulk(&g_can.scratch_frame);
    }

    /* 1000 ms Build Identity (0x601) */
    if (kr_time_is_deadline_reached(now_ms, g_can.next_build_ms)) {
        g_can.next_build_ms = (uint32_t)(now_ms + KR_CAN_PERIOD_KR_BUILD_IDENTITY);
        (void)kr_can_encode_build_identity(now_ms, in, &g_can.scratch_frame);
        try_enqueue_bulk(&g_can.scratch_frame);
    }

    /* Token-bucket fault event emission (0x600) */
    while (kr_elapsed_ms(now_ms, g_can.last_token_refill_ms) >= KR_CAN_EVT_REFILL_MS) {
        g_can.last_token_refill_ms = (uint32_t)(g_can.last_token_refill_ms + KR_CAN_EVT_REFILL_MS);
        if (g_can.evt_tokens < KR_CAN_EVT_TOKENS_MAX) {
            g_can.evt_tokens++;
        }
    }
    while (g_can.evt_tokens > 0U) {
        kr_fault_event_t evt_copy;
        uint32_t seq_copy;
        bool has_evt = false;
        uint32_t cs = kr_platform_enter_critical();
        if (g_can.evt_count > 0U) {
            evt_copy = g_can.evt_ring[g_can.evt_head];
            g_can.evt_head = (uint8_t)((g_can.evt_head + 1U) % KR_CAN_EVT_RING_CAP);
            g_can.evt_count--;
            g_can.evt_tokens--;
            g_can.evt_seq++;
            seq_copy = g_can.evt_seq;
            has_evt = true;
        }
        kr_platform_exit_critical(cs);
        if (!has_evt) {
            break;
        }
        (void)kr_can_encode_fault_event(now_ms, &evt_copy, (uint8_t)(seq_copy & 0xFFUL), &g_can.scratch_frame);
        try_enqueue_hp(&g_can.scratch_frame);
    }
}

static void step_coherent_bulk_sweeps(uint32_t now_ms, const kr_can_service_inputs_t *in) {
    uint16_t sweep_period = (g_can.cfg.cell_sweep_period_ms > 0U) ? g_can.cfg.cell_sweep_period_ms : 500U;
    uint16_t temp_period = (g_can.cfg.temp_sweep_period_ms > 0U) ? g_can.cfg.temp_sweep_period_ms : 500U;

    /* Copy-once cell sweep initiation */
    if (!g_can.cell_sweep_active && (in != NULL) && (in->cell_v != NULL) &&
        kr_time_is_deadline_reached(now_ms, g_can.next_cell_sweep_ms)) {
        g_can.next_cell_sweep_ms = (uint32_t)(now_ms + sweep_period);
        g_can.cached_cell_v = *in->cell_v;
        g_can.diag.cell_sweep_gen++;
        g_can.cell_mux_cursor = 0U;
        g_can.cell_sweep_active = true;
        (void)kr_can_encode_cell_bulk_meta(now_ms, g_can.diag.cell_sweep_gen,
                                           &g_can.cached_cell_v, &g_can.scratch_frame);
        try_enqueue_bulk(&g_can.scratch_frame);
    }

    if (g_can.cell_sweep_active) {
        uint8_t added = 0U;
        while (g_can.cell_sweep_active && (added < KR_CAN_BULK_FRAMES_PER_TICK) &&
               (g_can.queues.bulk_tx.count < (KR_CAN_BULK_TX_CAP - 4U))) {
            (void)kr_can_encode_cell_bulk_data(now_ms, g_can.diag.cell_sweep_gen,
                                               g_can.cell_mux_cursor, &g_can.cached_cell_v,
                                               &g_can.scratch_frame);
            try_enqueue_bulk(&g_can.scratch_frame);
            g_can.cell_mux_cursor++;
            added++;
            if (g_can.cell_mux_cursor >= KR_CAN_CELL_SWEEP_FRAMES) {
                g_can.cell_sweep_active = false;
            }
        }
    }

    /* Copy-once temp sweep initiation */
    if (!g_can.temp_sweep_active && (in != NULL) && (in->temp != NULL) &&
        kr_time_is_deadline_reached(now_ms, g_can.next_temp_sweep_ms)) {
        uint16_t act = in->temp->active_sensor_count;
        if (act > KR_MAX_TEMP_SENSORS) { act = KR_MAX_TEMP_SENSORS; }
        g_can.next_temp_sweep_ms = (uint32_t)(now_ms + temp_period);
        g_can.cached_temp = *in->temp;
        g_can.diag.temp_sweep_gen++;
        g_can.temp_mux_cursor = 0U;
        g_can.temp_sweep_frames = (act == 0U) ? 0U : (uint8_t)((act + 2U) / 3U);
        (void)kr_can_encode_temp_bulk_meta(now_ms, g_can.diag.temp_sweep_gen,
                                           &g_can.cached_temp, &g_can.scratch_frame);
        try_enqueue_bulk(&g_can.scratch_frame);
        g_can.temp_sweep_active = (g_can.temp_sweep_frames > 0U);
    }

    if (g_can.temp_sweep_active) {
        uint8_t added = 0U;
        while (g_can.temp_sweep_active && (added < 2U) &&
               (g_can.queues.bulk_tx.count < (KR_CAN_BULK_TX_CAP - 4U))) {
            (void)kr_can_encode_temp_bulk_data(now_ms, g_can.diag.temp_sweep_gen,
                                               g_can.temp_mux_cursor, &g_can.cached_temp,
                                               &g_can.scratch_frame);
            try_enqueue_bulk(&g_can.scratch_frame);
            g_can.temp_mux_cursor++;
            added++;
            if (g_can.temp_mux_cursor >= g_can.temp_sweep_frames) {
                g_can.temp_sweep_active = false;
            }
        }
    }

    /* Balancing mask 6-frame sweep (1000 ms) */
    if (!g_can.bal_mask_active && (in != NULL) && (in->bal != NULL) &&
        kr_time_is_deadline_reached(now_ms, g_can.next_bal_mask_ms)) {
        g_can.next_bal_mask_ms = (uint32_t)(now_ms + KR_CAN_PERIOD_KR_BAL_MASK_DATA);
        g_can.cached_bal = *in->bal;
        g_can.bal_mux_cursor = 0U;
        g_can.bal_mask_active = true;
    }

    if (g_can.bal_mask_active && (g_can.queues.bulk_tx.count < (KR_CAN_BULK_TX_CAP - 4U))) {
        uint8_t gen_nib = (uint8_t)(g_can.cached_bal.generation & 0x0FUL);
        (void)kr_can_encode_bal_mask_data(now_ms, gen_nib, g_can.bal_mux_cursor,
                                          &g_can.cached_bal, &g_can.scratch_frame);
        try_enqueue_bulk(&g_can.scratch_frame);
        g_can.bal_mux_cursor++;
        if (g_can.bal_mux_cursor >= KR_CAN_BAL_MASK_FRAMES) {
            g_can.bal_mask_active = false;
        }
    }
}

static void drain_tx_queues(void) {
    uint8_t bulk_budget = 6U;
    uint8_t sent = 0U;
    bool was_hp = false;
    while (!g_can.diag.bus_off_active && (sent < 14U) &&
           (kr_can_queue_pop_tx_priority(&g_can.queues, (bulk_budget > 0U),
                                         &g_can.scratch_frame, &was_hp) == KR_OK)) {
        kr_status_t st = kr_platform_can_tx(g_can.scratch_frame.std_id,
                                            g_can.scratch_frame.data,
                                            g_can.scratch_frame.dlc, 0UL);
        if (st == KR_OK) {
            g_can.diag.tx_ok_count++;
        } else {
            g_can.diag.tx_fail_count++;
            if (st == KR_ERR_NOT_SUPPORTED) {
                g_can.diag.hw_ready = false;
                break;
            }
        }
        if (!was_hp && (bulk_budget > 0U)) {
            bulk_budget--;
        }
        sent++;
    }
}

kr_status_t kr_can_service_run(uint32_t now_ms,
                               const kr_can_service_inputs_t *in,
                               kr_can_diag_t *diag_out) {
    if (!g_can.initialized) {
        if (diag_out != NULL) {
            memset(diag_out, 0, sizeof(*diag_out));
        }
        return KR_ERR_NOT_INITIALIZED;
    }

    poll_hw_status_and_rx(now_ms);
    if (!g_can.diag.bus_off_active) {
        schedule_periodic_frames(now_ms, in);
        step_coherent_bulk_sweeps(now_ms, in);
        drain_tx_queues();
    }
    if (diag_out != NULL) {
        uint32_t cs = kr_platform_enter_critical();
        *diag_out = g_can.diag;
        kr_platform_exit_critical(cs);
    }
    return KR_OK;
}

kr_status_t kr_can_service_step(uint32_t now_ms,
                                const kr_safety_snapshot_t *safety,
                                const kr_pack_snapshot_t *pack,
                                const kr_cell_v_snapshot_t *cell_v,
                                const kr_temp_snapshot_t *temp,
                                const kr_est_snapshot_t *est,
                                const kr_bal_snapshot_t *bal,
                                kr_can_diag_t *diag_out) {
    kr_can_service_inputs_t in;
    memset(&in, 0, sizeof(in));
    in.safety = safety;
    in.pack = pack;
    in.cell_v = cell_v;
    in.temp = temp;
    in.est = est;
    in.bal = bal;
    in.fw_major = 1U;
    in.fw_minor = 0U;
    in.fw_patch = 0U;
    return kr_can_service_run(now_ms, &in, diag_out);
}

kr_status_t kr_platform_can_calc_timing(uint32_t ker_clk_hz,
                                        uint32_t bitrate_bps,
                                        kr_can_timing_t *timing_out) {
    static const uint8_t tq_candidates[] = { 16U, 20U, 10U, 8U, 25U, 12U, 32U };
    size_t i;
    if ((timing_out == NULL) || (ker_clk_hz == 0UL) || (bitrate_bps != KR_CAN_BITRATE_BPS)) {
        return KR_ERR_INVALID_ARG;
    }
    memset(timing_out, 0, sizeof(*timing_out));

    for (i = 0U; i < (sizeof(tq_candidates) / sizeof(tq_candidates[0])); i++) {
        uint32_t tq = tq_candidates[i];
        uint32_t denom = bitrate_bps * tq;
        if ((ker_clk_hz % denom) == 0UL) {
            uint32_t presc = ker_clk_hz / denom;
            if ((presc >= 1UL) && (presc <= 512UL)) {
                /* Target ~87.5% (or nearest <= 87.5% and >= 75%) sample point */
                uint32_t seg2 = (tq >= 16U) ? (tq / 8U) : 2U;
                uint32_t seg1 = tq - UINT32_C(1) - seg2;
                if (seg2 < UINT32_C(2)) { seg2 = UINT32_C(2); seg1 = tq - UINT32_C(1) - seg2; }
                if ((seg1 >= UINT32_C(2)) && (seg1 <= UINT32_C(256)) && (seg2 <= UINT32_C(128))) {
                    uint16_t sp = (uint16_t)(((UINT32_C(1) + seg1) * UINT32_C(1000)) / tq);
                    if ((sp >= 750U) && (sp <= 900U)) {
                        timing_out->ker_clk_hz = ker_clk_hz;
                        timing_out->bitrate_bps = bitrate_bps;
                        timing_out->prescaler = (uint16_t)presc;
                        timing_out->time_seg1 = (uint16_t)seg1;
                        timing_out->time_seg2 = (uint8_t)seg2;
                        timing_out->sjw = (uint8_t)((seg2 >= 2UL) ? 2UL : 1UL);
                        timing_out->sample_point_pmille = sp;
                        return KR_OK;
                    }
                }
            }
        }
    }
    return KR_ERR_NOT_SUPPORTED;
}
