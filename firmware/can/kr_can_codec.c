// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_can_codec.c
 * @brief Explicit Little-Endian Classical CAN 2.0A Encoders & Read-Only Validator.
 *
 * Uses integer math (`int64_t` scaling, explicit overflow/invalid sentinels), zero bitfields,
 * zero C struct aliasing, and zero `double` (`__aeabi_d*`) operations.
 */

#include "kr_can_codec.h"
#include "kr_fault_mgr.h"
#include "kr_timebase.h"

#include <math.h>
#include <string.h>

static void init_std_frame(uint16_t std_id, uint32_t now_ms, kr_can_frame_t *out) {
    memset(out, 0, sizeof(*out));
    out->std_id = std_id;
    out->dlc = KR_CAN_MAX_DLC;
    out->timestamp_ms = now_ms;
}

static void put_u16_le(uint8_t *buf, size_t off, uint16_t val) {
    buf[off] = (uint8_t)((unsigned int)val & 0xFFU);
    buf[off + 1U] = (uint8_t)(((unsigned int)val >> 8U) & 0xFFU);
}

static void put_i16_le(uint8_t *buf, size_t off, int16_t val) {
    put_u16_le(buf, off, (uint16_t)val);
}

static void put_u24_le(uint8_t *buf, size_t off, uint32_t val) {
    buf[off] = (uint8_t)(val & 0xFFU);
    buf[off + 1U] = (uint8_t)((val >> 8U) & 0xFFU);
    buf[off + 2U] = (uint8_t)((val >> 16U) & 0xFFU);
}

static void put_u32_le(uint8_t *buf, size_t off, uint32_t val) {
    buf[off] = (uint8_t)(val & 0xFFU);
    buf[off + 1U] = (uint8_t)((val >> 8U) & 0xFFU);
    buf[off + 2U] = (uint8_t)((val >> 16U) & 0xFFU);
    buf[off + 3U] = (uint8_t)((val >> 24U) & 0xFFU);
}

static void put_i32_le(uint8_t *buf, size_t off, int32_t val) {
    put_u32_le(buf, off, (uint32_t)val);
}

static void put_u48_le(uint8_t *buf, size_t off, uint64_t val) {
    uint8_t k;
    for (k = 0U; k < 6U; k++) {
        buf[off + k] = (uint8_t)((val >> ((uint32_t)k * 8U)) & 0xFFULL);
    }
}

static uint16_t scale_u32_to_u16_div(uint32_t val, uint32_t div_u, bool valid) {
    uint32_t scaled;
    if (!valid || (div_u == 0UL)) {
        return KR_CAN_INV_U16;
    }
    scaled = (val + (div_u / UINT32_C(2))) / div_u;
    if (scaled >= (uint32_t)KR_CAN_INV_U16) {
        return KR_CAN_INV_U16;
    }
    return (uint16_t)scaled;
}

static int16_t scale_i32_to_i16_div(int32_t val, int32_t div_s, bool valid) {
    int64_t num;
    int64_t scaled;
    if (!valid || (div_s <= 0L)) {
        return KR_CAN_INV_I16;
    }
    num = (int64_t)val;
    scaled = (num >= 0LL)
                 ? ((num + ((int64_t)div_s / 2LL)) / (int64_t)div_s)
                 : ((num - ((int64_t)div_s / 2LL)) / (int64_t)div_s);
    if ((scaled <= (int64_t)KR_CAN_INV_I16) || (scaled > (int64_t)INT16_MAX)) {
        return KR_CAN_INV_I16;
    }
    return (int16_t)scaled;
}

static bool sg_bit_test(const uint32_t *bm, uint16_t idx) {
    return ((bm[idx >> 5U] >> (idx & 31U)) & 1UL) != 0UL;
}

uint8_t kr_can_crc8_j1850(const uint8_t *data, size_t len) {
    uint8_t crc = 0xFFU;
    size_t i;
    uint8_t b;
    if (data == NULL) {
        return 0U;
    }
    for (i = 0U; i < len; i++) {
        crc ^= data[i];
        for (b = 0U; b < 8U; b++) {
            crc = ((crc & 0x80U) != 0U)
                      ? (uint8_t)((((unsigned int)crc << 1U) ^ 0x1DU) & 0xFFU)
                      : (uint8_t)(((unsigned int)crc << 1U) & 0xFFU);
        }
    }
    return (uint8_t)(crc ^ 0xFFU);
}

kr_status_t kr_can_encode_heartbeat(uint32_t now_ms, uint8_t alive_cnt, bool restarted,
                                    const kr_can_service_inputs_t *in, kr_can_frame_t *out) {
    uint8_t flags = 0U;
    uint32_t uptime_s;
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_HEARTBEAT, now_ms, out);
    out->data[0] = KR_CAN_PROTO_MAJOR;
    out->data[1] = KR_CAN_PROTO_MINOR;
    if ((in != NULL) && (in->safety != NULL)) {
        out->data[2] = (uint8_t)((in->safety->bms_state & 0x0FU) | ((alive_cnt & 0x0FU) << 4U));
        if (in->safety->logical_ams_in_ok_req)     { flags |= 0x01U; }
        if (in->safety->hw_outputs_authorized)     { flags |= 0x02U; }
        if (in->safety->physical_sdc_feedback_known) { flags |= 0x04U; }
        if (in->safety->physical_sdc_closed)       { flags |= 0x08U; }
        if (in->safety->latched_fault_mask_lo != 0UL) { flags |= 0x80U; }
    } else {
        out->data[2] = (uint8_t)((alive_cnt & 0x0FU) << 4U);
    }
    if ((in != NULL) && in->is_sim_mode)  { flags |= 0x10U; }
    if ((in != NULL) && in->is_target_hw) { flags |= 0x20U; }
    if (restarted)                        { flags |= 0x40U; }
    out->data[3] = flags;
    uptime_s = (now_ms / UINT32_C(1000)) & UINT32_C(0x00FFFFFF);
    put_u24_le(out->data, 4U, uptime_s);
    out->data[7] = kr_can_crc8_j1850(out->data, 7U);
    return KR_OK;
}

kr_status_t kr_can_encode_safety_faults(uint32_t now_ms, const kr_safety_snapshot_t *safety,
                                        kr_can_frame_t *out) {
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_SAFETY_FAULTS, now_ms, out);
    if (safety != NULL) {
        put_u32_le(out->data, 0U, safety->active_fault_mask_lo);
        put_u32_le(out->data, 4U, safety->latched_fault_mask_lo);
    }
    return KR_OK;
}

kr_status_t kr_can_encode_pack_electrical(uint32_t now_ms, const kr_pack_snapshot_t *pack,
                                          kr_can_frame_t *out) {
    uint16_t sum_dv = KR_CAN_INV_U16;
    uint16_t hv_dv = KR_CAN_INV_U16;
    int16_t curr_da = KR_CAN_INV_I16;
    uint8_t st6 = 0U;
    uint8_t st7 = 0U;
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_PACK_ELECTRICAL, now_ms, out);
    if (pack != NULL) {
        bool sum_ok = (pack->pack_v_sum_status == KR_MEAS_VALID) && pack->pack_v_sum_complete;
        bool hv_ok = (pack->pack_v_hv_status == KR_MEAS_VALID) && (pack->pack_v_hv_mv >= 0L);
        bool cur_ok = (pack->curr_status == KR_MEAS_VALID);
        bool plaus_chk = pack->pack_v_sum_complete && (pack->pack_v_hv_status == KR_MEAS_VALID);
        sum_dv = scale_u32_to_u16_div(pack->pack_v_sum_mv, 100UL, sum_ok);
        hv_dv = scale_u32_to_u16_div((pack->pack_v_hv_mv >= 0L) ? (uint32_t)pack->pack_v_hv_mv : 0UL,
                                     100UL, hv_ok);
        curr_da = scale_i32_to_i16_div(pack->pack_curr_ma, 100L, cur_ok);
        st6 = (uint8_t)((((uint8_t)pack->curr_status) & 0x0FU) |
                        ((((uint8_t)pack->pack_v_hv_status) & 0x0FU) << 4U));
        st7 = (uint8_t)(((uint8_t)pack->pack_v_sum_status) & 0x07U);
        if (pack->pack_v_plausibility_ok) { st7 |= 0x08U; }
        if (plaus_chk)                    { st7 |= 0x10U; }
        if (pack->oc_hw_alert_active)     { st7 |= 0x20U; }
        st7 |= (uint8_t)((((uint8_t)pack->curr_backend) & 0x03U) << 6U);
    }
    put_u16_le(out->data, 0U, sum_dv);
    put_u16_le(out->data, 2U, hv_dv);
    put_i16_le(out->data, 4U, curr_da);
    out->data[6] = st6;
    out->data[7] = st7;
    return KR_OK;
}

kr_status_t kr_can_encode_cell_stats(uint32_t now_ms, const kr_cell_v_snapshot_t *cell_v,
                                     kr_can_frame_t *out) {
    uint16_t vmin = KR_CAN_INV_U16;
    uint16_t vmax = KR_CAN_INV_U16;
    uint16_t vavg = KR_CAN_INV_U16;
    uint8_t smin = KR_CAN_INV_U8;
    uint8_t smax = KR_CAN_INV_U8;
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_CELL_STATS, now_ms, out);
    if ((cell_v != NULL) && (cell_v->valid_count > 0U)) {
        vmin = cell_v->min_cell_mv;
        vmax = cell_v->max_cell_mv;
        vavg = cell_v->avg_cell_mv;
        smin = (cell_v->min_cell_sg_idx < KR_PACK_SERIES_GROUPS) ? cell_v->min_cell_sg_idx : KR_CAN_INV_U8;
        smax = (cell_v->max_cell_sg_idx < KR_PACK_SERIES_GROUPS) ? cell_v->max_cell_sg_idx : KR_CAN_INV_U8;
    }
    put_u16_le(out->data, 0U, vmin);
    put_u16_le(out->data, 2U, vmax);
    put_u16_le(out->data, 4U, vavg);
    out->data[6] = smin;
    out->data[7] = smax;
    return KR_OK;
}

kr_status_t kr_can_encode_temp_stats(uint32_t now_ms, const kr_temp_snapshot_t *temp,
                                     kr_can_frame_t *out) {
    int16_t tmin = KR_CAN_INV_I16;
    int16_t tmax = KR_CAN_INV_I16;
    int16_t tavg = KR_CAN_INV_I16;
    uint8_t imin = KR_CAN_INV_U8;
    uint8_t imax = KR_CAN_INV_U8;
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_TEMP_STATS, now_ms, out);
    if ((temp != NULL) && (temp->valid_count > 0U)) {
        tmin = (temp->min_temp_ddegc != KR_CAN_INV_I16) ? temp->min_temp_ddegc : KR_CAN_INV_I16;
        tmax = (temp->max_temp_ddegc != KR_CAN_INV_I16) ? temp->max_temp_ddegc : KR_CAN_INV_I16;
        tavg = (temp->avg_temp_ddegc != KR_CAN_INV_I16) ? temp->avg_temp_ddegc : KR_CAN_INV_I16;
        imin = temp->min_sensor_idx;
        imax = temp->max_sensor_idx;
    }
    put_i16_le(out->data, 0U, tmin);
    put_i16_le(out->data, 2U, tmax);
    put_i16_le(out->data, 4U, tavg);
    out->data[6] = imin;
    out->data[7] = imax;
    return KR_OK;
}

static uint8_t encode_pct_half_u8(float32_t pct, bool valid, uint8_t max_raw) {
    int32_t r;
    if (!valid || !isfinite(pct) || (pct < 0.0f)) {
        return KR_CAN_INV_U8;
    }
    r = (int32_t)((pct * 2.0f) + 0.5f);
    if (r > (int32_t)max_raw) {
        return KR_CAN_INV_U8;
    }
    return (uint8_t)r;
}

kr_status_t kr_can_encode_estimation(uint32_t now_ms, const kr_est_snapshot_t *est,
                                     kr_can_frame_t *out) {
    uint16_t soc_cp = KR_CAN_INV_U16;
    uint8_t cap_hp = KR_CAN_INV_U8;
    uint8_t res_hp = KR_CAN_INV_U8;
    uint8_t r0_hm = KR_CAN_INV_U8;
    uint8_t conf = KR_CAN_INV_U8;
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_ESTIMATION, now_ms, out);
    if (est != NULL) {
        if (est->soc_valid && isfinite(est->soc_pct) && (est->soc_pct >= 0.0f) && (est->soc_pct <= 100.0f)) {
            int32_t v = (int32_t)((est->soc_pct * 100.0f) + 0.5f);
            soc_cp = (v > 10000L) ? 10000U : (uint16_t)v;
        }
        cap_hp = encode_pct_half_u8(est->soh_cap_pct, est->soh_cap_valid, 200U);
        res_hp = encode_pct_half_u8(est->soh_res_pct, est->soh_res_valid, 254U);
        r0_hm = encode_pct_half_u8(est->est_r0_mohm, est->soc_valid && (est->est_r0_mohm > 0.0f), 254U);
        conf = (est->soc_valid && (est->soc_confidence_pct <= 100U)) ? est->soc_confidence_pct : KR_CAN_INV_U8;

        out->data[4] = (uint8_t)((est->est_state & 0x0FU) | ((est->model_id & 0x0FU) << 4U));
        out->data[5] = (uint8_t)(est->provenance & 0x07U);
        if (est->soc_valid)                { out->data[5] |= 0x08U; }
        if (est->soh_valid)                { out->data[5] |= 0x10U; }
        if (est->soh_cap_valid)            { out->data[5] |= 0x20U; }
        if (est->soh_res_valid)            { out->data[5] |= 0x40U; }
        if (est->numerical_fault_fallback) { out->data[5] |= 0x80U; }
    } else {
        out->data[4] = 0U;
        out->data[5] = 0U;
    }
    put_u16_le(out->data, 0U, soc_cp);
    out->data[2] = cap_hp;
    out->data[3] = res_hp;
    out->data[6] = conf;
    out->data[7] = r0_hm;
    return KR_OK;
}

kr_status_t kr_can_encode_current_limits(uint32_t now_ms, const kr_est_snapshot_t *est,
                                         kr_can_frame_t *out) {
    uint16_t dcl_da = KR_CAN_INV_U16;
    uint16_t ccl_da = KR_CAN_INV_U16;
    uint8_t lim_ch = KR_CAN_INV_U8;
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_CURRENT_LIMITS, now_ms, out);
    if (est != NULL) {
        dcl_da = scale_u32_to_u16_div(est->dcl_mag_ma, 100UL, est->op_limits_valid);
        ccl_da = scale_u32_to_u16_div(est->ccl_mag_ma, 100UL, est->op_limits_valid);
        out->data[4] = (uint8_t)((est->op_limits_state & 0x0FU) |
                                 ((est->op_limits_provenance & 0x03U) << 4U));
        if (est->op_limits_valid) { out->data[4] |= 0x40U; }
        if (est->dcl_inhibited)   { out->data[4] |= 0x80U; }
        out->data[5] = (uint8_t)((est->dcl_reason & 0x0FU) | ((est->ccl_reason & 0x0FU) << 4U));
        lim_ch = est->op_limits_valid ? est->dcl_limiting_ch : KR_CAN_INV_U8;
    }
    put_u16_le(out->data, 0U, dcl_da);
    put_u16_le(out->data, 2U, ccl_da);
    out->data[6] = lim_ch;
    out->data[7] = kr_can_crc8_j1850(out->data, 7U);
    return KR_OK;
}

kr_status_t kr_can_encode_bms_shutdown_state(uint32_t now_ms, uint8_t alive_cnt,
                                             const kr_can_service_inputs_t *in,
                                             const kr_can_diag_t *diag,
                                             kr_can_frame_t *out) {
    int16_t diff_cv = KR_CAN_INV_I16;
    uint8_t f1 = 0U;
    uint8_t f6 = 0U;
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_BMS_SHUTDOWN_STATE, now_ms, out);
    out->data[0] = (uint8_t)((alive_cnt & 0x0FU) << 4U);
    if ((in != NULL) && (in->safety != NULL)) {
        out->data[0] |= (uint8_t)(in->safety->bms_state & 0x0FU);
        if (in->safety->logical_ams_in_ok_req)       { f1 |= 0x01U; }
        if (in->sdc_sw_latch)                        { f1 |= 0x02U; }
        if (in->safety->physical_sdc_feedback_known) { f1 |= 0x04U; }
        if (in->safety->physical_sdc_closed)         { f1 |= 0x08U; }
        if (in->ext_latch_active)                    { f1 |= 0x10U; }
        if (in->safety->hw_outputs_authorized)       { f1 |= 0x20U; }
        if ((in->cell_v != NULL)) {
            f1 |= (uint8_t)((((uint8_t)in->cell_v->afe_comm_status) & 0x03U) << 6U);
        }
        out->data[4] = in->first_crit_fault_id;
        out->data[5] = in->crit_event_cnt;
    }
    if ((in != NULL) && (in->pack != NULL)) {
        bool diff_ok = in->pack->pack_v_sum_complete && (in->pack->pack_v_hv_status == KR_MEAS_VALID);
        diff_cv = scale_i32_to_i16_div(in->pack->pack_v_diff_mv, 10L, diff_ok);
    }
    if ((diag != NULL) && diag->bus_off_active)     { f6 |= 0x01U; }
    if ((diag != NULL) && diag->err_passive_active) { f6 |= 0x02U; }
    if ((in != NULL) && in->port_a_ok)              { f6 |= 0x04U; }
    if ((in != NULL) && in->port_b_ok)              { f6 |= 0x08U; }
    if ((in != NULL) && in->redundant_ring_intact)  { f6 |= 0x10U; }
    if ((in != NULL) && (in->est != NULL)) {
        if (in->est->ccl_inhibited)                 { f6 |= 0x20U; }
        if (in->est->soc_valid && in->est->op_limits_valid) { f6 |= 0x40U; }
        if (in->est->soh_valid && in->est->op_limits_valid) { f6 |= 0x80U; }
    }
    out->data[1] = f1;
    put_i16_le(out->data, 2U, diff_cv);
    out->data[6] = f6;
    out->data[7] = kr_can_crc8_j1850(out->data, 7U);
    return KR_OK;
}

kr_status_t kr_can_encode_balancing_status(uint32_t now_ms, const kr_bal_snapshot_t *bal,
                                           kr_can_frame_t *out) {
    uint8_t req_cnt = KR_CAN_INV_U8;
    uint8_t obs_cnt = KR_CAN_INV_U8;
    uint16_t sess_s = KR_CAN_INV_U16;
    uint8_t gen_lsb = 0U;
    uint8_t f0 = 0U;
    uint8_t f4 = 0U;
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_BALANCING_STATUS, now_ms, out);
    if (bal != NULL) {
        f0 = (uint8_t)((bal->bal_state & 0x0FU) | ((bal->provenance & 0x03U) << 4U));
        if (bal->bal_hw_authorized) { f0 |= 0x40U; }
        if (bal->obs_state_known)   { f0 |= 0x80U; }
        out->data[1] = bal->inhibit_reason;
        req_cnt = (bal->active_channel_count <= KR_PACK_SERIES_GROUPS)
                      ? (uint8_t)bal->active_channel_count : KR_CAN_INV_U8;
        obs_cnt = (bal->obs_state_known && (bal->obs_channel_count <= KR_PACK_SERIES_GROUPS))
                      ? (uint8_t)bal->obs_channel_count : KR_CAN_INV_U8;
        if (bal->bal_active)             { f4 |= 0x01U; }
        if (bal->acq_mute_active)        { f4 |= 0x02U; }
        if (bal->readback_mismatch)      { f4 |= 0x04U; }
        if (bal->obs_unintended_active)  { f4 |= 0x08U; }
        if (bal->obs_state_unverifiable) { f4 |= 0x10U; }
        if (bal->obs_cmd_rejected)       { f4 |= 0x20U; }
        if (bal->obs_not_achieved)       { f4 |= 0x40U; }
        if (bal->obs_unavailable)        { f4 |= 0x80U; }
        sess_s = scale_u32_to_u16_div(bal->session_elapsed_ms, 1000UL, true);
        gen_lsb = (uint8_t)(bal->req_generation & 0xFFUL);
    }
    out->data[0] = f0;
    out->data[2] = req_cnt;
    out->data[3] = obs_cnt;
    out->data[4] = f4;
    put_u16_le(out->data, 5U, sess_s);
    out->data[7] = gen_lsb;
    return KR_OK;
}

kr_status_t kr_can_encode_external_status(uint32_t now_ms, uint8_t unavail_reason,
                                          kr_can_frame_t *out) {
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_EXTERNAL_STATUS, now_ms, out);
    /* External IMD/charger/AIR/VCU ICDs unverified: explicit UNAVAILABLE */
    out->data[0] = 0x00U;
    put_u16_le(out->data, 1U, KR_CAN_INV_U16);
    put_u16_le(out->data, 3U, KR_CAN_INV_U16);
    put_u16_le(out->data, 5U, KR_CAN_INV_U16);
    out->data[7] = unavail_reason;
    return KR_OK;
}

kr_status_t kr_can_encode_energy_charge(uint32_t now_ms, const kr_pack_snapshot_t *pack,
                                        kr_can_frame_t *out) {
    int32_t net_mah = KR_CAN_INV_I32;
    uint32_t abs_mah = KR_CAN_INV_U32;
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_ENERGY_CHARGE, now_ms, out);
    if ((pack != NULL) && (pack->curr_sample_seq > 0UL)) {
        int64_t net_div = pack->cum_charge_ma_ms / 3600000LL;
        uint64_t abs_div = pack->cum_abs_charge_ma_ms / 3600000ULL;
        if ((net_div > (int64_t)KR_CAN_INV_I32) && (net_div <= (int64_t)INT32_MAX)) {
            net_mah = (int32_t)net_div;
        }
        if (abs_div < (uint64_t)KR_CAN_INV_U32) {
            abs_mah = (uint32_t)abs_div;
        }
    }
    put_i32_le(out->data, 0U, net_mah);
    put_u32_le(out->data, 4U, abs_mah);
    return KR_OK;
}

kr_status_t kr_can_encode_system_health(uint32_t now_ms, const kr_can_service_inputs_t *in,
                                        const kr_can_diag_t *diag, kr_can_frame_t *out) {
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_SYSTEM_HEALTH, now_ms, out);
    if (in != NULL) {
        out->data[0] = (uint8_t)((in->fw_major & 0x0FU) | ((in->fw_minor & 0x0FU) << 4U));
        out->data[1] = in->fw_patch;
        out->data[2] = (uint8_t)((in->afe_valid_cnt & 0x0FU) | ((in->reset_cause & 0x0FU) << 4U));
        if (in->pack != NULL) {
            out->data[7] = (in->pack->curr_gap_count > 255UL) ? 255U : (uint8_t)in->pack->curr_gap_count;
        }
    }
    if (diag != NULL) {
        uint32_t tx_ovf = diag->tx_ring_overflow_count + diag->tx_bulk_overflow_count;
        out->data[3] = (tx_ovf > 255UL) ? 255U : (uint8_t)tx_ovf;
        out->data[4] = (diag->rx_ring_overflow_count > 255UL) ? 255U : (uint8_t)diag->rx_ring_overflow_count;
        out->data[5] = diag->can_tec;
        out->data[6] = diag->can_rec;
    }
    return KR_OK;
}

kr_status_t kr_can_encode_seg_telemetry(uint32_t now_ms, uint8_t seg_idx,
                                        const kr_cell_v_snapshot_t *cell_v,
                                        const kr_temp_snapshot_t *temp,
                                        kr_can_frame_t *out) {
    uint16_t vmin = KR_CAN_INV_U16;
    uint16_t vmax = KR_CAN_INV_U16;
    uint8_t vcnt = 0U;
    uint8_t tcnt = 0U;
    int8_t tmin_c = KR_CAN_INV_I8;
    int8_t tmax_c = KR_CAN_INV_I8;
    if ((out == NULL) || (seg_idx >= KR_PACK_SEGMENTS)) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame((uint16_t)(KR_CAN_ID_KR_SEG_TELEMETRY_0 + seg_idx), now_ms, out);
    if ((cell_v != NULL) && (cell_v->seg_valid_count[seg_idx] > 0U)) {
        vmin = cell_v->seg_min_mv[seg_idx];
        vmax = cell_v->seg_max_mv[seg_idx];
        vcnt = cell_v->seg_valid_count[seg_idx] & 0x1FU;
    }
    if ((temp != NULL) && (temp->seg_valid_count[seg_idx] > 0U)) {
        int32_t t0 = (temp->seg_min_ddegc[seg_idx] >= 0)
                         ? ((temp->seg_min_ddegc[seg_idx] + 5) / 10)
                         : ((temp->seg_min_ddegc[seg_idx] - 5) / 10);
        int32_t t1 = (temp->seg_max_ddegc[seg_idx] >= 0)
                         ? ((temp->seg_max_ddegc[seg_idx] + 5) / 10)
                         : ((temp->seg_max_ddegc[seg_idx] - 5) / 10);
        tcnt = (temp->seg_valid_count[seg_idx] > 160U) ? 160U : temp->seg_valid_count[seg_idx];
        tmin_c = ((t0 <= (int32_t)KR_CAN_INV_I8) || (t0 > (int32_t)INT8_MAX)) ? KR_CAN_INV_I8 : (int8_t)t0;
        tmax_c = ((t1 <= (int32_t)KR_CAN_INV_I8) || (t1 > (int32_t)INT8_MAX)) ? KR_CAN_INV_I8 : (int8_t)t1;
    }
    put_u16_le(out->data, 0U, vmin);
    put_u16_le(out->data, 2U, vmax);
    out->data[4] = (uint8_t)((vcnt & 0x1FU) | ((seg_idx & 0x07U) << 5U));
    out->data[5] = tcnt;
    out->data[6] = (uint8_t)tmin_c;
    out->data[7] = (uint8_t)tmax_c;
    return KR_OK;
}

kr_status_t kr_can_encode_cell_bulk_meta(uint32_t now_ms, uint8_t sweep_gen,
                                         const kr_cell_v_snapshot_t *cell_v,
                                         kr_can_frame_t *out) {
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_CELL_BULK_META, now_ms, out);
    out->data[0] = sweep_gen;
    out->data[1] = KR_CAN_CELL_SWEEP_FRAMES;
    out->data[2] = KR_PACK_SERIES_GROUPS;
    if (cell_v != NULL) {
        out->data[3] = (cell_v->valid_count > KR_PACK_SERIES_GROUPS)
                           ? KR_PACK_SERIES_GROUPS : (uint8_t)cell_v->valid_count;
        out->data[4] = (uint8_t)(((uint8_t)cell_v->overall_status & 0x0FU) |
                                 (((uint8_t)cell_v->afe_comm_status & 0x03U) << 4U) |
                                 (cell_v->complete ? 0x40U : 0x00U));
        put_u16_le(out->data, 5U, (uint16_t)(cell_v->acq_timestamp_ms & 0xFFFFUL));
        out->data[7] = (uint8_t)(cell_v->cfg_crc32 & 0xFFUL);
    }
    return KR_OK;
}

kr_status_t kr_can_encode_cell_bulk_data(uint32_t now_ms, uint8_t sweep_gen, uint8_t mux_idx,
                                         const kr_cell_v_snapshot_t *cell_v,
                                         kr_can_frame_t *out) {
    uint8_t k;
    uint8_t flags = (uint8_t)(sweep_gen & 0x0FU);
    if ((out == NULL) || (mux_idx >= KR_CAN_CELL_SWEEP_FRAMES)) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_CELL_BULK_DATA, now_ms, out);
    out->data[0] = mux_idx;
    if (((uint16_t)mux_idx * 3U + 3U) > KR_PACK_SERIES_GROUPS) {
        flags |= 0x80U; /* is_partial */
    }
    for (k = 0U; k < 3U; k++) {
        uint16_t sg = (uint16_t)((uint16_t)mux_idx * 3U + k);
        uint16_t mv = KR_CAN_INV_U16;
        if ((cell_v != NULL) && (sg < KR_PACK_SERIES_GROUPS) && sg_bit_test(cell_v->valid_bitmap, sg)) {
            mv = (cell_v->cell_mv[sg] != KR_CAN_INV_U16) ? cell_v->cell_mv[sg] : (KR_CAN_INV_U16 - 1U);
            flags |= (uint8_t)(1U << (4U + k));
        }
        put_u16_le(out->data, (size_t)(2U + (k * 2U)), mv);
    }
    out->data[1] = flags;
    return KR_OK;
}

kr_status_t kr_can_encode_cell_mux_frame(const kr_cell_v_snapshot_t *snap,
                                         uint8_t mux_idx,
                                         kr_can_frame_t *frame_out) {
    if (snap == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    return kr_can_encode_cell_bulk_data(snap->acq_timestamp_ms,
                                        (uint8_t)(snap->generation & 0x0FUL),
                                        mux_idx, snap, frame_out);
}

kr_status_t kr_can_encode_bal_mask_data(uint32_t now_ms, uint8_t gen_nib, uint8_t mux_idx,
                                        const kr_bal_snapshot_t *bal, kr_can_frame_t *out) {
    uint64_t chunk = 0ULL;
    uint8_t local_idx;
    uint8_t is_obs;
    uint16_t bit_base;
    const uint32_t *src_bm;
    uint8_t f1 = (uint8_t)(gen_nib & 0x0FU);
    if ((out == NULL) || (mux_idx >= KR_CAN_BAL_MASK_FRAMES)) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_BAL_MASK_DATA, now_ms, out);
    is_obs = (mux_idx >= 3U) ? 1U : 0U;
    local_idx = (mux_idx >= 3U) ? (uint8_t)(mux_idx - 3U) : mux_idx;
    bit_base = (uint16_t)local_idx * 48U;
    if (is_obs != 0U) { f1 |= 0x10U; }
    if ((bal != NULL) && bal->obs_state_known) { f1 |= 0x20U; }

    src_bm = (bal != NULL) ? (is_obs ? bal->active_mask : bal->req_mask) : NULL;
    if (src_bm != NULL) {
        uint8_t b;
        for (b = 0U; b < 48U; b++) {
            uint16_t sg = (uint16_t)(bit_base + b);
            if ((sg < KR_PACK_SERIES_GROUPS) && sg_bit_test(src_bm, sg)) {
                chunk |= (1ULL << b);
            }
        }
    }
    out->data[0] = mux_idx;
    out->data[1] = f1;
    put_u48_le(out->data, 2U, chunk);
    return KR_OK;
}

kr_status_t kr_can_encode_temp_bulk_meta(uint32_t now_ms, uint8_t sweep_gen,
                                         const kr_temp_snapshot_t *temp,
                                         kr_can_frame_t *out) {
    uint16_t act = 0U;
    uint8_t frames = 0U;
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_TEMP_BULK_META, now_ms, out);
    if (temp != NULL) {
        act = (temp->active_sensor_count > KR_MAX_TEMP_SENSORS)
                  ? KR_MAX_TEMP_SENSORS : temp->active_sensor_count;
        frames = (act == 0U) ? 0U : (uint8_t)((act + 2U) / 3U);
        out->data[3] = (temp->valid_count > KR_MAX_TEMP_SENSORS)
                           ? (uint8_t)KR_MAX_TEMP_SENSORS : (uint8_t)temp->valid_count;
        out->data[4] = (uint8_t)(((uint8_t)temp->overall_status & 0x0FU) |
                                 (((uint8_t)temp->afe_comm_status & 0x03U) << 4U) |
                                 (temp->complete ? 0x40U : 0x00U));
        put_u16_le(out->data, 5U, (uint16_t)(temp->acq_timestamp_ms & 0xFFFFUL));
        out->data[7] = (uint8_t)(temp->cfg_crc32 & 0xFFUL);
    }
    out->data[0] = sweep_gen;
    out->data[1] = frames;
    out->data[2] = (uint8_t)act;
    return KR_OK;
}

kr_status_t kr_can_encode_temp_bulk_data(uint32_t now_ms, uint8_t sweep_gen, uint8_t mux_idx,
                                         const kr_temp_snapshot_t *temp,
                                         kr_can_frame_t *out) {
    uint8_t k;
    uint8_t flags = (uint8_t)(sweep_gen & 0x0FU);
    uint16_t act = (temp != NULL) ? temp->active_sensor_count : 0U;
    if ((out == NULL) || (mux_idx >= KR_CAN_TEMP_SWEEP_MAX)) {
        return KR_ERR_INVALID_ARG;
    }
    if (act > KR_MAX_TEMP_SENSORS) {
        act = KR_MAX_TEMP_SENSORS;
    }
    init_std_frame(KR_CAN_ID_KR_TEMP_BULK_DATA, now_ms, out);
    out->data[0] = mux_idx;
    if (((uint16_t)mux_idx * 3U + 3U) > act) {
        flags |= 0x80U;
    }
    for (k = 0U; k < 3U; k++) {
        uint16_t ch = (uint16_t)((uint16_t)mux_idx * 3U + k);
        int16_t td = KR_CAN_INV_I16;
        if ((temp != NULL) && (ch < act) && sg_bit_test(temp->valid_bitmap, ch) &&
            (temp->temp_ddegc[ch] != KR_CAN_INV_I16)) {
            td = temp->temp_ddegc[ch];
            flags |= (uint8_t)(1U << (4U + k));
        }
        put_i16_le(out->data, (size_t)(2U + (k * 2U)), td);
    }
    out->data[1] = flags;
    return KR_OK;
}

kr_status_t kr_can_encode_fault_event(uint32_t now_ms, const kr_fault_event_t *evt,
                                      uint8_t seq_lsb, kr_can_frame_t *out) {
    int16_t val_i16 = KR_CAN_INV_I16;
    const kr_fault_meta_t *meta;
    if ((out == NULL) || (evt == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_FAULT_EVENT, now_ms, out);
    meta = kr_fault_get_meta((kr_fault_id_t)evt->fault_id);
    if ((evt->meas_value > (int32_t)KR_CAN_INV_I16) && (evt->meas_value <= (int32_t)INT16_MAX)) {
        val_i16 = (int16_t)evt->meas_value;
    }
    out->data[0] = (uint8_t)evt->fault_id;
    out->data[1] = (uint8_t)(((uint8_t)evt->event_type & 0x0FU) | (((uint8_t)meta->severity & 0x0FU) << 4U));
    put_u16_le(out->data, 2U, evt->channel_or_dev);
    put_i16_le(out->data, 4U, val_i16);
    out->data[6] = (uint8_t)((evt->bms_state & 0x0FU) | (((uint8_t)evt->meas_validity & 0x0FU) << 4U));
    out->data[7] = seq_lsb;
    return KR_OK;
}

kr_status_t kr_can_encode_build_identity(uint32_t now_ms, const kr_can_service_inputs_t *in,
                                         kr_can_frame_t *out) {
    uint8_t f4 = 0U;
    uint16_t crc16 = 0U;
    uint8_t backend = 0U;
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    init_std_frame(KR_CAN_ID_KR_BUILD_IDENTITY, now_ms, out);
    out->data[0] = KR_CAN_PROTO_MAJOR;
    out->data[1] = KR_CAN_PROTO_MINOR;
    if (in != NULL) {
        out->data[2] = (uint8_t)((in->fw_major & 0x0FU) | ((in->fw_minor & 0x0FU) << 4U));
        out->data[3] = in->fw_patch;
        if (in->is_target_hw) { f4 |= 0x08U; }
        if (in->sys_cfg != NULL) {
            f4 |= (uint8_t)(in->sys_cfg->hw.origin & 0x07U);
            if (in->sys_cfg->calib.calibrated)                   { f4 |= 0x10U; }
            if (in->sys_cfg->safety.limits_verified_for_target_hw) { f4 |= 0x20U; }
            if (in->sys_cfg->hw.bal_hw_verified)                 { f4 |= 0x40U; }
            if (in->sys_cfg->hw.sdc_hw_buffer_verified)          { f4 |= 0x80U; }
            crc16 = (uint16_t)(in->sys_cfg->crc32 & 0xFFFFUL);
            backend = (uint8_t)in->sys_cfg->hw.curr_backend;
        }
    }
    out->data[4] = f4;
    put_u16_le(out->data, 5U, crc16);
    out->data[7] = backend;
    return KR_OK;
}

kr_can_rx_verdict_t kr_can_validate_rx_frame(const kr_can_frame_t *frame) {
    if ((frame == NULL) || (frame->dlc != KR_CAN_MAX_DLC) || (frame->std_id > KR_CAN_STD_ID_MAX)) {
        return KR_CAN_RX_ERR_BAD_DLC;
    }
    switch (frame->std_id) {
        case KR_CAN_ID_KR_HEARTBEAT:
        case KR_CAN_ID_KR_BUILD_IDENTITY:
            if (frame->data[0] != KR_CAN_PROTO_MAJOR) {
                return KR_CAN_RX_ERR_UNSUPPORTED_PROTO;
            }
            if ((frame->std_id == KR_CAN_ID_KR_HEARTBEAT) &&
                (kr_can_crc8_j1850(frame->data, 7U) != frame->data[7])) {
                return KR_CAN_RX_ERR_CRC_MISMATCH;
            }
            return KR_CAN_RX_OK_READONLY_IGNORED;
        case KR_CAN_ID_KR_CURRENT_LIMITS:
        case KR_CAN_ID_KR_BMS_SHUTDOWN_STATE:
            if (kr_can_crc8_j1850(frame->data, 7U) != frame->data[7]) {
                return KR_CAN_RX_ERR_CRC_MISMATCH;
            }
            return KR_CAN_RX_OK_READONLY_IGNORED;
        case KR_CAN_ID_KR_SAFETY_FAULTS:
        case KR_CAN_ID_KR_PACK_ELECTRICAL:
        case KR_CAN_ID_KR_CELL_STATS:
        case KR_CAN_ID_KR_TEMP_STATS:
        case KR_CAN_ID_KR_ESTIMATION:
        case KR_CAN_ID_KR_BALANCING_STATUS:
        case KR_CAN_ID_KR_EXTERNAL_STATUS:
        case KR_CAN_ID_KR_ENERGY_CHARGE:
        case KR_CAN_ID_KR_SYSTEM_HEALTH:
        case KR_CAN_ID_KR_SEG_TELEMETRY_0:
        case KR_CAN_ID_KR_SEG_TELEMETRY_1:
        case KR_CAN_ID_KR_SEG_TELEMETRY_2:
        case KR_CAN_ID_KR_SEG_TELEMETRY_3:
        case KR_CAN_ID_KR_SEG_TELEMETRY_4:
        case KR_CAN_ID_KR_CELL_BULK_META:
        case KR_CAN_ID_KR_CELL_BULK_DATA:
        case KR_CAN_ID_KR_BAL_MASK_DATA:
        case KR_CAN_ID_KR_TEMP_BULK_META:
        case KR_CAN_ID_KR_TEMP_BULK_DATA:
        case KR_CAN_ID_KR_FAULT_EVENT:
            return KR_CAN_RX_OK_READONLY_IGNORED;
        default:
            return KR_CAN_RX_ERR_UNSUPPORTED_ID;
    }
}
