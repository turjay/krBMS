// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_soa.c
 * @brief Deterministic integer Safe Operating Area (SOA) evaluator.
 */

#include "kr_soa.h"
#include "kr_meas_val.h"

#include <string.h>

static bool test_bitmap(const uint32_t *bm, uint16_t bit_idx) {
    uint16_t w = (uint16_t)(bit_idx >> 5U);
    uint16_t b = (uint16_t)(bit_idx & 31U);
    return ((bm[w] >> b) & 1UL) != 0UL;
}

static void evaluate_cells_soa(uint32_t now_ms,
                               const kr_cfg_bundle_t *cfg,
                               const kr_cell_v_snapshot_t *cell_v,
                               kr_soa_result_t *out) {
    const kr_safety_cfg_t *sc = &cfg->safety;
    kr_meas_status_t fresh_st = KR_MEAS_INVALID;
    bool all_valid = true;
    bool any_ow = false;
    bool ov_hit = false;
    bool uv_hit = false;
    bool ov_clear = true;
    bool uv_clear = true;
    uint16_t i;

    if ((sc->cell_ov_trip_mv == 0U) || (sc->cell_uv_trip_mv == 0U) ||
        (sc->cell_ov_clear_mv >= sc->cell_ov_trip_mv) ||
        (sc->cell_uv_trip_mv >= sc->cell_uv_clear_mv)) {
        out->cell_ov_status = KR_SOA_UNKNOWN_LIMIT;
        out->cell_uv_status = KR_SOA_UNKNOWN_LIMIT;
        out->cell_v_stale_or_invalid = true;
        return;
    }

    if (cell_v == NULL) {
        out->cell_ov_status = KR_SOA_MISSING_MEAS;
        out->cell_uv_status = KR_SOA_MISSING_MEAS;
        out->cell_freshness = KR_SOA_MISSING_MEAS;
        out->cell_v_stale_or_invalid = true;
        return;
    }

    /* Check domain freshness at consumption + config identity */
    if ((kr_meas_eval_freshness_ms(now_ms, cell_v->acq_timestamp_ms,
                                   sc->cell_v_freshness_ms,
                                   (cell_v->valid_count > 0U) || cell_v->complete ||
                                       (cell_v->overall_status == KR_MEAS_STALE),
                                   &fresh_st) != KR_OK) ||
        (cell_v->cfg_crc32 != cfg->crc32)) {
        out->cell_freshness = KR_SOA_INVALID_MEAS;
        out->cell_v_stale_or_invalid = true;
    } else if ((fresh_st == KR_MEAS_STALE) || (cell_v->overall_status == KR_MEAS_STALE)) {
        out->cell_freshness = KR_SOA_STALE_MEAS;
        out->cell_v_stale_or_invalid = true;
    } else {
        out->cell_freshness = KR_SOA_OK;
    }

    if (cell_v->afe_comm_status == KR_COMM_FAULT) {
        out->cell_v_stale_or_invalid = true;
    }

    /* Inspect every individual 130s series group directly (never trust aggregate min/max alone) */
    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        bool ow = test_bitmap(cell_v->open_wire_bitmap, i);
        bool valid = test_bitmap(cell_v->valid_bitmap, i);

        if (ow) {
            if (!any_ow) {
                out->ow_sg_idx = i;
            }
            any_ow = true;
            all_valid = false;
            continue;
        }
        if (!valid) {
            all_valid = false;
            continue;
        }

        {
            uint16_t mv = cell_v->cell_mv[i];
            if (mv > sc->cell_ov_trip_mv) {
                if (!ov_hit) {
                    out->ov_sg_idx = i;
                    out->off_cell_mv = mv;
                }
                ov_hit = true;
            }
            if (mv > sc->cell_ov_clear_mv) {
                ov_clear = false;
            }
            if (mv < sc->cell_uv_trip_mv) {
                if (!uv_hit) {
                    out->uv_sg_idx = i;
                    out->off_cell_mv = mv;
                }
                uv_hit = true;
            }
            if (mv < sc->cell_uv_clear_mv) {
                uv_clear = false;
            }
        }
    }

    if (!cell_v->complete || (cell_v->valid_count != KR_PACK_SERIES_GROUPS) ||
        (cell_v->overall_status != KR_MEAS_VALID)) {
        all_valid = false;
    }

    out->open_wire_cell_asserted = any_ow;
    out->cell_ov_asserted = ov_hit;
    out->cell_uv_asserted = uv_hit;
    out->cell_v_obs_valid = (all_valid && (out->cell_freshness == KR_SOA_OK));
    out->cell_ov_within_clear = (out->cell_v_obs_valid && ov_clear && !ov_hit);
    out->cell_uv_within_clear = (out->cell_v_obs_valid && uv_clear && !uv_hit);

    if (!all_valid && !out->cell_v_stale_or_invalid) {
        out->cell_v_stale_or_invalid = true;
    }

    if (ov_hit) {
        out->cell_ov_status = KR_SOA_VIOLATION;
    } else if (out->cell_freshness == KR_SOA_STALE_MEAS) {
        out->cell_ov_status = KR_SOA_STALE_MEAS;
    } else if (!all_valid || (out->cell_freshness != KR_SOA_OK)) {
        out->cell_ov_status = KR_SOA_INVALID_MEAS;
    } else {
        out->cell_ov_status = KR_SOA_OK;
    }

    if (uv_hit) {
        out->cell_uv_status = KR_SOA_VIOLATION;
    } else if (out->cell_freshness == KR_SOA_STALE_MEAS) {
        out->cell_uv_status = KR_SOA_STALE_MEAS;
    } else if (!all_valid || (out->cell_freshness != KR_SOA_OK)) {
        out->cell_uv_status = KR_SOA_INVALID_MEAS;
    } else {
        out->cell_uv_status = KR_SOA_OK;
    }
}

static void evaluate_temp_soa(uint32_t now_ms,
                              const kr_cfg_bundle_t *cfg,
                              const kr_temp_snapshot_t *temp,
                              bool is_charging,
                              kr_soa_result_t *out) {
    const kr_safety_cfg_t *sc = &cfg->safety;
    kr_meas_status_t fresh_st = KR_MEAS_INVALID;
    bool all_valid = true;
    bool any_os = false;
    bool ot_d = false;
    bool ot_c = false;
    bool ut_d = false;
    bool ut_c = false;
    bool within_clear = true;

    if (!cfg->calib.calibrated || (cfg->calib.temp_method == KR_TEMP_CONV_NONE)) {
        out->cell_ot_status = KR_SOA_UNCALIBRATED;
        out->cell_ut_status = KR_SOA_UNCALIBRATED;
        out->temp_stale_or_invalid = true;
        return;
    }

    if ((sc->required_temp_sensors == 0U) ||
        (sc->cell_ot_discharge_clear_ddegc >= sc->cell_ot_discharge_ddegc) ||
        (sc->cell_ut_charge_ddegc >= sc->cell_ut_charge_clear_ddegc)) {
        out->cell_ot_status = KR_SOA_UNKNOWN_LIMIT;
        out->cell_ut_status = KR_SOA_UNKNOWN_LIMIT;
        out->temp_stale_or_invalid = true;
        return;
    }

    if (temp == NULL) {
        out->cell_ot_status = KR_SOA_MISSING_MEAS;
        out->cell_ut_status = KR_SOA_MISSING_MEAS;
        out->temp_freshness = KR_SOA_MISSING_MEAS;
        out->temp_stale_or_invalid = true;
        return;
    }

    if ((kr_meas_eval_freshness_ms(now_ms, temp->acq_timestamp_ms,
                                   sc->temp_freshness_ms,
                                   (temp->valid_count > 0U) || temp->complete ||
                                       (temp->overall_status == KR_MEAS_STALE),
                                   &fresh_st) != KR_OK) ||
        (temp->cfg_crc32 != cfg->crc32)) {
        out->temp_freshness = KR_SOA_INVALID_MEAS;
        out->temp_stale_or_invalid = true;
    } else if ((fresh_st == KR_MEAS_STALE) || (temp->overall_status == KR_MEAS_STALE)) {
        out->temp_freshness = KR_SOA_STALE_MEAS;
        out->temp_stale_or_invalid = true;
    } else {
        out->temp_freshness = KR_SOA_OK;
    }

    if ((temp->active_sensor_count < sc->required_temp_sensors) ||
        (temp->active_sensor_count > KR_MAX_TEMP_SENSORS) ||
        !temp->complete ||
        (temp->valid_count != temp->active_sensor_count) ||
        (temp->overall_status != KR_MEAS_VALID)) {
        all_valid = false;
    }

    {
        uint16_t i;
        uint16_t scan_cnt = (temp->active_sensor_count <= KR_MAX_TEMP_SENSORS)
                                ? temp->active_sensor_count
                                : KR_MAX_TEMP_SENSORS;
        for (i = 0U; i < scan_cnt; i++) {
            bool os = test_bitmap(temp->open_short_bitmap, i);
            bool valid = test_bitmap(temp->valid_bitmap, i);

            if (os) {
                if (!any_os) {
                    out->bad_ntc_sensor_idx = i;
                }
                any_os = true;
                all_valid = false;
                continue;
            }
            if (!valid) {
                all_valid = false;
                continue;
            }

            {
                int16_t t = temp->temp_ddegc[i];
                if (t > sc->cell_ot_discharge_ddegc) {
                    if (!ot_d) {
                        out->ot_sensor_idx = i;
                        out->off_temp_ddegc = t;
                    }
                    ot_d = true;
                }
                if (is_charging && (t > sc->cell_ot_charge_ddegc)) {
                    if (!ot_c && !ot_d) {
                        out->ot_sensor_idx = i;
                        out->off_temp_ddegc = t;
                    }
                    ot_c = true;
                }
                if (t < sc->cell_ut_discharge_ddegc) {
                    if (!ut_d) {
                        out->ut_sensor_idx = i;
                        out->off_temp_ddegc = t;
                    }
                    ut_d = true;
                }
                if (is_charging && (t < sc->cell_ut_charge_ddegc)) {
                    if (!ut_c && !ut_d) {
                        out->ut_sensor_idx = i;
                        out->off_temp_ddegc = t;
                    }
                    ut_c = true;
                }
                if ((t > sc->cell_ot_discharge_clear_ddegc) ||
                    (t < sc->cell_ut_discharge_clear_ddegc) ||
                    (is_charging && ((t > sc->cell_ot_charge_clear_ddegc) ||
                                     (t < sc->cell_ut_charge_clear_ddegc)))) {
                    within_clear = false;
                }
            }
        }
    }

    out->open_short_ntc_asserted = any_os;
    out->cell_ot_disch_asserted = ot_d;
    out->cell_ot_chg_asserted = ot_c;
    out->cell_ut_disch_asserted = ut_d;
    out->cell_ut_chg_asserted = ut_c;
    out->temp_obs_valid = (all_valid && (out->temp_freshness == KR_SOA_OK));
    out->cell_temp_within_clear = (out->temp_obs_valid && within_clear && !ot_d && !ot_c && !ut_d && !ut_c);

    if (!all_valid) {
        out->temp_stale_or_invalid = true;
    }

    if (ot_d || ot_c) {
        out->cell_ot_status = KR_SOA_VIOLATION;
    } else if (out->temp_freshness == KR_SOA_STALE_MEAS) {
        out->cell_ot_status = KR_SOA_STALE_MEAS;
    } else if (!all_valid || (out->temp_freshness != KR_SOA_OK)) {
        out->cell_ot_status = KR_SOA_INVALID_MEAS;
    } else {
        out->cell_ot_status = KR_SOA_OK;
    }

    if (ut_d || ut_c) {
        out->cell_ut_status = KR_SOA_VIOLATION;
    } else if (out->temp_freshness == KR_SOA_STALE_MEAS) {
        out->cell_ut_status = KR_SOA_STALE_MEAS;
    } else if (!all_valid || (out->temp_freshness != KR_SOA_OK)) {
        out->cell_ut_status = KR_SOA_INVALID_MEAS;
    } else {
        out->cell_ut_status = KR_SOA_OK;
    }
}

static void evaluate_pack_soa(uint32_t now_ms,
                              const kr_cfg_bundle_t *cfg,
                              const kr_pack_snapshot_t *pack,
                              kr_soa_result_t *out) {
    const kr_safety_cfg_t *sc = &cfg->safety;
    kr_meas_status_t fresh_st = KR_MEAS_INVALID;
    bool curr_valid;

    if (!cfg->calib.calibrated) {
        out->pack_oc_disch_status = KR_SOA_UNCALIBRATED;
        out->pack_oc_chg_status = KR_SOA_UNCALIBRATED;
        out->pack_plaus_status = KR_SOA_UNCALIBRATED;
        out->pack_stale_or_invalid = true;
        return;
    }

    if ((sc->pack_oc_discharge_ma <= 0L) || (sc->pack_oc_charge_ma >= 0L)) {
        out->pack_oc_disch_status = KR_SOA_UNKNOWN_LIMIT;
        out->pack_oc_chg_status = KR_SOA_UNKNOWN_LIMIT;
        out->pack_stale_or_invalid = true;
        return;
    }

    if (pack == NULL) {
        out->pack_oc_disch_status = KR_SOA_MISSING_MEAS;
        out->pack_oc_chg_status = KR_SOA_MISSING_MEAS;
        out->pack_freshness = KR_SOA_MISSING_MEAS;
        out->pack_stale_or_invalid = true;
        return;
    }

    if ((kr_meas_eval_freshness_ms(now_ms, pack->curr_acq_timestamp_ms,
                                   sc->pack_vi_freshness_ms,
                                   (pack->curr_status == KR_MEAS_VALID) ||
                                       (pack->curr_status == KR_MEAS_STALE),
                                   &fresh_st) != KR_OK) ||
        (pack->cfg_crc32 != cfg->crc32)) {
        out->pack_freshness = KR_SOA_INVALID_MEAS;
        out->pack_stale_or_invalid = true;
    } else if ((fresh_st == KR_MEAS_STALE) || (pack->curr_status == KR_MEAS_STALE)) {
        out->pack_freshness = KR_SOA_STALE_MEAS;
        out->pack_stale_or_invalid = true;
    } else {
        out->pack_freshness = KR_SOA_OK;
    }

    curr_valid = ((pack->curr_status == KR_MEAS_VALID) &&
                  (out->pack_freshness == KR_SOA_OK) &&
                  (pack->pack_comm_status != KR_COMM_FAULT));

    if (!curr_valid && (pack->curr_status != KR_MEAS_STALE)) {
        out->curr_sensor_loss_asserted = true;
        out->pack_stale_or_invalid = true;
    }

    out->curr_obs_valid = curr_valid;
    out->off_curr_ma = pack->pack_curr_ma;
    out->off_pack_diff_mv = pack->pack_v_diff_mv;

    if (pack->oc_hw_alert_active) {
        if (curr_valid && (pack->pack_curr_ma < 0L)) {
            out->pack_oc_chg_asserted = true;
        } else {
            out->pack_oc_disch_asserted = true;
        }
    }

    if (curr_valid) {
        /* Exact integer bounds per pack current sign convention (+ discharge, - charge) */
        if (pack->pack_curr_ma > sc->pack_oc_discharge_ma) {
            out->pack_oc_disch_asserted = true;
        }
        if (pack->pack_curr_ma < sc->pack_oc_charge_ma) {
            out->pack_oc_chg_asserted = true;
        }
        out->pack_oc_within_clear =
            (!pack->oc_hw_alert_active &&
             (pack->pack_curr_ma <= sc->pack_oc_discharge_clear_ma) &&
             (pack->pack_curr_ma >= sc->pack_oc_charge_clear_ma));
    }

    out->pack_oc_disch_status = out->pack_oc_disch_asserted
                                    ? KR_SOA_VIOLATION
                                    : (curr_valid ? KR_SOA_OK : out->pack_freshness);
    out->pack_oc_chg_status = out->pack_oc_chg_asserted
                                  ? KR_SOA_VIOLATION
                                  : (curr_valid ? KR_SOA_OK : out->pack_freshness);

    /* Dual pack voltage plausibility cross-check (when HV divider is fitted & valid) */
    if ((pack->pack_v_hv_status == KR_MEAS_VALID) && pack->pack_v_sum_complete) {
        int32_t abs_diff = (pack->pack_v_diff_mv >= 0L)
                               ? pack->pack_v_diff_mv
                               : -pack->pack_v_diff_mv;
        if (!pack->pack_v_plausibility_ok || (abs_diff > (int32_t)sc->pack_v_plaus_tol_mv)) {
            out->meas_plaus_asserted = true;
            out->pack_plaus_status = KR_SOA_VIOLATION;
        } else {
            out->pack_plaus_status = KR_SOA_OK;
        }
    } else if (pack->pack_v_hv_status == KR_MEAS_OUT_OF_RANGE) {
        out->meas_plaus_asserted = true;
        out->pack_plaus_status = KR_SOA_INVALID_MEAS;
    } else {
        out->pack_plaus_status = KR_SOA_OK;
    }
}

kr_status_t kr_soa_evaluate(uint32_t now_ms,
                            const kr_cfg_bundle_t *cfg,
                            const kr_cell_v_snapshot_t *cell_v,
                            const kr_temp_snapshot_t *temp,
                            const kr_pack_snapshot_t *pack,
                            bool is_charging,
                            kr_soa_result_t *out) {
    if ((cfg == NULL) || (out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    memset(out, 0, sizeof(*out));
    evaluate_cells_soa(now_ms, cfg, cell_v, out);
    evaluate_temp_soa(now_ms, cfg, temp, is_charging, out);
    evaluate_pack_soa(now_ms, cfg, pack, out);

    if (out->cell_ov_asserted || out->cell_uv_asserted ||
        out->cell_ot_disch_asserted || out->cell_ot_chg_asserted ||
        out->cell_ut_disch_asserted || out->cell_ut_chg_asserted ||
        out->pack_oc_disch_asserted || out->pack_oc_chg_asserted ||
        out->meas_plaus_asserted) {
        out->overall_status = KR_SOA_VIOLATION;
    } else if (!cfg->calib.calibrated) {
        out->overall_status = KR_SOA_UNCALIBRATED;
    } else if (out->cell_v_stale_or_invalid || out->temp_stale_or_invalid || out->pack_stale_or_invalid) {
        out->overall_status = ((out->cell_freshness == KR_SOA_STALE_MEAS) ||
                               (out->temp_freshness == KR_SOA_STALE_MEAS) ||
                               (out->pack_freshness == KR_SOA_STALE_MEAS))
                                  ? KR_SOA_STALE_MEAS
                                  : KR_SOA_INVALID_MEAS;
    } else {
        out->overall_status = KR_SOA_OK;
    }

    return KR_OK;
}
