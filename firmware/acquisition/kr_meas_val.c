// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_meas_val.c
 * @brief Independent measurement validation, wide statistics, plausibility & freshness engine.
 */

#include "kr_meas_val.h"
#include "kr_timebase.h"

#include <string.h>

static void set_bitmap_bit(uint32_t *words, uint16_t word_count, uint16_t idx) {
    uint16_t w = (uint16_t)(idx / 32U);
    uint16_t b = (uint16_t)(idx % 32U);
    if (w < word_count) {
        words[w] |= (uint32_t)(1UL << b);
    }
}

kr_status_t kr_meas_uv_to_mv_rounded(int32_t uv,
                                     kr_meas_status_t in_status,
                                     uint16_t *mv_out,
                                     kr_meas_status_t *out_status) {
    if ((mv_out == NULL) || (out_status == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    *mv_out = 0U;
    if (in_status != KR_MEAS_VALID) {
        *out_status = in_status;
        return KR_OK;
    }

    if ((uv < KR_CELL_PLAUSIBLE_MIN_UV) || (uv > KR_CELL_PLAUSIBLE_MAX_UV)) {
        *out_status = KR_MEAS_OUT_OF_RANGE;
        return KR_OK;
    }

    /* Half-up rounding (+/-0.5 mV); valid OV/UV values remain KR_MEAS_VALID for SOA evaluation */
    *mv_out = (uint16_t)(((uint32_t)uv + 500UL) / 1000UL);
    *out_status = KR_MEAS_VALID;
    return KR_OK;
}

kr_status_t kr_meas_val_cell_redundancy(int32_t c_uv,
                                        int32_t s_uv,
                                        int32_t max_delta_uv,
                                        bool *consistent_out) {
    int64_t diff;

    if ((consistent_out == NULL) || (max_delta_uv < 0L)) {
        return KR_ERR_INVALID_ARG;
    }

    diff = (int64_t)c_uv - (int64_t)s_uv;
    if (diff < 0LL) {
        diff = -diff;
    }
    *consistent_out = (diff <= (int64_t)max_delta_uv);
    return KR_OK;
}

kr_status_t kr_meas_compute_cell_stats(const uint16_t cell_mv[KR_PACK_SERIES_GROUPS],
                                       const kr_meas_status_t sg_status[KR_PACK_SERIES_GROUPS],
                                       const bool open_wire_flags[KR_PACK_SERIES_GROUPS],
                                       kr_cell_v_snapshot_t *snap_io) {
    uint16_t i;
    uint64_t pack_sum = 0ULL;
    bool has_min_max = false;
    uint16_t v_cnt = 0U;
    uint16_t inv_cnt = 0U;
    uint16_t stale_cnt = 0U;
    bool seg_has_min[KR_PACK_SEGMENTS];

    if ((cell_mv == NULL) || (sg_status == NULL) || (snap_io == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    memset(snap_io->valid_bitmap, 0, sizeof(snap_io->valid_bitmap));
    memset(snap_io->open_wire_bitmap, 0, sizeof(snap_io->open_wire_bitmap));
    memset(snap_io->seg_sum_mv, 0, sizeof(snap_io->seg_sum_mv));
    memset(snap_io->seg_min_mv, 0, sizeof(snap_io->seg_min_mv));
    memset(snap_io->seg_max_mv, 0, sizeof(snap_io->seg_max_mv));
    memset(snap_io->seg_valid_count, 0, sizeof(snap_io->seg_valid_count));
    memset(seg_has_min, 0, sizeof(seg_has_min));

    snap_io->min_cell_mv = 0U;
    snap_io->max_cell_mv = 0U;
    snap_io->avg_cell_mv = 0U;
    snap_io->spread_mv = 0U;
    snap_io->min_cell_sg_idx = 0U;
    snap_io->max_cell_sg_idx = 0U;
    snap_io->pack_v_sum_mv = 0UL;

    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        uint8_t seg = (uint8_t)(i / KR_SEG_SERIES_GROUPS);
        snap_io->cell_mv[i] = cell_mv[i];

        if ((open_wire_flags != NULL) && open_wire_flags[i]) {
            set_bitmap_bit(snap_io->open_wire_bitmap, KR_BITMAP_WORDS_130, i);
        }

        if (sg_status[i] == KR_MEAS_VALID) {
            uint16_t v = cell_mv[i];
            set_bitmap_bit(snap_io->valid_bitmap, KR_BITMAP_WORDS_130, i);
            v_cnt++;
            pack_sum += (uint64_t)v;
            snap_io->seg_sum_mv[seg] += (uint32_t)v;
            snap_io->seg_valid_count[seg]++;

            if (!has_min_max) {
                snap_io->min_cell_mv = v;
                snap_io->max_cell_mv = v;
                snap_io->min_cell_sg_idx = (uint8_t)i;
                snap_io->max_cell_sg_idx = (uint8_t)i;
                has_min_max = true;
            } else {
                /* Strict < / > preserves deterministic lowest-index tie-break */
                if (v < snap_io->min_cell_mv) {
                    snap_io->min_cell_mv = v;
                    snap_io->min_cell_sg_idx = (uint8_t)i;
                }
                if (v > snap_io->max_cell_mv) {
                    snap_io->max_cell_mv = v;
                    snap_io->max_cell_sg_idx = (uint8_t)i;
                }
            }

            if (!seg_has_min[seg]) {
                snap_io->seg_min_mv[seg] = v;
                snap_io->seg_max_mv[seg] = v;
                seg_has_min[seg] = true;
            } else {
                if (v < snap_io->seg_min_mv[seg]) {
                    snap_io->seg_min_mv[seg] = v;
                }
                if (v > snap_io->seg_max_mv[seg]) {
                    snap_io->seg_max_mv[seg] = v;
                }
            }
        } else if (sg_status[i] == KR_MEAS_STALE) {
            stale_cnt++;
            snap_io->cell_mv[i] = 0U;
        } else {
            inv_cnt++;
            snap_io->cell_mv[i] = 0U;
            if (sg_status[i] == KR_MEAS_OPEN_WIRE) {
                set_bitmap_bit(snap_io->open_wire_bitmap, KR_BITMAP_WORDS_130, i);
            }
        }
    }

    snap_io->valid_count = v_cnt;
    snap_io->invalid_count = inv_cnt;
    snap_io->stale_count = stale_cnt;
    snap_io->complete = (v_cnt == KR_PACK_SERIES_GROUPS);
    snap_io->pack_v_sum_mv = (uint32_t)pack_sum;

    if (v_cnt > 0U) {
        snap_io->avg_cell_mv = (uint16_t)((pack_sum + ((uint64_t)v_cnt / 2ULL)) / (uint64_t)v_cnt);
        snap_io->spread_mv = (uint16_t)(snap_io->max_cell_mv - snap_io->min_cell_mv);
    }

    if (snap_io->complete) {
        snap_io->overall_status = KR_MEAS_VALID;
    } else if ((inv_cnt == 0U) && (stale_cnt > 0U)) {
        snap_io->overall_status = KR_MEAS_STALE;
    } else {
        snap_io->overall_status = KR_MEAS_INVALID;
    }
    return KR_OK;
}

kr_status_t kr_meas_compute_temp_stats(uint16_t active_sensor_count,
                                       const int16_t temp_ddegc[KR_MAX_TEMP_SENSORS],
                                       const kr_meas_status_t sensor_status[KR_MAX_TEMP_SENSORS],
                                       const uint8_t seg_assign[KR_MAX_TEMP_SENSORS],
                                       kr_temp_snapshot_t *snap_io) {
    uint16_t i;
    int64_t sum = 0LL;
    bool has_min_max = false;
    uint16_t v_cnt = 0U;
    uint16_t inv_cnt = 0U;
    uint16_t stale_cnt = 0U;
    bool seg_has_min[KR_PACK_SEGMENTS];

    if ((temp_ddegc == NULL) || (sensor_status == NULL) || (snap_io == NULL) ||
        (active_sensor_count > KR_MAX_TEMP_SENSORS)) {
        return KR_ERR_INVALID_ARG;
    }

    memset(snap_io->temp_ddegc, 0, sizeof(snap_io->temp_ddegc));
    memset(snap_io->valid_bitmap, 0, sizeof(snap_io->valid_bitmap));
    memset(snap_io->open_short_bitmap, 0, sizeof(snap_io->open_short_bitmap));
    memset(snap_io->seg_min_ddegc, 0, sizeof(snap_io->seg_min_ddegc));
    memset(snap_io->seg_max_ddegc, 0, sizeof(snap_io->seg_max_ddegc));
    memset(snap_io->seg_valid_count, 0, sizeof(snap_io->seg_valid_count));
    memset(seg_has_min, 0, sizeof(seg_has_min));

    snap_io->active_sensor_count = active_sensor_count;
    snap_io->min_temp_ddegc = 0;
    snap_io->max_temp_ddegc = 0;
    snap_io->avg_temp_ddegc = 0;
    snap_io->min_sensor_idx = 0U;
    snap_io->max_sensor_idx = 0U;

    for (i = 0U; i < active_sensor_count; i++) {
        kr_meas_status_t st = sensor_status[i];
        snap_io->temp_ddegc[i] = temp_ddegc[i];

        if (st == KR_MEAS_VALID) {
            int16_t t = temp_ddegc[i];
            set_bitmap_bit(snap_io->valid_bitmap, KR_BITMAP_WORDS_TEMP, i);
            v_cnt++;
            sum += (int64_t)t;

            if (!has_min_max) {
                snap_io->min_temp_ddegc = t;
                snap_io->max_temp_ddegc = t;
                snap_io->min_sensor_idx = (uint8_t)i;
                snap_io->max_sensor_idx = (uint8_t)i;
                has_min_max = true;
            } else {
                if (t < snap_io->min_temp_ddegc) {
                    snap_io->min_temp_ddegc = t;
                    snap_io->min_sensor_idx = (uint8_t)i;
                }
                if (t > snap_io->max_temp_ddegc) {
                    snap_io->max_temp_ddegc = t;
                    snap_io->max_sensor_idx = (uint8_t)i;
                }
            }

            if ((seg_assign != NULL) && (seg_assign[i] < KR_PACK_SEGMENTS)) {
                uint8_t seg = seg_assign[i];
                snap_io->seg_valid_count[seg]++;
                if (!seg_has_min[seg]) {
                    snap_io->seg_min_ddegc[seg] = t;
                    snap_io->seg_max_ddegc[seg] = t;
                    seg_has_min[seg] = true;
                } else {
                    if (t < snap_io->seg_min_ddegc[seg]) {
                        snap_io->seg_min_ddegc[seg] = t;
                    }
                    if (t > snap_io->seg_max_ddegc[seg]) {
                        snap_io->seg_max_ddegc[seg] = t;
                    }
                }
            }
        } else if (st == KR_MEAS_STALE) {
            stale_cnt++;
            snap_io->temp_ddegc[i] = 0;
        } else {
            inv_cnt++;
            snap_io->temp_ddegc[i] = 0;
            if ((st == KR_MEAS_OPEN_WIRE) || (st == KR_MEAS_SHORT_CIRCUIT)) {
                set_bitmap_bit(snap_io->open_short_bitmap, KR_BITMAP_WORDS_TEMP, i);
            }
        }
    }

    snap_io->valid_count = v_cnt;
    snap_io->invalid_count = inv_cnt;
    snap_io->stale_count = stale_cnt;
    snap_io->complete = ((active_sensor_count > 0U) && (v_cnt == active_sensor_count));

    if (v_cnt > 0U) {
        int64_t half = (int64_t)v_cnt / 2LL;
        snap_io->avg_temp_ddegc = (int16_t)((sum >= 0LL) ? ((sum + half) / (int64_t)v_cnt)
                                                         : ((sum - half) / (int64_t)v_cnt));
    }

    if (snap_io->complete) {
        snap_io->overall_status = KR_MEAS_VALID;
    } else if ((inv_cnt == 0U) && (stale_cnt > 0U)) {
        snap_io->overall_status = KR_MEAS_STALE;
    } else {
        snap_io->overall_status = KR_MEAS_INVALID;
    }
    return KR_OK;
}

kr_status_t kr_meas_val_pack_v_plausibility(uint32_t sum_mv,
                                            bool sum_complete,
                                            uint32_t sum_ts_ms,
                                            int32_t hv_mv,
                                            kr_meas_status_t hv_status,
                                            uint32_t hv_ts_ms,
                                            uint32_t max_skew_ms,
                                            int32_t max_diff_mv,
                                            bool *plausible_out,
                                            int32_t *diff_mv_out) {
    uint32_t skew_a;
    uint32_t skew_b;
    uint32_t skew;
    int64_t diff;
    int64_t abs_diff;

    if ((plausible_out == NULL) || (max_diff_mv < 0L) ||
        (kr_time_validate_interval_ms(max_skew_ms) != KR_OK)) {
        return KR_ERR_INVALID_ARG;
    }

    *plausible_out = false;
    if (diff_mv_out != NULL) {
        *diff_mv_out = 0L;
    }

    if (!sum_complete || (hv_status != KR_MEAS_VALID)) {
        return KR_OK;
    }

    diff = (int64_t)hv_mv - (int64_t)sum_mv;
    if (diff_mv_out != NULL) {
        *diff_mv_out = (int32_t)diff;
    }

    skew_a = kr_time_elapsed_ms(hv_ts_ms, sum_ts_ms);
    skew_b = kr_time_elapsed_ms(sum_ts_ms, hv_ts_ms);
    skew = (skew_a <= skew_b) ? skew_a : skew_b;
    if (skew > max_skew_ms) {
        return KR_OK;
    }

    abs_diff = (diff >= 0LL) ? diff : -diff;
    *plausible_out = (abs_diff <= (int64_t)max_diff_mv);
    return KR_OK;
}

kr_status_t kr_meas_eval_freshness_ms(uint32_t now_ms,
                                      uint32_t acq_timestamp_ms,
                                      uint32_t max_age_ms,
                                      bool has_sample,
                                      kr_meas_status_t *status_out) {
    uint32_t age;

    if (status_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (kr_time_validate_interval_ms(max_age_ms) != KR_OK) {
        *status_out = KR_MEAS_INVALID;
        return KR_ERR_INVALID_ARG;
    }
    if (!has_sample) {
        *status_out = KR_MEAS_INVALID;
        return KR_OK;
    }

    age = kr_time_elapsed_ms(now_ms, acq_timestamp_ms);
    /* Reject future/inconsistent timestamp (> 2^31-1 wrap half-range) */
    if (age > KR_TIMEBASE_MAX_INTERVAL_MS) {
        *status_out = KR_MEAS_INVALID;
        return KR_ERR_INVALID_DATA;
    }

    *status_out = (age <= max_age_ms) ? KR_MEAS_VALID : KR_MEAS_STALE;
    return KR_OK;
}
