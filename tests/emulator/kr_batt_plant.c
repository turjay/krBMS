// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_batt_plant.c
 * @brief Host-only synthetic 130s4p measurement plant for pipeline & SIL scenarios.
 */

#include "kr_batt_plant.h"

#include <math.h>
#include <string.h>

static int16_t uv_to_6830b_raw(int32_t uv) {
    int32_t diff = uv - INT32_C(1500000);
    int32_t raw = (diff >= INT32_C(0)) ? ((diff + INT32_C(75)) / INT32_C(150)) : ((diff - INT32_C(75)) / INT32_C(150));
    return (int16_t)raw;
}

static int16_t temp_ddegc_to_gpio_raw(int16_t temp_ddegc,
                                       int32_t vref2_uv,
                                       const kr_calib_cfg_t *calib) {
    float32_t t_k;
    float32_t r_ntc;
    float32_t ratio;
    int32_t gpio_uv;

    if ((calib == NULL) || (!calib->calibrated) || (calib->ntc_r25_ohm == 0UL) ||
        (calib->ntc_pullup_rp_ohm == 0UL) || (calib->ntc_beta_k <= 0.0f)) {
        return KR_6830B_RAW_INVALID_SENTINEL;
    }

    t_k = ((float32_t)temp_ddegc * 0.1f) + 273.15f;
    r_ntc = (float32_t)calib->ntc_r25_ohm *
            expf(calib->ntc_beta_k * ((1.0f / t_k) - (1.0f / 298.15f)));
    ratio = r_ntc / ((float32_t)calib->ntc_pullup_rp_ohm + r_ntc);
    gpio_uv = (int32_t)(ratio * (float32_t)vref2_uv);
    return uv_to_6830b_raw(gpio_uv);
}

void kr_batt_plant_init(kr_batt_plant_t *plant, uint16_t temp_sensor_count) {
    uint16_t i;

    if (plant == NULL) {
        return;
    }
    memset(plant, 0, sizeof(*plant));
    plant->initialized = true;
    plant->temp_count = (temp_sensor_count > KR_MAX_TEMP_SENSORS)
                            ? KR_MAX_TEMP_SENSORS
                            : temp_sensor_count;

    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        plant->sim_cell_uv[i] = 3650000L;
    }
    for (i = 0U; i < plant->temp_count; i++) {
        plant->sim_temp_ddegc[i] = 250; /* 25.0 degC */
    }
    plant->sim_pack_curr_ma = 0L;
    plant->sim_hv_node_mv = 4745L; /* 474,500 mV with synthetic 100:1 gain */
}

void kr_batt_plant_apply_profile(kr_batt_plant_t *plant, kr_plant_profile_t profile) {
    uint16_t i;

    if ((plant == NULL) || (!plant->initialized)) {
        return;
    }

    /* Start from nominal baseline before applying profile delta */
    kr_batt_plant_init(plant, plant->temp_count);

    switch (profile) {
    case KR_PLANT_PROF_NOMINAL_BALANCED:
        break;

    case KR_PLANT_PROF_IMBALANCE:
        for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
            plant->sim_cell_uv[i] = INT32_C(3600000) + ((int32_t)(i % 13U) * INT32_C(15000));
        }
        break;

    case KR_PLANT_PROF_CELL_OV:
        plant->sim_cell_uv[17] = 4320000L; /* Valid EXTREME overvoltage (4.32 V) */
        break;

    case KR_PLANT_PROF_CELL_UV:
        plant->sim_cell_uv[99] = 2250000L; /* Valid EXTREME undervoltage (2.25 V) */
        break;

    case KR_PLANT_PROF_DISCHARGE:
        plant->sim_pack_curr_ma = 125000L; /* +125.0 A discharge */
        break;

    case KR_PLANT_PROF_CHARGE:
        plant->sim_pack_curr_ma = -42000L; /* -42.0 A charge/regen */
        break;

    case KR_PLANT_PROF_SIGN_REVERSAL:
        plant->sim_pack_curr_ma = -15500L;
        break;

    case KR_PLANT_PROF_TEMP_RISE:
        for (i = 0U; i < plant->temp_count; i++) {
            plant->sim_temp_ddegc[i] = (int16_t)(480 + (int16_t)((i % 5U) * 30U));
        }
        break;

    case KR_PLANT_PROF_PACK_V_DISAGREE:
        plant->sim_hv_node_mv = 4500L; /* 450,000 mV vs 474,500 mV sum (~24.5 V mismatch) */
        break;

    case KR_PLANT_PROF_NTC_OPEN:
    case KR_PLANT_PROF_NTC_SHORT:
    default:
        break;
    }
}

void kr_batt_plant_sync_to_emulator(const kr_batt_plant_t *plant,
                                    const kr_adi_chain_cfg_t *chain_cfg,
                                    const kr_acq_temp_sensor_map_t *temp_map,
                                    uint16_t temp_map_count,
                                    const kr_calib_cfg_t *sim_calib,
                                    kr_adi_emu_t *emu,
                                    uint32_t now_ms,
                                    kr_acq_sim_pack_in_t *pack_in_out) {
    uint8_t d;
    uint16_t i;
    int32_t vref2_uv = 3000000L;

    if ((plant == NULL) || (chain_cfg == NULL) || (emu == NULL)) {
        return;
    }

    for (d = 0U; d < chain_cfg->device_count; d++) {
        emu->devs[d].vref2_raw = uv_to_6830b_raw(vref2_uv);
        if (chain_cfg->devices[d].variant == KR_ADI_DEV_ADBMS6830B) {
            uint8_t ch;
            for (ch = 0U; ch < KR_6830B_CELL_CHANNELS; ch++) {
                if ((((unsigned int)chain_cfg->devices[d].cell_map.active_mask >> ch) & 1U) != 0U) {
                    int16_t sg = chain_cfg->devices[d].cell_map.local_to_pack_sg[ch];
                    if ((sg >= 0) && ((uint16_t)sg < KR_PACK_SERIES_GROUPS)) {
                        int32_t uv = plant->sim_cell_uv[sg] + plant->cell_offset_uv;
                        int16_t raw = uv_to_6830b_raw(uv);
                        emu->devs[d].cell_raw[ch] = raw;
                        emu->devs[d].s_cell_raw[ch] = raw;
                    }
                }
            }
        }
    }

    if ((temp_map != NULL) && (sim_calib != NULL)) {
        for (i = 0U; (i < temp_map_count) && (i < plant->temp_count); i++) {
            const kr_acq_temp_sensor_map_t *tm = &temp_map[i];
            if (tm->active && !tm->mux_present &&
                (tm->dev_idx < emu->dev_count) && (tm->aux_ch < KR_6830B_AUX_CHANNELS)) {
                int16_t t_eff = (int16_t)(plant->sim_temp_ddegc[i] + (int16_t)plant->temp_offset_ddegc);
                emu->devs[tm->dev_idx].gpio_raw[tm->aux_ch] =
                    temp_ddegc_to_gpio_raw(t_eff, vref2_uv, sim_calib);
            }
        }
    }

    if (pack_in_out != NULL) {
        pack_in_out->valid = true;
        pack_in_out->raw_curr_input = plant->sim_pack_curr_ma;
        pack_in_out->hall_vref_mv = 2500U;
        pack_in_out->hv_divider_node_mv = plant->sim_hv_node_mv;
        pack_in_out->hw_oc_asserted = false;
        pack_in_out->acq_timestamp_ms = now_ms;
    }
}

void kr_batt_plant_build_sim_temp_map(kr_acq_temp_sensor_map_t *map_out,
                                      uint16_t sensor_count,
                                      uint8_t afe_count) {
    uint16_t i;
    if ((map_out == NULL) || (afe_count == 0U)) {
        return;
    }
    if (sensor_count > KR_MAX_TEMP_SENSORS) {
        sensor_count = KR_MAX_TEMP_SENSORS;
    }
    memset(map_out, 0, (size_t)sensor_count * sizeof(kr_acq_temp_sensor_map_t));
    for (i = 0U; i < sensor_count; i++) {
        map_out[i].active = true;
        map_out[i].mux_present = false;
        map_out[i].dev_idx = (uint8_t)(i % afe_count);
        map_out[i].aux_ch = (uint8_t)((i / afe_count) % KR_6830B_AUX_CHANNELS);
        map_out[i].segment_index = (uint8_t)((i / 8U) % KR_PACK_SEGMENTS);
        map_out[i].covered_cell_count = 4U;
    }
}

void kr_batt_plant_step_bal_sim(kr_batt_plant_t *plant,
                                const uint32_t active_sg_mask[KR_BITMAP_WORDS_130],
                                float32_t dt_s) {
    uint16_t i;
    uint16_t act_cnt = 0U;
    int32_t dv_uv;

    if ((plant == NULL) || (!plant->initialized) || (active_sg_mask == NULL) || (dt_s <= 0.0f)) {
        return;
    }

    /* Strictly SYNTHETIC bleed droop (~150 uV/s) for closed-loop host SIL convergence check */
    dv_uv = (int32_t)(150.0f * dt_s);
    if (dv_uv < 1L) {
        dv_uv = 1L;
    }
    for (i = 0U; i < KR_PACK_SERIES_GROUPS; i++) {
        if (((active_sg_mask[i >> 5U] >> (i & 31U)) & UINT32_C(1)) != UINT32_C(0)) {
            act_cnt++;
            if (plant->sim_cell_uv[i] > (INT32_C(2600000) + dv_uv)) {
                plant->sim_cell_uv[i] -= dv_uv;
            }
        }
    }
    /* Synthetic tiny heat rise while channels bleed (never claims hardware thermal rating) */
    if (act_cnt > 0U) {
        for (i = 0U; i < plant->temp_count; i++) {
            if (plant->sim_temp_ddegc[i] < 420) {
                plant->sim_temp_ddegc[i] = (int16_t)(plant->sim_temp_ddegc[i] + 1);
            }
        }
    }
}
