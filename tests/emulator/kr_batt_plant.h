// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_batt_plant.h
 * @brief Host-Only Synthetic 130s4p Battery Measurement Plant.
 *
 * All parameters, cell distributions, NTC pull-up models, and noise/offset values are
 * explicitly labeled SIMULATION_ONLY. Not a validated electrochemical model (belongs to pack estimation).
 */

#ifndef KR_BATT_PLANT_H
#define KR_BATT_PLANT_H

#include "kr_adi_emulator.h"
#include "kr_afe_acq.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Synthetic cell/pack test profile selectors. */
typedef enum {
    KR_PLANT_PROF_NOMINAL_BALANCED = 0U,
    KR_PLANT_PROF_IMBALANCE = 1U,
    KR_PLANT_PROF_CELL_OV = 2U,
    KR_PLANT_PROF_CELL_UV = 3U,
    KR_PLANT_PROF_DISCHARGE = 4U,
    KR_PLANT_PROF_CHARGE = 5U,
    KR_PLANT_PROF_SIGN_REVERSAL = 6U,
    KR_PLANT_PROF_TEMP_RISE = 7U,
    KR_PLANT_PROF_NTC_OPEN = 8U,
    KR_PLANT_PROF_NTC_SHORT = 9U,
    KR_PLANT_PROF_PACK_V_DISAGREE = 10U
} kr_plant_profile_t;

/** @brief Synthetic measurement plant instance driving `kr_adi_emulator` & sim pack inputs. */
typedef struct {
    bool initialized;
    int32_t sim_cell_uv[KR_PACK_SERIES_GROUPS];
    int16_t sim_temp_ddegc[KR_MAX_TEMP_SENSORS];
    int32_t sim_pack_curr_ma;
    int32_t sim_hv_node_mv;
    uint16_t temp_count;
    int32_t temp_offset_ddegc;
    int32_t cell_offset_uv;
} kr_batt_plant_t;

/** @brief Initialize plant with a balanced nominal 130s4p synthetic battery (`3650 mV`, `25.0 degC`). */
void kr_batt_plant_init(kr_batt_plant_t *plant, uint16_t temp_sensor_count);

/** @brief Configure one of the repeatable scenario profiles. */
void kr_batt_plant_apply_profile(kr_batt_plant_t *plant, kr_plant_profile_t profile);

/**
 * @brief Synchronize synthetic cell voltages, S-ADC shadows, VREF2, and synthetic NTC GPIO
 *        voltages (Beta 10k/10k/3977K simulation curve) into `emu` and pack inputs.
 */
void kr_batt_plant_sync_to_emulator(const kr_batt_plant_t *plant,
                                    const kr_adi_chain_cfg_t *chain_cfg,
                                    const kr_acq_temp_sensor_map_t *temp_map,
                                    uint16_t temp_map_count,
                                    const kr_calib_cfg_t *sim_calib,
                                    kr_adi_emu_t *emu,
                                    uint32_t now_ms,
                                    kr_acq_sim_pack_in_t *pack_in_out);

/** @brief Build a host-only simulation temperature sensor mapping (non-MUX direct AUX). */
void kr_batt_plant_build_sim_temp_map(kr_acq_temp_sensor_map_t *map_out,
                                      uint16_t sensor_count,
                                      uint8_t afe_count);

/**
 * @brief Simulation-only passive discharge & thermal bump step.
 * @note Uses strictly synthetic bleed/thermal rates; never target code.
 */
void kr_batt_plant_step_bal_sim(kr_batt_plant_t *plant,
                                const uint32_t active_sg_mask[KR_BITMAP_WORDS_130],
                                float32_t dt_s);

#ifdef __cplusplus
}
#endif

#endif /* KR_BATT_PLANT_H */
