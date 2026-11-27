// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_app_runtime.h
 * @brief Deterministic 12-stage boot lifecycle & 6-task portable runtime orchestrator.
 *
 * Separates target hardware gating (`is_target_hw = true`, physical outputs disabled until unverified hardware interfaces)
 * from integrated host/SIL simulation mode while executing the exact same core firmware logic
 * and holding a single shared immutable runtime configuration bundle (`~3.2 KiB` SRAM1 saved).
 */

#ifndef KR_APP_RUNTIME_H
#define KR_APP_RUNTIME_H

#include "kr_adi_chain.h"
#include "kr_afe_acq.h"
#include "kr_can.h"
#include "kr_cfg.h"
#include "kr_data_mgr.h"
#include "kr_diag_log.h"
#include "kr_platform.h"
#include "kr_safety.h"
#include "kr_sys_mon.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Explicit 12-stage boot & initialization lifecycle. */
typedef enum {
    KR_BOOT_RESET = 0U,
    KR_BOOT_CLOCK_INIT = 1U,
    KR_BOOT_MEM_INIT = 2U,
    KR_BOOT_PLATFORM_CAP_CHECK = 3U,
    KR_BOOT_CFG_VALIDATE = 4U,
    KR_BOOT_STATIC_OBJ_INIT = 5U,
    KR_BOOT_SCHEDULER_READY = 6U,
    KR_BOOT_SUBSYS_INIT = 7U,
    KR_BOOT_SELF_TEST = 8U,
    KR_BOOT_MONITORING_READY = 9U,
    KR_BOOT_NON_AUTH_OP = 10U,
    KR_BOOT_FAULTED_UNAVAILABLE = 11U
} kr_boot_stage_t;

/** @brief Optional extended simulation hooks (strictly NULL/false on STM32 target HW). */
typedef struct {
    bool is_target_hw;
    bool allow_sim_logical_auth;
    bool inject_afe_init_fail;
    bool inject_can_init_fail;
    bool inject_est_init_fail;
    bool inject_bal_init_fail;
    bool self_test_fault_inject;
    const kr_cfg_bundle_t *custom_cfg;
    const kr_adi_chain_cfg_t *custom_chain_cfg;
    const kr_acq_temp_sensor_map_t *custom_temp_map;
    uint16_t custom_temp_map_count;
} kr_app_rt_boot_cfg_t;

/** @brief Observable consolidated application runtime state (copy-out safe). */
typedef struct {
    kr_boot_stage_t boot_stage;
    bool initialized;
    bool is_target_hw;
    bool cfg_valid;
    bool allow_physical_outputs;
    bool partial_init_failure;
    bool safety_init_ok;
    bool afe_init_ok;
    bool can_init_ok;
    bool est_init_ok;
    bool bal_init_ok;
    bool oplim_init_ok;
    bool diag_init_ok;
    bool self_test_passed;
    uint32_t cfg_crc32;
    kr_sys_mon_summary_t sys_mon_summary;
    kr_diag_log_stats_t diag_stats;
    kr_can_diag_t can_diag;
    kr_safety_snapshot_t last_safety;
} kr_app_rt_state_t;

/** @brief Execute pre-scheduler deterministic boot stages 1..6 (halting fail-closed on critical fault). */
kr_status_t kr_app_rt_boot_init(const kr_app_rt_boot_cfg_t *boot_cfg);

/** @brief Execute subsystem initialization stage 7..8 cleanly, recording partial failures without auth. */
kr_status_t kr_app_rt_init_subsystems(void);

/** @brief Deterministic periodic task step hooks shared by FreeRTOS tasks & SIL scheduler. */
void kr_app_rt_step_safety_sup(uint32_t nominal_release_ms,
                               uint32_t start_ms,
                               uint32_t missed_activations,
                               uint16_t stack_hwm_words,
                               bool timing_valid);

void kr_app_rt_step_afe_acq(uint32_t nominal_release_ms,
                            uint32_t start_ms,
                            uint32_t missed_activations,
                            uint16_t stack_hwm_words,
                            bool timing_valid);

void kr_app_rt_step_sys_mon(uint32_t nominal_release_ms,
                            uint32_t start_ms,
                            uint32_t missed_activations,
                            uint16_t stack_hwm_words,
                            bool timing_valid);

void kr_app_rt_step_can_comm(uint32_t nominal_release_ms,
                             uint32_t start_ms,
                             uint32_t missed_activations,
                             uint16_t stack_hwm_words,
                             bool timing_valid);

void kr_app_rt_step_app_est(uint32_t nominal_release_ms,
                            uint32_t start_ms,
                            uint32_t missed_activations,
                            uint16_t stack_hwm_words,
                            bool timing_valid);

void kr_app_rt_step_diag_log(uint32_t nominal_release_ms,
                             uint32_t start_ms,
                             uint32_t missed_activations,
                             uint16_t stack_hwm_words,
                             bool timing_valid);

/** @brief Read single shared validated configuration pointer (read-only immutable after boot). */
const kr_cfg_bundle_t *kr_app_rt_get_active_cfg(void);

/** @brief Copy out consolidated runtime & lifecycle status cleanly under critical section. */
kr_status_t kr_app_rt_get_state(kr_app_rt_state_t *state_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_APP_RUNTIME_H */
