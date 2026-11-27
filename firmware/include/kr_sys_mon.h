// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_sys_mon.h
 * @brief Deterministic RTOS task health supervision, timing instrumentation & gated WDG contracts.
 *
 * Unconditional watchdog refreshing is prohibited. IWDG/WWDG refresh occurs ONLY
 * when all mandatory tasks report fresh monotonic tokens within deadline and their
 * subsystems are ready. A safely handled battery shutdown does NOT trigger a WDG reset.
 */

#ifndef KR_SYS_MON_H
#define KR_SYS_MON_H

#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Six static native FreeRTOS tasks in the execution model. */
typedef enum {
    KR_TASK_SAFETY_SUP = 0U,
    KR_TASK_AFE_ACQ = 1U,
    KR_TASK_SYS_MON = 2U,
    KR_TASK_CAN_COMM = 3U,
    KR_TASK_APP_EST = 4U,
    KR_TASK_DIAG_LOG = 5U,
    KR_TASK_COUNT = 6U
} kr_task_id_t;

/** @brief Explicit runtime lifecycle classification distinguishing task run vs HW readiness. */
typedef enum {
    KR_TASK_LC_UNINIT = 0U,
    KR_TASK_LC_INIT_FAILED = 1U,
    KR_TASK_LC_RUNNING_UNAVAILABLE = 2U,
    KR_TASK_LC_READY_SIM = 3U,
    KR_TASK_LC_READY_NON_AUTH = 4U,
    KR_TASK_LC_DEGRADED = 5U,
    KR_TASK_LC_FAULTED = 6U
} kr_task_lifecycle_t;

/** @brief Bounded per-task timing and stack watermark diagnostics (rollover-safe ms,). */
typedef struct {
    uint32_t last_release_ms;
    uint32_t last_start_ms;
    uint32_t last_end_ms;
    uint32_t last_exec_ms;
    uint32_t max_exec_ms;
    uint32_t last_response_ms;
    uint32_t max_response_ms;
    uint32_t last_jitter_ms;
    uint32_t max_jitter_ms;
    uint32_t cycle_count;
    uint32_t deadline_miss_count;
    uint32_t missed_activation_count;
    uint32_t overrun_count;
    uint16_t stack_hwm_words;
    bool timing_valid;
} kr_task_timing_t;

/** @brief Health check-in record per task. */
typedef struct {
    uint32_t last_checkin_ms;
    uint32_t max_period_ms;
    uint32_t last_generation;
    bool checkin_received;
    bool subsystem_ready;
    bool required_for_wdg;
    bool healthy;
    kr_task_lifecycle_t lifecycle;
    kr_task_timing_t timing;
} kr_task_health_t;

/** @brief Explicit health-token structure reported by supervised tasks. */
typedef struct {
    kr_task_id_t task_id;
    uint32_t timestamp_ms;
    uint32_t generation;
    bool subsystem_ready;
} kr_health_token_t;

/** @brief System-wide runtime health summary separating execution health from battery fault state. */
typedef struct {
    bool initialized;
    bool all_mandatory_exec_healthy;
    bool all_mandatory_subsys_ready;
    bool controlled_shutdown_active;
    bool safety_deadline_missed;
    bool non_critical_degraded;
    bool wdg_kick_permitted;
    uint32_t safety_deadline_misses;
    uint32_t total_overruns;
    uint32_t total_missed_activations;
} kr_sys_mon_summary_t;

/** @brief Initialize task watchdog deadline table (all mandatory tasks unready until checked in). */
kr_status_t kr_sys_mon_init(void);

/** @brief Configure max token age & mandatory watchdog participation for one task. */
kr_status_t kr_sys_mon_configure_task(kr_task_id_t task_id,
                                      uint32_t max_age_ms,
                                      bool required_for_wdg);

/** @brief Report health token with timestamp, monotonic generation, and subsystem readiness. */
kr_status_t kr_sys_mon_report_token(const kr_health_token_t *token);

/** @brief Update task lifecycle state cleanly under critical section. */
kr_status_t kr_sys_mon_set_lifecycle(kr_task_id_t task_id, kr_task_lifecycle_t lifecycle);

/** @brief Record one cycle's rollover-safe release, start, completion, jitter, missed activations & stack HWM. */
kr_status_t kr_sys_mon_record_timing(kr_task_id_t task_id,
                                     uint32_t nominal_release_ms,
                                     uint32_t start_ms,
                                     uint32_t end_ms,
                                     uint32_t period_ms,
                                     uint32_t missed_activations,
                                     uint16_t stack_hwm_words,
                                     bool timing_valid);

/** @brief Indicate whether BMS is intentionally holding a handled fault/shutdown state (no false WDG reset). */
kr_status_t kr_sys_mon_set_controlled_shutdown(bool active);

/** @brief Record cyclic execution completion for a supervised task (legacy convenience). */
kr_status_t kr_sys_mon_checkin(kr_task_id_t task_id, uint32_t now_ms);

/** @brief Inspect tracked health record (including lifecycle & timing) for a given task ID. */
kr_status_t kr_sys_mon_get_task_health(kr_task_id_t task_id, kr_task_health_t *health_out);

/** @brief Inspect system-wide runtime integrity summary cleanly. */
kr_status_t kr_sys_mon_get_summary(uint32_t now_ms, kr_sys_mon_summary_t *summary_out);

/**
 * @brief Evaluate health of all required tasks before permitting hardware watchdog refresh.
 * @param now_ms Current monotonic time.
 * @param permit_wdg_kick_out Set true ONLY if all required tasks are fresh and healthy.
 */
kr_status_t kr_sys_mon_eval_wdg(uint32_t now_ms, bool *permit_wdg_kick_out);

/** @brief Conditionally call `kr_platform_wdg_service()` iff `kr_sys_mon_eval_wdg()` permits. */
kr_status_t kr_sys_mon_service_watchdog_if_permitted(uint32_t now_ms, bool *serviced_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_SYS_MON_H */
