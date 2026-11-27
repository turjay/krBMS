// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_app_tasks.h
 * @brief Static FreeRTOS six-task scaffolding interface.
 */

#ifndef KR_APP_TASKS_H
#define KR_APP_TASKS_H

#include "kr_sys_mon.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Explicit Subsystem readiness state for unimplemented application subsystems. */
typedef enum {
    KR_SUBSYS_NOT_IMPLEMENTED = 0U,
    KR_SUBSYS_NOT_READY = 1U,
    KR_SUBSYS_READY = 2U
} kr_subsys_state_t;

/** @brief Diagnostic telemetry counters per statically allocated RTOS task. */
typedef struct {
    kr_subsys_state_t subsys_state;
    uint32_t cycle_count;
    uint32_t overrun_count;
    uint32_t last_start_ms;
    uint32_t last_end_ms;
} kr_task_runtime_info_t;

/** @brief Create all six static FreeRTOS tasks (does not start scheduler). */
kr_status_t kr_app_tasks_create_all(void);

/** @brief Read diagnostic status of one statically scaffolded task. */
kr_status_t kr_app_tasks_get_info(kr_task_id_t task_id, kr_task_runtime_info_t *info_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_APP_TASKS_H */
