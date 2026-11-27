// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_app_tasks.c
 * @brief Static FreeRTOS 6-task bindings delegating to `kr_app_runtime`.
 *
 * Design notes:
 *  - Shares one immutable validated `kr_cfg_bundle_t` inside `kr_app_runtime`
 *    (eliminating redundant static copies across task contexts).
 *  - Implements anti-catch-up periodic scheduling via `xTaskDelayUntil()` with missed
 *    activation detection so missed deadlines never trigger uncontrolled burst catch-up.
 *  - Records execution duration, response time, jitter, missed activations, and
 *    `uxTaskGetStackHighWaterMark()` into `kr_sys_mon`.
 */

#include "kr_app_tasks.h"
#include "kr_app_runtime.h"
#include "kr_platform.h"

#include "FreeRTOS.h"
#include "task.h"

#include <string.h>

/* Explicit StackType_t element counts (= allocated bytes / sizeof(StackType_t)) */
#define KR_STACK_WORDS_SAFETY_SUP (2048U / sizeof(StackType_t)) /* 512 words */
#define KR_STACK_WORDS_AFE_ACQ    (2560U / sizeof(StackType_t)) /* 640 words */
#define KR_STACK_WORDS_SYS_MON    (1536U / sizeof(StackType_t)) /* 384 words */
#define KR_STACK_WORDS_CAN_COMM   (2048U / sizeof(StackType_t)) /* 512 words */
#define KR_STACK_WORDS_APP_EST    (3072U / sizeof(StackType_t)) /* 768 words */
#define KR_STACK_WORDS_DIAG_LOG   (1536U / sizeof(StackType_t)) /* 384 words */

/* Priorities strictly within [1 .. configMAX_PRIORITIES-1] (0 reserved for Idle) */
#define KR_PRIO_SAFETY_SUP ((UBaseType_t)6U)
#define KR_PRIO_AFE_ACQ    ((UBaseType_t)5U)
#define KR_PRIO_SYS_MON    ((UBaseType_t)4U)
#define KR_PRIO_CAN_COMM   ((UBaseType_t)3U)
#define KR_PRIO_APP_EST    ((UBaseType_t)2U)
#define KR_PRIO_DIAG_LOG   ((UBaseType_t)1U)

/* Nominal periodic rates (ms) */
#define KR_PERIOD_SAFETY_SUP_MS (10UL)
#define KR_PERIOD_AFE_ACQ_MS    (10UL)
#define KR_PERIOD_SYS_MON_MS    (20UL)
#define KR_PERIOD_CAN_COMM_MS   (10UL)
#define KR_PERIOD_APP_EST_MS    (100UL)
#define KR_PERIOD_DIAG_LOG_MS   (200UL)

static StaticTask_t g_tcb_safety_sup;
static StackType_t g_stack_safety_sup[KR_STACK_WORDS_SAFETY_SUP];

static StaticTask_t g_tcb_afe_acq;
static StackType_t g_stack_afe_acq[KR_STACK_WORDS_AFE_ACQ];

static StaticTask_t g_tcb_sys_mon;
static StackType_t g_stack_sys_mon[KR_STACK_WORDS_SYS_MON];

static StaticTask_t g_tcb_can_comm;
static StackType_t g_stack_can_comm[KR_STACK_WORDS_CAN_COMM];

static StaticTask_t g_tcb_app_est;
static StackType_t g_stack_app_est[KR_STACK_WORDS_APP_EST];

static StaticTask_t g_tcb_diag_log;
static StackType_t g_stack_diag_log[KR_STACK_WORDS_DIAG_LOG];

static TaskHandle_t g_task_handles[KR_TASK_COUNT];

typedef void (*kr_rt_step_fn_t)(uint32_t nominal_release_ms,
                                 uint32_t start_ms,
                                 uint32_t missed_activations,
                                 uint16_t stack_hwm_words,
                                 bool timing_valid);

static void run_periodic_task_loop(kr_task_id_t tid, uint32_t period_ms, kr_rt_step_fn_t step_fn) {
    TickType_t period_ticks = pdMS_TO_TICKS(period_ms);
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t nominal_release_ms = (uint32_t)last_wake;
    uint32_t missed_next = 0UL;
    (void)tid;

    if (period_ticks == 0U) {
        period_ticks = 1U;
    }

    for (;;) {
        uint32_t start_ms = kr_platform_get_time_ms();
        uint16_t hwm_words = (uint16_t)uxTaskGetStackHighWaterMark(NULL);
        TickType_t now_tick;
        TickType_t elapsed_ticks;

        step_fn(nominal_release_ms, start_ms, missed_next, hwm_words, true);

        /* Anti-catch-up sleep: re-anchor cleanly if overrun exceeded one full period */
        now_tick = xTaskGetTickCount();
        elapsed_ticks = (TickType_t)(now_tick - last_wake);
        if (elapsed_ticks >= period_ticks) {
            missed_next = (uint32_t)(elapsed_ticks / period_ticks);
            last_wake = now_tick;
            nominal_release_ms = (uint32_t)now_tick;
            taskYIELD();
        } else {
            missed_next = 0UL;
            (void)xTaskDelayUntil(&last_wake, period_ticks);
            nominal_release_ms = (uint32_t)last_wake;
        }
    }
}

static void task_safety_sup_entry(void *arg) {
    (void)arg;
    run_periodic_task_loop(KR_TASK_SAFETY_SUP, KR_PERIOD_SAFETY_SUP_MS, kr_app_rt_step_safety_sup);
}

static void task_afe_acq_entry(void *arg) {
    (void)arg;
    run_periodic_task_loop(KR_TASK_AFE_ACQ, KR_PERIOD_AFE_ACQ_MS, kr_app_rt_step_afe_acq);
}

static void task_sys_mon_entry(void *arg) {
    (void)arg;
    run_periodic_task_loop(KR_TASK_SYS_MON, KR_PERIOD_SYS_MON_MS, kr_app_rt_step_sys_mon);
}

static void task_can_comm_entry(void *arg) {
    (void)arg;
    run_periodic_task_loop(KR_TASK_CAN_COMM, KR_PERIOD_CAN_COMM_MS, kr_app_rt_step_can_comm);
}

static void task_app_est_entry(void *arg) {
    (void)arg;
    run_periodic_task_loop(KR_TASK_APP_EST, KR_PERIOD_APP_EST_MS, kr_app_rt_step_app_est);
}

static void task_diag_log_entry(void *arg) {
    (void)arg;
    run_periodic_task_loop(KR_TASK_DIAG_LOG, KR_PERIOD_DIAG_LOG_MS, kr_app_rt_step_diag_log);
}

kr_status_t kr_app_tasks_create_all(void) {
    uint8_t i;
    memset(g_task_handles, 0, sizeof(g_task_handles));

    g_task_handles[KR_TASK_SAFETY_SUP] = xTaskCreateStatic(
        task_safety_sup_entry, "Task_SafetySup", KR_STACK_WORDS_SAFETY_SUP,
        NULL, KR_PRIO_SAFETY_SUP, g_stack_safety_sup, &g_tcb_safety_sup);

    g_task_handles[KR_TASK_AFE_ACQ] = xTaskCreateStatic(
        task_afe_acq_entry, "Task_AfeAcq", KR_STACK_WORDS_AFE_ACQ,
        NULL, KR_PRIO_AFE_ACQ, g_stack_afe_acq, &g_tcb_afe_acq);

    g_task_handles[KR_TASK_SYS_MON] = xTaskCreateStatic(
        task_sys_mon_entry, "Task_SysMon", KR_STACK_WORDS_SYS_MON,
        NULL, KR_PRIO_SYS_MON, g_stack_sys_mon, &g_tcb_sys_mon);

    g_task_handles[KR_TASK_CAN_COMM] = xTaskCreateStatic(
        task_can_comm_entry, "Task_CanComm", KR_STACK_WORDS_CAN_COMM,
        NULL, KR_PRIO_CAN_COMM, g_stack_can_comm, &g_tcb_can_comm);

    g_task_handles[KR_TASK_APP_EST] = xTaskCreateStatic(
        task_app_est_entry, "Task_AppEst", KR_STACK_WORDS_APP_EST,
        NULL, KR_PRIO_APP_EST, g_stack_app_est, &g_tcb_app_est);

    g_task_handles[KR_TASK_DIAG_LOG] = xTaskCreateStatic(
        task_diag_log_entry, "Task_DiagLog", KR_STACK_WORDS_DIAG_LOG,
        NULL, KR_PRIO_DIAG_LOG, g_stack_diag_log, &g_tcb_diag_log);

    for (i = 0U; i < (uint8_t)KR_TASK_COUNT; i++) {
        if (g_task_handles[i] == NULL) {
            return KR_ERR_INVALID_DATA;
        }
    }
    return KR_OK;
}

kr_status_t kr_app_tasks_get_info(kr_task_id_t task_id, kr_task_runtime_info_t *info_out) {
    kr_task_health_t h;
    kr_status_t st;

    if ((task_id >= KR_TASK_COUNT) || (info_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    memset(info_out, 0, sizeof(*info_out));
    st = kr_sys_mon_get_task_health(task_id, &h);
    if (st != KR_OK) {
        return st;
    }
    info_out->cycle_count = h.timing.cycle_count;
    info_out->overrun_count = h.timing.overrun_count;
    info_out->last_start_ms = h.timing.last_start_ms;
    info_out->last_end_ms = h.timing.last_end_ms;
    info_out->subsys_state =
        (h.lifecycle == KR_TASK_LC_READY_SIM || h.lifecycle == KR_TASK_LC_READY_NON_AUTH)
            ? KR_SUBSYS_READY
            : ((h.lifecycle == KR_TASK_LC_UNINIT) ? KR_SUBSYS_NOT_IMPLEMENTED : KR_SUBSYS_NOT_READY);
    return KR_OK;
}
