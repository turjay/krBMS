// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_sys_mon.c
 * @brief Critical-section-protected task health, timing & gated watchdog supervisor.
 */

#include "kr_sys_mon.h"
#include "kr_platform.h"
#include "kr_timebase.h"

#include <string.h>

static struct {
    bool initialized;
    bool controlled_shutdown_active;
    kr_task_health_t tasks[KR_TASK_COUNT];
} g_sys_mon;

static void set_default_task_policy(void) {
    memset(g_sys_mon.tasks, 0, sizeof(g_sys_mon.tasks));

    /* Mandatory safety, acquisition & monitor execution path */
    g_sys_mon.tasks[KR_TASK_SAFETY_SUP].max_period_ms = 25U;
    g_sys_mon.tasks[KR_TASK_SAFETY_SUP].required_for_wdg = true;

    g_sys_mon.tasks[KR_TASK_AFE_ACQ].max_period_ms = 25U;
    g_sys_mon.tasks[KR_TASK_AFE_ACQ].required_for_wdg = true;

    g_sys_mon.tasks[KR_TASK_SYS_MON].max_period_ms = 50U;
    g_sys_mon.tasks[KR_TASK_SYS_MON].required_for_wdg = true;

    /* Non-critical / telemetry / estimation / diagnostic tasks (supervised, optional for WDG) */
    g_sys_mon.tasks[KR_TASK_CAN_COMM].max_period_ms = 100U;
    g_sys_mon.tasks[KR_TASK_CAN_COMM].required_for_wdg = false;

    g_sys_mon.tasks[KR_TASK_APP_EST].max_period_ms = 250U;
    g_sys_mon.tasks[KR_TASK_APP_EST].required_for_wdg = false;

    g_sys_mon.tasks[KR_TASK_DIAG_LOG].max_period_ms = 500U;
    g_sys_mon.tasks[KR_TASK_DIAG_LOG].required_for_wdg = false;
}

kr_status_t kr_sys_mon_init(void) {
    uint32_t cs = kr_platform_enter_critical();
    g_sys_mon.controlled_shutdown_active = false;
    set_default_task_policy();
    g_sys_mon.initialized = true;
    kr_platform_exit_critical(cs);
    return KR_OK;
}

kr_status_t kr_sys_mon_configure_task(kr_task_id_t task_id,
                                      uint32_t max_age_ms,
                                      bool required_for_wdg) {
    uint32_t cs;
    if ((task_id >= KR_TASK_COUNT) || (kr_time_validate_interval_ms(max_age_ms) != KR_OK)) {
        if (!g_sys_mon.initialized) {
            return KR_ERR_NOT_INITIALIZED;
        }
        return KR_ERR_INVALID_ARG;
    }

    cs = kr_platform_enter_critical();
    if (!g_sys_mon.initialized) {
        kr_platform_exit_critical(cs);
        return KR_ERR_NOT_INITIALIZED;
    }

    g_sys_mon.tasks[task_id].max_period_ms = max_age_ms;
    g_sys_mon.tasks[task_id].required_for_wdg = required_for_wdg;
    g_sys_mon.tasks[task_id].healthy = false;
    g_sys_mon.tasks[task_id].checkin_received = false;
    g_sys_mon.tasks[task_id].subsystem_ready = false;
    kr_platform_exit_critical(cs);
    return KR_OK;
}

kr_status_t kr_sys_mon_report_token(const kr_health_token_t *token) {
    kr_task_health_t *rec;
    uint32_t cs;

    if (token == NULL) {
        if (!g_sys_mon.initialized) {
            return KR_ERR_NOT_INITIALIZED;
        }
        return KR_ERR_INVALID_ARG;
    }

    cs = kr_platform_enter_critical();
    if (!g_sys_mon.initialized) {
        kr_platform_exit_critical(cs);
        return KR_ERR_NOT_INITIALIZED;
    }
    if (token->task_id >= KR_TASK_COUNT) {
        kr_platform_exit_critical(cs);
        return KR_ERR_INVALID_ARG;
    }

    rec = &g_sys_mon.tasks[token->task_id];

    /* Generation must be non-zero and advance monotonically on repeat check-ins */
    if ((token->generation == 0UL) ||
        (rec->checkin_received && (kr_time_gen_delta(token->generation, rec->last_generation) == 0UL))) {
        rec->healthy = false;
        rec->subsystem_ready = false;
        kr_platform_exit_critical(cs);
        return KR_ERR_INVALID_DATA;
    }

    rec->last_checkin_ms = token->timestamp_ms;
    rec->last_generation = token->generation;
    rec->subsystem_ready = token->subsystem_ready;
    rec->checkin_received = true;
    rec->healthy = token->subsystem_ready;
    kr_platform_exit_critical(cs);

    return KR_OK;
}

kr_status_t kr_sys_mon_set_lifecycle(kr_task_id_t task_id, kr_task_lifecycle_t lifecycle) {
    uint32_t cs;
    if (task_id >= KR_TASK_COUNT) {
        return KR_ERR_INVALID_ARG;
    }
    cs = kr_platform_enter_critical();
    if (!g_sys_mon.initialized) {
        kr_platform_exit_critical(cs);
        return KR_ERR_NOT_INITIALIZED;
    }
    g_sys_mon.tasks[task_id].lifecycle = lifecycle;
    kr_platform_exit_critical(cs);
    return KR_OK;
}

kr_status_t kr_sys_mon_record_timing(kr_task_id_t task_id,
                                     uint32_t nominal_release_ms,
                                     uint32_t start_ms,
                                     uint32_t end_ms,
                                     uint32_t period_ms,
                                     uint32_t missed_activations,
                                     uint16_t stack_hwm_words,
                                     bool timing_valid) {
    kr_task_timing_t *tm;
    uint32_t cs;

    if ((task_id >= KR_TASK_COUNT) || (period_ms == 0UL)) {
        return KR_ERR_INVALID_ARG;
    }

    cs = kr_platform_enter_critical();
    if (!g_sys_mon.initialized) {
        kr_platform_exit_critical(cs);
        return KR_ERR_NOT_INITIALIZED;
    }

    tm = &g_sys_mon.tasks[task_id].timing;
    tm->cycle_count++;
    tm->last_release_ms = nominal_release_ms;
    tm->last_start_ms = start_ms;
    tm->last_end_ms = end_ms;
    tm->timing_valid = timing_valid;

    if ((stack_hwm_words > 0U) &&
        ((tm->stack_hwm_words == 0U) || (stack_hwm_words < tm->stack_hwm_words))) {
        tm->stack_hwm_words = stack_hwm_words;
    }

    if (missed_activations > 0UL) {
        tm->missed_activation_count += missed_activations;
    }

    if (timing_valid) {
        uint32_t jitter = kr_elapsed_ms(start_ms, nominal_release_ms);
        uint32_t exec_dur = kr_elapsed_ms(end_ms, start_ms);
        uint32_t resp_dur = kr_elapsed_ms(end_ms, nominal_release_ms);
        uint32_t deadline_ms = (uint32_t)(nominal_release_ms + period_ms);

        tm->last_jitter_ms = jitter;
        if (jitter > tm->max_jitter_ms) {
            tm->max_jitter_ms = jitter;
        }
        tm->last_exec_ms = exec_dur;
        if (exec_dur > tm->max_exec_ms) {
            tm->max_exec_ms = exec_dur;
        }
        tm->last_response_ms = resp_dur;
        if (resp_dur > tm->max_response_ms) {
            tm->max_response_ms = resp_dur;
        }
        if (kr_time_is_deadline_reached(end_ms, deadline_ms) || (missed_activations > 0UL)) {
            tm->overrun_count++;
            tm->deadline_miss_count++;
        }
    }

    kr_platform_exit_critical(cs);
    return KR_OK;
}

kr_status_t kr_sys_mon_set_controlled_shutdown(bool active) {
    uint32_t cs = kr_platform_enter_critical();
    if (!g_sys_mon.initialized) {
        kr_platform_exit_critical(cs);
        return KR_ERR_NOT_INITIALIZED;
    }
    g_sys_mon.controlled_shutdown_active = active;
    kr_platform_exit_critical(cs);
    return KR_OK;
}

kr_status_t kr_sys_mon_checkin(kr_task_id_t task_id, uint32_t now_ms) {
    kr_health_token_t tok;
    uint32_t last_gen;
    uint32_t cs;

    if (task_id >= KR_TASK_COUNT) {
        if (!g_sys_mon.initialized) {
            return KR_ERR_NOT_INITIALIZED;
        }
        return KR_ERR_INVALID_ARG;
    }

    cs = kr_platform_enter_critical();
    if (!g_sys_mon.initialized) {
        kr_platform_exit_critical(cs);
        return KR_ERR_NOT_INITIALIZED;
    }
    last_gen = g_sys_mon.tasks[task_id].last_generation;
    kr_platform_exit_critical(cs);

    tok.task_id = task_id;
    tok.timestamp_ms = now_ms;
    tok.generation = (last_gen == UINT32_MAX) ? 1UL : (uint32_t)(last_gen + 1UL);
    tok.subsystem_ready = true;
    return kr_sys_mon_report_token(&tok);
}

kr_status_t kr_sys_mon_get_task_health(kr_task_id_t task_id, kr_task_health_t *health_out) {
    uint32_t cs;
    if (health_out == NULL) {
        if (!g_sys_mon.initialized) {
            return KR_ERR_NOT_INITIALIZED;
        }
        return KR_ERR_INVALID_ARG;
    }

    cs = kr_platform_enter_critical();
    if (!g_sys_mon.initialized) {
        kr_platform_exit_critical(cs);
        return KR_ERR_NOT_INITIALIZED;
    }
    if (task_id >= KR_TASK_COUNT) {
        kr_platform_exit_critical(cs);
        return KR_ERR_INVALID_ARG;
    }
    *health_out = g_sys_mon.tasks[task_id];
    kr_platform_exit_critical(cs);
    return KR_OK;
}

kr_status_t kr_sys_mon_get_summary(uint32_t now_ms, kr_sys_mon_summary_t *summary_out) {
    uint8_t i;
    uint32_t cs;

    if (summary_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(summary_out, 0, sizeof(*summary_out));

    cs = kr_platform_enter_critical();
    if (!g_sys_mon.initialized) {
        kr_platform_exit_critical(cs);
        return KR_ERR_NOT_INITIALIZED;
    }

    summary_out->initialized = true;
    summary_out->all_mandatory_exec_healthy = true;
    summary_out->all_mandatory_subsys_ready = true;
    summary_out->controlled_shutdown_active = g_sys_mon.controlled_shutdown_active;

    for (i = 0U; i < (uint8_t)KR_TASK_COUNT; i++) {
        kr_task_health_t *rec = &g_sys_mon.tasks[i];
        bool fresh = false;
        bool exec_ok;

        if (rec->checkin_received) {
            fresh = kr_time_is_fresh(now_ms, rec->last_checkin_ms, rec->max_period_ms);
        }
        exec_ok = (rec->checkin_received && fresh);
        rec->healthy = (exec_ok && rec->subsystem_ready);

        summary_out->total_overruns += rec->timing.overrun_count;
        summary_out->total_missed_activations += rec->timing.missed_activation_count;

        if (rec->required_for_wdg) {
            if (!exec_ok) {
                summary_out->all_mandatory_exec_healthy = false;
            }
            if (!rec->subsystem_ready) {
                summary_out->all_mandatory_subsys_ready = false;
            }
        } else if (!exec_ok && rec->checkin_received) {
            summary_out->non_critical_degraded = true;
        }
    }

    summary_out->safety_deadline_misses = g_sys_mon.tasks[KR_TASK_SAFETY_SUP].timing.deadline_miss_count;
    summary_out->safety_deadline_missed = (summary_out->safety_deadline_misses > 0UL);
    {
        bool core_sw_ready = g_sys_mon.tasks[KR_TASK_SAFETY_SUP].subsystem_ready &&
                             g_sys_mon.tasks[KR_TASK_SYS_MON].subsystem_ready;
        summary_out->wdg_kick_permitted =
            summary_out->all_mandatory_exec_healthy &&
            (summary_out->all_mandatory_subsys_ready ||
             (summary_out->controlled_shutdown_active && core_sw_ready));
    }

    kr_platform_exit_critical(cs);
    return KR_OK;
}

kr_status_t kr_sys_mon_eval_wdg(uint32_t now_ms, bool *permit_wdg_kick_out) {
    kr_sys_mon_summary_t sum;
    kr_status_t st;

    if (permit_wdg_kick_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    *permit_wdg_kick_out = false;

    st = kr_sys_mon_get_summary(now_ms, &sum);
    if (st != KR_OK) {
        return st;
    }

    *permit_wdg_kick_out = sum.wdg_kick_permitted;
    return KR_OK;
}

kr_status_t kr_sys_mon_service_watchdog_if_permitted(uint32_t now_ms, bool *serviced_out) {
    bool permitted = false;
    kr_status_t st;

    if (serviced_out != NULL) {
        *serviced_out = false;
    }

    st = kr_sys_mon_eval_wdg(now_ms, &permitted);
    if (st != KR_OK) {
        return st;
    }

    if (!permitted) {
        return KR_ERR_NOT_AUTHORIZED;
    }

    st = kr_platform_wdg_service();
    if ((st == KR_OK) && (serviced_out != NULL)) {
        *serviced_out = true;
    }
    return st;
}
