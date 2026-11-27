// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_bms_sm.c
 * @brief Deterministic 9-state BMS State Machine implementation.
 */

#include "kr_bms_sm.h"

#include <string.h>

#define KR_SM_SELF_TEST_TIMEOUT_MS (1000UL)

static void update_state_permissions(kr_bms_sm_output_t *out,
                                     const kr_bms_sm_input_t *in) {
    switch (out->state) {
    case KR_STATE_READY:
    case KR_STATE_MONITORING:
        out->logical_ams_in_permitted = (in->hw_outputs_authorized && !in->critical_fault_active);
        out->balancing_permitted = false; /* Inhibited by base safety FSM */
        out->charging_active = false;
        break;

    case KR_STATE_CHARGING:
        out->logical_ams_in_permitted = (in->hw_outputs_authorized && !in->critical_fault_active);
        out->balancing_permitted = false; /* Inhibited by base safety FSM */
        out->charging_active = out->logical_ams_in_permitted;
        break;

    case KR_STATE_BOOT:
    case KR_STATE_INITIALIZATION:
    case KR_STATE_SELF_TEST:
    case KR_STATE_MONITORING_NOT_AUTHORIZED:
    case KR_STATE_FAULT_LATCHED:
    case KR_STATE_SHUTDOWN:
    default:
        out->logical_ams_in_permitted = false;
        out->balancing_permitted = false;
        out->charging_active = false;
        break;
    }
}

static void transition_to(kr_bms_sm_output_t *out, kr_bms_state_t next, uint32_t now_ms) {
    if (out->state != next) {
        out->state = next;
        out->state_entry_ms = now_ms;
    }
}

kr_status_t kr_bms_sm_init(kr_bms_sm_output_t *out) {
    if (out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(out, 0, sizeof(*out));
    out->state = KR_STATE_BOOT;
    out->state_entry_ms = 0UL;
    out->logical_ams_in_permitted = false;
    out->balancing_permitted = false;
    out->charging_active = false;
    return KR_OK;
}

kr_status_t kr_bms_sm_step(const kr_bms_sm_input_t *in, kr_bms_sm_output_t *out) {
    if ((in == NULL) || (out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    switch (out->state) {
    case KR_STATE_BOOT:
        /* Unconditional progression BOOT -> INITIALIZATION once step invoked */
        transition_to(out, KR_STATE_INITIALIZATION, in->now_ms);
        break;

    case KR_STATE_INITIALIZATION:
        /* Precedence 1: mandatory critical fault / invalid structural config */
        if (!in->cfg_struct_valid || in->critical_fault_active) {
            transition_to(out, KR_STATE_FAULT_LATCHED, in->now_ms);
        } else if (in->shutdown_requested) {
            transition_to(out, KR_STATE_SHUTDOWN, in->now_ms);
        } else {
            transition_to(out, KR_STATE_SELF_TEST, in->now_ms);
        }
        break;

    case KR_STATE_SELF_TEST:
        /* Precedence 1: fault or 1000 ms self-test timeout */
        if (in->critical_fault_active ||
            (kr_elapsed_ms(in->now_ms, out->state_entry_ms) > KR_SM_SELF_TEST_TIMEOUT_MS)) {
            transition_to(out, KR_STATE_FAULT_LATCHED, in->now_ms);
        } else if (in->shutdown_requested) {
            transition_to(out, KR_STATE_SHUTDOWN, in->now_ms);
        } else if (in->self_test_passed && in->first_valid_full_scan) {
            if (in->hw_outputs_authorized) {
                transition_to(out, KR_STATE_READY, in->now_ms);
            } else {
                transition_to(out, KR_STATE_MONITORING_NOT_AUTHORIZED, in->now_ms);
            }
        }
        break;

    case KR_STATE_MONITORING_NOT_AUTHORIZED:
        /* Critical fault wins over shutdown; NEVER promotes to READY at runtime */
        if (in->critical_fault_active) {
            transition_to(out, KR_STATE_FAULT_LATCHED, in->now_ms);
        } else if (in->shutdown_requested) {
            transition_to(out, KR_STATE_SHUTDOWN, in->now_ms);
        }
        break;

    case KR_STATE_READY:
        if (in->critical_fault_active || !in->hw_outputs_authorized) {
            transition_to(out, KR_STATE_FAULT_LATCHED, in->now_ms);
        } else if (in->shutdown_requested) {
            transition_to(out, KR_STATE_SHUTDOWN, in->now_ms);
        } else if (in->charger_present) {
            transition_to(out, KR_STATE_CHARGING, in->now_ms);
        } else {
            transition_to(out, KR_STATE_MONITORING, in->now_ms);
        }
        break;

    case KR_STATE_MONITORING:
        if (in->critical_fault_active || !in->hw_outputs_authorized) {
            transition_to(out, KR_STATE_FAULT_LATCHED, in->now_ms);
        } else if (in->shutdown_requested) {
            transition_to(out, KR_STATE_SHUTDOWN, in->now_ms);
        } else if (in->charger_present) {
            transition_to(out, KR_STATE_CHARGING, in->now_ms);
        }
        break;

    case KR_STATE_CHARGING:
        if (in->critical_fault_active || !in->hw_outputs_authorized) {
            transition_to(out, KR_STATE_FAULT_LATCHED, in->now_ms);
        } else if (in->shutdown_requested) {
            transition_to(out, KR_STATE_SHUTDOWN, in->now_ms);
        } else if (!in->charger_present) {
            transition_to(out, KR_STATE_READY, in->now_ms);
        }
        break;

    case KR_STATE_FAULT_LATCHED:
        /* EV 6.1.6: zero recovery path back to READY/MONITORING/CHARGING; orderly power-down only */
        if (in->shutdown_requested) {
            transition_to(out, KR_STATE_SHUTDOWN, in->now_ms);
        }
        break;

    case KR_STATE_SHUTDOWN:
    default:
        /* Terminal state requiring LVS power cycle / hardware reset */
        break;
    }

    update_state_permissions(out, in);
    return KR_OK;
}
