// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_sdc_if.c
 * @brief Fail-closed Safety & SDC Interface foundation (zero physical pin actuation).
 *
 * Explicitly separates:
 *  1. logical_ams_healthy
 *  2. logical_ams_in_ok_req
 *  3. hw_cfg_valid
 *  4. hw_outputs_authorized
 *  5. physical_sdc_state_known
 *
 * Physical Tractive System / AMS_IN outputs remain unauthorized and untouched.
 */

#include "kr_safety.h"
#include "kr_platform.h"

#include <string.h>

static struct {
    bool initialized;
    kr_sdc_if_state_t state;
} g_sdc_if;

kr_status_t kr_sdc_if_init(bool hw_cfg_valid, bool hw_outputs_authorized) {
    if (!kr_platform_is_initialized()) {
        memset(&g_sdc_if, 0, sizeof(g_sdc_if));
        return KR_ERR_NOT_INITIALIZED;
    }

    memset(&g_sdc_if, 0, sizeof(g_sdc_if));
    g_sdc_if.state.logical_ams_healthy = false;
    g_sdc_if.state.logical_ams_in_ok_req = false;
    g_sdc_if.state.hw_cfg_valid = hw_cfg_valid;
    /*
     * Even if a caller passes hw_outputs_authorized=true, never enable physical
     * outputs when hw_cfg_valid is false. Unverified platform targets pass false.
     */
    g_sdc_if.state.hw_outputs_authorized = (hw_cfg_valid && hw_outputs_authorized);
    g_sdc_if.state.physical_sdc_state_known = false;
    g_sdc_if.state.physical_sdc_closed = false;
    g_sdc_if.state.fault_latch_sw_active = !hw_cfg_valid;
    g_sdc_if.initialized = true;

    return KR_OK;
}

kr_status_t kr_sdc_if_latch_sw_fault(void) {
    if (!kr_platform_is_initialized() || !g_sdc_if.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    g_sdc_if.state.fault_latch_sw_active = true;
    g_sdc_if.state.logical_ams_in_ok_req = false;
    g_sdc_if.state.logical_ams_healthy = false;
    return KR_OK;
}

kr_status_t kr_sdc_if_set_ext_latch_state(bool known, bool ext_latch_open) {
    if (!kr_platform_is_initialized() || !g_sdc_if.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    g_sdc_if.state.ext_latch_state_known = known;
    g_sdc_if.state.ext_latch_open = (known && ext_latch_open);
    if (known && ext_latch_open) {
        g_sdc_if.state.logical_ams_in_ok_req = false;
        g_sdc_if.state.logical_ams_healthy = false;
    }
    return KR_OK;
}

kr_status_t kr_sdc_if_set_request(bool logical_ams_in_ok_req, kr_sdc_auth_state_t *auth_out) {
    if (!kr_platform_is_initialized() || !g_sdc_if.initialized) {
        if (auth_out != NULL) {
            memset(auth_out, 0, sizeof(*auth_out));
        }
        return KR_ERR_NOT_INITIALIZED;
    }

    /* Any latched SW/HW fault or invalid HW config forces logical request fail-closed */
    if (!g_sdc_if.state.hw_cfg_valid ||
        g_sdc_if.state.fault_latch_sw_active ||
        (g_sdc_if.state.ext_latch_state_known && g_sdc_if.state.ext_latch_open)) {
        g_sdc_if.state.logical_ams_in_ok_req = false;
        g_sdc_if.state.logical_ams_healthy = false;
    } else {
        g_sdc_if.state.logical_ams_in_ok_req = logical_ams_in_ok_req;
        g_sdc_if.state.logical_ams_healthy = logical_ams_in_ok_req;
    }

    if (auth_out != NULL) {
        auth_out->logical_ams_in_ok_req = g_sdc_if.state.logical_ams_in_ok_req;
        auth_out->hw_output_driver_enabled = g_sdc_if.state.hw_outputs_authorized;
        auth_out->sdc_state_known = g_sdc_if.state.physical_sdc_state_known;
        auth_out->fault_latch_sw_active = g_sdc_if.state.fault_latch_sw_active;
    }

    if (logical_ams_in_ok_req && !g_sdc_if.state.hw_outputs_authorized) {
        return KR_ERR_NOT_AUTHORIZED;
    }

    return KR_OK;
}

kr_status_t kr_sdc_if_get_state(kr_sdc_if_state_t *state_out) {
    if (state_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_sdc_if.initialized) {
        memset(state_out, 0, sizeof(*state_out));
        return KR_ERR_NOT_INITIALIZED;
    }
    *state_out = g_sdc_if.state;
    return KR_OK;
}
