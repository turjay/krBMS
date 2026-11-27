// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file platform_sil.c
 * @brief Host Platform-Level Software-in-the-Loop (SIL) Smoke Runner.
 *
 * Scope Limitation:
 *   Exercises virtual-clock initialization, canonical configuration provenance checks,
 *   Data Manager fail-closed initialization, and SysMon watchdog gating only.
 *   Does not represent full 130s4p electro-thermal battery plant simulation.
 */

#include "kr_cfg.h"
#include "kr_cfg_defaults.h"
#include "kr_data_mgr.h"
#include "kr_platform_host.h"
#include "kr_safety.h"
#include "kr_sys_mon.h"

#include <stdio.h>

int main(void) {
    kr_cfg_bundle_t sim_cfg;
    kr_cfg_bundle_t tgt_cfg;
    kr_safety_snapshot_t safety;
    kr_sdc_if_state_t sdc_state;
    bool sim_outputs = true;
    bool tgt_outputs = true;
    bool wdg_permit = true;
    uint32_t step;

    kr_host_reset_all();
    kr_host_set_time_ms(0U);

    if ((kr_platform_init() != KR_OK) || (kr_data_mgr_init() != KR_OK) || (kr_sys_mon_init() != KR_OK)) {
        printf("FAIL: Platform SIL bootstrap error\n");
        return 1;
    }

    kr_cfg_build_simulation_default(&sim_cfg);
    kr_cfg_build_target_unverified_default(&tgt_cfg);

    if ((kr_cfg_validate_for_target(&sim_cfg, false, &sim_outputs) != KR_OK) || sim_outputs) {
        printf("FAIL: Simulation config failed or unexpectedly authorized physical outputs\n");
        return 1;
    }

    if (kr_cfg_validate_for_target(&sim_cfg, true, &sim_outputs) != KR_ERR_NOT_AUTHORIZED) {
        printf("FAIL: Simulation config was not rejected on target mode\n");
        return 1;
    }

    if ((kr_cfg_validate_for_target(&tgt_cfg, true, &tgt_outputs) != KR_OK) || tgt_outputs) {
        printf("FAIL: Target unverified config unexpectedly authorized physical outputs\n");
        return 1;
    }

    if (kr_sdc_if_init(true, tgt_outputs) != KR_OK) {
        printf("FAIL: SDC interface init failed\n");
        return 1;
    }

    for (step = 0U; step < 10U; step++) {
        uint32_t now_ms = step * 10U;
        kr_health_token_t tok;
        kr_host_set_time_ms(now_ms);

        tok.task_id = KR_TASK_SAFETY_SUP;
        tok.timestamp_ms = now_ms;
        tok.generation = step + 1U;
        tok.subsystem_ready = false; /* Simulation baseline without active safety evaluation stays unready */
        (void)kr_sys_mon_report_token(&tok);

        (void)kr_sys_mon_eval_wdg(now_ms, &wdg_permit);
        if (wdg_permit) {
            printf("FAIL: Watchdog unexpectedly permitted at step %lu\n", (unsigned long)step);
            return 1;
        }
    }

    (void)kr_data_read_safety(&safety, 5U);
    (void)kr_sdc_if_get_state(&sdc_state);

    printf("PASS: krBMS Platform-Level SIL (virtual-clock bootstrap, fail-closed=%d, hw_auth=%d, wdg_permit=%d)\n",
           safety.logical_ams_in_ok_req ? 1 : 0,
           sdc_state.hw_outputs_authorized ? 1 : 0,
           wdg_permit ? 1 : 0);
    return 0;
}
