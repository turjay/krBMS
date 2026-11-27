// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file main.c
 * @brief krBMS consolidated STM32G473RET6 entry point & static FreeRTOS scheduler bootstrap.
 *
 * Non-actuating target baseline:
 *  1. Executes deterministic boot & config checks (`kr_app_rt_boot_init`, target-unverified, no output auth).
 *  2. Initializes safety, AFE, CAN, estimator, OpLim, balancing, and DiagLog subsystems (partial fail safe).
 *  3. Creates all 6 static FreeRTOS tasks in SRAM1 (`zero heap_x.c`) and starts the scheduler.
 */

#include "kr_app_runtime.h"
#include "kr_app_tasks.h"
#include "kr_platform.h"
#include "kr_safety.h"

#include "FreeRTOS.h"
#include "task.h"

#include <string.h>

static void fail_closed_halt(uint32_t fault_code, uint32_t detail) {
    kr_platform_report_fault(fault_code, detail);
    (void)kr_sdc_if_init(false, false);
    for (;;) {
        /* Fail-closed halt; no physical actuation permitted */
    }
}

int main(void) {
    kr_app_rt_boot_cfg_t boot_cfg;
    kr_status_t st;

    memset(&boot_cfg, 0, sizeof(boot_cfg));
    boot_cfg.is_target_hw = true;
    boot_cfg.allow_sim_logical_auth = false;

    st = kr_app_rt_boot_init(&boot_cfg);
    if (st != KR_OK) {
        fail_closed_halt(0x00090101UL, (uint32_t)st);
    }

    /* Partial subsystem initialization errors leave safety/telemetry observable without physical auth */
    (void)kr_app_rt_init_subsystems();

    if (kr_app_tasks_create_all() != KR_OK) {
        fail_closed_halt(0x00090102UL, 0UL);
    }

    vTaskStartScheduler();

    /* Unreachable cleanly under static FreeRTOS allocation */
    fail_closed_halt(0x00090103UL, 0UL);
    return 0;
}
