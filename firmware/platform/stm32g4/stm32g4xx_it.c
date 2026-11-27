// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file stm32g4xx_it.c
 * @brief STM32G473RET6 Cortex-M4F system exception & SysTick interrupt handlers.
 *
 * Errata Compliance (ES0430 Rev 10):
 *  - Section 2.1.2 (Arm 776924): All C ISRs contain > 2 instructions.
 *  - Section 2.1.3 (Arm 838869): Explicit __DSB() barrier executed before
 *    exception return after peripheral/interrupt state writes.
 */

#include "FreeRTOS.h"
#include "task.h"
#include "stm32g4xx_hal.h"
#include "kr_platform.h"

void xPortSysTickHandler(void);

static volatile uint32_t g_fault_vector_latched = 0U;

void NMI_Handler(void) {
    g_fault_vector_latched = 2U;
    kr_platform_report_fault(0x00000002UL, 0UL);
    __DSB();
    for (;;) {
        __NOP();
    }
}

void HardFault_Handler(void) {
    g_fault_vector_latched = 3U;
    kr_platform_report_fault(0x00000003UL, SCB->CFSR);
    __DSB();
    for (;;) {
        __NOP();
    }
}

void MemManage_Handler(void) {
    g_fault_vector_latched = 4U;
    kr_platform_report_fault(0x00000004UL, SCB->CFSR);
    __DSB();
    for (;;) {
        __NOP();
    }
}

void BusFault_Handler(void) {
    g_fault_vector_latched = 5U;
    kr_platform_report_fault(0x00000005UL, SCB->CFSR);
    __DSB();
    for (;;) {
        __NOP();
    }
}

void UsageFault_Handler(void) {
    g_fault_vector_latched = 6U;
    kr_platform_report_fault(0x00000006UL, SCB->CFSR);
    __DSB();
    for (;;) {
        __NOP();
    }
}

void DebugMon_Handler(void) {
    __DSB();
}

void SysTick_Handler(void) {
    HAL_IncTick();
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        xPortSysTickHandler();
    }
    __DSB();
}
