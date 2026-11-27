// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_platform_stm32.c
 * @brief STM32G473RET6 target platform abstraction implementation.
 *
 * Non-actuating platform scope:
 *  - Configures documented internal HSI (16 MHz) reference clock baseline only.
 *  - Captures RCC_CSR reset cause cleanly.
 *  - Adapts FreeRTOS static PI mutexes, timebase, critical sections, ISR detection.
 *  - Keeps hardware watchdog refresh returning KR_ERR_NOT_SUPPORTED until LSI/clock
 * and Master PCB reset hardware evidence are resolved.
 */

#include "kr_platform.h"
#include "kr_timebase.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "stm32g4xx_hal.h"

#include <string.h>

_Static_assert(sizeof(((kr_platform_sync_t *)0)->opaque_storage) >= sizeof(StaticSemaphore_t),
               "kr_platform_sync_t opaque_storage too small for FreeRTOS StaticSemaphore_t");
_Static_assert(_Alignof(kr_platform_sync_t) >= _Alignof(StaticSemaphore_t),
               "kr_platform_sync_t alignment incompatible with StaticSemaphore_t");

typedef struct {
    uint32_t magic;
    uint32_t fault_count;
    uint32_t last_fault_code;
    uint32_t last_fault_detail;
    kr_reset_cause_t last_reset_cause;
} kr_diag_retention_t;

__attribute__((section(".diag_sram2")))
static kr_diag_retention_t g_diag_sram2;

__attribute__((section(".ccm_bss")))
static volatile uint32_t g_ccm_assert_line;

static struct {
    bool initialized;
    kr_reset_cause_t reset_cause;
} g_plat;

static kr_reset_cause_t capture_and_clear_reset_cause(void) {
    kr_reset_cause_t cause = KR_RESET_UNKNOWN;

    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET) {
        cause = KR_RESET_IWDG;
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST) != RESET) {
        cause = KR_RESET_WWDG;
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST) != RESET) {
        cause = KR_RESET_POR_BOR;
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST) != RESET) {
        cause = KR_RESET_PIN;
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST) != RESET) {
        cause = KR_RESET_SW;
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST) != RESET) {
        cause = KR_RESET_LPWR;
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_OBLRST) != RESET) {
        cause = KR_RESET_OBL;
    }

    __HAL_RCC_CLEAR_RESET_FLAGS();
    return cause;
}

static kr_status_t configure_hsi_reference_clock(void) {
    RCC_OscInitTypeDef osc_init;
    RCC_ClkInitTypeDef clk_init;

    memset(&osc_init, 0, sizeof(osc_init));
    memset(&clk_init, 0, sizeof(clk_init));

    __HAL_RCC_PWR_CLK_ENABLE();

    /* Documented internal 16 MHz HSI reference clock; external HSE untouched */
    osc_init.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc_init.HSIState = RCC_HSI_ON;
    osc_init.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc_init.PLL.PLLState = RCC_PLL_NONE;
    if (HAL_RCC_OscConfig(&osc_init) != HAL_OK) {
        return KR_ERR_HW_FAULT;
    }

    clk_init.ClockType = (RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                          RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2);
    clk_init.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    clk_init.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk_init.APB1CLKDivider = RCC_HCLK_DIV1;
    clk_init.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk_init, FLASH_LATENCY_0) != HAL_OK) {
        return KR_ERR_HW_FAULT;
    }

    return KR_OK;
}

kr_status_t kr_platform_init(void) {
    g_plat.initialized = false;
    g_plat.reset_cause = capture_and_clear_reset_cause();

    if (HAL_Init() != HAL_OK) {
        kr_platform_report_fault(0x00010001UL, 0UL);
        return KR_ERR_HW_FAULT;
    }

    /* Group 4 NVIC preemption priority bits (0..15, zero subpriority bits) per FreeRTOS CM4F */
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);

    if (configure_hsi_reference_clock() != KR_OK) {
        kr_platform_report_fault(0x00010002UL, 0UL);
        return KR_ERR_HW_FAULT;
    }

    g_diag_sram2.magic = 0x4B52424DUL; /* "KRBM" */
    g_diag_sram2.last_reset_cause = g_plat.reset_cause;
    g_ccm_assert_line = 0UL;
    g_plat.initialized = true;

    return KR_OK;
}

bool kr_platform_is_initialized(void) {
    return g_plat.initialized;
}

uint32_t kr_platform_get_time_ms(void) {
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        if (kr_platform_in_isr()) {
            return (uint32_t)xTaskGetTickCountFromISR();
        }
        return (uint32_t)xTaskGetTickCount();
    }
    return HAL_GetTick();
}

kr_status_t kr_platform_delay_ms(uint32_t delay_ms) {
    uint32_t ticks = 0U;
    if (!g_plat.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (kr_platform_in_isr()) {
        return KR_ERR_NOT_SUPPORTED;
    }
    if (kr_time_ms_to_ticks(delay_ms, (uint32_t)configTICK_RATE_HZ, &ticks) != KR_OK) {
        return KR_ERR_INVALID_ARG;
    }
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        vTaskDelay((TickType_t)ticks);
        return KR_OK;
    }
    return KR_ERR_NOT_INITIALIZED;
}

kr_status_t kr_platform_delay_until_ms(uint32_t *prev_wake_ms, uint32_t period_ms) {
    uint32_t period_ticks = 0U;
    TickType_t prev_tick;

    if ((prev_wake_ms == NULL) || (kr_time_validate_interval_ms(period_ms) != KR_OK)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!g_plat.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (kr_platform_in_isr() || (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED)) {
        return KR_ERR_NOT_SUPPORTED;
    }
    if (kr_time_ms_to_ticks(period_ms, (uint32_t)configTICK_RATE_HZ, &period_ticks) != KR_OK) {
        return KR_ERR_INVALID_ARG;
    }

    prev_tick = (TickType_t)(*prev_wake_ms);
    (void)xTaskDelayUntil(&prev_tick, (TickType_t)period_ticks);
    *prev_wake_ms = (uint32_t)prev_tick;
    return KR_OK;
}

bool kr_platform_in_isr(void) {
    return ((SCB->ICSR & SCB_ICSR_VECTACTIVE_Msk) != 0UL);
}

uint32_t kr_platform_enter_critical(void) {
    if (kr_platform_in_isr()) {
        uint32_t saved_isr = (uint32_t)taskENTER_CRITICAL_FROM_ISR();
        return (0x40000000UL | (saved_isr & 0x0FFFFFFFUL));
    }
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        taskENTER_CRITICAL();
        return 0x20000000UL;
    }
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        return (0x80000000UL | (primask & 1UL));
    }
}

void kr_platform_exit_critical(uint32_t saved_state) {
    if ((saved_state & 0x40000000UL) != 0UL) {
        taskEXIT_CRITICAL_FROM_ISR((UBaseType_t)(saved_state & 0x0FFFFFFFUL));
    } else if ((saved_state & 0x20000000UL) != 0UL) {
        taskEXIT_CRITICAL();
    } else if ((saved_state & 0x80000000UL) != 0UL) {
        __set_PRIMASK(saved_state & 1UL);
    } else {
        /* Invalid token ignored defensively */
    }
}

kr_status_t kr_platform_mutex_init(kr_platform_sync_t *mtx) {
    SemaphoreHandle_t handle;

    if (mtx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (kr_platform_in_isr()) {
        return KR_ERR_NOT_SUPPORTED;
    }

    memset(mtx, 0, sizeof(*mtx));
    handle = xSemaphoreCreateMutexStatic((StaticSemaphore_t *)(void *)mtx->opaque_storage);
    if (handle == NULL) {
        return KR_ERR_INVALID_DATA;
    }
    mtx->initialized = true;
    return KR_OK;
}

kr_status_t kr_platform_mutex_lock(kr_platform_sync_t *mtx, uint32_t timeout_ms) {
    uint32_t ticks = 0U;
    SemaphoreHandle_t handle;

    if (mtx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (kr_platform_in_isr()) {
        return KR_ERR_NOT_SUPPORTED;
    }
    if (!mtx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (kr_time_ms_to_ticks(timeout_ms, (uint32_t)configTICK_RATE_HZ, &ticks) != KR_OK) {
        return KR_ERR_INVALID_ARG;
    }

    handle = (SemaphoreHandle_t)(void *)mtx->opaque_storage;
    if (xSemaphoreTake(handle, (TickType_t)ticks) != pdTRUE) {
        return KR_ERR_TIMEOUT;
    }
    return KR_OK;
}

kr_status_t kr_platform_mutex_unlock(kr_platform_sync_t *mtx) {
    SemaphoreHandle_t handle;

    if (mtx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (kr_platform_in_isr()) {
        return KR_ERR_NOT_SUPPORTED;
    }
    if (!mtx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    handle = (SemaphoreHandle_t)(void *)mtx->opaque_storage;
    if (xSemaphoreGive(handle) != pdTRUE) {
        return KR_ERR_INVALID_DATA;
    }
    return KR_OK;
}

kr_reset_cause_t kr_platform_get_reset_cause(void) {
    return g_plat.reset_cause;
}

void kr_platform_assert_failed(const char *file, uint32_t line) {
    (void)file;
    __disable_irq();
    g_ccm_assert_line = line;
    kr_platform_report_fault(0xA55E0001UL, line);
    __DSB();
    for (;;) {
        __NOP();
    }
}

void kr_platform_report_fault(uint32_t fault_code, uint32_t detail) {
    g_diag_sram2.fault_count++;
    g_diag_sram2.last_fault_code = fault_code;
    g_diag_sram2.last_fault_detail = detail;
}

uint32_t kr_platform_get_last_fault_code(void) {
    return g_diag_sram2.last_fault_code;
}

kr_status_t kr_platform_wdg_service(void) {
    if (!g_plat.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    /* IWDG/WWDG remain unactivated pending HW schematic & clock verification */
    return KR_ERR_NOT_SUPPORTED;
}
