// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file FreeRTOSConfig.h
 * @brief Native FreeRTOS Kernel V11.3.0 LTS configuration for STM32G473RET6.
 *
 * Design Policies:
 *  - Static allocation exclusively (configSUPPORT_STATIC_ALLOCATION = 1,
 *    configSUPPORT_DYNAMIC_ALLOCATION = 0, zero heap_x.c linked).
 *  - No CMSIS-RTOS2 wrapper layer.
 *  - 1 kHz RTOS tick (scheduling tick, NOT a high-resolution timebase).
 *  - Software timers disabled (configUSE_TIMERS = 0) to eliminate unused
 * Timer Service Task SRAM overhead.
 *  - Stack overflow checking method 2 enabled.
 *  - 4-bit NVIC priority space matching stm32g473xx.h (__NVIC_PRIO_BITS = 4).
 */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include <stdint.h>

extern uint32_t SystemCoreClock;
void kr_platform_assert_failed(const char *file, uint32_t line);

#define configUSE_PREEMPTION                    1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1
#define configUSE_TICKLESS_IDLE                 0
#define configCPU_CLOCK_HZ                      (SystemCoreClock)
#define configTICK_RATE_HZ                      ((TickType_t)1000U)
#define configTICK_TYPE_WIDTH_IN_BITS           TICK_TYPE_WIDTH_32_BITS
#define configMAX_PRIORITIES                    (8U)
#define configMINIMAL_STACK_SIZE                ((uint16_t)128U) /* 128 StackType_t = 512 B */
#define configMAX_TASK_NAME_LEN                 (20U)
#define configIDLE_SHOULD_YIELD                 1
#define configUSE_TASK_NOTIFICATIONS            1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES   2
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             0
#define configUSE_COUNTING_SEMAPHORES           0
#define configUSE_TIME_SLICING                  0
#define configUSE_QUEUE_SETS                    0
#define configQUEUE_REGISTRY_SIZE               0
#define configUSE_NEWLIB_REENTRANT              0
#define configENABLE_BACKWARD_COMPATIBILITY     0
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS 0

/* Static Allocation Only (Zero Dynamic Heap) */
#define configSUPPORT_STATIC_ALLOCATION         1
#define configSUPPORT_DYNAMIC_ALLOCATION        0
#define configKERNEL_PROVIDED_STATIC_MEMORY     0

/* Hook Functions */
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_MALLOC_FAILED_HOOK            0
#define configUSE_DAEMON_TASK_STARTUP_HOOK      0

/* Software Timers Disabled (avoids Timer Task TCB + stack allocation) */
#define configUSE_TIMERS                        0
#define configTIMER_TASK_PRIORITY               2
#define configTIMER_QUEUE_LENGTH                4
#define configTIMER_TASK_STACK_DEPTH            configMINIMAL_STACK_SIZE

/* Diagnostics & Tracing */
#define configUSE_TRACE_FACILITY                0
#define configGENERATE_RUN_TIME_STATS           0
#define configUSE_STATS_FORMATTING_FUNCTIONS    0
#define configRECORD_STACK_HIGH_ADDRESS         1

/* Cortex-M4F NVIC Interrupt Priority Configuration (__NVIC_PRIO_BITS == 4) */
#define configPRIO_BITS                         4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY         15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY    5
#define configKERNEL_INTERRUPT_PRIORITY \
    (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8U - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8U - configPRIO_BITS))

/* Hardware FPU Configuration */
#define configENABLE_FPU                        1
#define configENABLE_MPU                        0

/* Assertion Policy (fail-closed) */
#define configASSERT(x) \
    do { if ((x) == 0) { kr_platform_assert_failed(__FILE__, (uint32_t)__LINE__); } } while (0)

/* Map FreeRTOS port handlers directly to CMSIS vector table names */
#define vPortSVCHandler    SVC_Handler
#define xPortPendSVHandler PendSV_Handler

/* Selective API inclusions */
#define INCLUDE_vTaskPrioritySet                0
#define INCLUDE_uxTaskPriorityGet               0
#define INCLUDE_vTaskDelete                     0
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_xTaskGetIdleTaskHandle          0

#endif /* FREERTOS_CONFIG_H */
