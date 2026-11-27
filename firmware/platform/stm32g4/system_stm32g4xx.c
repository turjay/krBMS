/**
  ******************************************************************************
  * @file    system_stm32g4xx.c
  * @brief   krBMS CMSIS Cortex-M4F System Source File for STM32G473RET6.
  *
  * Copyright (c) 2019 STMicroelectronics. All rights reserved.
  *
  * Provenance & License:
  *   Adapted from STM32CubeG4 v1.6.3 template system_stm32g4xx.c
  *   (STMicroelectronics CMSIS Device, licensed under Apache-2.0; see
  *   LICENSE-STM32G4-CMSIS.txt in this directory).
  *
  * Notice of Modifications (Apache-2.0 Section 4(b)):
  *   Uses internal HSI (16 MHz) reference clock after reset. External HSE crystal
  *   frequency is not activated until hardware schematics specify the crystal
  *   configuration.
  ******************************************************************************
  */

#include "stm32g4xx.h"

#if !defined(HSE_VALUE)
  #define HSE_VALUE    (16000000UL) /* Placeholder only; HSE not activated */
#endif

#if !defined(HSI_VALUE)
  #define HSI_VALUE    (16000000UL) /* Internal HSI 16 MHz */
#endif

uint32_t SystemCoreClock = HSI_VALUE;

const uint8_t AHBPrescTable[16] = {
    0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
    1U, 2U, 3U, 4U, 6U, 7U, 8U, 9U
};
const uint8_t APBPrescTable[8] = {
    0U, 0U, 0U, 0U, 1U, 2U, 3U, 4U
};

void SystemInit(void) {
#if (__FPU_PRESENT == 1U) && (__FPU_USED == 1U)
    /* Enable CP10 and CP11 Full Access for Cortex-M4F single-precision FPU */
    SCB->CPACR |= ((3UL << (10U * 2U)) | (3UL << (11U * 2U)));
    __DSB();
    __ISB();
#endif
}

void SystemCoreClockUpdate(void) {
    uint32_t tmp;
    uint32_t pllvco;
    uint32_t pllr;
    uint32_t pllsource;
    uint32_t pllm;

    switch (RCC->CFGR & RCC_CFGR_SWS) {
        case 0x04U: /* HSI used as system clock source */
            SystemCoreClock = HSI_VALUE;
            break;

        case 0x08U: /* HSE used as system clock source */
            SystemCoreClock = HSE_VALUE;
            break;

        case 0x0CU: /* PLL used as system clock source */
            pllsource = (RCC->PLLCFGR & RCC_PLLCFGR_PLLSRC);
            pllm = ((RCC->PLLCFGR & RCC_PLLCFGR_PLLM) >> 4U) + 1U;
            if (pllsource == 0x02UL) {
                pllvco = (HSI_VALUE / pllm);
            } else {
                pllvco = (HSE_VALUE / pllm);
            }
            pllvco = pllvco * ((RCC->PLLCFGR & RCC_PLLCFGR_PLLN) >> 8U);
            pllr = (((RCC->PLLCFGR & RCC_PLLCFGR_PLLR) >> 25U) + 1U) * 2U;
            if (pllr != 0U) {
                SystemCoreClock = pllvco / pllr;
            }
            break;

        default:
            SystemCoreClock = HSI_VALUE;
            break;
    }

    tmp = AHBPrescTable[((RCC->CFGR & RCC_CFGR_HPRE) >> 4U)];
    SystemCoreClock >>= tmp;
}
