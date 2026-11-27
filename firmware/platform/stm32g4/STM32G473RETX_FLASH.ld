/* SPDX-License-Identifier: Apache-2.0 */
/* Copyright 2026 Türkay Kurtaran */
/*
 * krBMS Custom Linker Script for STM32G473RET6
 * Authoritative References:
 *   - RM0440 (Memory map: 512 KiB Flash, 80 KiB SRAM1, 16 KiB SRAM2, 32 KiB CCMSRAM)
 *   - STM32CubeG4 v1.6.3 stm32g473xx.h
 *   - ES0430 Rev 10 (Errata §2.2.6 SRAM write error handled in startup_stm32g473xx.s)
 *
 * CRITICAL MEMORY BOUNDARY:
 *   SRAM1 (0x20000000, 80K) and SRAM2 (0x20014000, 16K) end at 0x20018000.
 *   CCMSRAM is mapped exclusively at 0x10000000 (32K, CPU I/D-bus only, NOT DMA-accessible).
 *   Its System-bus alias at 0x20018000..0x2001FFFF is intentionally NOT assigned to RAM
 *   to prevent silent physical memory corruption (unlike generic 128K G474 templates).
 */

ENTRY(Reset_Handler)

_Min_Heap_Size  = 0x0;    /* Dynamic heap prohibited (static allocation only) */
_Min_Stack_Size = 0x1000; /* 4096 bytes reserved for MSP / interrupt stack in CCMSRAM */

MEMORY
{
  FLASH   (rx)  : ORIGIN = 0x08000000, LENGTH = 512K
  SRAM1   (xrw) : ORIGIN = 0x20000000, LENGTH = 80K
  SRAM2   (xrw) : ORIGIN = 0x20014000, LENGTH = 16K
  CCMSRAM (xrw) : ORIGIN = 0x10000000, LENGTH = 32K
}

_estack = ORIGIN(CCMSRAM) + LENGTH(CCMSRAM); /* 0x10008000 (8-byte aligned) */

SECTIONS
{
  /* Interrupt vector table at start of Flash */
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } >FLASH

  /* Executable program code */
  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)

    KEEP(*(.init))
    KEEP(*(.fini))

    . = ALIGN(4);
    _etext = .;
  } >FLASH

  /* Read-only constants and static Flash configuration bundles */
  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    *(.kr_cfg_rodata)
    *(.kr_cfg_rodata*)
    . = ALIGN(4);
  } >FLASH

  .ARM.extab (READONLY) :
  {
    . = ALIGN(4);
    *(.ARM.extab* .gnu.linkonce.armextab.*)
    . = ALIGN(4);
  } >FLASH

  .ARM (READONLY) :
  {
    . = ALIGN(4);
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
    . = ALIGN(4);
  } >FLASH

  .preinit_array (READONLY) :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .init_array (READONLY) :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .fini_array (READONLY) :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
    . = ALIGN(4);
  } >FLASH

  /* LMA of .data in Flash */
  _sidata = LOADADDR(.data);

  /* Initialized data in DMA-accessible SRAM1 */
  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } >SRAM1 AT> FLASH

  /* Zero-initialized data (Data Manager stores, task stacks, TCBs, mutexes) in SRAM1 */
  .bss :
  {
    . = ALIGN(8);
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(8);
    _ebss = .;
    __bss_end__ = _ebss;
  } >SRAM1

  /* Dedicated DMA-accessible buffers strictly in SRAM1 (32-byte aligned) */
  .dma_buffers (NOLOAD) :
  {
    . = ALIGN(32);
    _sdma_buffers = .;
    KEEP(*(.dma_buffers))
    KEEP(*(.dma_buffers*))
    . = ALIGN(32);
    _edma_buffers = .;
  } >SRAM1

  /* Dedicated CAN software ring / descriptor staging buffers strictly in SRAM1 */
  .can_buffers (NOLOAD) :
  {
    . = ALIGN(32);
    _scan_buffers = .;
    KEEP(*(.can_buffers))
    KEEP(*(.can_buffers*))
    . = ALIGN(32);
    _ecan_buffers = .;
  } >SRAM1

  /* Diagnostic retention & parity-protected storage in SRAM2 (16 KiB) */
  .diag_sram2 (NOLOAD) :
  {
    . = ALIGN(8);
    _sdiag_sram2 = .;
    KEEP(*(.diag_sram2))
    KEEP(*(.diag_sram2*))
    . = ALIGN(8);
    _ediag_sram2 = .;
  } >SRAM2

  /* CPU-only zero-wait-state CCMSRAM data (non-DMA) */
  .ccm_bss (NOLOAD) :
  {
    . = ALIGN(8);
    _sccm_bss = .;
    *(.ccm_bss)
    *(.ccm_bss*)
    . = ALIGN(8);
    _eccm_bss = .;
  } >CCMSRAM

  /* Reserve MSP interrupt stack in CCMSRAM and anchor end symbols cleanly */
  ._user_heap_stack :
  {
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >CCMSRAM

  .ARM.attributes 0 : { *(.ARM.attributes) }
}

/* Mandatory architectural placement & memory-bound assertions */
ASSERT((ORIGIN(SRAM1) + LENGTH(SRAM1)) == ORIGIN(SRAM2),
       "SRAM1 (80K) must abut SRAM2 (16K) at 0x20014000")
ASSERT((ORIGIN(SRAM2) + LENGTH(SRAM2)) == 0x20018000,
       "SRAM2 must end strictly before CCMSRAM S-bus alias 0x20018000")
ASSERT(_Min_Heap_Size == 0,
       "Dynamic heap allocation must remain zero (static RTOS policy)")
ASSERT((_sdma_buffers >= ORIGIN(SRAM1)) && (_edma_buffers <= (ORIGIN(SRAM1) + LENGTH(SRAM1))),
       "DMA buffers must reside strictly in DMA-accessible SRAM1")
ASSERT((_scan_buffers >= ORIGIN(SRAM1)) && (_ecan_buffers <= (ORIGIN(SRAM1) + LENGTH(SRAM1))),
       "CAN buffers must reside strictly in DMA-accessible SRAM1")
ASSERT(_estack == (ORIGIN(CCMSRAM) + LENGTH(CCMSRAM)),
       "Initial MSP _estack must match top of CCMSRAM (0x10008000)")
ASSERT((_eccm_bss + _Min_Stack_Size) <= _estack,
       "Insufficient CCMSRAM remaining for MSP interrupt stack")
