# Hardware Interfaces & Integration Boundaries

`krBMS` isolates hardware-independent core logic (`kr_core`) behind explicit platform and safety boundaries (`kr_platform.h`, `kr_sdc_if.h`). Target STM32G473 peripheral adapters compile cleanly in `Debug`/`Release` builds and fail closed (`KR_ERR_NOT_SUPPORTED`) until PCB pinouts and electrical circuits are commissioned.

---

## Interface Matrix Summary

| Interface | Implementation File | Status | Validation Scope |
|---|---|---|---|
| STM32G4 Clock & Core Startup | `startup_stm32g473xx.s`, `system_stm32g4xx.c`, `kr_platform_stm32.c` | `16 MHz HSI` active baseline; HSE/PLL unconfigured | ARM `Debug`/`Release` ELF link + `.map`/`.su` audit only; unexecuted on silicon |
| SPI / isoSPI AFE Link | `kr_platform_spi_can_stm32.c` (`kr_platform_spi_rx_tx`) | **Gated (`KR_ERR_NOT_SUPPORTED`)** | ADI protocol/drivers verified on host against virtual `kr_adi_emulator` |
| Classical CAN 2.0A (`FDCAN`) | `kr_platform_spi_can_stm32.c` (`kr_platform_can_*`) | **Gated (`KR_ERR_NOT_SUPPORTED`)** | CAN codec/queues verified on host SIL bridge & DBC golden vectors |
| Shutdown Circuit (`AMS_IN` / Fault Latch) | `kr_sdc_if.c`, `kr_platform_stm32.c` | Logical shutdown active; GPIO actuation **disabled** | Host unit, SIL, and fault-injection/mutation tests (`MUT-05`/`06`/`14`) |
| Independent Watchdog (`IWDG`) | `kr_sys_mon.c`, `kr_platform_stm32.c` | Supervised SW kick policy; HW peripheral **inactive** | Rollover-safe host/SIL tests (`INV-12`/`13`, `MUT-12`/`13`) |
| Passive Cell Balancing (`DCC`) | `kr_balancing.c`, `kr_afe_acq.c` | Logical state machine verified; target `DCC` **inhibited (`0`)** | Host SIL (`INV-01`/`02`, `MUT-15`/`18`) + stuck-FET readback tests |
| High-Res Timer & Flash NVM Diagnostics | `kr_hr_time_stm32.c`, `kr_diag_log.c` | **Gated (`KR_ERR_NOT_SUPPORTED`)** / `SRAM2` RAM retention | Host microsecond rollover tests + `SRAM2` freeze-frame tests |

---

## 1. STM32G473 Clock, Startup & Memory Regions
- **Supported Software Functionality:** Cortex-M4F hard-float (`fpv4-sp-d16`) initialization, `ES0430` Rev 10 Erratum 2.2.6 SRAM dummy-read workaround, static zeroing of `.dma_buffers`, `.can_buffers` (`SRAM1`), `.diag_sram2` (`SRAM2`), and `.ccm_bss` (`CCMSRAM`), plus static FreeRTOS V11.3.0 tick startup.
- **Interface Contract:** Linker symbols defined in [`STM32G473RETX_FLASH.ld`](../firmware/platform/stm32g4/STM32G473RETX_FLASH.ld); `_Min_Heap_Size = 0x0`.
- **Required Hardware Configuration:** External HSE oscillator frequency/load capacitance and target PLL tree configuration (up to `170 MHz`).
- **Implementation Status:** Runs on internal `16 MHz HSI` baseline after reset; HSE remains disabled.
- **Validation Scope:** ARM GNU GCC `13.3.1` `Debug`/`Release` ELF builds and static `.su` stack depth audit; never executed on physical silicon.

## 2. SPI / isoSPI AFE Link (`ADBMS6830B`, `ADBMS2950B`, `ADBMS6822`)
- **Supported Software Functionality:** Clean-room `PEC-15`/`PEC-10` framing, `CCNT` tracking, `WDCFGA`/`WDCFGB` verify, `ADCV`/`ADSV`/`ADOW`, `MUTE`/`UNMUTE`, reversible Port A/Port B dual-end scan failover without masking ring breaks (`kr_adi_proto`, `kr_isospi`, `kr_adi_chain`).
- **Interface Contract:** Single-task SPI owner (`Task_AfeAcq`) invoking `kr_platform_spi_rx_tx(bus_id, tx, rx, len, timeout_ms)`.
- **Required Hardware Configuration:** SPI peripheral instances, DMA channels (`SRAM1` aligned buffers), chip-select GPIOs, isoSPI wakeup/idle timings, and `ADBMS2950B` vs non-`B` silicon identification.
- **Implementation Status:** `kr_platform_spi_rx_tx()` returns `KR_ERR_NOT_SUPPORTED`; zero HAL SPI/DMA drivers enabled.
- **Validation Scope:** Host unit tests, isoSPI fault-injection tests, and `kr_adi_emulator` SIL scenarios.

## 3. Classical CAN 2.0A (`FDCAN`)
- **Supported Software Functionality:** Priority TX (`16 HP` / `64 BULK`) and `16`-slot RX rings (`kr_can_queue.c`), `24`-ID little-endian packing/validation (`kr_can_codec.c`), `CRC-8/SAE-J1850`, and read-only RX filtering (`kr_can_comm.c`).
- **Interface Contract:** Classical CAN 2.0A at `500 kbit/s` only via `kr_platform_can_init/tx/rx/get_status`.
- **Required Hardware Configuration:** `FDCAN` instance clock, TX/RX GPIO pin mux, transceiver standby/slope pinout, and verified external VCU/charger/IMD ICDs (`0x109` currently reports external interfaces unintegrated).
- **Implementation Status:** Target `kr_platform_can_*()` stubs return `KR_ERR_NOT_SUPPORTED`.
- **Validation Scope:** Golden vectors, fuzzing, DBC round-trip parity, SIL scenarios, and C-to-Inspector telemetry streaming.

## 4. Shutdown Circuit & External Fault Latch
- **Supported Software Functionality:** Deterministic active-HIGH-OK `logical_ams_in_ok_req` supervision (`kr_safety_sup.c`), software fault latch state retention (`kr_sdc_if.c`), and SDC-before-logging ordering (`INV-04`).
- **Interface Contract:** `kr_sdc_if_set_request()` and `kr_platform_set_ams_ok_gpio()` output logical state; `hw_outputs_authorized` requires verified target configuration.
- **Required Hardware Configuration:** `3.3 V -> 5 V` `AMS_IN` buffer polarity, external non-programmable latch/relay stage with manual physical reset, and `AMS` status indicator wiring.
- **Implementation Status:** Fail-closed (`allow_physical_outputs == false`, `hw_outputs_authorized == false`); zero GPIO pin actuation enabled.
- **Validation Scope:** Host safety invariant, SIL fault reaction (`< 500 ms` V/I, `< 1,000 ms` T), and mutation tests.

## 5. Independent Watchdog (`IWDG`)
- **Supported Software Functionality:** Rollover-safe task check-in supervision (`kr_sys_mon.c`) permitting watchdog kick only when `Task_SafetySup` and `Task_SysMon` are healthy and either `AFE_ACQ` is healthy or `controlled_shutdown_active && core_sw_ready`.
- **Interface Contract:** `kr_sys_mon_eval_wdg()` governs calls to `kr_platform_wdg_kick()`.
- **Required Hardware Configuration:** LSI frequency tolerance, target `IWDG` prescaler/reload window, and any external hardware watchdog pinout.
- **Implementation Status:** Physical `IWDG` initialization and servicing remain unactivated (`KR_ERR_NOT_SUPPORTED`).
- **Validation Scope:** Host rollover, hang injection (`MUT-12`), overrun (`MUT-13`), and clean unverified-board shutdown checks.

## 6. Passive Cell Balancing Outputs
- **Supported Software Functionality:** Hysteresis/dwell cell bleed selection (`kr_balancing.c`), per-IC concurrency caps, request expiry/`cfg_crc32` authentication (`kr_afe_acq.c`), `RDCFGB` readback comparison, and stuck/unintended FET latching (`KR_FLT_BAL_UNINTENDED`).
- **Interface Contract:** Separated `KR_DOM_BAL_REQ` and `KR_DOM_BAL_FB` Data Manager domains (`kr_bal_hw_authorized()`).
- **Required Hardware Configuration:** Bleed resistor values, slave thermal derating limits, and physical PCB bleed path sign-off.
- **Implementation Status:** Target balancing requests stay rejected (`DCC = 0x0000U`, `KR_ERR_NOT_AUTHORIZED`).
- **Validation Scope:** Host unit tests, 16-scenario balancing SIL, and Inspector fault matrix verification.

## 7. High-Resolution Timer & Non-Volatile Diagnostics
- **Supported Software Functionality:** Monotonic microsecond deltas (`kr_hr_time.c`) and bounded `32`-entry critical fault ring + first-critical latch capture (`kr_diag_log.c`) in `.diag_sram2`.
- **Interface Contract:** `kr_platform_hr_time_get_us()` and `kr_diag_log` NVM drain hooks.
- **Required Hardware Configuration:** `TIM2`/`TIM5` 32-bit timer clock config and target Flash/EEPROM wear-leveling partition.
- **Implementation Status:** Target `TIM` and NVM persistence hooks return `KR_ERR_NOT_SUPPORTED`; `SRAM2` freeze-frame logging operates in RAM only.
- **Validation Scope:** `UINT32_MAX` rollover tests and event overflow/preservation unit tests.
