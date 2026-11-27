# FreeRTOS Task Schedule, Memory Layout & Concurrency

`krBMS` runs on `FreeRTOS-Kernel V11.3.0 LTS` with **100% static allocation** (`configSUPPORT_STATIC_ALLOCATION = 1`, `configSUPPORT_DYNAMIC_ALLOCATION = 0`, `configUSE_TIMERS = 0`, `configUSE_PREEMPTION = 1`, `configUSE_TIME_SLICING = 0`, `configUSE_MUTEXES = 1`).

---

## 1. Authoritative 6-Task Static Schedule (`kr_app_tasks.c`)

Verified directly against [`firmware/application/kr_app_tasks.c`](../firmware/application/kr_app_tasks.c) lines 24–45 and `FreeRTOSConfig.h`:

| Task | Priority | Period | Deadline / Max Age | Static Stack | WDG Health Policy |
|---|---:|---:|---:|---:|---|
| `Task_SafetySup` | **`6`** *(Highest App)* | `10 ms` | `25 ms` | `2,048 B` (`512` w) | Mandatory (`required_for_wdg = true`) |
| `Task_AfeAcq` | **`5`** | `10 ms` | `25 ms` | `2,560 B` (`640` w) | Mandatory (`required_for_wdg = true`; `subsystem_ready=false` when target HW gated) |
| `Task_SysMon` | **`4`** | `20 ms` | `50 ms` | `1,536 B` (`384` w) | Mandatory (`required_for_wdg = true`) |
| `Task_CanComm` | **`3`** | `10 ms` | `100 ms` | `2,048 B` (`512` w) | Supervised Non-Critical (`required_for_wdg = false`) |
| `Task_AppEst` | **`2`** | `100 ms` | `250 ms` | `3,072 B` (`768` w) | Supervised Non-Critical (`required_for_wdg = false`) |
| `Task_DiagLog` | **`1`** *(Lowest App)* | `200 ms` | `500 ms` | `1,536 B` (`384` w) | Supervised Non-Critical (`required_for_wdg = false`) |
| `IDLE` (Kernel) | `0` | Continuous | — | `512 B` (`128` w) | Hardware stack overflow hook (`configCHECK_FOR_STACK_OVERFLOW = 2`) |

**Anti-Catch-Up Periodic Loop:** If a task overruns its period, `kr_app_tasks.c` increments `missed_activations`, re-anchors `last_wake = now_tick`, and yields rather than firing a burst catch-up storm that would starve lower-priority telemetry tasks.

---

## 2. Eight-Domain Data Manager (`kr_data_mgr.c`)

Inter-task telemetry uses **single-writer / multi-reader Priority-Inheritance (`PI`) mutex copy-out domains** rather than lock-free seqlocks (eliminating seqlock reader starvation under preemptive fixed-priority scheduling on single-core Cortex-M4F):

| Domain | Single Writer | Primary Readers | Rationale |
|---|---|---|---|
| `KR_DOM_PACK` | `Task_AfeAcq` | `SafetySup`, `AppEst`, `CanComm` | Pack V, shunt/Hall I, 64-bit `kr_curr_accum_t` |
| `KR_DOM_CELL_V` | `Task_AfeAcq` | `SafetySup`, `AppEst`, `CanComm` | `130`-SG cell voltages, open-wire & redundancy bits |
| `KR_DOM_TEMP` | `Task_AfeAcq` | `SafetySup`, `AppEst`, `CanComm` | Cell NTCs, segment min/max temps, valid bitmap |
| `KR_DOM_SAFETY` | `Task_SafetySup` | `AppEst`, `CanComm`, `SysMon`, `DiagLog` | BMS SM state, active/latched faults, `logical_ams_ok` |
| `KR_DOM_EST` | `Task_AppEst` | `CanComm` | `float32` SOC/SOH, covariance, provenance (`SafetySup` never reads `EST`) |
| `KR_DOM_OPLIM` | `Task_AppEst` | `CanComm` | Uncertainty-derated `DCL`/`CCL` advisories |
| `KR_DOM_BAL` / `KR_DOM_BAL_REQ` | `Task_AppEst` | `Task_AfeAcq`, `CanComm` | Requested cell bleed masks + `expiry_ms` + `cfg_crc32` |
| `KR_DOM_BAL_FB` | `Task_AfeAcq` | `SafetySup`, `AppEst`, `CanComm` | Separate hardware readback (`RDCFGB`) vs request mask |

ISR mutex calls fail explicitly (`KR_ERR_NOT_SUPPORTED`). Contention timeouts return error status without overwriting caller fail-safe defaults.

---

## 3. STM32G473 Memory Map & Static Stack Analysis (`Release -O2 -g`)

Linker script [`STM32G473RETX_FLASH.ld`](../firmware/platform/stm32g4/STM32G473RETX_FLASH.ld) binds regions cleanly (`_Min_Heap_Size = 0x0`):
- **`FLASH` (`0x08000000`, `512 KiB`):** `74,548 B` (`14.22%`) — `.isr_vector` + `.text` + `.data` LMA.
- **`SRAM1` (`0x20000000`, `80 KiB`):** `44,448 B` (`54.26%`) — `.data` (`96 B`) + `.bss` (`43,816 B`) + `24 B` alignment pad + 32B-aligned `.dma_buffers` (`256 B`). Note: all DMA-accessible staging stays in `SRAM1`.
- **`SRAM2` (`0x20014000`, `16 KiB`):** `24 B` (`0.15%`) — `.diag_sram2` reset-retained fault records.
- **`CCMSRAM` (`0x10000000`, `32 KiB`, CPU-only, un-aliased):** `4,104 B` (`12.52%`) — `.ccm_bss` (`8 B`) + `4,096 B` MSP/ISR stack.

**Static Call-Chain Stack Audit (`-fstack-usage` + `140 B` worst-case Cortex-M4F lazy FPU context frame):**
- `Task_SafetySup` (`2,048 B`): `kr_safety_eval_ext` (`688 B`) chain = `1,016 B` C + `140 B` trap = **`1,156 B`** peak (`56.4%`, `892 B` headroom).
- `Task_AfeAcq` (`2,560 B`): config verify / cell read chain = `832–1,080 B` C + `140 B` trap = **`1,220 B`** peak (`47.7%`).
- `Task_AppEst` (`3,072 B`): `run_core_step` (`344 B`) chain = `600 B` C + `140 B` trap = **`740 B`** peak (`24.1%`).
- **Disclosure:** Dynamic RTOS stack high-water marks (`uxTaskGetStackHighWaterMark`) and `DWT->CYCCNT` WCET remain **unmeasured on physical STM32 silicon**.
