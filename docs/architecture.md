# System Architecture

`krBMS` enforces a strict five-layer unidirectional software architecture separating hardware-independent battery safety, acquisition, estimation, control, and CAN serialization from target STM32 HAL bindings and host verification emulators.

> [!NOTE]
> Diagrams in this document illustrate software architecture and conceptual signal flows only. They are not verified PCB wiring schematics.

---

## 1. Layered Dependency Architecture

```mermaid
flowchart TB
  L1["Layer 1: Application & RTOS Integration\n(kr_app_runtime.c, kr_app_tasks.c, main.c)"]
  L2["Layer 2: Estimation, Control & Telemetry\n(kr_state_est, kr_curr_integ, kr_ocv_model, kr_soh, kr_op_limits, kr_balancing, kr_can_*)"]
  L3["Layer 3: Safety Supervision & Acquisition\n(kr_safety_sup, kr_soa, kr_fault_mgr, kr_fault_event, kr_bms_sm, kr_sdc_if, kr_sys_mon, kr_afe_acq, kr_meas_val, kr_sensor_conv, kr_calib)"]
  L4["Layer 4: ADI Drivers, Services & Platform Contract\n(kr_adi_chain, kr_adbms6830b/2950/6822, kr_adi_proto, kr_isospi, kr_data_mgr, kr_cfg, kr_diag_log, kr_timebase, kr_hr_time, kr_platform.h)"]
  L5["Layer 5: Target / Verification Implementation Swap\n(STM32G4 HAL + FreeRTOS V11.3.0 vs. kr_platform_host + kr_adi_emulator + kr_batt_plant)"]

  L1 --> L2
  L1 --> L3
  L2 --> L4
  L3 --> L4
  L4 --> L5
```

---

## 2. Acquisition, Safety & Control Dataflow

```mermaid
flowchart LR
  AFE["Virtual AFE Chain / Target Gated\n(10x ADBMS6830B, ADBMS2950-family, ADBMS6822)"] --> ACQ["Task_AfeAcq (Pri 5, 10 ms)\nConvert -> Validate -> Plausibility -> Integrate Ah"]
  ACQ -->|"Write PACK, CELL_V, TEMP, BAL_FB"| DM["kr_data_mgr\n(8 Single-Writer Domains, PI Mutex Copy-Out)"]
  DM -->|"Read PACK, CELL_V, TEMP, BAL_FB"| SAF["Task_SafetySup (Pri 6, 10 ms)\nPure Integer SOA -> Latch -> SDC First -> Log Second"]
  DM -->|"Read PACK, CELL_V, TEMP, SAFETY"| EST["Task_AppEst (Pri 2, 100 ms)\n1RC/2RC float32 EKF -> SOH -> DCL/CCL -> Bal Select"]
  EST -->|"Write EST, OPLIM, BAL, BAL_REQ"| DM
  DM -->|"Read BAL_REQ"| ACQ
  DM -->|"Read All Snapshots"| CAN["Task_CanComm (Pri 3, 10 ms)\nHP=16 / BULK=64 Rings -> Classical CAN 500 kbit/s"]
```

---

## 3. Portable Application Runtime vs. RTOS Wrapper Split

- [`kr_app_runtime.c`](../firmware/application/kr_app_runtime.c) implements the 12-stage boot state machine (`KR_BOOT_RESET` through `KR_BOOT_MONITORING_READY` / `KR_BOOT_NON_AUTH_OP` / `KR_BOOT_FAULTED_UNAVAILABLE`), holds the single shared validated configuration bundle (`active_cfg`), and exposes deterministic periodic `kr_app_rt_step_*()` entrypoints.
- [`kr_app_tasks.c`](../firmware/application/kr_app_tasks.c) binds those exact C11 step hooks to six static FreeRTOS tasks (`vTaskDelayUntil` anti-catch-up scheduling + `uxTaskGetStackHighWaterMark()` telemetry). Host SIL executables invoke the identical `kr_app_rt_step_*()` functions on a virtual scheduler clock.

*(Authoritative task priorities/periods from `kr_app_tasks.c`: `SafetySup` Pri 6 / 10 ms, `AfeAcq` Pri 5 / 10 ms, `SysMon` Pri 4 / 20 ms, `CanComm` Pri 3 / 10 ms, `AppEst` Pri 2 / 100 ms, `DiagLog` Pri 1 / 200 ms. See [RTOS & Concurrency](rtos-and-concurrency.md).)*
