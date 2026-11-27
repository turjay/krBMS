# Changelog

All notable changes for **krBMS — Embedded Battery Management System** are summarized below.

> [!NOTE]
> Version `v1.0.0` marks completion of the software reference implementation (`STM32G473RET6`, Embedded `C11`, static `FreeRTOS V11.3.0`). It does not certify physical hardware, race readiness, or functional safety compliance.

## [1.0.0] — Software Reference Release Candidate
- **Platform & Static RTOS:** Reproducible 6-preset + 2 Linux-sanitizer CMake/Ninja build system, zero-heap STM32G473 startup/linker layout (`SRAM1`/`SRAM2`/`CCMSRAM`), CRC-32 5-domain configuration validation, and 8-domain PI-mutex Data Manager (`KR_DOM_BAL_REQ`/`KR_DOM_BAL_FB` split).
- **Clean-Room ADI Drivers & Acquisition:** `PEC-15`/`PEC-10`/`CCNT` framing, `ADBMS6830B`/`ADBMS2950`/`ADBMS6822` driver abstractions, reversible dual-port isoSPI break detection without masking break faults, calibrated conversion defaulting to `KR_MEAS_INVALID`, C/S-ADC redundancy checks, `ADOW` open-wire detection, sum-vs-HV plausibility, and virtual AFE/plant emulator.
- **Safety Supervision & Watchdog:** Pure integer SOA checks (`kr_soa`), persistence/hysteresis timers with `UNKNOWN_INVALID` freeze, SDC-before-logging ordering, non-clearable critical fault latching, 12-stage portable runtime orchestrator (`kr_app_runtime.c`), controlled-shutdown watchdog policy, and `SRAM2` critical freeze-frame log (`kr_diag_log`).
- **Estimation, Limits & Balancing:** MATLAB/Simulink R2025b synthetic P42A `Rint`/`1RC`/`2RC` models (`6` `.slx` models vs `3RC` plant), `float32` `1RC`/`2RC` EKF SOC, Kahan/median SOH, worst-case uncertainty-padded `DCL`/`CCL` limits, and readback-supervised passive balancing logic (target physical balancing disabled).
- **Classical CAN 2.0A & Inspector:** Single-source `krbms_can_spec.json` generator (`24` IDs, `CRC-8/SAE-J1850`, `28` golden vectors), bounded `HP=16`/`BULK=64` rings, strictly read-only 8-view `PySide6` `krBMS Inspector` (`1280x720` & `1920x1080` layout fixes, tooltips, multi-stage `"demo"` scenario, `.asc` replay/export).
- **Repository Organization & CI:** Standardized cross-platform CMake presets, external `STM32CubeG4` build integration, GitHub Actions verification workflows, and product documentation.
