# krBMS — Embedded Battery Management System (`v1.0.0`)

[![CI](https://github.com/turjay/krBMS/actions/workflows/ci.yml/badge.svg)](https://github.com/turjay/krBMS/actions/workflows/ci.yml)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)
[![Language: C11](https://img.shields.io/badge/Language-C11-00599C.svg)](CMakeLists.txt)
[![RTOS: FreeRTOS](https://img.shields.io/badge/RTOS-FreeRTOS%20V11.3.0-green.svg)](third_party/freertos/LICENSE.md)
[![Target: STM32G4](https://img.shields.io/badge/Target-STM32G473-orange.svg)](docs/hardware-interfaces.md)
[![Version: 1.0.0](https://img.shields.io/badge/Version-1.0.0-informational.svg)](CHANGELOG.md)

An STM32G473 and FreeRTOS-based Formula Student Master Battery Management System software reference implementation featuring clean-room Analog Devices isoSPI drivers, model-based state estimation, integer safety supervision, Classical CAN 2.0A telemetry, a read-only desktop Inspector, and software-in-the-loop verification.

---

## 1. Project Overview

`krBMS` provides a deterministic, zero-heap Embedded C11 Master BMS software stack paired with double-precision MATLAB/Simulink models, virtual AFE/plant simulation, and a `PySide6` telemetry Inspector. Hardware-independent safety, estimation, control, and communication subsystems execute identically across host unit/SIL builds and STM32G473RET6 ARM cross-compiled ELF targets, while uncommissioned hardware peripherals remain cleanly gated and fail-closed.

---

## 2. Key Features

- **Zero-Heap C11 Firmware Core:** Compiled under `-std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion -Wsign-conversion -Wshadow` with `-fno-finite-math-only` and zero dynamic memory allocations (`malloc`, `free`, `pvPortMalloc` absent from target ELFs).
- **Clean-Room ADI isoSPI Protocol & Drivers:** Original `PEC-15`/`PEC-10` codecs, 6-bit `CCNT` tracking, `ADBMS6830B`/`ADBMS2950`/`ADBMS6822` driver abstractions, and reversible Port A/Port B dual-end scan recovery that preserves link-break fault visibility.
- **Independent Integer Safety Supervision:** Default `KR_MEAS_INVALID` acquisition policy, C/S-ADC redundancy validation, `ADOW` open-wire detection, pure integer SOA evaluation (`kr_soa`), `UNKNOWN`-freezing persistence timers, SDC-before-logging ordering, non-clearable critical fault latching, and controlled-shutdown watchdog supervision.
- **Model-Based Estimation & Limits:** Key-on OCV initialization, multi-rate `10 ms -> 100 ms` `1RC`/`2RC` `float32` EKF SOC estimation, separated capacity/resistance SOH tracking (confidence capped `<= 60%`), outward uncertainty-shifted `DCL`/`CCL` limits, and readback-supervised passive balancing logic.
- **Single-Source CAN 2.0A & Read-Only Inspector:** JSON-driven `krBMS.dbc`, C header, and Python constants generation (`24` IDs at `500 kbit/s`, `CRC-8/SAE-J1850`, `28` golden vectors) connected to an 8-view `PySide6` Inspector enforcing read-only isolation by construction.

---

## 3. System Architecture

```mermaid
flowchart TB
  App["Layer 1: Application & Static FreeRTOS Tasks\n(kr_app_runtime.c, kr_app_tasks.c)"]
  Ctrl["Layer 2: Estimation, Limits, Balancing & CAN\n(1RC/2RC float32 EKF, SOH, DCL/CCL, 24-Msg CAN Stack)"]
  Safety["Layer 3: Integer Safety Supervision & Acquisition\n(SOA, Fault Mgr, BMS SM, SDC IF, SysMon, Acquisition Validation)"]
  Drivers["Layer 4: Clean-Room ADI Drivers, Data Manager & Services\n(ADBMS6830B/2950/6822 isoSPI, PEC-15/10, 8-Domain PI Mutex, CRC-32 Config)"]
  Swap["Layer 5: Target & Simulation Platform Boundary\n(STM32G4 HAL [Gated] vs. Host Platform + Virtual ADI Emulator + Plant)"]

  App --> Ctrl
  App --> Safety
  Ctrl --> Drivers
  Safety --> Drivers
  Drivers --> Swap
```

**Static FreeRTOS Task Schedule (`firmware/application/kr_app_tasks.c`):**

| Task | Priority | Period | Static Stack | Primary Responsibility |
|---|---:|---:|---:|---|
| `Task_SafetySup` | `6` | `10 ms` | `2,048 B` | Pure integer SOA evaluation, fault persistence/latching, BMS SM, logical SDC |
| `Task_AfeAcq` | `5` | `10 ms` | `2,560 B` | Sole SPI/isoSPI owner, cell/temp/current/HV acquisition, balancing handoff |
| `Task_SysMon` | `4` | `20 ms` | `1,536 B` | Rollover-safe task check-ins, deadline tracking, watchdog servicing policy |
| `Task_CanComm` | `3` | `10 ms` | `2,048 B` | Priority TX (`16` HP / `64` Bulk) & RX ring drainage, Classical CAN framing |
| `Task_AppEst` | `2` | `100 ms` | `3,072 B` | `float32` `1RC`/`2RC` EKF SOC, SOH, `DCL`/`CCL` limits, balancing selection |
| `Task_DiagLog` | `1` | `200 ms` | `1,536 B` | `SRAM2` critical fault freeze-frame preservation and non-blocking diagnostic drain |

See [Architecture](docs/architecture.md) and [RTOS & Concurrency](docs/rtos-and-concurrency.md).

---

## 4. Reference Configuration

| Domain | Reference Specification |
|---|---|
| **Battery Topology** | `130s4p` (`520` `INR-21700-P42A` cells in `5 x 26s4p` segments, `546.0 V DC` max, `109.2 V` max/segment) |
| **MCU & RTOS** | `STM32G473RET6` (`ARM Cortex-M4F`, `512 KiB` Flash, `128 KiB` SRAM), `FreeRTOS-Kernel V11.3.0 LTS` (static) |
| **External HAL SDK** | `STMicroelectronics STM32CubeG4 v1.6.3` (fetched externally for ARM presets) |
| **AFE & Telemetry Bus** | `10 x ADBMS6830B` + `ADBMS2950B`-family + `ADBMS6822` isoSPI; Classical CAN `2.0A` at `500 kbit/s` |
| **Model Parameter Set** | Reference simulation P42A ECM & aging curves (`KR_EST_PROV_SYNTHETIC_LIT`, uncalibrated on target) |

Full domain-separated configuration details and commissioning requirements are documented in [Reference Configuration](docs/reference-configuration.md) and [Hardware Interfaces](docs/hardware-interfaces.md).

---

## 5. krBMS Inspector

Captured directly from `krBMS Inspector` (`PySide6`) decoding Classical CAN 2.0A frames emitted by the compiled C11 `kr_can_sil_bridge` simulation:

| Nominal Simulated Operation (`Overview`) | Latched Overvoltage Fault Shutdown (`Safety & Faults`) |
|---|---|
| ![krBMS Inspector Overview Healthy](docs/inspector/screenshots/01_overview_healthy.png) | ![krBMS Inspector Safety Faults OV](docs/inspector/screenshots/03_safety_faults_ov.png) |

---

## 6. Build and Quick Start

```bash
# 1. Host Unit & Integration Tests (32 Unity suites)
cmake --preset HostTest && cmake --build --preset HostTest && ctest --preset HostTest --output-on-failure

# 2. System-in-the-Loop Simulation (42 CTest targets incl. endurance subset)
cmake --preset SIL && cmake --build --preset SIL && ctest --preset SIL --output-on-failure

# 3. Code Coverage (gcov) & Cppcheck Static Analysis
cmake --preset Coverage && cmake --build --preset Coverage && ctest --preset Coverage --output-on-failure
cmake --build --preset Coverage --target coverage_report
cmake --preset StaticAnalysis && cmake --build --preset StaticAnalysis

# 4. CAN Single-Source Parity & Documentation Check
python tools/can/generate_can_artifacts.py --check
python tools/verification/check_docs.py

# 5. krBMS Inspector Suite & Reproducible Demo
python -m pytest -v inspector/tests
python inspector/tools/run_demo.py --mode sim --scenario demo --ticks 120
python inspector/tools/run_demo.py --mode replay --asc inspector/examples/demo_session.asc
```

See [Getting Started](docs/getting-started.md) and [Build & Toolchain](docs/build-and-toolchain.md) for Linux sanitizers (`LinuxASanUBSan` / `LinuxTSan`), external `STM32CubeG4 v1.6.3` acquisition, ARM cross-compilation, and optional MATLAB execution.

---

## 7. Verification Results

- **GitHub Actions CI (`ubuntu-24.04`, all 6 `ci.yml` jobs + `extended-verification.yml` passing):** `32 / 32` `HostTest` suites, `42 / 42` `SIL` tests, `42 / 42` `ASan + UBSan` tests (`0` leaks/UB), `3 / 3` `TSan` concurrency suites (`0` data races), `15 / 15` headless `Inspector` `pytest` cases, `PARITY_OK` (`24` CAN IDs / `28` golden vectors), `18 / 18` (`100%`) controlled mutants killed, and `0` `Cppcheck 2.13.0` findings.
- **Host Coverage (`gcov 13.3.0` Linux CI / `gcov 15.2.0` Windows):** `7,735 / 8,098` lines (`95.52%`), `98.67%` branches executed, **`80.26%` branches taken** (`5,411` measured Linux host branches; `80.22%` on Windows — `85%` branch-taken target **unmet**), `0` uncovered functions within host-compiled scope.
- **STM32G473 Release ELF (`-O2 -g`, Ubuntu CI `arm-none-eabi-gcc 13.2.1` vs `STM32CubeG4 v1.6.3`):** `FLASH = 74,620 B` (`14.23%` of `512 KiB`), combined static RAM = `48,576 B` (`37.05%` of `128 KiB`: `SRAM1=44,448 B`, `SRAM2=24 B`, `CCMSRAM=4,104 B`), `0` heap or host-emulator symbols, `0` `__aeabi_d*` soft-double symbols.
- **Local Modeling & Long-Duration SIL (Windows / MATLAB R2025b):** `24.001 h` (`86,405,000 ms`) `-O2` `kr_endurance_sil` run emitted `39,745,657` CAN frames with `0` deadline misses and `0` invariant violations; MATLAB/Simulink models (`6` `.slx` models vs. `3RC` plant) verified `float32`/`float64` parity within `0.00008%` max SOC delta.

---

## 8. Documentation

Start at [`docs/README.md`](docs/README.md) for guides covering [Getting Started](docs/getting-started.md), [Reference Configuration](docs/reference-configuration.md), [Hardware Interfaces](docs/hardware-interfaces.md), [Architecture](docs/architecture.md), [RTOS & Concurrency](docs/rtos-and-concurrency.md), [ADI Drivers](docs/adi-drivers.md), [Measurement & Calibration](docs/measurement-and-calibration.md), [Safety & Fault Management](docs/safety-and-fault-management.md), [State Estimation](docs/state-estimation.md), [Battery Control](docs/battery-control.md), [CAN Protocol](docs/can-protocol.md), [Inspector](docs/inspector.md), [MATLAB & Simulink](docs/matlab-and-simulink.md), [Verification](docs/verification.md), [Known Limitations](docs/known-limitations.md), and [Dependency & Licensing](docs/dependency-and-license-information.md).

---

## 9. Validation Scope and Limitations

`krBMS v1.0.0` is qualified solely as an embedded software, SIL, desktop UI, and ARM cross-compilation reference implementation:
- **Zero Physical Hardware Validation:** Never flashed onto STM32 silicon or tested with high-voltage cells; target SPI, FDCAN, IWDG, timer, NVM, and balancing outputs remain fail-closed (`hw_outputs_authorized == false`).
- **Unresolved Accumulator & Compliance Items:** Single `26s4p` electrical segment energy (`6.604 MJ` typical / `6.290 MJ` min) exceeds a `6 MJ` section limit if mapped 1:1 to a removable section; no physical Formula Student scrutineering, ISO 26262, or full MISRA certification is claimed.
- **Software Qualification Gaps:** Host branch-taken coverage (`80.26%` Linux / `80.22%` Windows) remains below the `85%` goal; dynamic sanitizers (`ASan`/`UBSan`/`TSan`) and full CI execute on Ubuntu `24.04` runners (Windows MinGW-w64 lacks sanitizer runtime libraries locally).

See [Known Limitations](docs/known-limitations.md) for the complete technical debt register.

---

## 10. License and Third-Party Dependencies

- **Original Project License:** Original `krBMS` source files, tests, models, specifications, and documentation are licensed under the **Apache License, Version 2.0** ([`LICENSE`](LICENSE), [`NOTICE`](NOTICE)), `Copyright 2026 Türkay Kurtaran`.
- **Maintainer:** Türkay Kurtaran ([turkaykurtaran@proton.me](mailto:turkaykurtaran@proton.me)). See [`SECURITY.md`](SECURITY.md) for private vulnerability reporting.
- **Bundled Third-Party Components:** `FreeRTOS-Kernel V11.3.0 LTS` (`MIT`), ThrowTheSwitch `Unity` (`MIT`), and adapted `STM32CubeG4` CMSIS Device templates (`Apache-2.0`; `Copyright (c) 2019 STMicroelectronics`). External HAL (`STM32CubeG4 v1.6.3`) and Python runtime packages (`PySide6`, `cantools`, `python-can`, `pyqtgraph`, `numpy`, `pytest`) retain their upstream licenses as documented in [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md) and [`docs/dependency-and-license-information.md`](docs/dependency-and-license-information.md).
- **Attribution & Non-Endorsement:** Original `krBMS` assets were created through human engineering direction combined with AI-assisted development. This project is independent and is not affiliated with or endorsed by Analog Devices, STMicroelectronics, The MathWorks, or other upstream vendors.
