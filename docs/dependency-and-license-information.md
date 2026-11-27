# Dependency & Licensing Information

See [`LICENSE`](../LICENSE), [`NOTICE`](../NOTICE), and [`THIRD_PARTY_NOTICES.md`](../THIRD_PARTY_NOTICES.md) for full license texts and upstream copyright attributions.

---

## 1. Original `krBMS` Project License (`Apache-2.0`)

- **License:** Original `krBMS` firmware, headers, simulation code, unit/integration/Inspector suites, tools, models, CAN specs/DBC, and documentation are licensed under the **Apache License, Version 2.0** ([`LICENSE`](../LICENSE)).
- **Copyright & Attribution:** `Copyright 2026 Türkay Kurtaran` ([`NOTICE`](../NOTICE)). Created through human engineering direction combined with AI-assisted software development, without claiming exclusive authorship over third-party dependencies or industry-standard protocol definitions.
- **Compatibility:** Apache-2.0 with explicit patent grant is cleanly compatible with bundled `MIT` dependencies (`FreeRTOS`, `Unity`), adapted STM32G4 CMSIS templates (`Apache-2.0`), externally fetched `STM32CubeG4` (`BSD-3-Clause` / `Apache-2.0`), and dynamically installed Python packages (`PySide6`, `python-can`, `cantools`).

---

## 2. Dependency Inventory & Compatibility Audit

| Component | Location | Version / Origin | License | Compatibility |
|---|---|---|---|---|
| **Original `krBMS` C11 Firmware, SIL, Tests, Inspector, Tools, Models, CAN Spec, Docs** | `firmware/`, `config/`, `tests/`, `simulation/`, `inspector/`, `models/`, `protocol/`, `tools/`, `docs/` | Original (`Copyright 2026 Türkay Kurtaran`) | **`Apache-2.0`** ([`LICENSE`](../LICENSE)) | Project license |
| **Adapted STM32G4 Device Templates** | `firmware/platform/stm32g4/startup_stm32g473xx.s`, `system_stm32g4xx.c` | Adapted from `STMicroelectronics STM32CubeG4 v1.6.3` (`Drivers/CMSIS/Device/ST/STM32G4xx/`) | **`Apache-2.0`** ([`LICENSE-STM32G4-CMSIS.txt`](../firmware/platform/stm32g4/LICENSE-STM32G4-CMSIS.txt)) | Compatible; ST copyright & modification notices preserved |
| **`FreeRTOS-Kernel`** | `third_party/freertos/` | `V11.3.0 LTS` | **`MIT`** | Fully compatible |
| **`Unity`** | `third_party/unity/` | `ThrowTheSwitch / Unity` | **`MIT`** | Fully compatible (test-only) |
| **`STM32CubeG4` HAL & CMSIS** *(External)* | `external/STM32CubeG4` *(user-fetched)* | `github.com/STMicroelectronics/STM32CubeG4` (`v1.6.3`) | `Apache-2.0` (CMSIS Core/Device), `BSD-3-Clause` / ST SLA (HAL Driver) | Compatible for public external fetch; **not vendored** in repo |
| **`PySide6` / `shiboken6` / `python-can`** *(Dynamic Python)* | Installed via `pip` (`requirements-lock.txt`) | `PySide6 6.12.0`, `python-can 4.6.1` | `LGPL-3.0` | Compatible as dynamic desktop tool dependency; zero static firmware linkage |
| **`pyqtgraph`, `cantools`, `numpy`, `pytest`** *(Dynamic Python)* | Installed via `pip` | Pinned in `requirements-lock.txt` | `MIT` / `BSD-3-Clause` | Fully compatible |
| **`MATLAB` / `Simulink`** *(Optional Tool)* | Local licensed install | R2025b tested | Proprietary runtime | Only required to re-run `.m`/`.slx` models; `C` tests do not depend on MATLAB |

---

## 3. Clean-Room Hardware & Vendor Restrictions

Confidential Analog Devices firmware archives, NDA datasheets/app notes, copyrighted standard PDFs, competition rulebooks, and team ESF schematics are strictly excluded. Hardware implementers must obtain official Analog Devices datasheets (`ADBMS6830B`, `ADBMS2950B`, `ADBMS6822`) directly through Analog Devices channels to complete low-level STM32 SPI/CAN bring-up. Mention of vendor part numbers indicates software target support only and does not imply endorsement by Analog Devices, STMicroelectronics, or The MathWorks.
