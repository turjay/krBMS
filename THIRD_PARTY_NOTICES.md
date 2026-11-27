# Third-Party Software & Reference Notices

This document records third-party components included under `third_party/`, external build dependencies acquired at build time, template provenance inside `firmware/platform/stm32g4/`, Python desktop runtime packages, and clean-room architectural acknowledgments. Original `krBMS` files are licensed under Apache-2.0 ([`LICENSE`](LICENSE), [`NOTICE`](NOTICE), `Copyright 2026 Türkay Kurtaran`). See [`docs/dependency-and-license-information.md`](docs/dependency-and-license-information.md) for compatibility details.

---

## 1. Bundled Open-Source Dependencies (`third_party/`)

### FreeRTOS-Kernel (`V11.3.0 LTS`)
- **Location:** `third_party/freertos/`
- **License:** MIT License ([`third_party/freertos/LICENSE.md`](third_party/freertos/LICENSE.md))
- **Upstream Origin:** FreeRTOS / Amazon Web Services (`FreeRTOS-Kernel`)
- **Use in `krBMS`:** Target STM32G473 RTOS kernel (`tasks.c`, `queue.c`, `list.c`, `portable/GCC/ARM_CM4F/port.c`). Static allocation only (`configSUPPORT_DYNAMIC_ALLOCATION = 0`; `heap_*.c` excluded).

### Unity Test Framework (`ThrowTheSwitch / Unity`)
- **Location:** `third_party/unity/`
- **License:** MIT License ([`third_party/unity/LICENSE.txt`](third_party/unity/LICENSE.txt))
- **Upstream Origin:** ThrowTheSwitch (`Unity`)
- **Use in `krBMS`:** Host C11 unit/integration test runner (`HostTest` and `Coverage` presets only; excluded from target ARM builds).

---

## 2. Adapted STM32G4 Device Templates (`firmware/platform/stm32g4/`)

- **`startup_stm32g473xx.s` & `system_stm32g4xx.c`:** Adapted from `STMicroelectronics STM32CubeG4 v1.6.3` (`Drivers/CMSIS/Device/ST/STM32G4xx/`, `Copyright 2019 STMicroelectronics`, licensed under **`Apache-2.0`**; full text preserved in [`firmware/platform/stm32g4/LICENSE-STM32G4-CMSIS.txt`](firmware/platform/stm32g4/LICENSE-STM32G4-CMSIS.txt)). Upstream `Apache-2.0` attribution and prominent modification notices (`.fpu fpv4-sp-d16`, `ES0430` SRAM dummy read workaround, DMA/CCM RAM section zeroing, 16 MHz HSI reset clock baseline) are preserved verbatim.
- *Note:* The external `Drivers/STM32G4xx_HAL_Driver/` dependency fetched separately at ARM build time is licensed under **`BSD-3-Clause`** (`Copyright 2017 STMicroelectronics`), whereas CMSIS Core headers use **`Apache-2.0`**.

---

## 3. External Build Dependency (Not Bundled)

### STM32CubeG4 (`v1.6.3`, STM32G4 HAL Driver & CMSIS)
- **Upstream Origin:** <https://github.com/STMicroelectronics/STM32CubeG4> (`tag v1.6.3`)
- **Licenses (Upstream `LICENSE.md` / `sbom_cdx.json`):** `Apache-2.0` (Arm CMSIS Core), `BSD-3-Clause` / STMicroelectronics Software License Agreement (STM32G4 CMSIS Device & HAL drivers).
- **Use in `krBMS`:** Required **only** for ARM STM32G473 presets (`Debug`, `Release`). Host test, SIL, coverage, static analysis, CAN codegen, and Inspector builds run without STM32CubeG4.

---

## 4. Python Runtime Dependencies (`inspector/requirements-lock.txt`)

- `PySide6` (`6.12.0`) / `shiboken6` — `LGPL-3.0-only` / `GPL-3.0-only` (dynamic PyPI dependency for desktop telemetry UI; not linked into C11 firmware)
- `pyqtgraph` (`0.14.0`) — `MIT`
- `python-can` (`4.6.1`) — `LGPL-3.0-or-later`
- `cantools` (`45.2.0`) — `MIT`
- `numpy` (`2.5.5`) — `BSD-3-Clause`
- `pytest` (`9.2.0`) / `pytest-qt` (`4.5.0`) — `MIT`

*(Host build and optional analysis tools installed externally: CMake, Ninja, GNU GCC / MinGW-w64, ARM GNU Toolchain `arm-none-eabi-gcc`, Cppcheck, and optional MATLAB/Simulink.)*

---

## 5. Clean-Room Reference Acknowledgments

- **foxBMS 2 (`v1.12.0`, Fraunhofer IISB):** Reviewed solely as an external architectural reference (`BSD-3-Clause` code / `CC-BY-4.0` docs). Zero foxBMS 2 source files or TMS570 layers are included in `krBMS`.
- **Restricted Vendor & Vehicle Materials:** Confidential Analog Devices source distributions/app notes, proprietary cell/vehicle engineering files, copyrighted coding standard PDFs, and competition rulebook PDFs are strictly excluded from this repository. All ADI driver modules in `firmware/drivers/adi/` are original C11 implementations written for public/standard protocol framing (`PEC-15`/`PEC-10`, command/register architecture). `krBMS` is independent and is not affiliated with or endorsed by Analog Devices, STMicroelectronics, The MathWorks, Amazon Web Services, or ThrowTheSwitch.
