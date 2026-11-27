# Getting Started & Reproducibility Guide

All host verification, SIL simulation, CAN code generation, and Inspector workflows operate out of the box without private vendor folders. ARM firmware cross-compilation requires only the public `STMicroelectronics/STM32CubeG4 v1.6.3` repository and `arm-none-eabi-gcc`.

---

## 1. Prerequisites (`Mandatory` vs. `Optional`)

| Workflow | Mandatory Tools | Optional Tools |
|---|---|---|
| **HostTest & SIL (`C11`)** | `CMake >= 3.24`, `Ninja`, `GCC` (`MinGW-w64` on Windows; system `gcc` on Linux) | — |
| **Coverage (`gcov`)** | Above + `Python 3.11+` + `gcov` | — |
| **Static Analysis** | Above + `Cppcheck >= 2.14` | — |
| **Linux Sanitizers (`ASan`/`UBSan`/`TSan`)** | Linux host (`GCC`/`Clang` with `-lasan`, `-lubsan`, `-ltsan`), `CMake`, `Ninja` | — |
| **CAN Parity Check** | `Python 3.11+` + `cantools` | — |
| **`krBMS Inspector` & Tests** | `Python 3.11–3.13`, packages in [`inspector/requirements-lock.txt`](../inspector/requirements-lock.txt), built `kr_can_sil_bridge` | Physical CAN adapter (`SocketCAN`/`PCAN`) for read-only `LIVE` mode |
| **ARM Cross-Build (`STM32G473`)** | `arm-none-eabi-gcc`, `binutils`, `CMake`, `Ninja`, public **`STM32CubeG4 v1.6.3`** | `STM32CubeIDE` / `STM32CubeProgrammer` (not required) |
| **MATLAB/Simulink Verification** | Optional: `MATLAB R2025b` + `Simulink` | Golden parity C fixtures are already committed in `tests/fixtures/` |

---

## 2. Host Build & Verification (`Linux` & `Windows`)

### Linux (Ubuntu 24.04 / Debian)
```bash
sudo apt-get update && sudo apt-get install -y cmake ninja-build gcc g++ cppcheck python3

cmake --preset HostTest && cmake --build --preset HostTest && ctest --preset HostTest --output-on-failure
cmake --preset SIL && cmake --build --preset SIL && ctest --preset SIL --output-on-failure

find build/coverage -name "*.gcda" -delete 2>/dev/null || true
cmake --preset Coverage && cmake --build --preset Coverage && ctest --preset Coverage --output-on-failure
cmake --build --preset Coverage --target coverage_report

cmake --preset StaticAnalysis && cmake --build --preset StaticAnalysis
```

### Windows (PowerShell + MSYS2 MinGW-w64 `gcc` on `PATH`)
```powershell
cmake --preset HostTest; if ($LASTEXITCODE -eq 0) { cmake --build --preset HostTest; ctest --preset HostTest --output-on-failure }
cmake --preset SIL;      if ($LASTEXITCODE -eq 0) { cmake --build --preset SIL;      ctest --preset SIL --output-on-failure }

Get-ChildItem -Path build\coverage -Recurse -Filter *.gcda -ErrorAction SilentlyContinue | Remove-Item -Force
cmake --preset Coverage; cmake --build --preset Coverage; ctest --preset Coverage --output-on-failure; cmake --build --preset Coverage --target coverage_report

cmake --preset StaticAnalysis; cmake --build --preset StaticAnalysis
```

*(Optional 24-hour endurance run: compile `kr_endurance_sil` with `-DCMAKE_BUILD_TYPE=Release` and run `kr_endurance_sil 8640000`.)*

---

## 3. Linux Sanitizers (`ASan`, `UBSan`, `TSan`)

`MinGW-w64` on Windows does not bundle sanitizer runtime libraries. On a Linux workstation or CI runner:
```bash
bash tools/verification/run_linux_sanitizers.sh
```

---

## 4. STM32G473 ARM Cross-Compilation (`STM32CubeG4 v1.6.3`)

Clone only the required public HAL and CMSIS directories from `STMicroelectronics/STM32CubeG4` (`v1.6.3`):
```bash
git clone --depth 1 --branch v1.6.3 https://github.com/STMicroelectronics/STM32CubeG4.git external/STM32CubeG4
git -C external/STM32CubeG4 submodule update --init --depth 1 Drivers/STM32G4xx_HAL_Driver Drivers/CMSIS/Include Drivers/CMSIS/Device/ST/STM32G4xx
```
Then cross-compile `Debug` (`-Og -g3`) and `Release` (`-O2 -g`):
```bash
# Optional if not cloned into external/STM32CubeG4: export KRBMS_STM32CUBEG4_DIR=/path/to/STM32CubeG4
# Optional if arm-none-eabi-gcc is not in PATH:     export KRBMS_ARM_TOOLCHAIN_DIR=/path/to/arm-gnu-toolchain/bin
cmake --preset Debug && cmake --build --preset Debug
cmake --preset Release && cmake --build --preset Release
arm-none-eabi-size build/arm-release/krBMS.elf
```

---

## 5. `krBMS Inspector` Setup, Pytest & Demo

```bash
python -m venv inspector/.venv
# Linux: source inspector/.venv/bin/activate   |   Windows: .\inspector\.venv\Scripts\Activate.ps1
pip install -r inspector/requirements-lock.txt

# Build C11 SIL bridge for firmware-backed simulation tests & live demo
cmake --preset SIL && cmake --build --preset SIL --target kr_can_sil_bridge

# Run Inspector test suite (set QT_QPA_PLATFORM=offscreen on headless Linux)
pytest -v inspector/tests

# Launch live multi-stage demo (startup -> imbalance -> mandatory OV fault latch)
python inspector/tools/run_demo.py --mode sim --scenario demo --ticks 120

# Or replay the committed demonstration trace (zero C compiler required)
python inspector/tools/run_demo.py --mode replay --asc inspector/examples/demo_session.asc
```

---

## 6. CAN Parity, Documentation & MATLAB Checks

```bash
python tools/can/generate_can_artifacts.py --check
python tools/verification/check_docs.py
matlab -batch "run('models/run_estimation_experiments.m')"   # Optional (requires MATLAB/Simulink)
```
