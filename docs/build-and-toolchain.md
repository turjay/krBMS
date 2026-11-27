# Build System & Toolchain Configuration

`krBMS` uses CLI-reproducible `CMake >= 3.24` and `Ninja` presets defined in [`CMakeLists.txt`](../CMakeLists.txt) and [`CMakePresets.json`](../CMakePresets.json), independent of vendor IDE project files.

---

## 1. CMake Presets

| Preset | Target | Compiler / Mode | Purpose |
|---|---|---|---|
| `HostTest` | `HOST` | `gcc`, `-O0 -g`, `KRBMS_BUILD_SIL=OFF` | Runs `32` Unity host unit/integration suites (`107` tests) |
| `SIL` | `HOST` | `gcc`, `KRBMS_BUILD_SIL=ON` | Runs `32` host tests + `10` integrated/stress/endurance SIL executables + builds `kr_can_sil_bridge` |
| `Coverage` | `HOST` | `gcc`, `--coverage -O0 -g3` | Instruments `kr_core` & host suites; `coverage_report` parses `gcov -b -c` output via [`run_coverage.py`](../tools/verification/run_coverage.py) |
| `StaticAnalysis` | `HOST` | `Cppcheck` | Runs `--enable=warning,style,performance,portability --std=c11 --check-level=exhaustive --error-exitcode=1` on all `39` `krBMS` `.c` files |
| `Debug` | `STM32G473` | `arm-none-eabi-gcc`, `-Og -g3` | Cross-compiles non-actuating `krBMS.elf`, `.hex`, `.bin`, `.map`, and `.su` files |
| `Release` | `STM32G473` | `arm-none-eabi-gcc`, `-O2 -g` | Cross-compiles optimized `krBMS.elf` (`74,548 B` Flash, `48,576 B` static RAM) |
| `LinuxASanUBSan` | `HOST` *(Linux)* | `-fsanitize=address,undefined` | Memory/UB sanitizer preset for Linux GCC/Clang (`CMake` fails fast on MinGW where `-lasan` is absent) |
| `LinuxTSan` | `HOST` *(Linux)* | `-fsanitize=thread` | ThreadSanitizer concurrency preset for Linux GCC/Clang |

---

## 2. Compiler Warning & Floating-Point Policy

Enforced in [`cmake/compiler_warnings.cmake`](../cmake/compiler_warnings.cmake) on all project-authored C11 sources (`kr_strict_warnings`):
- `-std=c11` (`CMAKE_C_EXTENSIONS OFF`)
- `-Wall -Wextra -Werror -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Wstrict-prototypes -Wundef -fno-common`
- `-fno-finite-math-only` (GCC) — **prohibits** `-ffast-math` optimizations so IEEE-754 `isfinite()`, `NaN`, and `Inf` fault checks in estimation and sensor conversion remain reliable.

Third-party libraries (`kr_stm32cubeg4_hal`, `kr_freertos`, `unity`) are included with `SYSTEM` headers so strict warning flags inspect project code cleanly without third-party header suppression pollution.

---

## 3. Target ARM Toolchain & ABI Flags

Configured in [`cmake/toolchains/arm-none-eabi-gcc.cmake`](../cmake/toolchains/arm-none-eabi-gcc.cmake):
- `-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard` (applied identically across assembly startup, C HAL, FreeRTOS, and `kr_core` objects)
- `-ffunction-sections -fdata-sections -Wl,--gc-sections`
- `-fstack-usage` (`57` `.su` files emitted for static stack depth audit)
- `--specs=nano.specs --specs=nosys.specs`
- Toolchain resolution order: CMake cache `KRBMS_ARM_TOOLCHAIN_DIR` -> environment `ENV{KRBMS_ARM_TOOLCHAIN_DIR}` -> system `PATH`.
- `STM32CubeG4` resolution order: `ENV{KRBMS_STM32CUBEG4_DIR}` -> CMake cache `KRBMS_STM32CUBEG4_DIR` (defaults cleanly to `external/STM32CubeG4`).
