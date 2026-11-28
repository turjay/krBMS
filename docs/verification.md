# Software Verification & Coverage Report (`v1.0.0`)

`krBMS` uses a multi-tier host/SIL/sanitizer/static/target-build verification pipeline executed both on Ubuntu `24.04` GitHub Actions CI runners and locally (Windows workstation + MATLAB R2025b). Gaps in branch-taken coverage, non-CI local hardware checks, and physical target profiling are documented openly below.

---

## 1. Verification Summary (`Ubuntu 24.04 CI + Local Baseline`)

| Gate | Command / Environment | Result |
|---|---|---|
| **CAN Parity & Docs** | `generate_can_artifacts.py --check` & `check_docs.py` (`Ubuntu 24.04 CI` + local) | **PASS** (`PARITY_OK: 24 CAN messages`, `28` golden vectors, `23` docs valid) |
| **Host Unit & Integration** | `ctest --preset HostTest` (`Ubuntu 24.04 GCC 13.3.0` CI + local) | **PASS (`32 / 32` suites, `0.16 s` CI, `107` Unity tests)** |
| **System-in-the-Loop (SIL)** | `ctest --preset SIL` (`Ubuntu 24.04 GCC 13.3.0` CI + local) | **PASS (`42 / 42` tests incl. 180s endurance slice, `8.16 s` CI)** |
| **Dynamic Sanitizers (`ASan`+`UBSan`)** | `ctest --preset LinuxASanUBSan` (`Ubuntu 24.04` CI, `detect_leaks=1`, `halt_on_error=1`) | **PASS (`42 / 42` tests, `12.05 s`, `0` memory/UB findings)** |
| **Concurrency Sanitizer (`TSan`)** | `ctest --preset LinuxTSan` (`Ubuntu 24.04` CI, `halt_on_error=1`) | **PASS (`3 / 3` suites incl. `test_rtos_concurrency`, `0.34 s`, `0` data races)** |
| **Static Analysis** | `cmake --preset StaticAnalysis && cmake --build --preset StaticAnalysis` (`Ubuntu 24.04` CI + local) | **PASS (`0` findings across `39 / 39` `.c` files; `-Werror` clean)** |
| **ARM Cross-Compilation** | `cmake --preset Debug/Release` (`Ubuntu 24.04 arm-none-eabi-gcc 13.2.1` vs `STM32CubeG4 v1.6.3`) | **PASS (`Release Flash = 74,620 B [14.23%]`, `Static RAM = 48,576 B [37.05%]`, `0` forbidden symbols)** |
| **Inspector Pytest & Demo** | `QT_QPA_PLATFORM=offscreen pytest -v inspector/tests` (`Ubuntu 24.04` CI) & local `run_demo.py` | **PASS (`15 / 15` tests in `2.97 s` CI, `1280x720` & `1920x1080` + replay clean)** |
| **Controlled Mutations** | `python tools/verification/run_mutation_tests.py` (`Ubuntu 24.04` Extended CI + local) | **PASS (`18 / 18` = `100.0%` killed across `12` critical C modules, `SHA-256` restore clean)** |
| **24h Endurance SIL** | `kr_endurance_sil 8640000` (`-O2`, local workstation; `18000` slice on Ubuntu CI) | **PASS (`86,405,000 ms` [24.001 h], `39,745,657` CAN frames, `0` misses, `0` invariant violations)** |
| **MATLAB/Simulink Models** | `6` `.slx` models vs `3RC` plant (`MATLAB R2025b`, local workstation) | **PASS (`float32`/`float64` parity within `0.00008%` max SOC delta)** |

---

## 2. Host Coverage Interpretation (`gcov` — Honest Accounting)

Clean instrumented `Coverage` build across compiled host firmware sources:
- **Ubuntu `24.04` CI (`gcc 13.3.0`):** **`7,735 / 8,098` lines (`95.52%`)**, **`98.67%` `BrExec%`**, **`80.26%` `BrTaken%`** (`5,411` measured branches), `0` uncovered functions within host-compiled scope.
- **Local Windows Baseline (`gcc 15.2.0`):** **`7,735 / 8,100` lines (`95.49%`)**, **`98.67%` `BrExec%`**, **`80.22%` `BrTaken%`** (`4,334 / 5,403` measured branches taken; `1,069` untaken branches — `72` never executed and `997` executed in only one direction).

**Critical Clarification:** Code excluded by `#ifdef KRBMS_TARGET_STM32G4` is preprocessed out of host object files and is **not** counted inside the host branch denominator. The `80.26%` / `80.22%` branch-taken rate reflects real unexercised paths inside host-compiled C code — **and therefore the `85%` branch-taken objective remains UNMET**. Major contributors include defensive parameter/NULL guards and multi-condition short-circuit arms across `kr_adi_chain.c`, `kr_afe_acq.c`, `kr_state_est.c`, `kr_cfg.c`, `kr_balancing.c`, `kr_op_limits.c`, `kr_can_codec.c`, and `kr_data_mgr.c` (e.g., OS mutex failure returns). Safety-critical modules maintain high coverage (`kr_bms_sm`, `kr_fault_event`, `kr_fault_mgr`, `kr_sdc_if`, `kr_soa` `100%` lines, `kr_safety_sup` `99.09%`, `kr_sys_mon` `95.71%`).

---

## 3. Executed GitHub Actions CI Evidence

[`.github/workflows/ci.yml`](../.github/workflows/ci.yml) (`6` parallel/staged Ubuntu `24.04` jobs) and [`extended-verification.yml`](../.github/workflows/extended-verification.yml) passed cleanly against commit `0bf829d`:
- **`ci.yml` Run `46122645853` (`conclusion: success`):** `HostTest, SIL, Coverage & Cppcheck`, `AddressSanitizer + UndefinedBehaviorSanitizer` (`42/42`), `ThreadSanitizer Concurrency Check` (`3/3`), `CAN Single-Source Parity & Documentation Check`, `krBMS Inspector Pytest (Headless Qt)` (`15/15`), and `STM32G473RET6 ARM Debug & Release ELFs` (`Debug Flash = 75,272 B`, `Release Flash = 74,620 B`, `0` forbidden symbols).
- **`extended-verification.yml` Run `46122647668` (`conclusion: success`, `endurance_ticks=18000`):** `18/18` (`100.0%`) controlled mutants killed + `-O2` `kr_endurance_sil` (`185,000 ms` simulated, `83,021` CAN frames, `dl_miss=0`, `inv_viol=0`).
