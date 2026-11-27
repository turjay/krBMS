# Software Verification & Coverage Report (`v1.0.0`)

`krBMS` uses a multi-tier host/SIL/static/target-build verification pipeline. All automated software gates execute reproducibly on clean checkouts; gaps in branch-taken coverage, dynamic sanitizers, and physical target profiling are documented openly below.

---

## 1. Verification Summary (`Clean-Checkout Verified`)

| Gate | Command | Result |
|---|---|---|
| **CAN Parity** | `python tools/can/generate_can_artifacts.py --check` | **PASS** (`PARITY_OK: 24 CAN messages`, `28` golden vectors) |
| **Host Unit & Integration** | `ctest --preset HostTest --output-on-failure` | **PASS (`32 / 32` suites, `107` Unity tests)** |
| **System-in-the-Loop (SIL)** | `ctest --preset SIL --output-on-failure` | **PASS (`42 / 42` tests, incl. 180s endurance slice)** |
| **Static Analysis** | `cmake --preset StaticAnalysis && cmake --build --preset StaticAnalysis` | **PASS (`0` findings across `39 / 39` `.c` files; `-Werror` clean)** |
| **ARM Cross-Compilation** | `cmake --preset Debug/Release && arm-none-eabi-size` | **PASS (`Release Flash = 74,548 B [14.22%]`, `Static RAM = 48,576 B [37.05%]`, `0` heap / `__aeabi_d*` / host-emu)** |
| **Inspector Pytest & Demo** | `pytest -v inspector/tests` & `run_demo.py` | **PASS (`15 / 15` tests, `1280x720` & `1920x1080` verified, demo + replay clean)** |
| **Controlled Mutations** | `python tools/verification/run_mutation_tests.py` | **PASS (`18 / 18` = `100.0%` killed across `12` critical C modules, `SHA-256` restore clean)** |
| **24h Endurance SIL** | `kr_endurance_sil 8640000` (`-O2`) | **PASS (`86,405,000 ms` [24.001 h], `39,745,657` CAN frames, `0` misses, `0` invariant violations)** |
| **Dynamic Sanitizers** | `LinuxASanUBSan` / `LinuxTSan` (`tools/verification/run_linux_sanitizers.sh`) | **`NOT EXECUTED`** on Windows workstation (Linux CI presets ready) |

---

## 2. Host Coverage Interpretation (`gcov 15.2.0` — Honest Accounting)

Clean instrumented `Coverage` build across `35` compiled firmware source/header files:
- **Lines Covered:** **`7,735 / 8,100` (`95.49%`)**
- **Branches Executed (`BrExec%`):** **`98.67%`**
- **Branches Taken (`BrTaken%`):** **`80.22%`** (`4,334 / 5,403` measured branches taken; **`1,069` untaken branches** — `72` never executed and `997` executed in only one direction)
- **Uncovered Functions:** **`0`** within host-compiled scope

**Critical Clarification:** Code excluded by `#ifdef KRBMS_TARGET_STM32G4` is preprocessed out of host object files and is **not** counted inside the `5,403`-branch host denominator. The `80.22%` branch-taken rate reflects real unexercised paths inside host-compiled C code — **and therefore the `85%` branch-taken objective remains UNMET**. Major contributors include defensive parameter/NULL guards and multi-condition short-circuit arms across `kr_adi_chain.c` (`112` untaken / `412`), `kr_afe_acq.c` (`98 / 436`), `kr_state_est.c` (`94 / 364`), `kr_cfg.c` (`85 / 312`), `kr_balancing.c` (`75 / 302`), `kr_op_limits.c` (`67 / 258`), `kr_can_codec.c` (`63 / 412`), and `kr_data_mgr.c` (`57 / 146`, e.g., OS mutex failure returns). Safety-critical modules maintain high coverage (`kr_bms_sm`, `kr_fault_event`, `kr_fault_mgr`, `kr_sdc_if`, `kr_soa` `100%` lines, `kr_safety_sup` `99.09%`, `kr_sys_mon` `95.71%`).

---

## 3. GitHub Actions CI Workflows

[`.github/workflows/ci.yml`](../.github/workflows/ci.yml) and [`extended-verification.yml`](../.github/workflows/extended-verification.yml) define Ubuntu `24.04` jobs (`HostTest`, `SIL`, `Coverage`, `StaticAnalysis`, `LinuxASanUBSan`, `LinuxTSan`, CAN parity, headless `Inspector` pytest, clean-checkout `ARM Debug`/`Release` against public `STM32CubeG4 v1.6.3`, plus manual mutation/endurance dispatch). **Status: Prepared in repo, not yet executed remotely on GitHub Actions.**
