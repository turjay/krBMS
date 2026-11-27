# Known Limitations & Verification Debt

`krBMS v1.0.0` is strictly a software and simulation reference implementation. Every limitation below must be addressed before physical cell commissioning, vehicle integration, or competition submission.

| # | Limitation / Unverified Scope | Technical Detail |
|---:|---|---|
| 1 | **Zero Physical STM32 Target Execution** | Firmware cross-compiles to `STM32G473RET6` ELFs (`Debug` / `Release`), but has never been flashed or executed on physical STM32 silicon. |
| 2 | **Target Hardware Drivers Gated** | `kr_platform_spi_rx_tx()`, `kr_platform_can_init/tx/rx()`, physical `IWDG` servicing, `kr_platform_hr_time_init()`, and Flash NVM flush return `KR_ERR_NOT_SUPPORTED`; zero physical peripheral HAL drivers are active (`16 MHz HSI` clock placeholder only). |
| 3 | **Physical Output Authorization Disabled** | `allow_physical_outputs == false` and `hw_outputs_authorized == false` on unverified hardware (`INV-01`/`02`). |
| 4 | **No Physical Balancing or Shutdown Actuation** | Target cell balancing `DCC` masks stay rejected (`0`); external hardware fault latch/relay actuation and `AMS_IN` buffer polarity (`3.3 V -> 5 V`) remain unverified on hardware. |
| 5 | **No Measured MCU WCET or Runtime Stack HWM** | Static `.su` frames (`kr_safety_eval_ext = 688 B` + `140 B` CM4F FPU frame inside `2,048 B`) are proven statically; live `DWT->CYCCNT` execution timings, NVIC ISR preemption nesting, and `uxTaskGetStackHighWaterMark()` are unmeasured on silicon. |
| 6 | **Synthetic P42A Cell & Control Parameters** | All EKF, SOH, and `DCL`/`CCL` derating curves are synthetic literature parameters (`KR_EST_PROV_SYNTHETIC_LIT`, confidence `<= 60%`); target estimation stays `KR_EST_STATE_UNAVAILABLE` until experimental HPPC/OCV/aging calibration is provided. |
| 7 | **Dynamic Sanitizers Not Executed Locally** | `ASan`, `UBSan`, and `TSan` were **not** executed on the Windows host (`MinGW-w64` lacks `-lasan`/`-lubsan`). Linux presets and `.github/workflows/ci.yml` jobs are provided. |
| 8 | **GitHub Actions CI Not Executed Remotely** | Workflows were authored and audited for reproducibility, not yet executed on GitHub-hosted runners. |
| 9 | **Branch-Taken Coverage Below Target (`80.22% < 85%`)** | Host `gcov` achieves `95.49%` line coverage and `0` uncovered functions across compiled host files, but `BrTaken%` (`80.22%`, `4,334 / 5,403`) remains below the `85%` goal due to unexercised defensive guards, compound short-circuits, and OS mutex error returns. |
| 10 | **Unresolved Accumulator Section Energy Issue** | Under `130s4p` (`5 x 26s4p`), a `26s4p` module stores `6.604 MJ` typical (`6.290 MJ` min), exceeding Formula Student **`EV 5.3.4` (`6 MJ` max per section)** if electrical segments correspond 1:1 to mechanical sections. Mechanical/electrical redesign lies outside BMS software scope. |
| 11 | **Missing External Hardware & Compliance Artifacts** | Master/Slave PCB schematics, charger CAN ICD (`0x109 chg_if_state = NOT_INTEGRATED`), current sensor (`LEM` `IPN` / shunt / HV divider) constants, NTC pull-up/mux spec, and `ADBMS2950B` vs non-`B` silicon proof remain external blockers. |
| 12 | **No ISO 26262, MISRA, or Race-Readiness Claim** | **Zero** functional safety (ISO 26262) certification, **zero** full MISRA C:2012 / SEI CERT C certification (strict C11 `-Werror` + Cppcheck applied instead), and **zero** claim of physical race/production readiness. |
