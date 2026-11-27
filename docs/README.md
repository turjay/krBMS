# krBMS Public Documentation Index

Technical documentation for **krBMS (`v1.0.0`)** targeting `STM32G473RET6`, Embedded `C11`, static `FreeRTOS V11.3.0`, Classical CAN `2.0A` (`500 kbit/s`), and the `130s4p` reference configuration.

## Quick Navigation

| Document | Focus |
|---|---|
| [`getting-started.md`](getting-started.md) | Prerequisites, mandatory vs. optional dependencies, host tests, Inspector demo, clean-checkout ARM builds |
| [`build-and-toolchain.md`](build-and-toolchain.md) | 6 primary CMake presets + 2 Linux sanitizer presets, compiler warning flags, ARM toolchain setup |
| [`reference-configuration.md`](reference-configuration.md) | `130s4p` topology, HW/calib/safety/estimator/CAN/simulation domains, units, provenance & commissioning needs |
| [`hardware-interfaces.md`](hardware-interfaces.md) | Supported software contracts, required hardware config, gated implementation status, validation scope |
| [`architecture.md`](architecture.md) | 5-layer dependency architecture, end-to-end signal & command pipelines, verified task summary |
| [`rtos-and-concurrency.md`](rtos-and-concurrency.md) | Exact 6-task FreeRTOS schedule, `SRAM1`/`SRAM2`/`CCMSRAM` map, `.su` stack chains, 8-domain PI-mutex Data Manager |
| [`adi-drivers.md`](adi-drivers.md) | Clean-room `ADBMS6830B`/`2950`/`6822` protocol/drivers, reversible dual-port isoSPI, virtual emulator |
| [`measurement-and-calibration.md`](measurement-and-calibration.md) | Default-invalid acquisition, `C/S`-ADC redundancy, `ADOW`, ratiometric NTC, plausibility, 64-bit Ah integration |
| [`safety-and-fault-management.md`](safety-and-fault-management.md) | Integer SOA limits, persistence/hysteresis, SDC-before-logging, latching, controlled-shutdown WDG, 15 invariants |
| [`state-estimation.md`](state-estimation.md) | `1RC`/`2RC` `float32` EKF SOC, Kahan/median SOH, reference simulation parameters & `<= 60%` confidence cap |
| [`battery-control.md`](battery-control.md) | Uncertainty-padded `DCL`/`CCL` limits, asymmetric rate-limiting, fail-closed balancing supervision |
| [`can-protocol.md`](can-protocol.md) | Single-source `krbms_can_spec.json` (`24` IDs, `CRC-8/SAE-J1850`), priority rings, generation coherence |
| [`inspector.md`](inspector.md) | Strictly read-only `PySide6` telemetry app, 8 views, SIL bridge demo, `.asc` replay, CSV export |
| [`matlab-and-simulink.md`](matlab-and-simulink.md) | Reference simulation MATLAB scripts, `6` `.slx` models, `3RC` plant, `float32`/`float64` parity, plots |
| [`verification.md`](verification.md) | Host/SIL/coverage/mutation/static-analysis/concurrency/endurance/ELF results & honest debt accounting |
| [`known-limitations.md`](known-limitations.md) | Full hardware, coverage, sanitizer, certification, and compliance disclosures |
| [`dependency-and-license-information.md`](dependency-and-license-information.md) | Third-party licenses, public dependency fetch, compatibility notes, pending original-code license status |
