# MATLAB & Simulink Battery Modeling (`models/`)

The `models/` directory contains double-precision MATLAB reference scripts, single-precision EKF parity verification, golden test-vector export, and six native Simulink `.slx` models.

> [!WARNING]
> **Reference Simulation Parameter Set:** Molicel `INR-21700-P42A` ECM and aging curves in [`krbms_p42a_params.m`](../models/parameters/krbms_p42a_params.m) represent a synthetic simulation parameter set combined with manufacturer nominal ratings. Real cell characterization curves (HPPC, OCV-SOC hysteresis, thermal chambers) have not been measured.

---

## 1. Script & Simulink Model Inventory

- **Entry Scripts:**
  - [`models/run_estimation_experiments.m`](../models/run_estimation_experiments.m) — Jacobians, 18 synthetic scenarios, Simulink model execution, SOH, golden fixture export, and PNG plot generation.
  - [`models/matlab/battery_control_experiments.m`](../models/matlab/battery_control_experiments.m) — 18-experiment estimator comparison, operating-limits sweep, passive balancing convergence, and representative control PNGs.
- **Simulink Models (`6` `.slx` files under `models/simulink/`):**
  - `krBMS_BatteryPlant.slx` (`3RC` + Arrhenius thermal + hysteresis + noise truth plant — higher-order than all estimators)
  - `krBMS_Rint.slx`, `krBMS_1RC.slx`, `krBMS_2RC.slx`, `krBMS_SOC_Comparison.slx`, `krBMS_SOH_Experiments.slx`
- **Representative Outputs Retained (`9` PNG plots in `models/results/plots/*.png` + `7` CSV tables):**
  - Analytical vs. central finite-difference Jacobian verification (`ekf_jacobian_verification.csv`).
  - MATLAB `float64` vs. C-equivalent `float32` EKF parity (`ekf_float32_parity.csv`, committed C fixture [`tests/fixtures/kr_ekf_golden_vectors.h`](../tests/fixtures/kr_ekf_golden_vectors.h)).
  - 18-experiment SOC/SOH comparison (`soc_estimation_metrics.csv`, `soh_estimation_summary.csv`, `estimator_comparison_summary.csv`) and reference operating-limits / balancing sweeps (`operating_limits_sweep.csv`, `passive_balancing_convergence.csv`).

*(Note: Running `.m` scripts requires MATLAB + Simulink `R2025b` or compatible; pre-exported golden C fixtures are committed in `tests/fixtures/` so C/SIL builds run with zero MATLAB dependency.)*
