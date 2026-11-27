# State Estimation (`SOC`, `SOH` & Validity Lifecycle)

Estimation runs at `100 ms` inside `Task_AppEst` (`Priority 2`) across `kr_ocv_model.c`, `kr_curr_integ.c`, `kr_state_est.c`, and `kr_soh.c` using Cortex-M4F single-precision hardware floating point (`float32_t`, zero soft doubles, `isfinite()` guards).

> [!WARNING]
> **Synthetic Cell Model Provenance:** Because experimental Molicel P42A HPPC, OCV-SOC, and cyclic aging test datasets are unavailable, all embedded ECM and SOH parameters carry provenance `KR_EST_PROV_SYNTHETIC_LIT`, SOC confidence is capped at **`<= 60%`**, and uncalibrated target hardware reports **`KR_EST_STATE_UNAVAILABLE`**.

---

## 1. Implemented Algorithms

1. **Key-On Rest OCV Initialization (`kr_ocv_model.c`):** Seeds initial SOC from monotonic lookup of rested terminal cell voltage with clamped boundary protection and piecewise derivative $dV_{\mathrm{OCV}}/dz$ for EKF linearization.
2. **Discrete Zero-Order-Hold ECM + EKF (`kr_state_est.c`):**
   - Selectable **Coulomb Counting**, **2-state `1RC` Thevenin EKF**, or **3-state `2RC` Thevenin EKF**.
   - Exact ZOH RC update $V_{\mathrm{RC},j,k} = e^{-\Delta t/\tau_j} V_{\mathrm{RC},j,k-1} + R_j (1 - e^{-\Delta t/\tau_j}) I_k$ remains unconditionally stable across irregular sample intervals (`dt`).
   - Multi-rate `kr_curr_consumer_read_delta()` integrates high-rate `10 ms` shunt/Hall charges (`int64_t`) into `100 ms` EKF prediction steps without synchronization drift or lost pulses.
3. **Separated SOH Estimator (`kr_soh.c`):**
   - **Capacity (`SOH_cap`):** Kahan-compensated `float32` $\Delta Q / \Delta z$ gated on $|\Delta z| \ge 0.25$, $|\Delta Q| \ge 3.0\text{ Ah}$, `10..45 °C`, and zero gap samples.
   - **Resistance (`SOH_res`):** Step-pulse $R_0 = -\Delta V / \Delta I$ (`0 < dt <= 250 ms`, $|\Delta I| \ge 30\text{ A}$, `0.20..0.85 SOC`) smoothed via a 16-sample median filter.
   - Gated `valid = false` whenever baseline calibration is absent.
4. **Numerical Robustness:** Rejects `NaN`/`Inf` voltage or current inputs (`KR_ERR_INVALID_DATA`), resets divergent covariances into `KR_EST_STATE_DIVERGED` without touching protection logic, and matches double-precision MATLAB EKF references within **`0.00008%` max dSOC** (`0.098 mV` dV).
