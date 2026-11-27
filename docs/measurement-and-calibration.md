# Measurement, Calibration & Acquisition Validation

Battery telemetry transforms raw AFE registers and sensor channels into timestamped, calibrated, and consistency-checked snapshots before any safety or estimation consumer reads them (`kr_calib.c`, `kr_sensor_conv.c`, `kr_meas_val.c`, `kr_afe_acq.c`, `kr_curr_integ.c`).

---

## 1. Fail-Closed Calibration & Conversion Rules

- **Default Status `KR_MEAS_INVALID`:** Uninitialized, uncalibrated, masked, out-of-range, `NaN`/`Inf`, or stale channels never coerce to `0 V`, `0 A`, or `25 °C`.
- **Calibration Validation (`kr_calib.c`, `kr_cfg.c`):** Zero/non-finite dividers, current sensitivities (`analog_hall_sens_mv_per_a <= 0`), shunt micro-ohms, or unconfirmed `calibrated == false` keep target acquisition invalid. Unused cell/temp inputs report `KR_MEAS_MASKED`.
- **Ratiometric NTC Conversion (`kr_sensor_conv.c`):** Computes thermistor resistance from `V_GPIO / VREF2`, applies Beta-model conversion with explicit open/short ADC voltage window guards (`-> KR_MEAS_INVALID`). Multiplexed NTC inputs are rejected unless hardware mux definitions are verified.
- **Polymorphic Current Backend:** Supports Hall/analog (`LEM < 50 mV` open-circuit guard, sign `+ = discharge`), shunt (`ADBMS2950`), and simulation backends with hardware overcurrent flag pass-through.

---

## 2. Redundancy, Open-Wire & Plausibility Checks (`kr_meas_val.c`)

1. **`C-ADC` vs. `S-ADC` Cell Redundancy:** When redundant conversion is active (`ADCV RD=1`), compares primary C-ADC vs. secondary S-ADC per cell (`|V_C - V_S| <= 20,000 uV` default). On mismatch, marks that series group `KR_MEAS_INVALID` and increments `redundancy_mismatches` — **never silently substituting S-ADC**.
2. **Periodic `ADOW` Open-Wire Detection:** Schedules pull-up/pull-down open-wire checks across `10` AFEs and surfaces open connections as `KR_MEAS_OPEN_WIRE`.
3. **Pack Sum-of-Cells vs. HV Plausibility:** Validates `pack_v_plaus_tol_mv > 0` in config (`kr_cfg.c` rejects zero tolerance) and compares `sum(V_cell_1..130)` against independent `V_HV`, tripping plausibility faults when divergence exceeds bounds.
4. **Wrap-Safe Freshness & `64-bit` Trapezoidal Current Integration:** Evaluates `(uint32_t)(now_ms - sample_ms)` across `UINT32_MAX` rollover; `kr_curr_integ.c` integrates `10 ms` samples into `int64_t` (`INT64_MIN`/`INT64_MAX` clamping) for lock-free consumer deltas in `Task_AppEst`.
