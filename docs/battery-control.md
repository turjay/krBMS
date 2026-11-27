# Battery Operating Limits & Passive Balancing Supervision

Control modules run at `100 ms` in `Task_AppEst` (`kr_op_limits.c`, `kr_balancing.c`), separated cleanly from safety protection (`Task_SafetySup`) and physical bus actuation (`Task_AfeAcq`).

---

## 1. Worst-Case Operating Limits (`kr_op_limits.c`)

- **Outward Uncertainty Shift:** Rather than using pack averages, `kr_op_limits` takes extremal `v_min`, `v_max`, `t_min`, `t_max` and pads inward by sensor tolerances ($V_{\min} - \Delta V_{\text{unc}}$, $V_{\max} + \Delta V_{\text{unc}}$, $T_{\min} - \Delta T_{\text{unc}}$, $T_{\max} + \Delta T_{\text{unc}}$).
- **Exact Integer `int64_t` LUT Derating:** Evaluates discharge (`DCL`) and charge (`CCL`) piecewise-linear lookup tables across cold, hot, UV, OV, and hardware bounds (`min` across active constraints).
- **Estimation Independence:** Optional `SOC`/`SOH` factors can only tighten limits; if `kr_state_est` diverges, `kr_op_limits` transitions to `VALID_DEGRADED_EST` and continues computing limits purely from direct voltage/temperature readings. Invalid sensor inputs clamp `DCL`/`CCL` fail-safe to `0 A`.
- **Asymmetric Rate Limiting:** Downward limit reductions apply instantaneously (`0 ms` lag); upward relaxations ramp smoothly per `max_relax_ma_per_s`. *(Derating tables remain synthetic until lab cell characterization is supplied.)*

---

## 2. Fail-Closed Passive Balancing (`kr_balancing.c` & `kr_afe_acq.c`)

```mermaid
flowchart LR
  Est["Task_AppEst\n(kr_balancing selection)"] -->|"KR_DOM_BAL_REQ\n(masks + expiry_ms + cfg_crc32)"| Acq["Task_AfeAcq\n(Authenticates req & HW auth)"]
  Acq -->|"Target HW Unverified:\nRejected, DCC=0\n(SIL Only: MUTE -> ADCV -> UNMUTE)"| Emul["AFE Chain / Emulator"]
  Emul -->|"RDCFGB Readback"| FB["KR_DOM_BAL_FB -> Task_SafetySup\n(Detects stuck/unintended DCC)"]
```

- **Request Validation:** Enforces per-IC concurrent channel caps (`<= max_concurrent_per_ic`), hysteresis thresholds, dwell timers, temperature bounds, active-fault inhibits, and target `cfg_crc32` + expiry verification.
- **Target Hardware Lockout:** When target hardware is unverified (`allow_physical_outputs == false`), `kr_afe_acq_process_bal_req()` rejects non-zero balancing requests (`DCC = 0`), while `RDCFGB` readback monitoring catches unintended or stuck discharge FETs (`KR_FLT_BAL_UNINTENDED`, `KR_FLT_BAL_READBACK_MISMATCH`).
- **Dual-Domain Isolation:** Requested bleed bitmasks (`KR_DOM_BAL_REQ`) and observed AFE register masks (`KR_DOM_BAL_FB`) are strictly separate domains (`MUT-14`/`MUT-15`/`MUT-18` verified).
