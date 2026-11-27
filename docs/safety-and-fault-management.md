# Safety Supervision, Fault Management & BMS State Machine

Safety logic executes in `Task_SafetySup` (`Priority 6`, `10 ms` period) using **pure integer fixed-width arithmetic** (`mV`, `mA`, `0.1 °C`) with zero runtime dependencies on state estimation (`SOC`/`SOH`), operating limits (`DCL`/`CCL`), CAN communication, or diagnostic flash logging.

---

## 1. Fault Propagation Pipeline

```mermaid
flowchart LR
  Snap["Acquisition Snapshots\n(CELL_V, TEMP, PACK, BAL_FB)"] --> SOA["kr_soa (Pure Integer Limits)"]
  SOA --> FM["kr_fault_mgr\n(Persist >= N ms; UNKNOWN freezes timer)"]
  FM --> SDC["1. kr_sdc_if_set_request(false)\n& kr_sdc_if_latch_sw_fault()"]
  FM --> Log["2. kr_fault_event_push()\n+ SRAM2 Diag Log"]
  FM --> SM["kr_bms_sm\n(INIT -> STANDBY/DRIVE/CHARGE -> FAULT_LATCHED)"]
```

---

## 2. Core Safety Mechanisms & 15 Verified Invariants

| Mechanism | Behavior Implemented |
|---|---|
| **Fail-Closed Startup Gate (`INV-01`/`02`)** | Unverified or simulation configurations (`TARGET_HW_UNVERIFIED`, uncalibrated sensors) keep `allow_physical_outputs == false` and `hw_outputs_authorized == false` even if caller requests authorization. |
| **Unknown/Stale Protection (`INV-03`)** | Missing or `KR_COND_UNKNOWN_INVALID` inputs freeze fault recovery timers and never decay active fault counters. |
| **SDC-Before-Logging (`INV-04`/`14`)** | `kr_sdc_if_set_request()` executes **before** ring buffer event logging (`kr_fault_event_push`); full event rings or `NVM` unavailability flag overflow without delaying shutdown. |
| **Non-Clearable Critical Latch (`INV-05`)** | Critical faults (`CELL_OV`, `CELL_UV`, `PACK_OC`, `CELL_OT`, etc.) transition `kr_bms_sm` to `KR_STATE_FAULT_LATCHED`; subsequent nominal voltages do not auto-clear `logical_ams_in_ok_req == false`. |
| **Bounded Persistence (`10 ms` ticks)** | Virtual fault detection verifies `< 500 ms` reaction bounds for critical V/I faults and `< 1,000 ms` for thermal faults, wrap-safe across `UINT32_MAX` tick rollovers. |
| **Can & Estimation Isolation (`INV-07`/`08`)** | `CAN_BUS_OFF` and `EST_DIVERGENCE` stay non-critical warnings and never spuriously open SDC or corrupt critical latching. |
| **Watchdog Health Policy (`INV-12`/`13`)** | `kr_sys_mon_get_summary()` blocks WDG kicking if `Task_SafetySup` or `Task_SysMon` hangs (`INV-12`), while permitting WDG servicing during clean `controlled_shutdown_active && core_sw_ready` when target `AFE_ACQ` is unavailable — preventing reset loops on uncommissioned boards (physical IWDG driver returns `KR_ERR_NOT_SUPPORTED`). |

All 15 invariants (`INV-01`–`INV-15`) pass deterministically in [`tests/integration/test_safety_invariants.c`](../tests/integration/test_safety_invariants.c).
