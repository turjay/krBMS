# Reference Configuration (`130s4p`)

`krBMS` targets a modular `130s4p` Formula Student accumulator reference configuration while separating validated software invariants, reference simulation parameters, and hardware commissioning requirements behind CRC-32–protected configuration domains (`kr_cfg.c`, `config/`).

---

## 1. Battery Topology

| Parameter | Value | Units / Range | Provenance & Status |
|---|---:|---|---|
| **Series Groups (`Ns`)** | `130` | groups (`KR_PACK_SERIES_GROUPS`) | Fixed compile-time reference topology (`5 x 26s4p`) |
| **Parallel Cells (`Np`)** | `4` | cells/group (`4p`) | Reference cell grouping (`520` physical cells total) |
| **Reference Cell** | `INR-21700-P42A` | `3.6 V` nom, `2.5–4.2 V`, `4.2 Ah` typ / `4.0 Ah` min | Manufacturer ratings; electrical parameters only |
| **Pack Voltage Envelope** | `325.0–546.0` | `V DC` | `130 x (2.5..4.2 V)`; `109.2 V` max per `26s4p` segment |
| **Temperature Coverage** | `1..160` | configured NTC channels | Requires `>= 30%` cell coverage (`>= 156` monitored channels) for EV competition packs; commissioning required |

> [!WARNING]
> **Unresolved Section Energy Constraint:** Under a `5 x 26s4p` arrangement where each electrical segment forms one removable mechanical section, stored energy per segment computes to **`6.604 MJ`** at `4.2 Ah` typical (`6.290 MJ` at `4.0 Ah` min), exceeding a `6.000 MJ` single-section limit even though segment voltage stays under `120 V DC` (`109.2 V`). Mechanical/electrical pack segmentation redesign lies outside Master BMS software scope and remains **unresolved**.

---

## 2. Hardware Interface Configuration

| Parameter | Simulation Reference | Target Unverified Default (`target_unverified_cfg.h`) | Status & Commissioning Requirement |
|---|---|---|---|
| **Origin (`hw.origin`)** | `KR_CFG_ORIGIN_SIMULATION` | `KR_CFG_ORIGIN_TARGET_HW_UNVERIFIED` | Fail-closed until target calibration and pinout verification |
| **Physical Output Auth** | `false` (`sim_allow_logical_auth` for SIL only) | `false` (`KR_TARGET_HW_OUTPUTS_AUTHORIZED`) | Target balancing & shutdown actuation stay inhibited (`KR_ERR_NOT_AUTHORIZED`) |
| **AFE Chain Topology** | `10 x ADBMS6830B` + `ADBMS2950B` + `ADBMS6822` | Unconfirmed board population | Requires production PCB schematics, SPI/CS pinout & `ADBMS2950B` silicon proof |
| **MCU Clock Baseline** | Virtual clock (`10 ms` tick) | `16 MHz` internal `HSI` | External `HSE` PLL (`<= 170 MHz`) requires verified schematic clock tree |
| **Active NTC Channels** | `20` (default) / up to `160` | `0` (`temp_sensor_count = 0U`) | Must match physical slave NTC count, pull-up `R_p`, and verified mux mapping |

---

## 3. Measurement Calibration

- **Current Sensing (`calib.curr_sense_mode`, `shunt_uohm`, `analog_hall_sens_mv_per_a`, `current_sign_mult`):** Enforces `+ = discharge` / `- = charge` sign convention (`current_sign_mult` in `{+1, -1}`), zero/non-finite slope rejection, and analog Hall `< 50 mV` open-circuit guard. Uncalibrated channels default to `KR_MEAS_INVALID`.
- **HV Pack Divider (`calib.hv_divider_gain`):** Requires non-zero finite scaling (`100.0` in host SIL; rejected when `<= 0` on target).
- **Thermistors (`calib.ntc_*`):** Ratiometric `V_GPIO / VREF2` conversion supporting Beta, Steinhart–Hart, and LUT models with pull-up resistance (`ntc_pullup_rp_ohm > 0`) and ADC short/open window checks.
- **Calibration Provenance Gate (`calib.calibrated`):** Target builds initialize uncalibrated (`calibrated == false`) and require bench calibration constants during hardware commissioning before measurements promote to `KR_MEAS_VALID`.

---

## 4. Safety Thresholds

All protection thresholds execute inside `Task_SafetySup` using fixed-width integer arithmetic (`mV`, `mA`, `0.1 °C`), validated by `kr_cfg_validate()` against hard ceiling invariants:

| Protection | Direction / Scope | Validated Config Constraints | Persistence & Recovery |
|---|---|---|---|
| **Cell Overvoltage (`CELL_OV`)** | Per series group (`130` SG) | `<= 4250 mV` ceiling (`4200 mV` ref trip) | Configurable persistence (`>= 0 ms`) + hysteresis; latches critical fault |
| **Cell Undervoltage (`CELL_UV`)** | Per series group (`130` SG) | `>= 2500 mV` floor (`2500 mV` ref trip) | Persistence + hysteresis; `UNKNOWN` freezes timers (`INV-03`) |
| **Pack Overcurrent (`PACK_OC`)** | Signed (`+` disch / `-` chg) | `pack_oc_discharge_ma > 0`, `pack_oc_charge_ma < 0` | Sign-checked & hysteresis-validated at init |
| **Cell Temperature (`CELL_OT`/`UT`)** | Active NTC bitmap | Validated `temp_ut_trip < temp_ot_trip` (`<= 60.0 °C` upper ref) | `< 1,000 ms` critical reaction verified in SIL |
| **Sum-vs-HV Plausibility** | Pack sum vs. HV tap | `pack_v_plaus_tol_mv > 0` (`kr_cfg.c` rejects `0`) | Flags mismatch fault without masking cell limits |

---

## 5. Estimator Parameters (`Reference Simulation Parameter Set`)

> [!WARNING]
> All `1RC` and `2RC` ECM impedances, thermal coefficients, and aging curves (`KR_EST_PROV_SYNTHETIC_LIT`) form a **reference simulation parameter set** anchored to public literature and datasheet nominal ratings (`DCIR ~16 mOhm/cell` at `25 °C`). Experimental cell HPPC, OCV-SOC hysteresis, and aging datasets have not been measured; embedded confidence stays capped at **`<= 60%`** and target estimation reports **`KR_EST_STATE_UNAVAILABLE`** until calibrated data is commissioned.

- **Nominal Pack Capacity:** `Q_nom = 16.8 Ah` (`4 x 4.2 Ah`), Coulombic charge factor `eta_chg = 1.0`.
- **1RC / 2RC Pack Parameters (`kr_est_model.c`, `krbms_p42a_params.m`):** `25 °C` nominal ohmic/polarization branches scaled strictly by `130 / 4` (`32.5x` cell resistance, `4 / 130` capacitance) with piecewise monotonic OCV lookup (`0–100%` SOC).

---

## 6. CAN Configuration

- **Physical & Data Link (`cfg.can`):** Fixed **Classical CAN 2.0A** at `500,000 bit/s` (`classical_can_only == true`, `fd_frames_enabled == false`, `brs_enabled == false`); `kr_cfg_validate()` rejects CAN FD, BRS, extended IDs, or alternative bit rates.
- **Rings & IDs:** `HP = 16`, `BULK = 64`, `RX = 16`; `24` standard `11-bit` IDs (`0x100`–`0x601`), `CRC-8/SAE-J1850` on safety frames, explicit invalid sentinels (`-32768`, `0xFFFF`).
- **Nominal Bus Load:** `~12.02%` average (`<= 14.55%` worst-case `160`-NTC sweep).

---

## 7. Simulation Parameters

- **Defaults Header ([`config/simulation/sim_default_cfg.h`](../config/simulation/sim_default_cfg.h)):** Enables `KR_CFG_ORIGIN_SIMULATION`, `20` virtual NTC channels (capacity up to `160`), calibrated virtual HV divider, synthetic `120 A` DCL / `40 A` CCL derating envelope, and `~50 mA` equivalent passive-balancing bleed simulation for host tests, SIL, and Inspector demos.
- **Target Isolation Header ([`config/target/target_unverified_cfg.h`](../config/target/target_unverified_cfg.h)):** Compiles under `KRBMS_TARGET_STM32G4=1` with `KR_CFG_ORIGIN_TARGET_HW_UNVERIFIED` and `KR_TARGET_HW_OUTPUTS_AUTHORIZED = false`; host SIL flags never grant physical actuation on target silicon.
