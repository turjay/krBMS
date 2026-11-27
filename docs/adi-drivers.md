# Clean-Room ADI Drivers & Reversible isoSPI Chain

All Analog Devices protocol codecs, device abstractions, and daisy-chain orchestration modules under `firmware/drivers/adi/` are original C11 implementations written without copying vendor reference C code.

---

## 1. Driver Modules & Device Scope

| Module | Scope & Key Verification Features |
|---|---|
| `kr_adi_proto.c` / `.h` | 16-bit command assembly + **`PEC-15`** CRC, **`PEC-10`** 6-byte register/counter CRC, 6-bit rolling `CCNT` increment/wrap (`63 -> 1`), strict `bool`/`NULL`/length guards (`99.46%` host line cov) |
| `kr_adbms6830b.c` | `16`-channel `ADBMS6830B` cell monitor: shadow config `WDCFGA`/`WDCFGB` & readback verify `RDCFGA`/`RDCFGB`, `ADCV` (incl. `RD=1` redundant S-ADC), `ADSV`, `ADOW` open-wire, `RDCVA`–`RDCVF`, `MUTE`/`UNMUTE`, PWM/DCC discharge mask assembly (target HW DCC gated `0`) |
| `kr_adbms2950.c` | Pack monitor family abstraction enforcing variant capability checks: `ADBMS2950B` distinguished explicitly from unverified non-`B` suffixes (`KR_ERR_NOT_SUPPORTED`) |
| `kr_adbms6822.c` | Dual-port isoSPI transceiver wake/idle timing & port-selection contract (`ADBMS6822`) |
| `kr_isospi.c` | Single-task SPI/isoSPI bus ownership guard (rejects cross-task calls), Port A/Port B dual-end failover orchestration |
| `kr_adi_chain.c` | Full `10`-IC (`5 x 2`) daisy-chain scan, shadow register verification, `CCNT` reset detection before `ADCV`, cumulative fault counters, and degraded Port B recovery |

---

## 2. Reversible isoSPI Break Detection (Zero Fault Masking)

```mermaid
flowchart LR
  Scan["Normal Scan via Port A"] --> Check{"Port A PEC / CCNT OK?"}
  Check -->|"Yes"| Done["KR_COMM_OK (Ring Intact)"]
  Check -->|"No"| Failover["Recover via Port B Reverse Scan\nAssert KR_FLT_ISOSPI_CHAIN_BREAK\nstatus = KR_COMM_DEGRADED"]
  Failover --> Dual{"Both Port A & Port B Lost?"}
  Dual -->|"Yes"| Trip["KR_COMM_FAILED -> Critical Fault -> Safe Shutdown"]
```

Re-establishing cell visibility over Port B maintains telemetry continuity **without hiding** the broken primary wire: `diag_out->port_a_ok = false`, `diag_out->broken_chain_detected = true`, and `KR_FLT_ISOSPI_CHAIN_BREAK` stays surfaced until explicit maintenance.

---

## 3. Virtual ADI Emulator & Hardware Integration Note

- Host unit tests and SIL link [`tests/emulator/kr_adi_emulator.c`](../tests/emulator/kr_adi_emulator.c) to inject PEC errors, frozen `CCNT`, mid-run IC resets (`CCNT == 0`), shadow config mismatches, single-port/dual-port isoSPI breaks, open wires, and stuck passive-balancing `DCC` bits deterministically.
- Users wishing to integrate physical hardware drivers must obtain production Analog Devices `ADBMS6830B`, `ADBMS2950B`, and `ADBMS6822` datasheets and kit manuals directly through authorized Analog Devices channels and implement `kr_platform_spi_rx_tx()` inside `firmware/platform/stm32g4/`.
