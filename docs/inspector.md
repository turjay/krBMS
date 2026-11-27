# krBMS Inspector Desktop Application (`v1.0.0`)

`krBMS Inspector` is a Python `PySide6` + `pyqtgraph` + `cantools` + `python-can` engineering GUI displaying live simulation, saved `.asc` replay, and read-only physical CAN telemetry across **8 functional views**.

---

## 1. Eight Engineering Pages & Strict Safety Policy

1. **Overview:** Top status cards, Pack V/I and SOC/DCL/CCL live trends, 5-segment summary table.
2. **Cell Monitor (`130s`):** Interactive bar chart and 130-series-group table with segment filter, sweep generation coherence (`Complete`, `Partial`, `Drops`, `Dup`, `OOO`), and balancing masks.
3. **Temperature Monitor:** Active NTC bar chart and channel table reporting explicit `UNAVAILABLE` states.
4. **Safety & Faults:** Active/latched fault table and freeze-frame event history (`CRITICAL_LATCHED`, `FAULT_LATCHED`, etc.).
5. **Estimation & Control:** Estimator state, synthetic SOC/confidence, SOH/`R0`, `DCL`/`CCL`, charge throughput.
6. **Balancing:** `13 x 10` matrix (`130` groups) showing OFF / REQ / R+O / UNINT states + mismatch banners.
7. **CAN Trace:** Bounded `2,000`-row filterable live CAN frame table with raw hex payloads and DBC decode status.
8. **System Diagnostics:** Firmware version (`1.0.0`), config provenance, CAN error counters, valid AFE IC count, isoSPI Port A/B status, stale IDs, and recorder metrics.

**Strict Read-Only Design:** Inspector omits all UI buttons to clear fault latches or enable balancing, and `LiveCanAdapter.send()` raises `ReadOnlyPolicyError` if called.

**UI Readability Fixes:** Narrow numeric columns use `ResizeToContents` while wide status/fault/diagnostic columns use `Stretch`, banners wrap cleanly, and every cell exposes full hover tooltips across `1280x720` and `1920x1080`.

---

## 2. Launching Simulation Demo, Replay & Live Mode

```bash
# 1. Build C11 SIL bridge (first time only)
cmake --preset SIL && cmake --build --preset SIL --target kr_can_sil_bridge

# 2. Launch reproducible multi-stage demo (startup -> imbalance -> mandatory OV shutdown)
python inspector/tools/run_demo.py --mode sim --scenario demo --ticks 120

# 3. Replay saved Vector ASCII (.asc) recording (no compiler needed)
python inspector/tools/run_demo.py --mode replay --asc inspector/examples/demo_session.asc

# 4. Run PySide6 & codec verification suite
pytest -v inspector/tests
```

*(Optional standalone binary packaging via `pyinstaller --noconfirm --windowed --name krBMS_Inspector --paths inspector/src inspector/src/krbms_inspector/views/app.py`; generated binaries must not be committed.)*

---

## 3. Screenshots & Demo Trace Provenance

| Screenshot | Captured Scenario |
|---|---|
| [`01_overview_healthy.png`](inspector/screenshots/01_overview_healthy.png) | `healthy`: signed Pack V/I (`474.5 V`, `25.0 A`), `0 mV` cell delta, `50.73%` SOC, explicit `UNAVAILABLE` SOH & Seg 3 temp |
| [`02_cell_monitor_imbalance.png`](inspector/screenshots/02_cell_monitor_imbalance.png) | `imbalance`: all `130` series groups plotted cleanly with `SG 5 = 3695 mV` spike & coherent sweep status |
| [`03_safety_faults_ov.png`](inspector/screenshots/03_safety_faults_ov.png) | `ov`: `CELL_OV` (`CRITICAL_LATCHED`), `FAULT_LATCHED`, `Logical AMS OK: False`, freeze-frame `4320 mV` on channel `17` |
| [`04_balancing_unintended.png`](inspector/screenshots/04_balancing_unintended.png) | `bal_unintended`: stuck/unintended `DCC` detection (`Req/Obs 0/1`, `Mismatch: True`, `Unintended: True`) |
| [`05_can_trace.png`](inspector/screenshots/05_can_trace.png) | `demo`: decoded Classical CAN trace payloads & CRC-verified DBC signals |
| [`06_system_diagnostics.png`](inspector/screenshots/06_system_diagnostics.png) | `all`: protocol `v1.0`, firmware `1.0.0`, `AFE Valid IC Count = 10`, isoSPI `Port A / Port B`, trace RX diagnostics |
