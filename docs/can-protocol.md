# Classical CAN 2.0A Protocol & Single-Source Codegen

`krBMS` uses dedicated **Classical CAN 2.0A** (`11-bit` standard IDs, `<= 8` byte payloads, `500 kbit/s` bit rate; no CAN FD or bit-rate switching).

---

## 1. Single-Source Generator Pipeline

[`protocol/krbms_can_spec.json`](../protocol/krbms_can_spec.json) drives [`tools/can/generate_can_artifacts.py`](../tools/can/generate_can_artifacts.py) to generate and verify consistency across all three consumers:
1. [`protocol/krBMS.dbc`](../protocol/krBMS.dbc) (Vector CAN database)
2. [`firmware/include/kr_can_ids.h`](../firmware/include/kr_can_ids.h) (C11 IDs, periods, sentinels)
3. [`inspector/src/krbms_inspector/protocol/spec_constants.py`](../inspector/src/krbms_inspector/protocol/spec_constants.py) (Python enums & timeouts)

Run `python tools/can/generate_can_artifacts.py --check` (`PARITY_OK`) to verify exact round-trip parity across all `24` CAN messages and `28` binary fixtures in [`protocol/golden_vectors.json`](../protocol/golden_vectors.json).

---

## 2. Message Architecture & Bus Utilization (`24` Standard IDs)

| ID Range | Schedule | Contents & Protection |
|---|---|---|
| `0x100`, `0x101`, `0x102`, `0x106`, `0x107` | `20 ms` (`50 Hz`) | Safety/heartbeat, faults, pack V/I, shutdown status (`CRC-8/SAE-J1850` on `0x100`/`0x106`/`0x107`, explicit unavailable sentinels `-32768` / `0xFFFF`) |
| `0x103`, `0x105`, `0x104` | `50–100 ms` | Cell & temp min/max summaries, SOC/SOH, `DCL`/`CCL` operating limits |
| `0x108` – `0x124` | `200–1000 ms` | Balancing summary, external/charger interface status (`chg_if_state = NOT_INTEGRATED`), system health, 5 segment telemetry frames |
| `0x200`–`0x202`, `0x300`–`0x301` | `500–1000 ms` | Generation-coherent multiplexed `44`-frame `130s` cell sweep, balancing request/observed bitmasks, NTC channel sweep |
| `0x600`, `0x601` | Event / `1000 ms` | Critical fault freeze-frame events & build identity (`v1.0.0`, config CRC16, origin) |

- **Estimated Bus Utilization:** **`~12.02%` nominal average** (`<= 14.55%` max `160`-NTC config), well under a `50%` arbitration margin.
- **Target FIFO Safety (`kr_can_queue.c` / `kr_can_comm.c`):** Static `HP=16`, `BULK=64`, and `RX=16` rings with per-tick TX dequeuing bounds prevent overflowing the 3-slot STM32 `FDCAN` hardware FIFO (`kr_platform_can_*` remains gated `KR_ERR_NOT_SUPPORTED` until target bring-up).
- **Read-Only RX Guard:** `kr_can_validate_rx_frame()` rejects external fault-clear, balancing-enable, or limit-bypass frames; `24/24` IDs are tested against endian/CRC corruptions and `500` random fuzzed RX payloads.
