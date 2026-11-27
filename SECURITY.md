# Security & Safety Disclosure Policy

- **Maintainer:** Türkay Kurtaran
- **Security Contact:** <turkaykurtaran@proton.me>

> [!IMPORTANT]
> `krBMS` is a software and simulation reference implementation (`STM32G473RET6`, Embedded C11, static FreeRTOS V11.3.0). It has not been tested on physical hardware and is not a certified or qualified production battery safety system.

## Responsible Disclosure

If you discover a safety logic defect, integer overflow, memory safety bug, CAN protocol/parser vulnerability, or unintended actuation vector:

1. Report the issue privately to <turkaykurtaran@proton.me> before making exploit details public.
2. Do **not** test or publish exploit payloads targeting live battery hardware or active vehicles.
3. Include in your report:
   - Affected file path, symbol, and line range
   - Deterministic reproduction steps (unit test, SIL scenario, or CAN frame sequence)
   - Observed behavior vs. expected fail-closed behavior.

This project is maintained as a reference implementation without guaranteed support SLAs or binding response-time commitments.
