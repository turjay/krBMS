# Contributing to krBMS

Contributions, bug reports, and verification improvements are welcome under the **Apache License, Version 2.0** ([`LICENSE`](LICENSE)). By submitting a contribution, you agree that your contribution is licensed under the project's Apache-2.0 terms and that you have the rights to contribute it cleanly.

- **Maintainer:** Türkay Kurtaran ([turkaykurtaran@proton.me](mailto:turkaykurtaran@proton.me))

## Ground Rules
1. **Clean-Room Policy:** Do not submit proprietary vendor source code, confidential datasheets, copyrighted standard excerpts, or unverified schematic screenshots. Write driver logic strictly from public datasheet definitions or open specifications.
2. **Embedded C11 Safety Constraints:**
   - Static allocation only (`0` `malloc`/`calloc`/`realloc`/`free`/`pvPortMalloc`).
   - Zero `-ffast-math` optimizations; guard floating-point paths with `isfinite()`.
   - Preserve fail-closed target output gates (`allow_physical_outputs == false` on unverified hardware).
   - Compile cleanly under `-std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion -Wsign-conversion -Wshadow` and `Cppcheck`.
3. **Verification:** Before opening a pull request, run `HostTest`, `SIL`, `Coverage`, `StaticAnalysis`, `generate_can_artifacts.py --check`, `pytest inspector/tests`, and `tools/verification/check_docs.py`.
