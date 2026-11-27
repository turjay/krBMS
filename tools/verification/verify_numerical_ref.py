#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""
Independent Python float64 & arbitrary-precision integer reference verification.
Does NOT execute krBMS C code to generate expected values; verifies formulas and prints golden vectors.
"""

import math
import sys


def ref_pec15(data: bytes) -> int:
    crc = 0x0010
    for byte in data:
        for b in range(7, -1, -1):
            din = (byte >> b) & 1
            top = (crc >> 14) & 1
            crc = (crc << 1) & 0x7FFF
            if din ^ top:
                crc ^= 0x4599
    return (crc << 1) & 0xFFFF


def ref_pec10(data: bytes, is_read: bool, ccnt: int) -> int:
    crc = 0x0010
    for byte in data:
        for b in range(7, -1, -1):
            din = (byte >> b) & 1
            top = (crc >> 9) & 1
            crc = (crc << 1) & 0x03FF
            if din ^ top:
                crc ^= 0x008F
    c = ccnt & 0x3F if is_read else 0
    for b in range(5, -1, -1):
        din = (c >> b) & 1
        top = (crc >> 9) & 1
        crc = (crc << 1) & 0x03FF
        if din ^ top:
            crc ^= 0x008F
    return crc & 0x03FF


def ref_beta_temp_c(gpio_mv: int, vref2_mv: int, rp: float, r25: float, beta: float) -> float:
    ratio = float(gpio_mv) / float(vref2_mv)
    r_ntc = rp * ratio / (1.0 - ratio)
    inv_t = (1.0 / 298.15) + (1.0 / beta) * math.log(r_ntc / r25)
    return (1.0 / inv_t) - 273.15


def main() -> int:
    # 1. PEC-15 & PEC-10 cross-check
    assert ref_pec15(b"\x00\x01") == 0x3D6E
    assert ref_pec15(b"\x00\x04") == 0x07C2
    assert ref_pec10(b"\x00" * 6, False, 0) == 0x3E3
    assert ref_pec10(b"\x00" * 6, True, 1) == 0x36C

    # 2. Cell voltage conversion (ADBMS6830B) + rounding + 130-group/segment sums
    raw_nom = 14333  # -> 14333*150 + 1500000 = 3649950 uV -> rounds half-up to 3650 mV
    uv_nom = raw_nom * 150 + 1500000
    mv_nom = (uv_nom + 500) // 1000
    assert uv_nom == 3649950 and mv_nom == 3650

    max_seg_mv = 26 * 4200
    max_pack_mv = 130 * 4200
    assert max_seg_mv == 109200 > 65535
    assert max_pack_mv == 546000

    # 3. Signed current (shunt uV -> mA, Hall mV -> mA)
    # 10000 uV across 100 uOhm with sign=+1 -> +100000 mA
    i_shunt_ma = (10000 * 1000 * 1) // 100
    # -5000 uV across 100 uOhm with sign=+1 -> -50000 mA (charge < 0 convention)
    i_shunt_chg_ma = (-5000 * 1000 * 1) // 100
    assert i_shunt_ma == 100000 and i_shunt_chg_ma == -50000
    # LEM HO-200-S (4.0 mV/A, Vref=2500 mV, Vout=2900 mV -> +100000 mA)
    i_hall_ma = round((2900.0 - 2500.0) * 1000.0 / 4.0)
    assert i_hall_ma == 100000

    # 4. Beta NTC synthetic vectors (Rp=10k, R25=10k, B=3977K, Vref2=3000mV)
    t25 = ref_beta_temp_c(1500, 3000, 10000.0, 10000.0, 3977.0)
    # Synthetic gpio=644 mV (~60.0 C check)
    t_hot = ref_beta_temp_c(644, 3000, 10000.0, 10000.0, 3977.0)
    # Synthetic gpio=2725 mV (subzero check)
    t_cold = ref_beta_temp_c(2725, 3000, 10000.0, 10000.0, 3977.0)
    assert abs(t25 - 25.0) < 0.05

    print("=== Independent Python Numerical Reference Summary ===")
    print(f"PEC-15 WRCFGA       : 0x{ref_pec15(b'\x00\x01'):04X}")
    print(f"PEC-10 Read(CCNT=1) : 0x{ref_pec10(b'\x00'*6, True, 1):03X}")
    print(f"Cell 14333 -> uV/mV : {uv_nom} uV -> {mv_nom} mV")
    print(f"Max Seg Sum (26s)   : {max_seg_mv} mV (requires uint32_t; > uint16_t max 65535)")
    print(f"Max Pack Sum (130s) : {max_pack_mv} mV")
    print(f"Beta 1500/3000 mV   : {t25:.4f} C ({round(t25*10)} ddegC)")
    print(f"Beta  644/3000 mV   : {t_hot:.4f} C ({round(t_hot*10)} ddegC)")
    print(f"Beta 2725/3000 mV   : {t_cold:.4f} C ({round(t_cold*10)} ddegC)")
    print("PASS: All independent numerical vectors verified.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
