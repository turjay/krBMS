# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""32-entry krBMS fault catalog mirrored from firmware/safety/kr_fault_mgr.c."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class FaultMeta:
    fault_id: int
    name: str
    severity: str
    mandatory_latch: bool
    description: str


FAULT_CATALOG: dict[int, FaultMeta] = {
    0: FaultMeta(0, "NONE", "INFO", False, "No fault"),
    1: FaultMeta(1, "CELL_OV", "CRITICAL_LATCHED", True, "Series-group overvoltage (>= 4.20 V); mandatory SDC trip"),
    2: FaultMeta(2, "CELL_UV", "CRITICAL_LATCHED", True, "Series-group undervoltage (<= 2.50 V); mandatory SDC trip"),
    3: FaultMeta(3, "CELL_OT_DISCH", "CRITICAL_LATCHED", True, "Cell overtemperature in discharge (> 60 C)"),
    4: FaultMeta(4, "CELL_OT_CHG", "CRITICAL_LATCHED", True, "Cell overtemperature in charge (> 45 C)"),
    5: FaultMeta(5, "CELL_UT_CHG", "CRITICAL_LATCHED", True, "Cell undertemperature in charge (< 0 C)"),
    6: FaultMeta(6, "PACK_OC_DISCH", "CRITICAL_LATCHED", True, "Pack discharge overcurrent"),
    7: FaultMeta(7, "PACK_OC_CHG", "CRITICAL_LATCHED", True, "Pack charge/regen overcurrent"),
    8: FaultMeta(8, "OPEN_WIRE_CELL", "CRITICAL_LATCHED", True, "Open sense tap on ADBMS6830B"),
    9: FaultMeta(9, "OPEN_SHORT_NTC", "CRITICAL_LATCHED", True, "Open or shorted thermistor channel"),
    10: FaultMeta(10, "CURR_SENSOR_LOSS", "CRITICAL_LATCHED", True, "Pack current sensor invalid or missing"),
    11: FaultMeta(11, "MEAS_PLAUSIBILITY", "CRITICAL_LATCHED", True, "HV pack V vs 130-group sum mismatch"),
    12: FaultMeta(12, "CELL_V_STALE_INV", "CRITICAL_LATCHED", True, "Cell voltage acquisition stale/invalid"),
    13: FaultMeta(13, "TEMP_STALE_INV", "CRITICAL_LATCHED", True, "Temperature acquisition stale/invalid"),
    14: FaultMeta(14, "PACK_STALE_INV", "CRITICAL_LATCHED", True, "Pack V/I snapshot stale/invalid"),
    15: FaultMeta(15, "AFE_COMM_LOSS", "CRITICAL_LATCHED", True, "AFE daisy-chain communication timeout/loss"),
    16: FaultMeta(16, "AFE_PEC_CCNT", "CRITICAL_LATCHED", True, "PEC-15/PEC-10 or command counter fault"),
    17: FaultMeta(17, "ISOSPI_BREAK", "CRITICAL_LATCHED", True, "Directional isoSPI link break (Port A or B)"),
    18: FaultMeta(18, "CFG_INVALID_OR_SIM", "CRITICAL_LATCHED", True, "Invalid or non-authorized configuration"),
    19: FaultMeta(19, "SYS_MON_TASK_FAULT", "CRITICAL_LATCHED", True, "FreeRTOS monitored task deadline/token fault"),
    20: FaultMeta(20, "DM_SYNC_TIMEOUT", "CRITICAL_LATCHED", True, "Data Manager mutex acquisition timeout"),
    21: FaultMeta(21, "EST_DIVERGENCE", "WARNING", False, "Estimator EKF divergence/fallback (advisory only)"),
    22: FaultMeta(22, "CAN_BUS_OFF", "WARNING", False, "CAN controller bus-off (safety autonomous)"),
    23: FaultMeta(23, "BAL_READBACK_ERR", "CRITICAL_LATCHED", True, "Passive balancing RDCFGB mismatch or unverifiable"),
    24: FaultMeta(24, "BAL_UNAVAILABLE", "INFO", False, "Physical balancing unavailable / unverified HW"),
    25: FaultMeta(25, "CELL_UT_DISCH", "CRITICAL_LATCHED", True, "Cell undertemperature in discharge (< -20 C)"),
    26: FaultMeta(26, "AFE_DEV_RESET", "CRITICAL_LATCHED", True, "Unexpected AFE register/IC reset detected"),
    27: FaultMeta(27, "AFE_CFG_MISMATCH", "CRITICAL_LATCHED", True, "AFE shadow CFGA/CFGB verification mismatch"),
    28: FaultMeta(28, "BAL_UNINTENDED", "CRITICAL_LATCHED", True, "Unrequested balancing discharge FET bit observed"),
    29: FaultMeta(29, "BAL_CMD_REJECTED", "WARNING", False, "Balancing request rejected or timed out cleanly"),
    30: FaultMeta(30, "EXT_LATCH_ACTIVE", "CRITICAL_LATCHED", True, "External SN74HC74 hardware latch active"),
    31: FaultMeta(31, "DIAG_BUF_OVERFLOW", "WARNING", False, "Diagnostic freeze-frame event ring overflow"),
}


def decode_mask_faults(mask_lo: int) -> list[FaultMeta]:
    return [FAULT_CATALOG[bit] for bit in range(1, 32) if (mask_lo >> bit) & 1]
