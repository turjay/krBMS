// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_fault_types.h
 * @brief Shared fault category, severity, and identifier enums breaking header cycles.
 */

#ifndef KR_FAULT_TYPES_H
#define KR_FAULT_TYPES_H

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Distinct fault classes separating mandatory AMS shutdown from non-critical alerts. */
typedef enum {
    KR_FAULT_CAT_NONE = 0U,
    KR_FAULT_CAT_CELL_VOLTAGE = 1U,       /**< OV / UV -> Mandatory SDC open (< 500 ms). */
    KR_FAULT_CAT_CELL_TEMP = 2U,          /**< OT / UT -> Mandatory SDC open (< 1 s). */
    KR_FAULT_CAT_PACK_CURRENT = 3U,       /**< OC / Charge OC -> Mandatory SDC open (< 500 ms). */
    KR_FAULT_CAT_OPEN_SHORT_WIRE = 4U,    /**< Open tap / NTC / current sense -> SDC open. */
    KR_FAULT_CAT_AFE_COMM = 5U,           /**< PEC / CCNT / chain break / timeout -> SDC open. */
    KR_FAULT_CAT_MEAS_INVALID_STALE = 6U, /**< Invalid / stale / implausible safety domain. */
    KR_FAULT_CAT_CONFIG_AUTH = 7U,        /**< Invalid/missing/simulation HW config -> Fail-closed. */
    KR_FAULT_CAT_INTERNAL_SW = 8U,        /**< Stack/task monitor/CRC/mutex timeout -> Fail-closed. */
    KR_FAULT_CAT_NON_CRITICAL = 9U        /**< Estimator divergence / CAN loss / bal diag -> No forced SDC. */
} kr_fault_cat_t;

/** @brief Fault reaction severity. */
typedef enum {
    KR_SEV_INFO = 0U,
    KR_SEV_WARNING = 1U,                  /**< Derate DCL/CCL or inhibit bal; no SDC trip. */
    KR_SEV_CRITICAL_LATCHED = 2U          /**< De-assert AMS_IN; SW latch + external HW latch. */
} kr_fault_severity_t;

/** @brief Structured safety fault identifiers (mapped to 64-bit lo/hi bitmasks). */
typedef enum {
    KR_FLT_NONE = 0U,
    KR_FLT_CELL_OV = 1U,
    KR_FLT_CELL_UV = 2U,
    KR_FLT_CELL_OT_DISCH = 3U,
    KR_FLT_CELL_OT_CHG = 4U,
    KR_FLT_CELL_UT_CHG = 5U,
    KR_FLT_PACK_OC_DISCH = 6U,
    KR_FLT_PACK_OC_CHG = 7U,
    KR_FLT_OPEN_WIRE_CELL = 8U,
    KR_FLT_OPEN_SHORT_NTC = 9U,
    KR_FLT_CURR_SENSOR_LOSS = 10U,
    KR_FLT_MEAS_PLAUSIBILITY = 11U,
    KR_FLT_CELL_V_STALE_OR_INVALID = 12U,
    KR_FLT_TEMP_STALE_OR_INVALID = 13U,
    KR_FLT_PACK_STALE_OR_INVALID = 14U,
    KR_FLT_AFE_COMM_LOSS = 15U,
    KR_FLT_AFE_PEC_CCNT = 16U,
    KR_FLT_ISOSPI_CHAIN_BREAK = 17U,
    KR_FLT_CFG_INVALID_OR_SIM = 18U,
    KR_FLT_SYS_MON_TASK_FAULT = 19U,
    KR_FLT_DATA_MGR_SYNC_TIMEOUT = 20U,
    KR_FLT_EST_DIVERGENCE = 21U,          /**< KR_SEV_WARNING: estimator fallback only. */
    KR_FLT_CAN_BUS_OFF = 22U,             /**< KR_SEV_WARNING: telemetry degraded; safety active. */
    KR_FLT_BAL_READBACK_ERR = 23U,        /**< KR_SEV_CRITICAL_LATCHED: unintended/mismatched bal. */
    KR_FLT_BAL_UNAVAILABLE = 24U,         /**< KR_SEV_INFO: balancing cleanly disabled/unavailable. */
    KR_FLT_CELL_UT_DISCH = 25U,           /**< KR_SEV_CRITICAL_LATCHED: cell below disch UT limit. */
    KR_FLT_AFE_DEV_RESET = 26U,           /**< KR_SEV_CRITICAL_LATCHED: unexpected AFE IC reset. */
    KR_FLT_AFE_CFG_MISMATCH = 27U,        /**< KR_SEV_CRITICAL_LATCHED: AFE shadow cfg mismatch. */
    KR_FLT_BAL_UNINTENDED = 28U,          /**< KR_SEV_CRITICAL_LATCHED: unintended/unverifiable bal. */
    KR_FLT_BAL_CMD_REJECTED = 29U,        /**< KR_SEV_WARNING: balancing request blocked cleanly. */
    KR_FLT_EXT_LATCH_ACTIVE = 30U,        /**< KR_SEV_CRITICAL_LATCHED: external HW latch open. */
    KR_FLT_DIAG_BUF_OVERFLOW = 31U,       /**< KR_SEV_WARNING: diagnostic event ring saturated. */
    KR_FLT_COUNT = 32U
} kr_fault_id_t;

/** @brief Non-critical INFO/WARNING fault bits in `active_fault_mask_lo` that MUST NOT force SDC or zero DCL/CCL. */
#define KR_FLT_NON_CRITICAL_WARN_MASK_LO \
    ((1UL << (uint32_t)KR_FLT_EST_DIVERGENCE) | \
     (1UL << (uint32_t)KR_FLT_CAN_BUS_OFF) | \
     (1UL << (uint32_t)KR_FLT_BAL_UNAVAILABLE) | \
     (1UL << (uint32_t)KR_FLT_BAL_CMD_REJECTED) | \
     (1UL << (uint32_t)KR_FLT_DIAG_BUF_OVERFLOW))

#ifdef __cplusplus
}
#endif

#endif /* KR_FAULT_TYPES_H */
