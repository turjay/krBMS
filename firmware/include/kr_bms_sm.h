// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_bms_sm.h
 * @brief Formal 9-state BMS State Machine interface contracts.
 *
 * Separates BMS operational authorization from physical Tractive System energization
 * (AIL owns AIRs & Precharge per TS_Schematic.pdf unless target HW changes).
 */

#ifndef KR_BMS_SM_H
#define KR_BMS_SM_H

#include "kr_safety.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Formal 9 states of the krBMS State Machine. */
typedef enum {
    KR_STATE_BOOT = 0U,
    KR_STATE_INITIALIZATION = 1U,
    KR_STATE_SELF_TEST = 2U,
    KR_STATE_MONITORING_NOT_AUTHORIZED = 3U,
    KR_STATE_READY = 4U,
    KR_STATE_MONITORING = 5U,
    KR_STATE_CHARGING = 6U,
    KR_STATE_FAULT_LATCHED = 7U,
    KR_STATE_SHUTDOWN = 8U
} kr_bms_state_t;

/** @brief Inputs evaluated on each state-machine transition step. */
typedef struct {
    uint32_t now_ms;
    bool cfg_struct_valid;
    bool hw_outputs_authorized;
    bool self_test_passed;
    bool first_valid_full_scan;
    bool critical_fault_active;
    bool charger_present;
    bool shutdown_requested;
} kr_bms_sm_input_t;

/** @brief Observable outputs & invariants of the BMS State Machine. */
typedef struct {
    kr_bms_state_t state;
    uint32_t state_entry_ms;
    bool logical_ams_in_permitted;
    bool balancing_permitted;
    bool charging_active;
} kr_bms_sm_output_t;

/** @brief Initialize BMS State Machine in KR_STATE_BOOT with outputs inhibited. */
kr_status_t kr_bms_sm_init(kr_bms_sm_output_t *out);

/** @brief Execute deterministic single-step transition of the 9-state machine. */
kr_status_t kr_bms_sm_step(const kr_bms_sm_input_t *in, kr_bms_sm_output_t *out);

#ifdef __cplusplus
}
#endif

#endif /* KR_BMS_SM_H */
