// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_fault_mgr.h
 * @brief Fault catalog metadata, elapsed-time persistence qualification, and latching manager.
 */

#ifndef KR_FAULT_MGR_H
#define KR_FAULT_MGR_H

#include "kr_fault_types.h"
#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Input condition passed per evaluation cycle to the Fault Manager. */
typedef enum {
    KR_COND_CLEAR = 0U,
    KR_COND_ASSERTED = 1U,
    KR_COND_UNKNOWN_INVALID = 2U
} kr_cond_state_t;

/** @brief Complete fault lifecycle state. */
typedef enum {
    KR_FLT_STATE_INACTIVE = 0U,
    KR_FLT_STATE_DETECTED = 1U,
    KR_FLT_STATE_QUAL_PENDING = 2U,
    KR_FLT_STATE_ACTIVE = 3U,
    KR_FLT_STATE_RECOVERY_PENDING = 4U,
    KR_FLT_STATE_LATCHED = 5U,
    KR_FLT_STATE_HISTORICAL = 6U
} kr_fault_state_t;

/** @brief Static fault catalog metadata entry. */
typedef struct {
    kr_fault_id_t id;
    kr_fault_cat_t category;
    kr_fault_severity_t severity;
    bool mandatory_latch;
    bool startup_grace_exempt;
    const char *name;
} kr_fault_meta_t;

/** @brief Per-fault runtime qualification and latching state record. */
typedef struct {
    kr_fault_state_t state;
    bool active;
    bool latched;
    bool historical;
    bool onset_valid;
    bool clear_onset_valid;
    uint32_t onset_ms;
    uint32_t clear_onset_ms;
    uint32_t occurrence_count;
} kr_fault_record_t;

/** @brief Bounded static Fault Manager context. */
typedef struct {
    bool initialized;
    kr_fault_record_t records[KR_FLT_COUNT];
    uint32_t active_mask_lo;
    uint32_t active_mask_hi;
    uint32_t latched_mask_lo;
    uint32_t latched_mask_hi;
    uint32_t historical_mask_lo;
    uint32_t historical_mask_hi;
} kr_fault_mgr_ctx_t;

const kr_fault_meta_t *kr_fault_get_meta(kr_fault_id_t id);

kr_status_t kr_fault_mgr_init(kr_fault_mgr_ctx_t *ctx);

kr_status_t kr_fault_mgr_update(kr_fault_mgr_ctx_t *ctx,
                                kr_fault_id_t id,
                                uint32_t now_ms,
                                kr_cond_state_t cond,
                                uint16_t persist_ms,
                                uint16_t recover_ms,
                                bool *transitioned_active_out,
                                bool *transitioned_latched_out,
                                bool *transitioned_recovered_out);

bool kr_fault_mgr_has_critical_latch(const kr_fault_mgr_ctx_t *ctx);

bool kr_fault_mask_test(uint32_t lo, uint32_t hi, kr_fault_id_t id);

#ifdef __cplusplus
}
#endif

#endif /* KR_FAULT_MGR_H */
