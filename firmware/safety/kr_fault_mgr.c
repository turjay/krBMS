// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_fault_mgr.c
 * @brief Complete 31-fault catalog metadata, time-based qualification & critical latching.
 */

#include "kr_fault_mgr.h"

#include <string.h>

static const kr_fault_meta_t g_fault_catalog[KR_FLT_COUNT] = {
    { KR_FLT_NONE,                    KR_FAULT_CAT_NONE,               KR_SEV_INFO,             false, false, "NONE" },
    { KR_FLT_CELL_OV,                 KR_FAULT_CAT_CELL_VOLTAGE,       KR_SEV_CRITICAL_LATCHED, true,  false, "CELL_OV" },
    { KR_FLT_CELL_UV,                 KR_FAULT_CAT_CELL_VOLTAGE,       KR_SEV_CRITICAL_LATCHED, true,  false, "CELL_UV" },
    { KR_FLT_CELL_OT_DISCH,           KR_FAULT_CAT_CELL_TEMP,          KR_SEV_CRITICAL_LATCHED, true,  false, "CELL_OT_DISCH" },
    { KR_FLT_CELL_OT_CHG,             KR_FAULT_CAT_CELL_TEMP,          KR_SEV_CRITICAL_LATCHED, true,  false, "CELL_OT_CHG" },
    { KR_FLT_CELL_UT_CHG,             KR_FAULT_CAT_CELL_TEMP,          KR_SEV_CRITICAL_LATCHED, true,  false, "CELL_UT_CHG" },
    { KR_FLT_PACK_OC_DISCH,           KR_FAULT_CAT_PACK_CURRENT,       KR_SEV_CRITICAL_LATCHED, true,  false, "PACK_OC_DISCH" },
    { KR_FLT_PACK_OC_CHG,             KR_FAULT_CAT_PACK_CURRENT,       KR_SEV_CRITICAL_LATCHED, true,  false, "PACK_OC_CHG" },
    { KR_FLT_OPEN_WIRE_CELL,          KR_FAULT_CAT_OPEN_SHORT_WIRE,    KR_SEV_CRITICAL_LATCHED, true,  false, "OPEN_WIRE_CELL" },
    { KR_FLT_OPEN_SHORT_NTC,          KR_FAULT_CAT_OPEN_SHORT_WIRE,    KR_SEV_CRITICAL_LATCHED, true,  false, "OPEN_SHORT_NTC" },
    { KR_FLT_CURR_SENSOR_LOSS,        KR_FAULT_CAT_OPEN_SHORT_WIRE,    KR_SEV_CRITICAL_LATCHED, true,  false, "CURR_SENSOR_LOSS" },
    { KR_FLT_MEAS_PLAUSIBILITY,       KR_FAULT_CAT_MEAS_INVALID_STALE, KR_SEV_CRITICAL_LATCHED, true,  false, "MEAS_PLAUSIBILITY" },
    { KR_FLT_CELL_V_STALE_OR_INVALID, KR_FAULT_CAT_MEAS_INVALID_STALE, KR_SEV_CRITICAL_LATCHED, true,  false, "CELL_V_STALE_INV" },
    { KR_FLT_TEMP_STALE_OR_INVALID,   KR_FAULT_CAT_MEAS_INVALID_STALE, KR_SEV_CRITICAL_LATCHED, true,  false, "TEMP_STALE_INV" },
    { KR_FLT_PACK_STALE_OR_INVALID,   KR_FAULT_CAT_MEAS_INVALID_STALE, KR_SEV_CRITICAL_LATCHED, true,  false, "PACK_STALE_INV" },
    { KR_FLT_AFE_COMM_LOSS,           KR_FAULT_CAT_AFE_COMM,           KR_SEV_CRITICAL_LATCHED, true,  false, "AFE_COMM_LOSS" },
    { KR_FLT_AFE_PEC_CCNT,            KR_FAULT_CAT_AFE_COMM,           KR_SEV_CRITICAL_LATCHED, true,  false, "AFE_PEC_CCNT" },
    { KR_FLT_ISOSPI_CHAIN_BREAK,      KR_FAULT_CAT_AFE_COMM,           KR_SEV_CRITICAL_LATCHED, true,  false, "ISOSPI_BREAK" },
    { KR_FLT_CFG_INVALID_OR_SIM,      KR_FAULT_CAT_CONFIG_AUTH,        KR_SEV_CRITICAL_LATCHED, true,  true,  "CFG_INVALID_OR_SIM" },
    { KR_FLT_SYS_MON_TASK_FAULT,      KR_FAULT_CAT_INTERNAL_SW,        KR_SEV_CRITICAL_LATCHED, true,  true,  "SYS_MON_TASK_FAULT" },
    { KR_FLT_DATA_MGR_SYNC_TIMEOUT,   KR_FAULT_CAT_INTERNAL_SW,        KR_SEV_CRITICAL_LATCHED, true,  true,  "DM_SYNC_TIMEOUT" },
    { KR_FLT_EST_DIVERGENCE,          KR_FAULT_CAT_NON_CRITICAL,       KR_SEV_WARNING,          false, true,  "EST_DIVERGENCE" },
    { KR_FLT_CAN_BUS_OFF,             KR_FAULT_CAT_NON_CRITICAL,       KR_SEV_WARNING,          false, true,  "CAN_BUS_OFF" },
    { KR_FLT_BAL_READBACK_ERR,        KR_FAULT_CAT_INTERNAL_SW,        KR_SEV_CRITICAL_LATCHED, true,  true,  "BAL_READBACK_ERR" },
    { KR_FLT_BAL_UNAVAILABLE,         KR_FAULT_CAT_NON_CRITICAL,       KR_SEV_INFO,             false, true,  "BAL_UNAVAILABLE" },
    { KR_FLT_CELL_UT_DISCH,           KR_FAULT_CAT_CELL_TEMP,          KR_SEV_CRITICAL_LATCHED, true,  false, "CELL_UT_DISCH" },
    { KR_FLT_AFE_DEV_RESET,           KR_FAULT_CAT_AFE_COMM,           KR_SEV_CRITICAL_LATCHED, true,  true,  "AFE_DEV_RESET" },
    { KR_FLT_AFE_CFG_MISMATCH,        KR_FAULT_CAT_AFE_COMM,           KR_SEV_CRITICAL_LATCHED, true,  true,  "AFE_CFG_MISMATCH" },
    { KR_FLT_BAL_UNINTENDED,          KR_FAULT_CAT_INTERNAL_SW,        KR_SEV_CRITICAL_LATCHED, true,  true,  "BAL_UNINTENDED" },
    { KR_FLT_BAL_CMD_REJECTED,        KR_FAULT_CAT_NON_CRITICAL,       KR_SEV_WARNING,          false, true,  "BAL_CMD_REJECTED" },
    { KR_FLT_EXT_LATCH_ACTIVE,        KR_FAULT_CAT_AFE_COMM,           KR_SEV_CRITICAL_LATCHED, true,  true,  "EXT_LATCH_ACTIVE" },
    { KR_FLT_DIAG_BUF_OVERFLOW,       KR_FAULT_CAT_NON_CRITICAL,       KR_SEV_WARNING,          false, true,  "DIAG_BUF_OVERFLOW" }
};

static void set_mask_bit(uint32_t *lo, uint32_t *hi, kr_fault_id_t id, bool on) {
    uint32_t bit = UINT32_C(1) << ((uint32_t)id & 31U);
    (void)hi; /* KR_FLT_COUNT == 32 fits within 32-bit lo word cleanly; keep hi zeroed cleanly */
    if (on) {
        *lo |= bit;
    } else {
        *lo &= ~bit;
    }
}

const kr_fault_meta_t *kr_fault_get_meta(kr_fault_id_t id) {
    if (id >= KR_FLT_COUNT) {
        return &g_fault_catalog[KR_FLT_NONE];
    }
    return &g_fault_catalog[id];
}

kr_status_t kr_fault_mgr_init(kr_fault_mgr_ctx_t *ctx) {
    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->initialized = true;
    return KR_OK;
}

kr_status_t kr_fault_mgr_update(kr_fault_mgr_ctx_t *ctx,
                                kr_fault_id_t id,
                                uint32_t now_ms,
                                kr_cond_state_t cond,
                                uint16_t persist_ms,
                                uint16_t recover_ms,
                                bool *transitioned_active_out,
                                bool *transitioned_latched_out,
                                bool *transitioned_recovered_out) {
    const kr_fault_meta_t *meta;
    kr_fault_record_t *rec;

    if (transitioned_active_out != NULL) {
        *transitioned_active_out = false;
    }
    if (transitioned_latched_out != NULL) {
        *transitioned_latched_out = false;
    }
    if (transitioned_recovered_out != NULL) {
        *transitioned_recovered_out = false;
    }

    if ((ctx == NULL) || (id == KR_FLT_NONE) || (id >= KR_FLT_COUNT)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!ctx->initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }

    meta = &g_fault_catalog[id];
    rec = &ctx->records[id];

    /* Unknown/invalid sample NEVER clears active faults, resets timers, or qualifies recovery! */
    if (cond == KR_COND_UNKNOWN_INVALID) {
        rec->clear_onset_valid = false;
        return KR_OK;
    }

    if (cond == KR_COND_ASSERTED) {
        uint32_t elapsed;
        rec->clear_onset_valid = false;

        if (!rec->onset_valid) {
            rec->onset_valid = true;
            rec->onset_ms = now_ms;
        }
        elapsed = kr_elapsed_ms(now_ms, rec->onset_ms);

        if ((persist_ms == 0U) || (elapsed >= (uint32_t)persist_ms)) {
            bool was_active = rec->active;
            bool was_latched = rec->latched;

            rec->active = true;
            rec->historical = true;
            if (meta->mandatory_latch) {
                rec->latched = true;
                rec->state = KR_FLT_STATE_LATCHED;
            } else {
                rec->state = KR_FLT_STATE_ACTIVE;
            }

            if (!was_active) {
                if (rec->occurrence_count < UINT32_MAX) {
                    rec->occurrence_count++;
                }
                if (transitioned_active_out != NULL) {
                    *transitioned_active_out = true;
                }
            }
            if (!was_latched && rec->latched && (transitioned_latched_out != NULL)) {
                *transitioned_latched_out = true;
            }
        } else {
            if (!rec->active && !rec->latched) {
                rec->state = (elapsed == 0UL) ? KR_FLT_STATE_DETECTED : KR_FLT_STATE_QUAL_PENDING;
            }
        }
    } else {
        /* KR_COND_CLEAR */
        rec->onset_valid = false;

        if (rec->latched) {
            /* EV 6.1.6: Critical fault stays latched; condition clearing only ends active flag */
            rec->active = false;
            rec->state = KR_FLT_STATE_LATCHED;
        } else if (rec->active) {
            uint32_t clr_elapsed;
            if (!rec->clear_onset_valid) {
                rec->clear_onset_valid = true;
                rec->clear_onset_ms = now_ms;
            }
            clr_elapsed = kr_elapsed_ms(now_ms, rec->clear_onset_ms);
            if ((recover_ms == 0U) || (clr_elapsed >= (uint32_t)recover_ms)) {
                rec->active = false;
                rec->clear_onset_valid = false;
                rec->state = rec->historical ? KR_FLT_STATE_HISTORICAL : KR_FLT_STATE_INACTIVE;
                if (transitioned_recovered_out != NULL) {
                    *transitioned_recovered_out = true;
                }
            } else {
                rec->state = KR_FLT_STATE_RECOVERY_PENDING;
            }
        } else {
            rec->clear_onset_valid = false;
            rec->state = rec->historical ? KR_FLT_STATE_HISTORICAL : KR_FLT_STATE_INACTIVE;
        }
    }

    set_mask_bit(&ctx->active_mask_lo, &ctx->active_mask_hi, id, rec->active);
    set_mask_bit(&ctx->latched_mask_lo, &ctx->latched_mask_hi, id, rec->latched);
    set_mask_bit(&ctx->historical_mask_lo, &ctx->historical_mask_hi, id, rec->historical);
    return KR_OK;
}

bool kr_fault_mgr_has_critical_latch(const kr_fault_mgr_ctx_t *ctx) {
    uint8_t id;
    if ((ctx == NULL) || (!ctx->initialized)) {
        return true; /* Uninitialized fails closed */
    }
    for (id = 1U; id < (uint8_t)KR_FLT_COUNT; id++) {
        if ((g_fault_catalog[id].severity == KR_SEV_CRITICAL_LATCHED) &&
            ctx->records[id].latched) {
            return true;
        }
    }
    return false;
}

bool kr_fault_mask_test(uint32_t lo, uint32_t hi, kr_fault_id_t id) {
    (void)hi;
    if ((id == KR_FLT_NONE) || (id >= KR_FLT_COUNT)) {
        return false;
    }
    return ((lo & (1UL << (uint32_t)id)) != 0UL);
}
