// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_isospi.c
 * @brief Hardware-independent isoSPI transport implementation with wake, retry & non-masking faults.
 */

#include "kr_isospi.h"
#include "kr_hr_time.h"

#include <string.h>

static bool is_valid_dir(kr_isospi_dir_t dir) {
    return ((dir == KR_ISOSPI_DIR_PORT_A) || (dir == KR_ISOSPI_DIR_PORT_B));
}

static kr_spi_bus_id_t select_bus(const kr_isospi_ctx_t *ctx, kr_isospi_dir_t dir) {
    return (dir == KR_ISOSPI_DIR_PORT_B) ? ctx->cfg.port_b_bus : ctx->cfg.port_a_bus;
}

static void latch_dir_fault(kr_isospi_ctx_t *ctx, kr_isospi_dir_t dir) {
    if (dir == KR_ISOSPI_DIR_PORT_B) {
        ctx->diag.port_b_healthy = false;
        ctx->diag.port_b_fault_latched = true;
    } else {
        ctx->diag.port_a_healthy = false;
        ctx->diag.port_a_fault_latched = true;
    }
    ctx->diag.broken_ring_detected =
        (ctx->diag.port_a_fault_latched || ctx->diag.port_b_fault_latched);
}

static kr_status_t validate_cfg(const kr_isospi_cfg_t *cfg) {
    kr_status_t st;

    if ((cfg == NULL) || (cfg->owner_id == 0U) ||
        (cfg->port_a_bus >= KR_SPI_BUS_COUNT) ||
        (cfg->max_retries > KR_ISOSPI_MAX_RETRIES_LIMIT) ||
        (kr_hr_time_validate_interval_us(cfg->default_timeout_us) != KR_OK) ||
        (kr_hr_time_validate_interval_us(cfg->t_ready_us) != KR_OK) ||
        (kr_hr_time_validate_interval_us(cfg->t_idle_us) != KR_OK) ||
        (kr_hr_time_validate_interval_us(cfg->t_wake_us) != KR_OK)) {
        return KR_ERR_INVALID_ARG;
    }
    if (cfg->reversible_enabled && (cfg->port_b_bus >= KR_SPI_BUS_COUNT)) {
        return KR_ERR_INVALID_ARG;
    }
    st = kr_adbms6822_validate_cfg(&cfg->xcvr_cfg, cfg->reversible_enabled);
    if (st != KR_OK) {
        return st;
    }
    return KR_OK;
}

static kr_status_t check_common_access(const kr_isospi_ctx_t *ctx,
                                       uint8_t caller_id,
                                       kr_isospi_dir_t dir) {
    if ((ctx == NULL) || (!is_valid_dir(dir))) {
        return KR_ERR_INVALID_ARG;
    }
    if (ctx->diag.state == KR_ISOSPI_STATE_UNINIT) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if (ctx->diag.state == KR_ISOSPI_STATE_HW_UNAVAILABLE) {
        return KR_ERR_NOT_SUPPORTED;
    }
    if (caller_id != ctx->cfg.owner_id) {
        return KR_ERR_NOT_AUTHORIZED;
    }
    if ((dir == KR_ISOSPI_DIR_PORT_B) && (!ctx->cfg.reversible_enabled)) {
        return KR_ERR_NOT_SUPPORTED;
    }
    return KR_OK;
}

void kr_isospi_get_default_cfg(kr_isospi_cfg_t *cfg_out, uint8_t owner_id) {
    if (cfg_out == NULL) {
        return;
    }
    memset(cfg_out, 0, sizeof(*cfg_out));
    cfg_out->port_a_bus = KR_SPI_BUS_AFE;
    cfg_out->port_b_bus = KR_SPI_BUS_PACK_MON;
    cfg_out->reversible_enabled = true;
    cfg_out->owner_id = owner_id;
    cfg_out->max_retries = 2U;
    cfg_out->default_timeout_us = KR_ISOSPI_DEFAULT_XFER_TO_US;
    cfg_out->t_ready_us = KR_ISOSPI_DEFAULT_TREADY_US;
    cfg_out->t_idle_us = KR_ISOSPI_DEFAULT_TIDLE_US;
    cfg_out->t_wake_us = KR_ISOSPI_DEFAULT_TWAKE_US;
    kr_adbms6822_get_default_cfg(&cfg_out->xcvr_cfg);
}

kr_status_t kr_isospi_init(kr_isospi_ctx_t *ctx, const kr_isospi_cfg_t *cfg) {
    kr_status_t st;

    if ((ctx == NULL) || (cfg == NULL)) {
        return KR_ERR_INVALID_ARG;
    }

    memset(ctx, 0, sizeof(*ctx));
    st = validate_cfg(cfg);
    if (st != KR_OK) {
        ctx->last_status = st;
        return st;
    }

    ctx->cfg = *cfg;
    ctx->diag.active_dir = KR_ISOSPI_DIR_PORT_A;

    if (!kr_platform_hr_time_is_available()) {
        ctx->diag.state = KR_ISOSPI_STATE_HW_UNAVAILABLE;
        ctx->last_status = KR_ERR_NOT_SUPPORTED;
        return KR_ERR_NOT_SUPPORTED;
    }

    st = kr_platform_spi_init(cfg->port_a_bus);
    if (st == KR_ERR_NOT_SUPPORTED) {
        ctx->diag.state = KR_ISOSPI_STATE_HW_UNAVAILABLE;
        ctx->last_status = st;
        return st;
    }
    if (st != KR_OK) {
        ctx->diag.state = KR_ISOSPI_STATE_ERROR;
        ctx->last_status = st;
        return st;
    }

    if (cfg->reversible_enabled && (cfg->port_b_bus != cfg->port_a_bus)) {
        st = kr_platform_spi_init(cfg->port_b_bus);
        if (st != KR_OK) {
            ctx->diag.port_b_fault_latched = true;
            ctx->diag.broken_ring_detected = true;
            ctx->diag.state = (st == KR_ERR_NOT_SUPPORTED)
                                  ? KR_ISOSPI_STATE_HW_UNAVAILABLE
                                  : KR_ISOSPI_STATE_ERROR;
            ctx->last_status = st;
            return st;
        }
    }

    ctx->diag.state = KR_ISOSPI_STATE_WAKE_REQUIRED;
    ctx->diag.port_a_healthy = true;
    ctx->diag.port_b_healthy = cfg->reversible_enabled;
    ctx->last_status = KR_OK;
    return KR_OK;
}

kr_status_t kr_isospi_wake_chain(kr_isospi_ctx_t *ctx,
                                 uint8_t caller_id,
                                 kr_isospi_dir_t dir,
                                 uint8_t device_count,
                                 bool from_sleep) {
    kr_status_t st;
    uint32_t wait_us;
    uint32_t total_wait_us;
    uint32_t now_us = 0UL;
    uint8_t wake_tx[1] = { 0x00U };
    uint8_t wake_rx[1] = { 0x00U };
    kr_spi_xfer_t xfer;

    if (device_count == 0U) {
        return KR_ERR_INVALID_ARG;
    }
    st = check_common_access(ctx, caller_id, dir);
    if (st != KR_OK) {
        return st;
    }
    if (ctx->diag.state == KR_ISOSPI_STATE_IN_PROGRESS) {
        return KR_ERR_BUSY;
    }

    wait_us = from_sleep ? ctx->cfg.t_wake_us : ctx->cfg.t_ready_us;
    total_wait_us = wait_us * (uint32_t)device_count;
    if (total_wait_us > KR_HR_TIME_MAX_BUSY_DELAY_US) {
        total_wait_us = KR_HR_TIME_MAX_BUSY_DELAY_US;
    }

    xfer.tx_buf = wake_tx;
    xfer.rx_buf = wake_rx;
    xfer.len = 1U;
    xfer.timeout_ms = 1U;
    xfer.use_dma = false;

    st = kr_platform_spi_transfer(select_bus(ctx, dir), &xfer);
    if (st != KR_OK) {
        latch_dir_fault(ctx, dir);
        ctx->diag.state = (st == KR_ERR_TIMEOUT) ? KR_ISOSPI_STATE_TIMEOUT : KR_ISOSPI_STATE_ERROR;
        ctx->last_status = st;
        return st;
    }

    st = kr_platform_hr_delay_us(total_wait_us);
    if (st != KR_OK) {
        ctx->diag.state = KR_ISOSPI_STATE_ERROR;
        ctx->last_status = st;
        return st;
    }

    (void)kr_platform_hr_time_get_us(&now_us);
    ctx->last_activity_us = now_us;
    ctx->has_activity = true;
    ctx->diag.wake_count++;
    ctx->diag.active_dir = dir;
    ctx->diag.state = KR_ISOSPI_STATE_IDLE;
    ctx->last_status = KR_OK;
    return KR_OK;
}

kr_status_t kr_isospi_transceive(kr_isospi_ctx_t *ctx,
                                 uint8_t caller_id,
                                 kr_isospi_dir_t dir,
                                 const uint8_t *tx_buf,
                                 uint8_t *rx_buf,
                                 uint16_t len,
                                 uint32_t timeout_us) {
    kr_status_t st;
    kr_status_t last_err = KR_ERR_HW_FAULT;
    uint32_t eff_timeout_us;
    uint32_t now_us = 0UL;
    uint32_t timeout_ms = 0UL;
    uint8_t attempt;
    kr_spi_bus_id_t bus;

    if ((tx_buf == NULL) || (len == 0U) || (len > KR_SPI_MAX_XFER_BYTES)) {
        return KR_ERR_INVALID_ARG;
    }
    st = check_common_access(ctx, caller_id, dir);
    if (st != KR_OK) {
        return st;
    }
    if (ctx->diag.state == KR_ISOSPI_STATE_IN_PROGRESS) {
        return KR_ERR_BUSY;
    }

    eff_timeout_us = (timeout_us == 0UL) ? ctx->cfg.default_timeout_us : timeout_us;
    if ((kr_hr_time_validate_interval_us(eff_timeout_us) != KR_OK) ||
        (kr_hr_time_us_to_ms_ceil(eff_timeout_us, &timeout_ms) != KR_OK)) {
        return KR_ERR_INVALID_ARG;
    }

    st = kr_platform_hr_time_get_us(&now_us);
    if (st != KR_OK) {
        ctx->diag.state = KR_ISOSPI_STATE_ERROR;
        ctx->last_status = st;
        return st;
    }

    /* Issue bounded wake if chain never woke or exceeded tIDLE inactivity threshold */
    if ((!ctx->has_activity) ||
        (kr_hr_time_elapsed_us(now_us, ctx->last_activity_us) >= ctx->cfg.t_idle_us)) {
        st = kr_isospi_wake_chain(ctx, caller_id, dir, 1U, false);
        if (st != KR_OK) {
            return st;
        }
    }

    bus = select_bus(ctx, dir);
    ctx->diag.state = KR_ISOSPI_STATE_IN_PROGRESS;
    ctx->diag.active_dir = dir;
    ctx->active_xfer_id = (ctx->active_xfer_id == UINT32_MAX) ? UINT32_C(1) : (ctx->active_xfer_id + UINT32_C(1));

    for (attempt = 0U; attempt <= ctx->cfg.max_retries; attempt++) {
        uint32_t t_start_us = 0UL;
        uint32_t t_end_us = 0UL;
        kr_spi_xfer_t xfer;
        kr_spi_bus_status_t bus_st;

        xfer.tx_buf = tx_buf;
        xfer.rx_buf = rx_buf;
        xfer.len = len;
        xfer.timeout_ms = timeout_ms;
        xfer.use_dma = true;

        ctx->diag.tx_count++;
        (void)kr_platform_hr_time_get_us(&t_start_us);
        st = kr_platform_spi_transfer(bus, &xfer);
        (void)kr_platform_hr_time_get_us(&t_end_us);

        if ((st == KR_OK) &&
            (kr_hr_time_elapsed_us(t_end_us, t_start_us) > eff_timeout_us)) {
            st = KR_ERR_TIMEOUT;
        }

        if (st == KR_OK) {
            memset(&bus_st, 0, sizeof(bus_st));
            if ((kr_platform_spi_get_status(bus, &bus_st) == KR_OK) &&
                (bus_st.err_flags != 0UL)) {
                st = KR_ERR_HW_FAULT;
            }
        }

        if (st == KR_OK) {
            ctx->last_activity_us = t_end_us;
            ctx->has_activity = true;
            if (dir == KR_ISOSPI_DIR_PORT_A) {
                ctx->diag.port_a_healthy = true;
            } else {
                ctx->diag.port_b_healthy = true;
            }
            ctx->diag.state = KR_ISOSPI_STATE_COMPLETE;
            ctx->last_status = KR_OK;
            return KR_OK;
        }

        last_err = st;
        if (st == KR_ERR_TIMEOUT) {
            ctx->diag.timeout_count++;
            (void)kr_platform_spi_abort(bus);
        } else {
            ctx->diag.dma_error_count++;
            (void)kr_platform_spi_abort(bus);
        }

        if (attempt < ctx->cfg.max_retries) {
            ctx->diag.retry_count++;
        }
    }

    latch_dir_fault(ctx, dir);
    ctx->diag.state = (last_err == KR_ERR_TIMEOUT)
                          ? KR_ISOSPI_STATE_TIMEOUT
                          : KR_ISOSPI_STATE_ERROR;
    ctx->last_status = last_err;
    return last_err;
}

kr_status_t kr_isospi_cancel(kr_isospi_ctx_t *ctx, uint8_t caller_id) {
    kr_status_t st = check_common_access(ctx, caller_id, ctx->diag.active_dir);
    if (st != KR_OK) {
        return st;
    }

    (void)kr_platform_spi_abort(select_bus(ctx, ctx->diag.active_dir));
    ctx->diag.cancel_count++;
    ctx->diag.state = KR_ISOSPI_STATE_CANCELLED;
    ctx->last_status = KR_ERR_TIMEOUT;
    return KR_OK;
}

kr_status_t kr_isospi_notify_late_completion(kr_isospi_ctx_t *ctx) {
    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (ctx->diag.state == KR_ISOSPI_STATE_UNINIT) {
        return KR_ERR_NOT_INITIALIZED;
    }

    /* Late completion after timeout/cancel is discarded cleanly and surfaced as fault */
    if ((ctx->diag.state == KR_ISOSPI_STATE_TIMEOUT) ||
        (ctx->diag.state == KR_ISOSPI_STATE_CANCELLED)) {
        ctx->diag.late_completion_count++;
        latch_dir_fault(ctx, ctx->diag.active_dir);
        ctx->diag.state = KR_ISOSPI_STATE_ERROR;
        ctx->last_status = KR_ERR_HW_FAULT;
        return KR_ERR_INVALID_DATA;
    }

    return KR_OK;
}

kr_status_t kr_isospi_notify_late_completion_id(kr_isospi_ctx_t *ctx, uint32_t expired_xfer_id) {
    if (ctx == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    if (ctx->diag.state == KR_ISOSPI_STATE_UNINIT) {
        return KR_ERR_NOT_INITIALIZED;
    }
    if ((expired_xfer_id == 0UL) || (expired_xfer_id != ctx->active_xfer_id) ||
        (ctx->diag.state == KR_ISOSPI_STATE_TIMEOUT) ||
        (ctx->diag.state == KR_ISOSPI_STATE_CANCELLED)) {
        ctx->diag.late_completion_count++;
        ctx->diag.rejected_late_id_count++;
        latch_dir_fault(ctx, ctx->diag.active_dir);
        ctx->last_status = KR_ERR_INVALID_DATA;
        return KR_ERR_INVALID_DATA;
    }
    return KR_OK;
}

kr_status_t kr_isospi_record_dir_fault(kr_isospi_ctx_t *ctx, kr_isospi_dir_t dir) {
    if ((ctx == NULL) || (!is_valid_dir(dir))) {
        return KR_ERR_INVALID_ARG;
    }
    if (ctx->diag.state == KR_ISOSPI_STATE_UNINIT) {
        return KR_ERR_NOT_INITIALIZED;
    }
    latch_dir_fault(ctx, dir);
    return KR_OK;
}

kr_status_t kr_isospi_clear_fault_latches(kr_isospi_ctx_t *ctx, uint8_t caller_id) {
    kr_status_t st = check_common_access(ctx, caller_id, KR_ISOSPI_DIR_PORT_A);
    if (st != KR_OK) {
        return st;
    }
    if (ctx->diag.state == KR_ISOSPI_STATE_IN_PROGRESS) {
        return KR_ERR_BUSY;
    }
    ctx->diag.port_a_fault_latched = false;
    ctx->diag.port_b_fault_latched = false;
    ctx->diag.broken_ring_detected = false;
    return KR_OK;
}

kr_status_t kr_isospi_get_diag(const kr_isospi_ctx_t *ctx, kr_isospi_diag_t *diag_out) {
    if ((ctx == NULL) || (diag_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    *diag_out = ctx->diag;
    return KR_OK;
}

bool kr_isospi_is_redundant_ring_intact(const kr_isospi_ctx_t *ctx) {
    if ((ctx == NULL) ||
        (ctx->diag.state == KR_ISOSPI_STATE_UNINIT) ||
        (ctx->diag.state == KR_ISOSPI_STATE_HW_UNAVAILABLE)) {
        return false;
    }
    if (!ctx->cfg.reversible_enabled) {
        return false;
    }
    return (!ctx->diag.port_a_fault_latched && !ctx->diag.port_b_fault_latched);
}
