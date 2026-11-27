// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_platform_spi_can_stm32.c
 * @brief SPI and Classical CAN 2.0A platform boundaries on STM32G473RET6.
 *
 * Explicitly allocates DMA/CAN staging buffers inside DMA-accessible SRAM1
 * (`.dma_buffers` and `.can_buffers`) while keeping physical SPI, DMA, and FDCAN
 * hardware initialization unavailable (`KR_ERR_NOT_SUPPORTED`) until Master PCB
 * schematics confirm exact pinout, clock, and transceiver control signals.
 */

#include "kr_platform.h"
#include "kr_can.h"

#include <string.h>

#define KR_DMA_STAGING_BYTES  (128U)
#define KR_CAN_STAGING_FRAMES (8U)

__attribute__((section(".dma_buffers"), aligned(32)))
static uint8_t g_spi_dma_tx_buf[KR_DMA_STAGING_BYTES];

__attribute__((section(".dma_buffers"), aligned(32)))
static uint8_t g_spi_dma_rx_buf[KR_DMA_STAGING_BYTES];

__attribute__((section(".can_buffers"), aligned(32)))
static kr_can_frame_t g_can_tx_staging[KR_CAN_STAGING_FRAMES];

__attribute__((section(".can_buffers"), aligned(32)))
static kr_can_frame_t g_can_rx_staging[KR_CAN_STAGING_FRAMES];

kr_status_t kr_platform_spi_init(kr_spi_bus_id_t bus) {
    if (bus >= KR_SPI_BUS_COUNT) {
        return KR_ERR_INVALID_ARG;
    }
    if (!kr_platform_is_initialized()) {
        return KR_ERR_NOT_INITIALIZED;
    }
    memset(g_spi_dma_tx_buf, 0, sizeof(g_spi_dma_tx_buf));
    memset(g_spi_dma_rx_buf, 0, sizeof(g_spi_dma_rx_buf));

    /* Master PCB SPI/isoSPI pin assignment unresolved in */
    return KR_ERR_NOT_SUPPORTED;
}

kr_status_t kr_platform_spi_transfer(kr_spi_bus_id_t bus, const kr_spi_xfer_t *xfer) {
    if ((bus >= KR_SPI_BUS_COUNT) || (xfer == NULL) ||
        (xfer->len == 0U) || (xfer->len > KR_SPI_MAX_XFER_BYTES)) {
        return KR_ERR_INVALID_ARG;
    }
    if ((xfer->tx_buf == NULL) && (xfer->rx_buf == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!kr_platform_is_initialized()) {
        return KR_ERR_NOT_INITIALIZED;
    }
    return KR_ERR_NOT_SUPPORTED;
}

kr_status_t kr_platform_spi_abort(kr_spi_bus_id_t bus) {
    if (bus >= KR_SPI_BUS_COUNT) {
        return KR_ERR_INVALID_ARG;
    }
    if (!kr_platform_is_initialized()) {
        return KR_ERR_NOT_INITIALIZED;
    }
    return KR_ERR_NOT_SUPPORTED;
}

kr_status_t kr_platform_spi_get_status(kr_spi_bus_id_t bus, kr_spi_bus_status_t *status_out) {
    if ((bus >= KR_SPI_BUS_COUNT) || (status_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    memset(status_out, 0, sizeof(*status_out));
    status_out->state = kr_platform_is_initialized() ? KR_PERIPH_UNSUPPORTED_HW : KR_PERIPH_UNINIT;
    return KR_OK;
}

kr_status_t kr_platform_can_init(uint32_t bitrate_bps) {
    /* Enforce Classical CAN 2.0A invariant: Classical CAN 2.0A exclusively at 500 kbit/s */
    if (bitrate_bps != 500000UL) {
        return KR_ERR_INVALID_ARG;
    }
    if (!kr_platform_is_initialized()) {
        return KR_ERR_NOT_INITIALIZED;
    }
    memset(g_can_tx_staging, 0, sizeof(g_can_tx_staging));
    memset(g_can_rx_staging, 0, sizeof(g_can_rx_staging));

    /* FDCAN pins & transceiver standby GPIO unresolved in */
    return KR_ERR_NOT_SUPPORTED;
}

kr_status_t kr_platform_can_tx(uint16_t std_id,
                               const uint8_t *data,
                               uint8_t dlc,
                               uint32_t timeout_ms) {
    (void)timeout_ms;
    /* Classical CAN 2.0A bounds: 11-bit ID <= 0x7FF and DLC <= 8 (NO CAN FD) */
    if ((std_id > KR_CAN_STD_ID_MAX) || (dlc > KR_CAN_MAX_DLC)) {
        return KR_ERR_INVALID_ARG;
    }
    if ((dlc > 0U) && (data == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!kr_platform_is_initialized()) {
        return KR_ERR_NOT_INITIALIZED;
    }
    return KR_ERR_NOT_SUPPORTED;
}

/* cppcheck-suppress constParameterPointer ; output parameters populated in target FDCAN RX driver */
kr_status_t kr_platform_can_rx(uint16_t *std_id_out, uint8_t *data_out, uint8_t *dlc_out) {
    if ((std_id_out == NULL) || (data_out == NULL) || (dlc_out == NULL)) {
        return KR_ERR_INVALID_ARG;
    }
    if (!kr_platform_is_initialized()) {
        return KR_ERR_NOT_INITIALIZED;
    }
    return KR_ERR_NOT_SUPPORTED;
}

kr_status_t kr_platform_can_get_status(kr_can_bus_status_t *status_out) {
    if (status_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    memset(status_out, 0, sizeof(*status_out));
    status_out->state = kr_platform_is_initialized() ? KR_PERIPH_UNSUPPORTED_HW : KR_PERIPH_UNINIT;
    return KR_OK;
}

kr_status_t kr_platform_can_recover(void) {
    if (!kr_platform_is_initialized()) {
        return KR_ERR_NOT_INITIALIZED;
    }
    /* FDCAN transceiver & PCB pins gated by unverified hardware interfaces */
    return KR_ERR_NOT_SUPPORTED;
}
