// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_platform.h
 * @brief Hardware-independent platform abstraction (clock, sync, ISR, reset, assertions, SPI, CAN 2.0A).
 *
 * Target (`STM32G473`) and Host (`POSIX/Win`) provide separate implementations.
 * Unresolved physical interfaces return `KR_ERR_NOT_SUPPORTED` / `KR_ERR_NOT_INITIALIZED`
 * rather than activating unverified pins or simulating physical hardware.
 */

#ifndef KR_PLATFORM_H
#define KR_PLATFORM_H

#include "kr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Normalized MCU / platform reset cause flags. */
typedef enum {
    KR_RESET_UNKNOWN = 0U,
    KR_RESET_POR_BOR = 1U,
    KR_RESET_PIN = 2U,
    KR_RESET_SW = 3U,
    KR_RESET_IWDG = 4U,
    KR_RESET_WWDG = 5U,
    KR_RESET_LPWR = 6U,
    KR_RESET_OBL = 7U
} kr_reset_cause_t;

/** @brief Opaque static synchronization primitive buffer (no heap allocation). */
typedef struct {
    uint64_t opaque_storage[16]; /**< Fits StaticSemaphore_t (CM4F) and host mutex handle. */
    bool initialized;
} kr_platform_sync_t;

/** @brief Logical SPI peripheral bus identifiers. */
typedef enum {
    KR_SPI_BUS_AFE = 0U,
    KR_SPI_BUS_PACK_MON = 1U,
    KR_SPI_BUS_COUNT = 2U
} kr_spi_bus_id_t;

/** @brief Explicit peripheral initialization & operational readiness states. */
typedef enum {
    KR_PERIPH_UNINIT = 0U,
    KR_PERIPH_UNSUPPORTED_HW = 1U, /**< PCB pinout/clock unresolved. */
    KR_PERIPH_READY = 2U,
    KR_PERIPH_BUSY = 3U,
    KR_PERIPH_FAULT = 4U
} kr_periph_state_t;

/** @brief Maximum single SPI/DMA frame supported by `.dma_buffers` (`128 B TX + 128 B RX = 256 B`). */
#define KR_SPI_MAX_XFER_BYTES (128U)

/** @brief Bounded SPI / DMA transaction descriptor. */
typedef struct {
    const uint8_t *tx_buf;
    uint8_t *rx_buf;
    uint16_t len;
    uint32_t timeout_ms;
    bool use_dma;
} kr_spi_xfer_t;

/** @brief Bounded SPI bus diagnostic status. */
typedef struct {
    kr_periph_state_t state;
    bool busy;
    bool dma_completed;
    bool timeout_occurred;
    uint32_t err_flags;
} kr_spi_bus_status_t;

/** @brief Bounded Classical CAN 2.0A controller status. */
typedef struct {
    kr_periph_state_t state;
    bool bus_off;
    bool err_passive;
    bool err_warning;
    bool rx_fifo_overflow;
    bool tx_fifo_overflow;
    uint8_t tec;
    uint8_t rec;
    uint32_t err_counters;
} kr_can_bus_status_t;

/** @brief STM32G473 FDCAN Nominal Bit Timing parameters (`RM0440` `FDCAN_NBTP`, Classical CAN). */
typedef struct {
    uint32_t ker_clk_hz;
    uint32_t bitrate_bps;
    uint16_t prescaler;                /**< NBRP + 1 (1 .. 512). */
    uint16_t time_seg1;                /**< NTSEG1 + 1 (2 .. 256). */
    uint8_t time_seg2;                 /**< NTSEG2 + 1 (2 .. 128). */
    uint8_t sjw;                       /**< NSJW + 1 (1 .. 128). */
    uint16_t sample_point_pmille;      /**< Exact sample point in permille (e.g., 875 = 87.5%). */
} kr_can_timing_t;

#define KR_STM32_FDCAN_MSG_RAM_WORDS (212U) /**< RM0440 Sec 44.3: 212 32-bit words per FDCAN instance. */

/** @brief Initialize platform clocks (documented reference), reset cause capture, and timebase. */
kr_status_t kr_platform_init(void);

/** @brief Return true iff platform core initialization succeeded. */
bool kr_platform_is_initialized(void);

/** @brief Return monotonic platform time in milliseconds. */
uint32_t kr_platform_get_time_ms(void);

/** @brief Bounded task delay (must not be called from ISR context). */
kr_status_t kr_platform_delay_ms(uint32_t delay_ms);

/** @brief Periodic wake delay updating `*prev_wake_ms`. */
kr_status_t kr_platform_delay_until_ms(uint32_t *prev_wake_ms, uint32_t period_ms);

/** @brief Return true when executing inside an interrupt/exception handler. */
bool kr_platform_in_isr(void);

/** @brief Enter critical section returning opaque interrupt mask / nesting cookie. */
uint32_t kr_platform_enter_critical(void);

/** @brief Restore interrupt/critical state captured by `kr_platform_enter_critical()`. */
void kr_platform_exit_critical(uint32_t saved_state);

/** @brief Initialize static mutex (priority inheritance on FreeRTOS target). */
kr_status_t kr_platform_mutex_init(kr_platform_sync_t *mtx);

/** @brief Acquire mutex with bounded millisecond timeout (disallowed from ISR). */
kr_status_t kr_platform_mutex_lock(kr_platform_sync_t *mtx, uint32_t timeout_ms);

/** @brief Release mutex acquired via `kr_platform_mutex_lock()`. */
kr_status_t kr_platform_mutex_unlock(kr_platform_sync_t *mtx);

/** @brief Return latched hardware/platform reset cause captured during boot. */
kr_reset_cause_t kr_platform_get_reset_cause(void);

/** @brief Fail-closed assertion handler (does not fabricate normal continuation). */
void kr_platform_assert_failed(const char *file, uint32_t line);

/** @brief Record platform/fault diagnostic event cleanly. */
void kr_platform_report_fault(uint32_t fault_code, uint32_t detail);

/** @brief Return last recorded platform fault code (0U if none). */
uint32_t kr_platform_get_last_fault_code(void);

/** @brief Request hardware watchdog refresh (gated by SysMon; returns NOT_SUPPORTED if unconfigured). */
kr_status_t kr_platform_wdg_service(void);

/** @brief Initialize SPI peripheral boundary (returns NOT_SUPPORTED until PCB pinout verified). */
kr_status_t kr_platform_spi_init(kr_spi_bus_id_t bus);

/** @brief Execute bounded SPI transaction (returns NOT_SUPPORTED / NOT_INITIALIZED when HW gated). */
kr_status_t kr_platform_spi_transfer(kr_spi_bus_id_t bus, const kr_spi_xfer_t *xfer);

/** @brief Abort any active/latched SPI transaction cleanly and de-assert chip select. */
kr_status_t kr_platform_spi_abort(kr_spi_bus_id_t bus);

/** @brief Read bounded SPI bus peripheral status & fault flags. */
kr_status_t kr_platform_spi_get_status(kr_spi_bus_id_t bus, kr_spi_bus_status_t *status_out);

/** @brief Initialize Classical CAN 2.0A boundary (`500000` bps only; NO CAN FD). */
kr_status_t kr_platform_can_init(uint32_t bitrate_bps);

/** @brief Transmit Classical CAN 2.0A frame (`std_id <= 0x7FF`, `dlc <= 8`). */
kr_status_t kr_platform_can_tx(uint16_t std_id, const uint8_t *data, uint8_t dlc, uint32_t timeout_ms);

/** @brief Poll/read received Classical CAN 2.0A frame (`KR_ERR_QUEUE_EMPTY` or `KR_ERR_NOT_SUPPORTED`). */
kr_status_t kr_platform_can_rx(uint16_t *std_id_out, uint8_t *data_out, uint8_t *dlc_out);

/** @brief Read Classical CAN controller state (bus-off, error counters, FIFO overflows). */
kr_status_t kr_platform_can_get_status(kr_can_bus_status_t *status_out);

/** @brief Attempt bounded FDCAN recovery (returns KR_ERR_NOT_SUPPORTED when HW gated). */
kr_status_t kr_platform_can_recover(void);

/** @brief Calculate STM32G473 FDCAN nominal bit timing decoupled from CPU HCLK (`RM0440` NBTP). */
kr_status_t kr_platform_can_calc_timing(uint32_t ker_clk_hz,
                                        uint32_t bitrate_bps,
                                        kr_can_timing_t *timing_out);

#ifdef __cplusplus
}
#endif

#endif /* KR_PLATFORM_H */
