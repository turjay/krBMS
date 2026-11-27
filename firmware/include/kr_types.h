// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_types.h
 * @brief Fundamental fixed-width types, engineering units, and 130s4p pack constants.
 *
 * Baseline: reference / Architecture (Interface-Only Header).
 * Zero hardware register definitions; host and target C11 portable.
 */

#ifndef KR_TYPES_H
#define KR_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Single-precision IEEE-754 floating-point type for STM32G473RET6 FPU. */
typedef float float32_t;

_Static_assert(sizeof(float32_t) == 4U, "float32_t must be 32 bits");

/** @brief Fixed reference battery pack topology constants (Molicel INR-21700-P42A). */
#define KR_PACK_SERIES_GROUPS        (130U)
#define KR_PACK_PARALLEL_CELLS       (4U)
#define KR_PACK_PHYSICAL_CELLS       (520U)
#define KR_PACK_SEGMENTS             (5U)
#define KR_SEG_SERIES_GROUPS         (26U)
#define KR_SEG_PHYSICAL_CELLS        (104U)
#define KR_MIN_MONITORED_TEMP_CELLS  (156U)

/** @brief Candidate Analog Devices AFE topology upper bounds. */
#define KR_AFE_COUNT_MAX             (10U)
#define KR_AFE_CHANNELS_MAX          (16U)
#define KR_MAX_TEMP_SENSORS          (160U)
#define KR_BITMAP_WORDS_130          (5U)  /**< ceil(130 / 32) = 5 x 32-bit words = 160 bits. */
#define KR_BITMAP_WORDS_TEMP         (5U)  /**< ceil(160 / 32) = 5 x 32-bit words. */

/** @brief Generic API return status codes. */
typedef enum {
    KR_OK = 0,
    KR_ERR_INVALID_ARG = 1,
    KR_ERR_NOT_INITIALIZED = 2,
    KR_ERR_TIMEOUT = 3,
    KR_ERR_BUSY = 4,
    KR_ERR_INVALID_CFG = 5,
    KR_ERR_CFG_CRC = 6,
    KR_ERR_COMM_PEC = 7,
    KR_ERR_COMM_CCNT = 8,
    KR_ERR_COMM_CHAIN_BREAK = 9,
    KR_ERR_STALE_DATA = 10,
    KR_ERR_INVALID_DATA = 11,
    KR_ERR_QUEUE_FULL = 12,
    KR_ERR_QUEUE_EMPTY = 13,
    KR_ERR_NOT_SUPPORTED = 14,
    KR_ERR_NOT_AUTHORIZED = 15,
    KR_ERR_HW_FAULT = 16
} kr_status_t;

/** @brief Explicit measurement validity classification (Invalid != Healthy). */
typedef enum {
    KR_MEAS_INVALID = 0U,      /**< Default/uninitialized or calibration missing. */
    KR_MEAS_VALID = 1U,        /**< Validated against range, CRC/PEC, and plausibility. */
    KR_MEAS_STALE = 2U,        /**< Exceeded domain freshness window. */
    KR_MEAS_OPEN_WIRE = 3U,    /**< Open-circuit wire / tap detected. */
    KR_MEAS_SHORT_CIRCUIT = 4U,/**< Shorted sensor input detected. */
    KR_MEAS_OUT_OF_RANGE = 5U, /**< Saturated or non-finite physical value. */
    KR_MEAS_MASKED = 6U        /**< Explicitly masked unused AFE channel. */
} kr_meas_status_t;

/** @brief Domain-level communication integrity state. */
typedef enum {
    KR_COMM_UNKNOWN = 0U,
    KR_COMM_OK = 1U,
    KR_COMM_DEGRADED = 2U,     /**< Transient retry recovered within budget. */
    KR_COMM_FAULT = 3U         /**< Persistent timeout, PEC/CCNT error, or chain break. */
} kr_comm_status_t;

/**
 * @brief Wrap-safe elapsed-time helper for unsigned 32-bit millisecond counters.
 * @param now_ms Current monotonic millisecond timestamp.
 * @param start_ms Prior monotonic millisecond timestamp.
 * @return Elapsed milliseconds modulo 2^32.
 */
static inline uint32_t kr_elapsed_ms(uint32_t now_ms, uint32_t start_ms) {
    return (uint32_t)(now_ms - start_ms);
}

#ifdef __cplusplus
}
#endif

#endif /* KR_TYPES_H */
