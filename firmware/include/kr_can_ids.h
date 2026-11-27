// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_can_ids.h
 * @brief AUTO-GENERATED Classical CAN 2.0A identifiers & protocol constants.
 * Source of truth: protocol/krbms_can_spec.json (generated via tools/can/generate_can_artifacts.py).
 */

#ifndef KR_CAN_IDS_H
#define KR_CAN_IDS_H

#define KR_CAN_PROTO_MAJOR          (1U)
#define KR_CAN_PROTO_MINOR          (0U)
#define KR_CAN_BITRATE_BPS          (500000UL)
#define KR_CAN_MSG_COUNT            (24U)

#define KR_CAN_ID_KR_HEARTBEAT             (0x100U)
#define KR_CAN_PERIOD_KR_HEARTBEAT         (20UL)
#define KR_CAN_ID_KR_SAFETY_FAULTS         (0x101U)
#define KR_CAN_PERIOD_KR_SAFETY_FAULTS     (20UL)
#define KR_CAN_ID_KR_PACK_ELECTRICAL       (0x102U)
#define KR_CAN_PERIOD_KR_PACK_ELECTRICAL   (20UL)
#define KR_CAN_ID_KR_CELL_STATS            (0x103U)
#define KR_CAN_PERIOD_KR_CELL_STATS        (50UL)
#define KR_CAN_ID_KR_TEMP_STATS            (0x104U)
#define KR_CAN_PERIOD_KR_TEMP_STATS        (100UL)
#define KR_CAN_ID_KR_ESTIMATION            (0x105U)
#define KR_CAN_PERIOD_KR_ESTIMATION        (100UL)
#define KR_CAN_ID_KR_CURRENT_LIMITS        (0x106U)
#define KR_CAN_PERIOD_KR_CURRENT_LIMITS    (20UL)
#define KR_CAN_ID_KR_BMS_SHUTDOWN_STATE    (0x107U)
#define KR_CAN_PERIOD_KR_BMS_SHUTDOWN_STATE (20UL)
#define KR_CAN_ID_KR_BALANCING_STATUS      (0x108U)
#define KR_CAN_PERIOD_KR_BALANCING_STATUS  (200UL)
#define KR_CAN_ID_KR_EXTERNAL_STATUS       (0x109U)
#define KR_CAN_PERIOD_KR_EXTERNAL_STATUS   (200UL)
#define KR_CAN_ID_KR_ENERGY_CHARGE         (0x10AU)
#define KR_CAN_PERIOD_KR_ENERGY_CHARGE     (500UL)
#define KR_CAN_ID_KR_SYSTEM_HEALTH         (0x10BU)
#define KR_CAN_PERIOD_KR_SYSTEM_HEALTH     (200UL)
#define KR_CAN_ID_KR_SEG_TELEMETRY_0       (0x120U)
#define KR_CAN_PERIOD_KR_SEG_TELEMETRY_0   (200UL)
#define KR_CAN_ID_KR_SEG_TELEMETRY_1       (0x121U)
#define KR_CAN_PERIOD_KR_SEG_TELEMETRY_1   (200UL)
#define KR_CAN_ID_KR_SEG_TELEMETRY_2       (0x122U)
#define KR_CAN_PERIOD_KR_SEG_TELEMETRY_2   (200UL)
#define KR_CAN_ID_KR_SEG_TELEMETRY_3       (0x123U)
#define KR_CAN_PERIOD_KR_SEG_TELEMETRY_3   (200UL)
#define KR_CAN_ID_KR_SEG_TELEMETRY_4       (0x124U)
#define KR_CAN_PERIOD_KR_SEG_TELEMETRY_4   (200UL)
#define KR_CAN_ID_KR_CELL_BULK_META        (0x200U)
#define KR_CAN_PERIOD_KR_CELL_BULK_META    (500UL)
#define KR_CAN_ID_KR_CELL_BULK_DATA        (0x201U)
#define KR_CAN_PERIOD_KR_CELL_BULK_DATA    (500UL)
#define KR_CAN_ID_KR_BAL_MASK_DATA         (0x202U)
#define KR_CAN_PERIOD_KR_BAL_MASK_DATA     (1000UL)
#define KR_CAN_ID_KR_TEMP_BULK_META        (0x300U)
#define KR_CAN_PERIOD_KR_TEMP_BULK_META    (500UL)
#define KR_CAN_ID_KR_TEMP_BULK_DATA        (0x301U)
#define KR_CAN_PERIOD_KR_TEMP_BULK_DATA    (500UL)
#define KR_CAN_ID_KR_FAULT_EVENT           (0x600U)
#define KR_CAN_ID_KR_BUILD_IDENTITY        (0x601U)
#define KR_CAN_PERIOD_KR_BUILD_IDENTITY    (1000UL)

#endif /* KR_CAN_IDS_H */
