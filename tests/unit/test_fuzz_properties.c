// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_fuzz_properties.c
 * @brief deterministic reproducible fuzz & property-based verification tests.
 */

#include "unity.h"
#include "kr_adi_proto.h"
#include "kr_can.h"
#include "kr_can_codec.h"
#include "kr_cfg.h"
#include "kr_cfg_defaults.h"
#include "kr_curr_integ.h"
#include "kr_data_mgr.h"
#include "kr_meas_val.h"
#include "kr_platform_host.h"
#include "kr_timebase.h"

#include <string.h>

static uint32_t g_rng_state;

static void rng_seed(uint32_t seed) {
    g_rng_state = (seed == 0UL) ? 1UL : seed;
}

static uint32_t rng_u32(void) {
    uint32_t x = g_rng_state;
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    g_rng_state = x;
    return x;
}

void setUp(void) {
    kr_host_reset_all();
}

void tearDown(void) {}

void test_m10_fuzz_adi_pec_and_can_rx_codec_properties(void) {
    uint32_t i;

    rng_seed(0x4B52424DUL);

    /* Property 1: Random 4B ADI cmd frames with corrupted bits must never pass verify when PEC bit flips */
    for (i = 0U; i < 500U; i++) {
        uint8_t cmd_frame[KR_ADI_CMD_FRAME_BYTES];
        uint16_t cmd11 = (uint16_t)(rng_u32() & 0x07FFU);
        uint16_t decoded = 0U;
        uint8_t byte_idx = (uint8_t)(rng_u32() % KR_ADI_CMD_FRAME_BYTES);
        uint8_t bit_mask = (uint8_t)(1U << (rng_u32() & 7U));

        TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_encode_cmd(cmd11, cmd_frame));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_verify_cmd_frame(cmd_frame, &decoded));
        TEST_ASSERT_EQUAL_UINT16(cmd11, decoded);

        /* Flip single bit (always changes either cmd or PEC15, and cmd_frame[1] LSB!=0 also fails) */
        cmd_frame[byte_idx] ^= bit_mask;
        TEST_ASSERT_NOT_EQUAL(KR_OK, kr_adi_verify_cmd_frame(cmd_frame, &decoded));
    }

    /* Property 2: Random 8B write slots detect single-bit corruption in PEC10 */
    for (i = 0U; i < 500U; i++) {
        uint8_t raw[KR_ADI_REG_GROUP_BYTES];
        uint8_t slot[KR_ADI_DATA_SLOT_BYTES];
        uint8_t dec[KR_ADI_REG_GROUP_BYTES];
        uint8_t ccnt = 0U;
        uint8_t k;

        for (k = 0U; k < KR_ADI_REG_GROUP_BYTES; k++) {
            raw[k] = (uint8_t)(rng_u32() & 0xFFU);
        }
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_encode_write_slot(raw, slot));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_adi_decode_read_slot(slot, dec, &ccnt));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(raw, dec, KR_ADI_REG_GROUP_BYTES);

        slot[rng_u32() % KR_ADI_REG_GROUP_BYTES] ^= (uint8_t)(1U << (rng_u32() & 7U));
        TEST_ASSERT_NOT_EQUAL(KR_OK, kr_adi_decode_read_slot(slot, dec, &ccnt));
    }

    /* Property 3: Arbitrary CAN RX frames never crash validator & never bypass read-only policy */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_can_init(&((const kr_cfg_bundle_t){ .can = {
        .bitrate_bps = 500000UL, .classical_can_only = true, .protocol_version = 1U,
        .critical_tx_period_ms = 20U, .cell_sweep_period_ms = 200U,
        .temp_sweep_period_ms = 500U, .charger_rx_timeout_ms = 1000U
    } }).can));

    for (i = 0U; i < 500U; i++) {
        kr_can_frame_t rx;
        kr_can_rx_verdict_t res;
        uint8_t k;
        rx.std_id = (uint16_t)(rng_u32() & 0x0FFFU);
        rx.dlc = (uint8_t)(rng_u32() & 0x0FU);
        rx.timestamp_ms = rng_u32();
        for (k = 0U; k < 8U; k++) {
            rx.data[k] = (uint8_t)(rng_u32() & 0xFFU);
        }
        res = kr_can_validate_rx_frame(&rx);
        TEST_ASSERT_TRUE((res == KR_CAN_RX_OK_READONLY_IGNORED) ||
                         (res == KR_CAN_RX_ERR_BAD_DLC) ||
                         (res == KR_CAN_RX_ERR_UNSUPPORTED_ID) ||
                         (res == KR_CAN_RX_ERR_UNSUPPORTED_PROTO) ||
                         (res == KR_CAN_RX_ERR_CRC_MISMATCH));
    }
}

void test_m10_fuzz_cfg_timebase_curr_accum_meas_val_and_dm(void) {
    uint32_t i;
    kr_curr_accum_t acc;
    kr_pack_snapshot_t pk_in;
    kr_pack_snapshot_t pk_out;

    rng_seed(0x20261010UL);

    /* Property 4: Wrap-safe elapsed_ms == modular distance for any u32 base + small delta <= 1,000,000 ms */
    for (i = 0U; i < 500U; i++) {
        uint32_t t0 = rng_u32();
        uint32_t dt = (rng_u32() % 1000000UL);
        uint32_t t1 = (uint32_t)(t0 + dt);
        TEST_ASSERT_EQUAL_UINT32(dt, kr_elapsed_ms(t1, t0));
        TEST_ASSERT_EQUAL(dt <= 500000UL, kr_time_is_fresh(t1, t0, 500000UL));
    }

    /* Property 5: 64-bit accumulator absolute throughput is ALWAYS monotonic non-decreasing */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_init(&acc));
    uint32_t t_cur = 0xFFFFFF80UL;
    uint64_t prev_abs = 0ULL;
    for (i = 0U; i < 400U; i++) {
        int32_t curr_ma = (int32_t)((int32_t)(rng_u32() % 400000UL) - INT32_C(200000));
        t_cur = (uint32_t)(t_cur + UINT32_C(10));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_curr_accum_update(&acc, t_cur, curr_ma, KR_MEAS_VALID));
        TEST_ASSERT_TRUE(acc.cum_abs_charge_ma_ms >= prev_abs);
        prev_abs = acc.cum_abs_charge_ma_ms;
    }

    /* Property 6: Mutating random bits of cfg bundle invalidates CRC unless re-signed */
    for (i = 0U; i < 200U; i++) {
        kr_cfg_bundle_t cfg;
        bool allow_phys = true;
        kr_cfg_build_simulation_default(&cfg);
        cfg.safety.cell_ov_trip_mv = (uint16_t)(4100U + (rng_u32() % 500U));
        /* Without updating crc32, validate_for_target passes because it recomputes, so test validate_bundle directly! */
        TEST_ASSERT_EQUAL_INT(KR_ERR_CFG_CRC, kr_cfg_validate_bundle(&cfg, kr_cfg_compute_crc32(&cfg), &allow_phys));
        TEST_ASSERT_FALSE(allow_phys);
    }

    /* Property 7: Data Manager preserves exact atomic copy of random timestamps & 64-bit fields */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_platform_init());
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_mgr_init());
    for (i = 1U; i <= 100U; i++) {
        memset(&pk_in, 0, sizeof(pk_in));
        pk_in.generation = i;
        pk_in.acq_timestamp_ms = rng_u32();
        pk_in.cum_abs_charge_ma_ms = ((uint64_t)rng_u32() << 32U) | (uint64_t)rng_u32();
        pk_in.cum_charge_ma_ms = (int64_t)pk_in.cum_abs_charge_ma_ms;
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_publish_pack(&pk_in, 2UL));
        TEST_ASSERT_EQUAL_INT(KR_OK, kr_data_read_pack(&pk_out, 2UL));
        TEST_ASSERT_EQUAL_UINT64(pk_in.cum_abs_charge_ma_ms, pk_out.cum_abs_charge_ma_ms);
        TEST_ASSERT_EQUAL_INT64(pk_in.cum_charge_ma_ms, pk_out.cum_charge_ma_ms);
    }
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_m10_fuzz_adi_pec_and_can_rx_codec_properties);
    RUN_TEST(test_m10_fuzz_cfg_timebase_curr_accum_meas_val_and_dm);
    return UNITY_END();
}
