// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file adi_driver_sil.c
 * @brief Deterministic virtual-clock SIL smoke scenario for emulated 130s4p ADI chain.
 *
 * Notice: Uses virtual AFE/pack emulation; validates clean-room ADI protocol, isoSPI
 * reversible link fault visibility, and fail-closed safety boundaries under virtual clock.
 */

#include "kr_adi_emulator.h"
#include "kr_hr_time.h"

#include <stdio.h>

static kr_adi_emu_t g_sil_emu;
static kr_isospi_ctx_t g_sil_iso;
static kr_adi_chain_ctx_t g_sil_chain;
static kr_adi_chain_cfg_t g_sil_cfg;

int main(void) {
    kr_isospi_cfg_t icfg;
    int32_t pack_uv[KR_PACK_SERIES_GROUPS];
    kr_meas_status_t pack_st[KR_PACK_SERIES_GROUPS];
    kr_adi_chain_health_t h;
    uint32_t now_us = 0UL;

    kr_host_reset_all();
    if ((kr_platform_init() != KR_OK) || (kr_platform_hr_time_init() != KR_OK)) {
        printf("SIL_FAIL: platform/hr_time init failed\n");
        return 1;
    }

    kr_adi_emu_init(&g_sil_emu, 10U, NULL, KR_SPI_BUS_AFE, KR_SPI_BUS_PACK_MON);
    kr_adi_emu_set_synthetic_pack(&g_sil_emu, 3620000L, 1000L);
    kr_adi_emu_attach(&g_sil_emu);

    kr_isospi_get_default_cfg(&icfg, 1U);
    kr_adi_chain_build_candidate_130s4p_cfg(&g_sil_cfg, 1U);
    if ((kr_isospi_init(&g_sil_iso, &icfg) != KR_OK) ||
        (kr_adi_chain_init(&g_sil_chain, &g_sil_iso, &g_sil_cfg) != KR_OK)) {
        printf("SIL_FAIL: isoSPI/chain init failed\n");
        return 1;
    }

    if ((kr_adi_chain_reset_ccnt(&g_sil_chain) != KR_OK) ||
        (kr_adi_chain_identify(&g_sil_chain) != KR_OK) ||
        (kr_adi_chain_write_and_verify_cfg(&g_sil_chain) != KR_OK) ||
        (kr_adi_chain_start_adcv(&g_sil_chain, false, false, false, false, 0U) != KR_OK)) {
        printf("SIL_FAIL: healthy boot scan failed\n");
        return 1;
    }

    kr_host_advance_time_us(1200UL);
    if ((kr_adi_chain_set_snap(&g_sil_chain, true) != KR_OK) ||
        (kr_adi_chain_read_all_cells(&g_sil_chain, pack_uv, pack_st) != KR_OK) ||
        (kr_adi_chain_set_snap(&g_sil_chain, false) != KR_OK)) {
        printf("SIL_FAIL: nominal cell readback failed\n");
        return 1;
    }

    (void)kr_platform_hr_time_get_us(&now_us);
    (void)kr_adi_chain_eval_health(&g_sil_chain, now_us, &h);
    if (!h.chain_healthy || !h.redundant_ring_intact || (pack_st[129] != KR_MEAS_VALID)) {
        printf("SIL_FAIL: healthy invariant failed\n");
        return 1;
    }

    /* Inject Port A link break + verify non-masked FSG26 #90 visibility during Port B recovery */
    g_sil_emu.faults.port_a_broken = true;
    if (kr_adi_chain_read_all_cells(&g_sil_chain, pack_uv, pack_st) != KR_OK) {
        printf("SIL_FAIL: Port B fallback readback failed\n");
        return 1;
    }
    (void)kr_platform_hr_time_get_us(&now_us);
    (void)kr_adi_chain_eval_health(&g_sil_chain, now_us, &h);
    if (h.port_a_ok || !h.broken_chain_detected || h.redundant_ring_intact) {
        printf("SIL_FAIL: Port A break was masked\n");
        return 1;
    }

    printf("SIL_PASS: emulated 130s4p ADI chain healthy (%ld..%ld uV) & dual-port ring fault verified.\n",
           (long)pack_uv[0], (long)pack_uv[129]);
    return 0;
}
